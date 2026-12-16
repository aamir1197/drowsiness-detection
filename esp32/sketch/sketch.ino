// ESP32 edge node: Smart Driver Drowsiness Detection & Alert System (DA2)
//
// - Reads head tilt from an MPU6050 at 20 Hz (I2C, SDA 21 / SCL 22).
// - Receives the PC's eye-closure decision over MQTT (.../vision) and acks each message.
// - Fuses both into NORMAL / DROWSY / TILT_WARN / CRITICAL and drives the buzzer,
//   LED and servo itself, so the alarm works even with no network.
// - Publishes telemetry (.../sensor, 2 Hz), state changes (.../alert) and
//   online/offline (.../status, retained, with a Last Will).
//
// Sensing and actuation run in loop(). Wi-Fi and MQTT run in their own FreeRTOS
// task, so a slow or dead network never delays the alarm.
//
// Libraries: Adafruit MPU6050, Adafruit Unified Sensor, PubSubClient, ArduinoJson (v7), ESP32Servo.

#include <Arduino.h>
#include <WiFi.h>
#include <Wire.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <ESP32Servo.h>

#include "config.h"
#include "fusion.h"

using fusion::Alert;

#define T_VISION TOPIC_PREFIX "vision"
#define T_ACK TOPIC_PREFIX "ack"
#define T_SENSOR TOPIC_PREFIX "sensor"
#define T_ALERT TOPIC_PREFIX "alert"
#define T_STATUS TOPIC_PREFIX "status"

static const float G = 9.80665f;

struct AlertEvent;

// Prototypes (declared here so the Arduino builder doesn't have to generate them)
static fusion::Vec3 readAccel(float *gyroDegPerS);
static void calibrate();
static void applyOutputs(const fusion::Outputs &o);
static void onMessage(char *topic, byte *payload, unsigned int len);
static bool connectMqtt();
static void publishSensor();
static void publishAlert(const AlertEvent &ev);
static void netTask(void *);

// ---------- state shared by the two tasks (guarded by `lock`) ----------
static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static fusion::Fusion fz;

struct Snapshot {
  Alert alert = Alert::NORMAL;
  fusion::Vec3 acc{0, 0, G};
  float tilt = 0, gyro = 0;
  bool visionOk = false, buzzer = false, led = false, servo = false;
};
static Snapshot snap;

struct AlertEvent {
  Alert from, to;
  char cause[12];
};
static QueueHandle_t alertQueue;

// ---------- hardware ----------
static Adafruit_MPU6050 mpu;
static Servo servo;
static bool imuOk = false;
static fusion::Vec3 upright{0, 0, G};  // replaced by calibration

// ---------- network (used only by netTask) ----------
static WiFiClient net;
static PubSubClient mqtt(net);
static uint32_t sensorSeq = 0;

// ============================================================
// Sensing
// ============================================================

static fusion::Vec3 readAccel(float *gyroDegPerS) {
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);
  if (gyroDegPerS) {
    const float w = sqrtf(g.gyro.x * g.gyro.x + g.gyro.y * g.gyro.y + g.gyro.z * g.gyro.z);
    *gyroDegPerS = w * 180.0f / PI;
  }
  return {a.acceleration.x, a.acceleration.y, a.acceleration.z};
}

// Average a few readings with the head upright; that direction becomes "0 degrees".
static void calibrate() {
  fusion::Vec3 sum{0, 0, 0};
  for (int i = 0; i < CALIBRATION_SAMPLES; i++) {
    const fusion::Vec3 a = readAccel(nullptr);
    sum.x += a.x; sum.y += a.y; sum.z += a.z;
    delay(20);
  }
  const fusion::Vec3 avg{sum.x / CALIBRATION_SAMPLES, sum.y / CALIBRATION_SAMPLES,
                         sum.z / CALIBRATION_SAMPLES};
  if (fusion::length(avg) > 0.5f * G) upright = avg;  // ignore a sensor reading nonsense
  Serial.printf("[imu] upright reference = (%.2f, %.2f, %.2f) m/s^2\n", upright.x, upright.y, upright.z);
}

// ============================================================
// Actuation
// ============================================================

static void applyOutputs(const fusion::Outputs &o) {
  static uint16_t lastTone = 1;  // force the first update
  static int lastDeg = -1;
  static bool lastLed = true;

  if (o.toneHz != lastTone) {
    if (o.toneHz) tone(PIN_BUZZER, o.toneHz);
    else noTone(PIN_BUZZER);
    lastTone = o.toneHz;
  }
  if (o.led != lastLed) {
    digitalWrite(PIN_LED, o.led ? HIGH : LOW);
    lastLed = o.led;
  }
  const int deg = o.servoSweep ? o.servoDeg : 0;
  if (deg != lastDeg) {
    servo.write(deg);
    lastDeg = deg;
  }
}

// ============================================================
// Network task
// ============================================================

static void onMessage(char *topic, byte *payload, unsigned int len) {
  if (strcmp(topic, T_VISION) != 0) return;
  JsonDocument doc;
  if (deserializeJson(doc, payload, len)) return;  // ignore malformed messages

  const long seq = doc["seq"] | -1L;
  const float ear = doc["ear"] | 0.0f;
  const bool drowsy = doc["drowsy"].as<bool>();  // accepts 1/0 or true/false
  const bool face = doc["face"].as<bool>();

  const uint32_t now = millis();
  portENTER_CRITICAL(&lock);
  fz.onVision(now, drowsy, face, ear);
  portEXIT_CRITICAL(&lock);

  // Echo the sequence number at once so the PC can measure the round trip.
  char ack[32];
  snprintf(ack, sizeof ack, "{\"vseq\":%ld}", seq);
  mqtt.publish(T_ACK, ack);
}

static bool connectMqtt() {
  char id[32];
  snprintf(id, sizeof id, "esp32-drowsy-%06lx", (unsigned long)(ESP.getEfuseMac() & 0xFFFFFF));
  Serial.printf("[mqtt] connecting to %s:%d as %s ... ", MQTT_HOST, MQTT_PORT, id);
  // Last Will: if we vanish without disconnecting, the broker publishes "offline" for us.
  if (!mqtt.connect(id, nullptr, nullptr, T_STATUS, 1, true, "offline")) {
    Serial.printf("failed (state %d)\n", mqtt.state());
    return false;
  }
  Serial.println("ok");
  mqtt.publish(T_STATUS, "online", true);  // retained: late dashboards still see it
  mqtt.subscribe(T_VISION, 0);
  return true;
}

static void publishSensor() {
  Snapshot s;
  float ear;
  bool drowsy, face;
  portENTER_CRITICAL(&lock);
  s = snap;
  ear = fz.ear();
  drowsy = fz.visionDrowsy();
  face = fz.face();
  portEXIT_CRITICAL(&lock);

  JsonDocument doc;
  doc["seq"] = ++sensorSeq;
  if (s.visionOk && face) doc["ear"] = roundf(ear * 1000) / 1000;
  else doc["ear"] = nullptr;  // no fresh face measurement
  doc["drowsy"] = drowsy ? 1 : 0;
  doc["face"] = face ? 1 : 0;
  doc["vision"] = s.visionOk ? "OK" : "LOST";
  doc["tilt"] = roundf(s.tilt * 10) / 10;
  doc["gyro"] = roundf(s.gyro * 10) / 10;
  doc["ax"] = roundf(s.acc.x / G * 100) / 100;
  doc["ay"] = roundf(s.acc.y / G * 100) / 100;
  doc["az"] = roundf(s.acc.z / G * 100) / 100;
  doc["imu"] = imuOk ? 1 : 0;
  doc["alert"] = fusion::alertName(s.alert);
  doc["buzzer"] = s.buzzer ? 1 : 0;
  doc["led"] = s.led ? 1 : 0;
  doc["servo"] = s.servo ? 1 : 0;
  doc["uptime"] = millis() / 1000;

  char buf[384];
  const size_t n = serializeJson(doc, buf, sizeof buf);
  mqtt.publish(T_SENSOR, (const uint8_t *)buf, n, false);
}

static void publishAlert(const AlertEvent &ev) {
  JsonDocument doc;
  doc["from"] = fusion::alertName(ev.from);
  doc["alert"] = fusion::alertName(ev.to);
  doc["cause"] = ev.cause;
  char buf[128];
  const size_t n = serializeJson(doc, buf, sizeof buf);
  mqtt.publish(T_ALERT, (const uint8_t *)buf, n, false);
}

static void netTask(void *) {
  uint32_t lastWifiTry = millis(), lastMqttTry = 0, lastTelemetry = 0;
  bool first = true;
  for (;;) {
    const uint32_t now = millis();
    if (WiFi.status() != WL_CONNECTED) {
      if (now - lastWifiTry > 10000) {  // nudge the radio every 10 s
        lastWifiTry = now;
        WiFi.disconnect();
        WiFi.begin(WIFI_SSID, WIFI_PASS, WIFI_CHANNEL);
      }
      xQueueReset(alertQueue);  // nobody to tell; the dashboard shows OFFLINE
    } else if (!mqtt.connected()) {
      if (first || now - lastMqttTry >= 3000) {
        first = false;
        lastMqttTry = now;
        connectMqtt();
      }
      xQueueReset(alertQueue);
    } else {
      mqtt.loop();
      AlertEvent ev;
      while (xQueueReceive(alertQueue, &ev, 0) == pdTRUE) publishAlert(ev);
      if (now - lastTelemetry >= TELEMETRY_PERIOD_MS) {
        lastTelemetry = now;
        publishSensor();
      }
    }
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

// ============================================================
// Arduino entry points
// ============================================================

void setup() {
  Serial.begin(115200);
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);

  // Let ESP32Servo manage the PWM timers so the servo and the buzzer tone don't clash.
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);
  servo.setPeriodHertz(50);
  servo.attach(PIN_SERVO, 500, 2400);
  servo.write(0);

  Wire.begin(PIN_SDA, PIN_SCL);
  imuOk = mpu.begin();
  if (imuOk) {
    mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
    Serial.println("[imu] MPU6050 found, keep the head upright for calibration");
    calibrate();
  } else {
    Serial.println("[imu] MPU6050 not found: running on vision only");
  }

  alertQueue = xQueueCreate(16, sizeof(AlertEvent));

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS, WIFI_CHANNEL);
  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setCallback(onMessage);
  mqtt.setKeepAlive(MQTT_KEEPALIVE_S);
  mqtt.setBufferSize(512);
  xTaskCreatePinnedToCore(netTask, "net", 8192, nullptr, 1, nullptr, 0);

  Serial.println("[edge] ready");
}

void loop() {
  static uint32_t lastImu = 0;
  static Alert last = Alert::NORMAL;
  const uint32_t now = millis();

  // 1. Read the MPU6050 every 50 ms and update the tilt.
  if (now - lastImu >= IMU_PERIOD_MS) {
    lastImu = now;
    float gyro = 0;
    const fusion::Vec3 a = imuOk ? readAccel(&gyro) : upright;
    const float tilt = imuOk ? fusion::angleDeg(a, upright) : 0;
    portENTER_CRITICAL(&lock);
    fz.onTilt(now, tilt);
    snap.acc = a;
    snap.tilt = tilt;
    snap.gyro = gyro;
    portEXIT_CRITICAL(&lock);
  }

  // 2. Fuse eyes + head into one state.
  Alert state;
  bool visionOk;
  AlertEvent ev;
  portENTER_CRITICAL(&lock);
  state = fz.evaluate(now);
  visionOk = fz.visionLinkOk(now);
  strncpy(ev.cause, state == Alert::NORMAL ? "cleared" : fz.cause(now), sizeof ev.cause);
  portEXIT_CRITICAL(&lock);
  ev.cause[sizeof ev.cause - 1] = '\0';

  // 3. Drive the actuators locally, without waiting for the network.
  const fusion::Outputs out = fusion::outputsFor(state, now);
  applyOutputs(out);

  portENTER_CRITICAL(&lock);
  snap.alert = state;
  snap.visionOk = visionOk;
  snap.buzzer = state != Alert::NORMAL;
  snap.led = out.led;
  snap.servo = out.servoSweep;
  portEXIT_CRITICAL(&lock);

  // 4. Report state changes.
  if (state != last) {
    ev.from = last;
    ev.to = state;
    Serial.printf("[alert] %s -> %s (%s)\n", fusion::alertName(last), fusion::alertName(state), ev.cause);
    xQueueSend(alertQueue, &ev, 0);
    last = state;
  }
  delay(2);
}
