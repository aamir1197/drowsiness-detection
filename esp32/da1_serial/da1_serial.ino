// ESP32 alert unit for the drowsiness detector.
// Listens on USB serial (115200 baud) for one-byte commands from detect.py:
//   '1' -> drowsy: buzzer on, red LED on, servo to ALERT_ANGLE
//   '0' -> awake:  everything off, servo back to REST_ANGLE
// Pins match the team build: buzzer GPIO 18, red LED GPIO 5 (via 220 ohm), servo GPIO 19.
// Needs the ESP32Servo library (Arduino Library Manager).

#include <ESP32Servo.h>

const int BUZZER_PIN = 18;
const int LED_PIN = 5;
const int SERVO_PIN = 19;
const int TONE_HZ = 2000;
const int REST_ANGLE = 0;
const int ALERT_ANGLE = 90;

Servo servo;
bool alarmOn = false;

void setAlarm(bool on);

void setAlarm(bool on) {
  alarmOn = on;
  digitalWrite(LED_PIN, on ? HIGH : LOW);
  if (on) tone(BUZZER_PIN, TONE_HZ);
  else noTone(BUZZER_PIN);
  servo.write(on ? ALERT_ANGLE : REST_ANGLE);
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  // Let ESP32Servo manage the PWM timers so the servo and the buzzer tone don't clash.
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);
  servo.setPeriodHertz(50);
  servo.attach(SERVO_PIN, 500, 2400);
  setAlarm(false);
  Serial.println("alert unit ready");
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '1') setAlarm(true);
    else if (c == '0') setAlarm(false);
  }
  delay(10);
}
