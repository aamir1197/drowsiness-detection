// ESP32 alert unit for the drowsiness detector.
// Listens on USB serial (115200 baud) for one-byte commands from detect.py:
//   '1' -> drowsy: buzzer on, red LED on, servo to ALERT_ANGLE
//   '0' -> awake:  everything off, servo back to REST_ANGLE
// Needs the ESP32Servo library (Arduino Library Manager).

#include <ESP32Servo.h>

const int BUZZER_PIN = 25;
const int LED_PIN = 26;
const int SERVO_PIN = 27;
const int REST_ANGLE = 0;
const int ALERT_ANGLE = 90;

Servo servo;
bool alarmOn = false;

void setAlarm(bool on) {
  alarmOn = on;
  digitalWrite(LED_PIN, on ? HIGH : LOW);
  if (!on) noTone(BUZZER_PIN);
  servo.write(on ? ALERT_ANGLE : REST_ANGLE);
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  servo.attach(SERVO_PIN);
  setAlarm(false);
  Serial.println("alert unit ready");
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '1') setAlarm(true);
    else if (c == '0') setAlarm(false);
  }
  // Pulse the buzzer while the alarm is on so it is hard to ignore.
  if (alarmOn) {
    tone(BUZZER_PIN, (millis() / 250) % 2 ? 2000 : 1500);
  }
  delay(10);
}
