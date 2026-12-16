// Settings for the ESP32 edge node. Change these to match your setup.
#pragma once

// Wi-Fi. "Wokwi-GUEST" with no password is the simulator's built-in access point.
#define WIFI_SSID "Wokwi-GUEST"
#define WIFI_PASS ""
#define WIFI_CHANNEL 6  // Wokwi-GUEST is on channel 6; ignored on real networks

// MQTT broker. The public HiveMQ broker needs no account and is reachable from Wokwi.
// It has no login or encryption: anyone can read these topics. Use a private broker for real data.
#define MQTT_HOST "broker.hivemq.com"
#define MQTT_PORT 1883
#define MQTT_KEEPALIVE_S 15

// Every topic starts with this prefix. The public broker is shared, so keep it unique,
// and use the same prefix in python/drowsiness_detector.py and node-red/flows.json.
#define TOPIC_PREFIX "vitcps/aamir1197/drowsiness/driver/"

// Pins (same as the DA1 build)
#define PIN_BUZZER 18
#define PIN_LED 5
#define PIN_SERVO 19
#define PIN_SDA 21
#define PIN_SCL 22

// Timing (milliseconds)
#define IMU_PERIOD_MS 50        // read the MPU6050 at 20 Hz
#define TELEMETRY_PERIOD_MS 500 // publish on .../sensor twice a second
#define CALIBRATION_SAMPLES 50  // readings averaged for the upright reference
