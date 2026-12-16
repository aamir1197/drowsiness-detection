# Smart Driver Drowsiness Detection & Alert System

[![CI](https://github.com/aamir1197/drowsiness-detection/actions/workflows/ci.yml/badge.svg)](https://github.com/aamir1197/drowsiness-detection/actions/workflows/ci.yml)
![Python](https://img.shields.io/badge/Python-3776AB?logo=python&logoColor=white)
![OpenCV](https://img.shields.io/badge/OpenCV-5C3EE8?logo=opencv&logoColor=white)
![ESP32](https://img.shields.io/badge/ESP32-E7352C?logo=espressif&logoColor=white)
![MQTT](https://img.shields.io/badge/MQTT-660066?logo=mqtt&logoColor=white)
![Node-RED](https://img.shields.io/badge/Node--RED-8F0000?logo=nodered&logoColor=white)
![Wokwi](https://img.shields.io/badge/Wokwi-simulation-1A1A1A)

Two independent sensors watch the driver. A webcam measures how open the eyes are, and an MPU6050 measures how far the head has dropped. An ESP32 fuses both into one of four alert levels, drives a buzzer, LED and servo on the spot, and streams everything over MQTT to a live Node-RED dashboard that a fleet manager could watch remotely.

![Node-RED dashboard during a CRITICAL alert: eyes closed and head dropped](docs/dashboard-critical.png)

Course project for **BECE402L, Communication for Cyber-Physical Systems**, VIT Chennai, 2025–26, built in two digital assignments (DA1 and DA2).
Faculty: Prof. Priyadarshini R R. Team: Sreerag R, Aamir, Shyamgokul.

> **About this code.** The team built and demonstrated the system in the Wokwi simulator for DA2. This repository is a complete rebuild of it, written in December 2026 from the team's DA2 design document, with the same pins, thresholds, MQTT topics, alert states and test plan. The [tests](#tests) section says what has been checked so far. It has not yet been run with a real webcam or inside Wokwi.

## Quick start

Start the three parts in this order: dashboard, ESP32, vision node.

**1. Dashboard (Node-RED).** Install [Node.js](https://nodejs.org), then:

```bash
npm install -g --unsafe-perm node-red
cd ~/.node-red && npm install node-red-dashboard
node-red
```

Open http://127.0.0.1:1880, choose **Import** from the menu, pick [`node-red/flows.json`](node-red/flows.json) and press **Deploy**. The dashboard is at http://127.0.0.1:1880/ui.

**2. ESP32 edge node (Wokwi).** Create a new ESP32 Arduino project on [wokwi.com](https://wokwi.com) and copy in the five files from [`esp32/sketch/`](esp32/sketch): `sketch.ino`, `fusion.h`, `config.h`, `diagram.json` and `libraries.txt`. Press play. The serial monitor shows the calibration and `[mqtt] ... ok`, and the dashboard turns ONLINE. Click the MPU6050 to tilt the "head" with its acceleration sliders: X = 0.5 g with Z = 1 g is about 27°.

**3. Vision node (Python, on the PC with the webcam).**

```bash
cd python
python -m venv .venv && source .venv/bin/activate   # Windows: .venv\Scripts\activate
pip install -r requirements.txt
# download http://dlib.net/files/shape_predictor_68_face_landmarks.dat.bz2 and unzip it here
python drowsiness_detector.py
```

Close your eyes for 3 seconds and Wokwi and the dashboard switch to DROWSY. Press `q` to stop. The run's logs and a communication summary are saved in `python/logs/`.

**No camera or Wokwi at hand?** `python python/drowsiness_detector.py --source synthetic` replays scripted eye closures, and `python tools/esp32_stub.py` stands in for the ESP32 (it speaks the same MQTT protocol). Add `--broker localhost` to both if you run your own broker.

**Your own topic prefix.** The public broker is shared, so every topic starts with `vitcps/aamir1197/drowsiness/driver/`. To change it, edit `TOPIC_PREFIX` in `esp32/sketch/config.h`, pass `--prefix` to the Python scripts, and edit the three MQTT-in nodes in Node-RED.

## Why two sensors

A camera alone fails when the face turns away, the light is poor or the head drops out of frame. An accelerometer doesn't need light. Adding one, plus a network link, turns a local gadget into a cyber-physical system that senses, decides, acts and reports.

## Architecture

```mermaid
flowchart LR
    subgraph Sensing
        CAM[Webcam<br/>~16 fps]
        MPU[MPU6050<br/>accel + gyro, 20 Hz]
    end
    subgraph Edge["Edge processing + actuation"]
        PC[PC vision node<br/>Python · OpenCV · dlib<br/>EAR under 0.25 for 48 frames]
        ESP[ESP32 edge node<br/>head tilt over 15° for 1 s<br/>fuses into 4 alert states]
        ACT[Buzzer · LED · servo<br/>GPIO 18, 5, 19]
    end
    subgraph Network["Network + monitoring"]
        BRK[(MQTT broker)]
        DASH[Node-RED dashboard<br/>gauges, charts, pop-ups]
    end
    CAM -- USB --> PC
    MPU -- I2C --> ESP
    PC -- vision --> BRK
    BRK -- vision --> ESP
    ESP -- ack --> BRK
    BRK -- ack --> PC
    ESP -- sensor, alert, status --> BRK
    BRK --> DASH
    ESP --> ACT
```

The PC and the ESP32 never talk directly: every message passes through a topic on the broker. The alarm path (MPU6050 → ESP32 → actuators) stays entirely on the ESP32. In the firmware, sensing and actuation run in the Arduino `loop()`, while Wi-Fi and MQTT run in a separate FreeRTOS task, so a slow or dead network never delays the alarm.

## Eyes: the eye aspect ratio (EAR)

dlib places 68 landmarks on the face, six of them around each eye:

**EAR = (‖p₂ − p₆‖ + ‖p₃ − p₅‖) / (2 ‖p₁ − p₄‖)**

- **EAR** is the eye aspect ratio. It has no unit: about 0.30 with the eye open, about 0.10 with it shut.
- **p₁ … p₆** are the six landmarks around one eye, as (x, y) pixel positions. p₁ and p₄ are the corners, p₂ and p₃ sit on the upper lid, and p₆ and p₅ sit on the lower lid directly below them.
- **‖a − b‖** is the straight-line distance between two landmarks.

The top measures the eye opening twice and the bottom is the eye's width (doubled to balance the two vertical gaps), so EAR doesn't change with distance from the camera. Both eyes are averaged. The vision node calls the driver drowsy when EAR stays **below 0.25 for 48 frames in a row**, about 3 s at 16 fps. A blink lasts 100–400 ms, only a few frames, so it never triggers the alarm. The method comes from Soukupová and Čech (2016).

## Head: tilt from the MPU6050

When the head is still, the accelerometer reads only gravity, so the direction of that reading gives the head's orientation. At start-up the ESP32 averages 50 readings with the head upright and keeps that as the reference. Every 50 ms it compares the current reading with it:

**θ = cos⁻¹( (a · b) / (‖a‖ ‖b‖) ) × 180 / π**

- **θ** is the head tilt in degrees.
- **a** = (aₓ, a_y, a_z) is the current accelerometer reading, in m/s².
- **b** is the reference reading recorded with the head upright.
- **a · b** is the dot product, aₓbₓ + a_y b_y + a_z b_z.
- **‖a‖** and **‖b‖** are the lengths of the two vectors.
- **180 / π** converts radians to degrees.

Tilt counts as abnormal only when **θ > 15° for at least 1 s**, which ignores quick glances at the mirrors. Calibrating at start-up means the sensor doesn't have to be mounted perfectly straight. Example: 0.5 g on X with 1 g on Z gives θ = tan⁻¹(0.5) ≈ 26.6°, which is abnormal. The gyroscope's total rotation speed is also sent, for detecting sudden head jerks later.

## Fusion: four alert states

| Eyes closed ≥ 3 s | Head tilt > 15° for 1 s | State | Buzzer | LED | Servo |
|---|---|---|---|---|---|
| no | no | `NORMAL` | off | off | idle |
| yes | no | `DROWSY` | steady 2000 Hz | on | idle |
| no | yes | `TILT_WARN` | steady 2000 Hz | on | idle |
| yes | yes | `CRITICAL` | pulsed 2500 Hz | on | sweeps 0° ↔ 90° |

Two rules keep it safe:

- **Act locally.** The ESP32 decides and drives the actuators itself, without waiting for the network.
- **Ignore stale vision.** If no camera message arrives for 2 s, the ESP32 marks the camera link `LOST` and runs on the MPU6050 alone, instead of trusting an old "awake" value.

```mermaid
stateDiagram-v2
    [*] --> NORMAL
    NORMAL --> DROWSY: eyes closed 3 s
    NORMAL --> TILT_WARN: tilt over 15° for 1 s
    DROWSY --> CRITICAL: head also drops
    TILT_WARN --> CRITICAL: eyes also close
    DROWSY --> NORMAL: eyes open
    TILT_WARN --> NORMAL: head upright
    CRITICAL --> DROWSY: head upright
    CRITICAL --> TILT_WARN: eyes open
```

## MQTT design

MQTT is a lightweight publish/subscribe protocol over TCP. It was chosen over HTTP because one connection stays open, the broker pushes data the moment it arrives (no polling), the header can be as small as 2 bytes, and a new dashboard can subscribe without any change on the ESP32.

| Topic | From → to | Rate | Example payload |
|---|---|---|---|
| `vision` | PC → ESP32 | 5 Hz, and at once on change | `{"seq":120,"ear":0.142,"drowsy":1,"face":1}` |
| `ack` | ESP32 → PC | one per vision message | `{"vseq":120}` |
| `sensor` | ESP32 → dashboard, PC | every 500 ms | `{"seq":57,"ear":0.142,"vision":"OK","tilt":26.6,"alert":"CRITICAL","buzzer":1,"led":1,"servo":1,…}` |
| `alert` | ESP32 → dashboard, PC | on state change | `{"from":"NORMAL","alert":"DROWSY","cause":"vision"}` |
| `status` | ESP32 / broker → dashboard | on connect and on loss | `online` / `offline` (retained) |

- **QoS 0** for telemetry: fastest, and a lost reading is replaced 500 ms later.
- **Retained `status`**, so a dashboard that connects late still sees the device's last state.
- **Last Will and Testament:** the ESP32 registers `offline` when it connects, and the broker publishes it if the device disappears without disconnecting.
- **Keep-alive of 15 s**, which is how the broker notices a dead device.
- **JSON payloads**, easy to read in C++, JavaScript and Python. `ear` is `null` when there is no face or the camera link is lost.

## Dashboard (Node-RED)

The flow subscribes to `sensor`, `status` and `alert` and shows three groups:

- **Driver state:** EAR gauge (red below 0.25), head-tilt gauge (red above 15°), system status, actuators and camera link.
- **Communication:** ESP32 online/offline (driven by the Last Will), messages received and missed with the loss %, and the last raw message.
- **Live trends:** EAR and tilt charts over the last 2 minutes.

Every state change also pops up an alert such as "TILT_WARN → CRITICAL, cause: vision+tilt".

| A state change pops up an alert | Camera lost and device offline |
|---|---|
| ![TILT_WARN with an alert pop-up](docs/dashboard-alert.png) | ![Camera link LOST, ESP32 OFFLINE, tilt alarm still on](docs/dashboard-failover.png) |

## Measuring the link

```mermaid
sequenceDiagram
    participant PC as PC (vision node)
    participant B as MQTT broker
    participant E as ESP32
    PC->>B: vision, seq n (PC notes send time)
    B->>E: vision, seq n
    E->>B: ack, vseq n
    B->>PC: ack, vseq n (PC notes arrival time)
    Note over PC: RTT = arrival − send, both on the PC clock
```

**RTT = t_ack − t_sent**, and one-way latency ≈ RTT / 2

- **RTT** is the round-trip time, in milliseconds.
- **t_sent** is the PC's clock when it published vision message n.
- **t_ack** is the PC's clock when the ack for n arrived.

Both times come from the same clock, so no clock synchronisation is needed. The vision node reports the mean, median, 95th percentile, minimum and maximum.

**Loss % = lost / (acked + lost) × 100**, where a vision message with no ack within 2 s counts as lost. Telemetry loss comes from sequence numbers instead: every `sensor` message is numbered, so a jump from 41 to 43 means one was missed.

When the vision node stops, it writes `summary_<time>.txt` with these numbers, plus CSV logs of every vision message, round trip, telemetry message and alert (`alert_log_<time>.csv`). In the team's first dashboard test, 0 of 62 telemetry messages were missed. Latency through the public broker and Wokwi's simulated network will be far higher than on a local broker.

## Tests

The DA2 test plan. Tilt is set with the MPU6050's accel-X slider in Wokwi (with Z = 1 g); the eyes are the real webcam.

| Test | Driver | Tilt | Expected state | Actuators | Dashboard |
|---|---|---|---|---|---|
| TC1 Normal | eyes open, upright | 0° | `NORMAL` | all off | green NORMAL |
| TC2 Mild drowsiness | eyes narrowed, EAR still > 0.25 | ≈ 6° | `NORMAL` | all off | green NORMAL |
| TC3 Eyes closed | closed ≥ 3 s | 0° | `DROWSY` | buzzer + LED | orange DROWSY + pop-up |
| TC4 Head drop | eyes open | ≈ 27° | `TILT_WARN` after 1 s | buzzer + LED | yellow TILT_WARN + pop-up |
| TC5 Both | closed ≥ 3 s | ≈ 31° | `CRITICAL` | pulsed buzzer, LED, servo sweeping | red CRITICAL + pop-up |
| TC6 Camera link lost | Python window closed | ≈ 31° | `TILT_WARN` continues | buzzer + LED stay on | camera link LOST within 2 s |
| TC7 Device lost | Wokwi simulation stopped | – | – | – | ESP32 OFFLINE (Last Will) |

**Automated checks** (run by [CI](.github/workflows/ci.yml) on every push):

- **Fusion logic on the host** ([`tests/firmware/test_fusion.cpp`](tests/firmware/test_fusion.cpp)): the exact `fusion.h` the ESP32 runs, through TC1–TC7 in simulated time, plus the tilt maths (the 26.6° example), the 1 s hold, the 2 s vision timeout, `millis()` wrap-around, the pulsed buzzer and the servo sweep. 339 checks.
- **Firmware builds** for the ESP32 (Arduino core 3.0.7), both the DA2 edge node and the DA1 serial unit.
- **Python** ([`tests/`](tests)): the EAR maths and 48-frame rule, 5 Hz and on-change publishing, the latency and loss maths, and an end-to-end run over a real local MQTT broker with the ESP32 stand-in: about 8 s of scripted eyes, zero lost messages, and the expected `NORMAL → DROWSY → NORMAL` alerts.

**Checked by hand** with Node-RED 4.1 and node-red-dashboard 3.6 on a local broker: the gauges, charts, status colours and pop-ups through NORMAL, DROWSY, TILT_WARN and CRITICAL; camera link LOST after killing the vision node (TC6); and OFFLINE from the Last Will after killing the ESP32 stand-in (TC7).

**Still to do on the real setup:** run the firmware inside Wokwi and the vision node with a real webcam, then copy the numbers from `summary_*.txt` into this README.

## What changed from the written design

| Area | First design | What was built | Why |
|---|---|---|---|
| PC → ESP32 link | USB serial | MQTT `vision` topic | A browser-based Wokwi simulation can't open the PC's serial port. A physical build can use serial, as in DA1 ([`esp32/da1_serial`](esp32/da1_serial)). |
| Head tilt | `abs(accel.y) > 15` | Angle from a calibrated upright pose, > 15° for 1 s | accel.y is in m/s² and gravity is only 9.81 m/s², so the old check would almost never trigger. |
| Main loop | `delay(500)` | Non-blocking `millis()` timers | The delay froze MQTT and the sensor for half a second on every loop. |
| Reliability | not covered | Vision timeout, Last Will, sequence numbers, ack-based latency | Turns latency and loss into measured numbers instead of assumptions. |

## Limitations and next steps

- The hardware is simulated, and head tilt comes from sliders, not a sensor worn by a driver.
- Fixed thresholds (EAR 0.25, tilt 15°) won't suit every face, driver or lighting. Per-driver calibration or a learned classifier would.
- The public broker has no login or encryption, so anyone could read these topics. A real deployment would use a private broker (such as Mosquitto) with a password and TLS on port 8883.
- dlib's face detector struggles in the dark and with sunglasses; an infrared camera would help at night.
- Vision runs on a PC. In a car it would run on an edge board such as a Raspberry Pi or an ESP32-S3 camera board.
- Further ideas: yawn detection with the mouth aspect ratio, a Kalman filter to fuse the accelerometer and gyroscope, stored history for fatigue analytics, and GPS with SMS alerts to a fleet manager.

## Repository layout

| Path | What it is |
|---|---|
| [`esp32/sketch/`](esp32/sketch) | DA2 edge-node firmware and its Wokwi project: `sketch.ino`, `fusion.h` (the decision logic), `config.h` (Wi-Fi, broker, pins), `diagram.json`, `libraries.txt` |
| [`esp32/da1_serial/`](esp32/da1_serial) | DA1 alert unit: buzzer, LED and servo driven by `1`/`0` over USB serial |
| [`python/drowsiness_detector.py`](python/drowsiness_detector.py) | DA2 vision node: webcam, EAR, MQTT, latency and loss, CSV logs |
| [`python/ear.py`](python/ear.py), [`python/linkstats.py`](python/linkstats.py) | EAR maths and the 48-frame rule; round-trip and loss statistics |
| [`python/da1_serial_detector.py`](python/da1_serial_detector.py) | DA1 vision script that talks to the ESP32 over serial |
| [`node-red/flows.json`](node-red/flows.json) | The dashboard flow |
| [`tools/esp32_stub.py`](tools/esp32_stub.py) | A stand-in for the ESP32, for testing the PC side without Wokwi |
| [`tests/`](tests) | Python tests and the host tests for `fusion.h` |

## Wiring

| ESP32 pin | Part |
|---|---|
| GPIO 18 | Buzzer |
| GPIO 5 | 220 Ω resistor → red LED |
| GPIO 19 | Servo signal (servo on 5 V) |
| GPIO 21 / 22 | MPU6050 SDA / SCL (MPU6050 on 3.3 V) |

The 220 Ω resistor limits the LED current: **I = (V_GPIO − V_LED) / R** = (3.3 − 2) / 220 ≈ 6 mA.

- **I** is the LED current.
- **V_GPIO** = 3.3 V is the ESP32 pin's output voltage.
- **V_LED** ≈ 2 V is the red LED's forward voltage.
- **R** = 220 Ω is the resistor.

6 mA is safe for both the LED and the ESP32 pin.
