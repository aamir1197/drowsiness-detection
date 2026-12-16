# Smart Driver Drowsiness Detection & Alert System

A camera watches the driver's eyes. When they stay closed for about 3 seconds, an ESP32 sounds a buzzer, lights a red LED and turns a servo. A second stage adds an MPU6050 motion sensor, MQTT telemetry and a live dashboard.

![Python](https://img.shields.io/badge/Python-3776AB?logo=python&logoColor=white)
![OpenCV](https://img.shields.io/badge/OpenCV-5C3EE8?logo=opencv&logoColor=white)
![dlib](https://img.shields.io/badge/dlib-landmarks-008000)
![ESP32](https://img.shields.io/badge/ESP32-E7352C?logo=espressif&logoColor=white)
![MQTT](https://img.shields.io/badge/MQTT-660066?logo=mqtt&logoColor=white)
![Wokwi](https://img.shields.io/badge/Wokwi-simulation-1A1A1A)

Course project for **BECE402L, Communication for Cyber-Physical Systems**, VIT Chennai, 2025–26.
Faculty: Prof. Priyadarshini R R. Team: Sreerag R, Aamir, Shyamgokul.

> **About the code in this repository.** The README documents the system the team built and tested. The code is a clean reference implementation of the first stage (DA1), rebuilt from the project's design: the EAR logic is unit-tested, while the camera script and the ESP32 sketch have not yet been run on the original hardware. The team's original files will be added alongside it.

## How it works

```mermaid
flowchart LR
    CAM[Webcam] --> CV[OpenCV<br/>grayscale frame]
    CV --> FACE[dlib face detector]
    FACE --> LM[68 facial landmarks]
    LM --> EAR[Eye Aspect Ratio<br/>both eyes averaged]
    EAR --> RULE{EAR < 0.25 for<br/>48 frames in a row?}
    RULE -- no --> CV
    RULE -- yes --> SER[USB serial: '1']
    SER --> ESP[ESP32]
    ESP --> BZ[Buzzer]
    ESP --> LED[Red LED]
    ESP --> SRV[Servo]
```

### The eye aspect ratio

dlib places six landmarks around each eye. Their ratio drops sharply when the eye closes:

**EAR = (‖p₂ − p₆‖ + ‖p₃ − p₅‖) / (2 ‖p₁ − p₄‖)**

- **EAR** is the eye aspect ratio. It has no unit: it is large when the eye is open and close to 0 when it is shut.
- **p₁ … p₆** are the six landmarks around one eye, as (x, y) pixel positions. p₁ and p₄ are the corners, p₂ and p₃ sit on the upper lid, and p₆ and p₅ sit on the lower lid directly below them.
- **‖a − b‖** is the straight-line distance between two landmarks.

The top half measures how open the eye is (two vertical gaps) and the bottom half is the eye's width, so the ratio stays the same whether the driver sits close to the camera or far from it.

### When the alarm fires

| Setting | Value | Why |
|---|---|---|
| EAR threshold | 0.25 | Below this the eye counts as closed |
| Consecutive frames | 48 | About 3 s at 16 frames per second, so a normal blink never triggers it |
| Reset | any open-eye frame, or no face found | Stops stale counts from adding up |

```mermaid
stateDiagram-v2
    [*] --> Awake
    Awake --> Counting: EAR < 0.25
    Counting --> Counting: EAR < 0.25 (count + 1)
    Counting --> Awake: eye opens or face lost
    Counting --> Alarm: count reaches 48
    Alarm --> Awake: eye opens (sends '0')
```

## Stage 2 (DA2): telemetry

```mermaid
flowchart LR
    MPU[MPU6050<br/>accelerometer + gyro] --> ESP[ESP32]
    DET[Drowsiness state] --> ESP
    ESP -- publish --> BROKER[(MQTT broker)]
    BROKER -- subscribe --> DASH[Dashboard]
```

The second stage adds an MPU6050 motion sensor, sends data over MQTT and shows it on a live dashboard. It also covers system testing and an analysis of the communication link.

## Repository layout

| Path | What it is |
|---|---|
| `detector/ear.py` | EAR maths and the 48-frame rule |
| `detector/detect.py` | Webcam loop: OpenCV + dlib, sends `1`/`0` to the ESP32 |
| `firmware/esp32_alert/` | ESP32 sketch: buzzer, red LED, servo |
| `wokwi/diagram.json` | Wiring for the Wokwi simulator |
| `tests/` | Unit tests for the EAR logic |

## Running it

1. Install the Python packages: `pip install -r detector/requirements.txt` (dlib needs CMake and a C++ compiler).
2. Download `shape_predictor_68_face_landmarks.dat` from [dlib.net](http://dlib.net/files/shape_predictor_68_face_landmarks.dat.bz2) and unzip it into `detector/`.
3. Flash `firmware/esp32_alert/esp32_alert.ino` to the ESP32 (needs the ESP32Servo library).
4. Run `python detector/detect.py --port COM5` (or `--no-serial` to try it without the board). Press `q` to quit.

**Simulate the alert unit:** open a new ESP32 project on [wokwi.com](https://wokwi.com), paste the sketch and `wokwi/diagram.json`, start it, then type `1` or `0` in the serial monitor.

**Tests:** `python -m pytest tests`

## Wiring

| ESP32 pin | Part |
|---|---|
| GPIO 25 | Buzzer + |
| GPIO 26 | 220 Ω resistor → red LED anode |
| GPIO 27 | Servo signal |
| 5 V / GND | Servo power, buzzer and LED ground |
