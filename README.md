# Camera Rig Controller (ESP32)

A wireless camera slider controller built on the ESP32. It drives a stepper motor via a DRV8825 driver and exposes a self-hosted web UI over Wi-Fi so you can control the slider from any phone or laptop — no app install required.

## Features

- **Wi-Fi Access Point** — The ESP32 creates its own network (`CameraRig` / `camrig123` by default). Connect and open the web UI in any browser.
- **Live Position Tracking** — Real-time position display in millimeters and as a percentage of the track, with a draggable track visualization.
- **Manual Jog Controls** — Touch-and-hold left/right buttons with adjustable speed (1–100%).
- **Move-to-Position** — Enter an exact position in mm and the carriage moves there with smooth acceleration.
- **Programmable Sequences** — Define up to 20 waypoints (position + dwell time), then play them back with optional looping. Includes built-in "Slide L→R" and "Ping Pong" presets.
- **Pause / Resume / Stop** — Full transport controls for sequences with graceful deceleration.
- **Home Calibration** — Manually position the carriage at one end and set home to zero the coordinate system.
- **Auto Motor Disable** — The DRV8825 is automatically disabled after 500 ms of idle to reduce heat and power draw.

## Hardware

| Component | Details |
|---|---|
| Microcontroller | ESP32 (any dev board) |
| Stepper Driver | DRV8825 |
| Stepper Motor | NEMA 17 (200 steps/rev) |
| Belt/Pulley | GT2 belt, 20-tooth pulley (40 mm/rev) |
| Microstepping | 1/16 (configurable) |
| Track Length | 785 mm (configurable) |

### Default Pin Mapping

| Function | GPIO |
|---|---|
| STEP | 19 |
| DIR | 18 |
| ENABLE | 23 |
| MS1 | 14 |
| MS2 | 27 |
| MS3 | 26 |

## Getting Started

### Prerequisites

- [Arduino IDE](https://www.arduino.cc/en/software) with ESP32 board support, **or** PlatformIO
- The following Arduino libraries:
  - **AccelStepper**
  - **ArduinoJson** (v6)
  - WiFi and WebServer are included with the ESP32 board package

### Upload

1. Clone or download this repository.
2. Open `camera_rig_controller_esp32.ino` in the Arduino IDE.
3. Select your ESP32 board and serial port.
4. Click **Upload**.

### Connect

1. Power on the ESP32.
2. Join the Wi-Fi network **CameraRig** (password: `camrig123`).
3. Open a browser and navigate to **http://192.168.4.1**.

## Configuration

All tuneable parameters are at the top of the `.ino` file:

| Parameter | Default | Description |
|---|---|---|
| `AP_SSID` / `AP_PASS` | `CameraRig` / `camrig123` | Wi-Fi network name and password |
| `TRACK_LENGTH_MM` | 785.0 | Total usable travel in mm |
| `STEPS_PER_MM` | 44.84 | Calibration constant (steps per millimeter) |
| `MAX_SPEED` | 5000 | Max speed in steps/sec (at 100% slider) |
| `MOVE_ACCEL` | 8000 | Acceleration for normal moves (steps/sec^2) |
| `STOP_ACCEL` | 80000 | Deceleration for emergency/stop braking |
| `MAX_WAYPOINTS` | 20 | Max waypoints per sequence |
| `MOTOR_DISABLE_DELAY_MS` | 500 | Idle time before driver is disabled |

## REST API

The web UI communicates over a simple JSON API. You can also call these endpoints directly for scripting or integration.

| Method | Endpoint | Body | Description |
|---|---|---|---|
| GET | `/` | — | Serves the web UI |
| GET | `/api/status` | — | Returns `{ pos, state, seqIndex, seqStatus }` |
| POST | `/api/home` | — | Sets current position as home (zero) |
| POST | `/api/move` | `{ "pos": <mm> }` | Move to an absolute position |
| POST | `/api/jog` | `{ "dir": "left"\|"right", "speed": 1-100 }` | Jog continuously in a direction |
| POST | `/api/stop` | — | Graceful stop with deceleration |
| POST | `/api/sequence` | `{ "waypoints": [{ "pos": <mm>, "dwell": <sec> }], "loop": bool }` | Run a waypoint sequence |
| POST | `/api/pause` | — | Toggle pause/resume on a running sequence |

## License

MIT
