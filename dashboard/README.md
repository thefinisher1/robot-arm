# ESP32 4-DOF Robotic Arm Control Dashboard

A modern, high-performance browser-based control dashboard and 3D digital twin for the ESP32 4-DOF articulated robotic arm.

The dashboard features a **Python FastAPI** backend communicating over WebSockets with the ESP32 firmware, serving an interactive **Three.js** 3D model, **Chart.js** real-time telemetry plots, analytic/geometric inverse & forward kinematics, a full waypoint record-and-replay sequencer, and responsive keyboard/gamepad jogging.

---

## Architecture Overview

```
+--------------------------------------------------------------+
|                     Browser Client (Web UI)                  |
|  - Three.js 3D Arm Digital Twin (Actual Solid + Ghost Target)|
|  - Real-Time 30s Rolling Charts (Joint Angles, Speed, Moving)|
|  - Joint Sliders, Cartesian IK/FK, Waypoint Sequencer        |
|  - Keyboard & Gamepad Direct Jogging Engine                  |
+------------------------------+-------------------------------+
                               |
                   WebSocket (/ui) JSON @ <= 20 Hz
                               |
+------------------------------v-------------------------------+
|                 FastAPI Backend (main.py)                    |
|  - Serves static Web UI (index.html)                         |
|  - Exposes /config, /ui endpoints                            |
|  - Bidirectional command & telemetry relay                   |
|  - Server-side Inverse & Forward Kinematics validation       |
|  - Waypoint file persistence (waypoints/*.json)              |
+------------------------------+-------------------------------+
                               |
       WebSocket (ws://<ARM_IP>/ws) @ 5 Hz Telemetry / <= 20 Hz Cmds
         with Exponential Backoff Reconnect & 1 Hz Keep-Alive
                               |
+------------------------------v-------------------------------+
|               ESP32 Firmware (or Local Simulator)            |
|  - FreeRTOS Core 0: NetworkTask + WebSocket                  |
|  - FreeRTOS Core 1: 50 Hz ServoControlTask + PCA9685 PWM     |
|  - Hardware Output Enable (GPIO 5) Emergency Stop            |
+--------------------------------------------------------------+
```

---

## Hardware Specifications & Kinematic Constants

### Joint Calibration & Safety Limits

| Joint Index | Joint Name | Physical Range | Hardware Limit | Home Position | Channel (PCA9685) |
|:-----------:|:----------:|:--------------:|:--------------:|:-------------:|:-----------------:|
| **0** | **Base** | $0^\circ \text{ to } 180^\circ$ | $[0^\circ, 180^\circ]$ | $90.0^\circ$ | Channel 0 |
| **1** | **Shoulder** | $15^\circ \text{ to } 165^\circ$ | $[15^\circ, 165^\circ]$ | $45.0^\circ$ | Channel 1 |
| **2** | **Elbow** | $10^\circ \text{ to } 170^\circ$ | $[10^\circ, 170^\circ]$ | $120.0^\circ$ | Channel 2 |
| **3** | **Wrist Pitch** | $0^\circ \text{ to } 180^\circ$ | $[0^\circ, 180^\circ]$ | $90.0^\circ$ | Channel 3 |

### Default Link Lengths (configurable)

- **$L_0$ (Base Pedestal Height):** $70.0\text{ mm}$
- **$L_1$ (Shoulder to Elbow):** $105.0\text{ mm}$
- **$L_2$ (Elbow to Wrist):** $100.0\text{ mm}$
- **$L_3$ (Wrist to End-Effector):** $70.0\text{ mm}$

---

## Installation & Prerequisites

### 1. Requirements
- Python 3.10+ (tested on Python 3.10, 3.11, 3.12)
- Modern web browser (Chrome, Edge, Firefox) with WebGL support

### 2. Install Python Dependencies
From the `dashboard/` directory:
```bash
pip install -r requirements.txt
```

---

## Finding the ESP32 IP Address

1. **Via PlatformIO Serial Monitor:**
   Connect the ESP32 DevKit to your computer via USB and run:
   ```bash
   pio device monitor -b 115200
   ```
   Reboot the ESP32 (press `EN` button). The serial monitor will display:
   ```
   [WiFi] Connecting to 'MyHomeWiFi' ...
   [WiFi] Connected! IP Address: 192.168.1.100
   [Server] WebSocket listener active at ws://192.168.1.100/ws
   ```

2. **Via Captive Portal (`RobotArm-Setup`):**
   If the ESP32 cannot connect to a known network, it launches a SoftAP named `RobotArm-Setup`.
   - Connect your phone/laptop to `RobotArm-Setup`.
   - Open browser at `http://192.168.4.1` and submit your local 2.4 GHz WiFi credentials.
   - Once connected, it will report its newly assigned DHCP IP address.

---

## Running the Dashboard

### 1. Simulation Mode (No Physical Hardware Required)
Test all features, 3D kinematics, charts, gamepad jogging, and waypoint replays locally:
```bash
python main.py --simulate
```
Open your browser at `http://localhost:8000`. The simulator emulates the ESP32 firmware's exact 50 Hz linear interpolation easing filter (`motion.cpp`) and broadcasts 5 Hz telemetry.

### 2. Real Hardware Mode
Connect to your physical ESP32 arm on your local WiFi network:
```bash
python main.py --arm-ip 192.168.1.100
```

### 3. Custom Ports & Physical Arm Dimensions
You can customize parameters via CLI flags:
```bash
python main.py --arm-ip 192.168.1.100 --arm-port 80 --port 8080 --l0 70 --l1 105 --l2 100 --l3 70
```
Or set environment variables in a `.env` file:
```env
ARM_IP=192.168.1.100
ARM_PORT=80
UI_PORT=8000
L0=70.0
L1=105.0
L2=100.0
L3=70.0
```

---

## Features & Controls

### 1. Live 3D Digital Twin (Three.js)
- **Solid Arm:** Renders the actual robot pose received from 5 Hz telemetry.
- **Translucent Ghost Arm:** Visualizes target positions from sliders, gamepad jogging, or IK solver before/during execution.
- **End-Effector Trail:** 200-point trail displaying recent end-effector motion paths.
- **Camera Controls:** Left-click rotate, right-click pan, scroll wheel zoom.

### 2. Telemetry & Diagnostics (Chart.js)
- **Joint Position Tracking:** 30-second rolling window showing target vs. actual angles for all 4 joints.
- **Dynamic Speed & Motion:** Real-time plot of commanded speed (%) and binary moving/idle status flag.
- **Status Bar:** Real-time link status, telemetry frequency (Hz), latency/age, and E-Stop state.

### 3. Cartesian Inverse & Forward Kinematics (IK / FK)
- **Forward Kinematics (FK):** Continuously computes and displays the actual end-effector position $(X, Y, Z\text{ mm})$ and wrist orientation angle ($\phi^\circ$).
- **Inverse Kinematics (IK):** Enter target $(X, Y, Z)$ coordinates and desired wrist pitch $\phi$.
  - Automatically calculates analytical 2-link geometric solutions across elbow-up and elbow-down configurations.
  - Automatically handles dual polar branches (forward reach and reverse folding).
  - Automatically selects the configuration closest to the current arm pose.
  - Previews solution on the 3D ghost arm before transmission.
  - Rejects unreachable coordinates or joint limit violations with clear error notifications.

### 4. Waypoint Sequencer (Record & Replay)
- **Record:** Capture current arm angles, speed, and programmable dwell time (ms).
- **Edit & Reorder:** Delete waypoints, adjust parameters.
- **Replay Modes:** Single-run or infinite loop.
- **Execution Synchronization:** Automatically waits for `moving == false` before initiating waypoint dwell and advancing.
- **Persistence:** Save and load named waypoint routines to/from JSON in `dashboard/waypoints/`.

### 5. Keyboard Jogging Map

| Key | Action |
|:---:|:---|
| <kbd>A</kbd> / <kbd>D</kbd> | Base rotate Left / Right ($\pm\text{step}$) |
| <kbd>W</kbd> / <kbd>S</kbd> | Shoulder pitch Up / Down ($\pm\text{step}$) |
| <kbd>↑</kbd> / <kbd>↓</kbd> | Elbow pitch Up / Down ($\pm\text{step}$) |
| <kbd>←</kbd> / <kbd>→</kbd> | Wrist pitch Up / Down ($\pm\text{step}$) |
| <kbd>+</kbd> / <kbd>=</kbd> | Increase jogging step angle ($1^\circ \rightarrow 2^\circ \rightarrow 5^\circ \rightarrow 10^\circ$) |
| <kbd>-</kbd> / <kbd>_</kbd> | Decrease jogging step angle ($10^\circ \rightarrow 5^\circ \rightarrow 2^\circ \rightarrow 1^\circ$) |
| <kbd>H</kbd> | Move to default Home position |
| <kbd>Space</kbd> | **EMERGENCY STOP** (Immediate servo de-energize) |

### 6. Gamepad Controller Mapping (Standard Gamepad API)

Connect any USB or Bluetooth gamepad (Xbox, PlayStation, Logitech). Press any button on the controller to activate browser polling.

| Gamepad Input | Function |
|:---|:---|
| **Left Stick X-Axis** | Base Yaw rotation |
| **Left Stick Y-Axis** | Shoulder Pitch |
| **Right Stick Y-Axis** | Elbow Pitch |
| **Right Stick X-Axis** | Wrist Pitch |
| **Button A / Cross** | Record current pose as waypoint |
| **Button B / Circle** | Return arm to Home pose |
| **Button X / Square** | Start / Stop Waypoint Replay |
| **Left / Right Bumpers** | Decrease / Increase Jog Speed |
| **Left / Right Triggers** | **EMERGENCY STOP** (Instant hardware de-energize) |

*Features configurable analog deadzones ($\pm 0.15$) and proportional velocity integration.*

---

## Offline / Air-Gapped CDN Vendoring

By default, `static/index.html` loads Three.js and Chart.js from CDN for zero-configuration setup. For standalone offline operation:

1. Download the libraries:
   - Three.js: `https://cdnjs.cloudflare.com/ajax/libs/three.js/r128/three.min.js`
   - OrbitControls: `https://cdn.jsdelivr.net/npm/three@0.128.0/examples/js/controls/OrbitControls.js`
   - Chart.js: `https://cdn.jsdelivr.net/npm/chart.js`
2. Place files into `dashboard/static/vendor/`:
   ```
   static/
     vendor/
       three.min.js
       OrbitControls.js
       chart.umd.min.js
   ```
3. Update script tags in `static/index.html`:
   ```html
   <script src="/static/vendor/three.min.js"></script>
   <script src="/static/vendor/OrbitControls.js"></script>
   <script src="/static/vendor/chart.umd.min.js"></script>
   ```

---

## Running Unit Tests

Run the kinematics test suite validating forward kinematics, inverse kinematics round-trips, reachability limits, and safety clamping:
```bash
pytest -v test_kinematics.py
```
All 22 test suites verify:
- Clamping within mechanical bounds
- Home angle defaults
- Base orientation quadrant mappings
- $FK(IK(pose)) \approx pose$ bidirectional consistency
- Unreachable coordinate rejection
- Nearest-solution branch selection

---

## Troubleshooting Guide

### 1. "Dashboard shows Disconnected / Reconnecting..."
- Verify your PC is connected to the same WiFi subnet (SSID) as the ESP32.
- Verify the IP address passed to `--arm-ip` matches the IP reported in the serial monitor.
- Test connection directly in your terminal:
  ```bash
  curl http://<ARM_IP>/
  ```
- If the connection drops intermittently, ensure your 5V power supply to the PCA9685 and servos provides at least 3A to 5A. Servo stall brownouts will reset the ESP32.

### 2. "Servos are Buzzing or Jerking"
- Ensure a common ground wire connects the ESP32 `GND` to the PCA9685 logic `GND` and motor power `GND`.
- The dashboard automatically sends a 1 Hz keep-alive message. If the firmware's 5000 ms silence watchdog trips, it disables power or homes joints.

### 3. "Emergency Stop Triggered"
- Press the green **Enable Servos** button in the dashboard top navigation bar to re-energize the PCA9685 Output Enable (OE) pin.

### 4. "Gamepad Not Responding"
- Web browsers require user interaction before granting Gamepad API access. Plug in the gamepad, click anywhere on the dashboard window, and press any gamepad button. The status bar will show "Gamepad Connected".
