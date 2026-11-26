# System Technical Architecture & Context Document

**Project:** ESP32 4-DOF Robotic Arm Controller Firmware & Advanced 3D Control Dashboard  
**Target Hardware:** ESP32 DevKit V1 (ESP-WROOM-32) + PCA9685 16-Channel 12-Bit I2C PWM Controller  
**Actuators:** 4x TowerPro MG995 High-Torque Metal-Gear Servos (expandable to 5+ DOF)  
**Embedded Framework:** Arduino Core on FreeRTOS (Dual-Core SMP) via PlatformIO  
**Host Application:** Python 3.10+ FastAPI Backend + Three.js 3D Digital Twin + Chart.js Telemetry  
**Version:** 2.0.0-FullStack  

---

## 1. Executive Summary & System Overview

This project is an industrial-grade, end-to-end robotics control ecosystem for a 4-degree-of-freedom articulated robotic arm. It spans hard real-time microcontroller firmware to an interactive browser-based 3D digital twin, addressing the classic pitfalls of hobbyist robotics: PWM jitter, blocking network delays, jerky motion profiles, brownouts, and disconnected simulation environments.

The architecture comprises three synchronized tiers:
1. **Real-Time ESP32 Firmware (`src/`):** A dual-core FreeRTOS architecture operating at 240 MHz. High-frequency servo motion planning and hardware PWM register writes are isolated to **Core 1** inside a deterministic 50 Hz (`vTaskDelayUntil()`) control task. Non-blocking asynchronous network I/O, captive portal provisioning, dual OTA flashing, and WebSocket telemetry run on **Core 0**.
2. **Self-Contained Edge Web UI (`src/web_ui.h`):** A zero-dependency, glassmorphic single-page application compiled directly into ESP32 Flash memory (`PROGMEM`), served over HTTP port 80 for standalone field operation without internet access or secondary computers.
3. **Advanced Host Control Dashboard & 3D Digital Twin (`dashboard/`):** A high-performance Python FastAPI backend and browser application featuring:
   - Real-time **Three.js** 3D digital twin rendering both actual robot pose and translucent ghost target preview with a 200-point motion trail.
   - **Chart.js** rolling 30-second telemetry graphs tracking target vs. actual angles, speed, and motion status.
   - Analytical closed-form **Inverse and Forward Kinematics (IK/FK)** engine supporting dual polar branches (forward reach and reverse folding) and elbow-up/down solutions with nearest-pose optimization.
   - Waypoint record-and-replay sequencer with JSON file persistence.
   - Keyboard jogging engine and HTML5 **Gamepad API** controller integration with proportional velocity integration.
   - Built-in 50 Hz physics/easing simulator matching the firmware's linear interpolation filter for offline simulation and testing.

```mermaid
graph TB
    subgraph BrowserClient["Browser Client (Dashboard UI)"]
        THREE["Three.js 3D Digital Twin<br/>(Solid Actual + Ghost Target + Trail)"]
        CHARTS["Chart.js Telemetry<br/>(30s Rolling Position, Speed, Moving)"]
        JOG["Jogging Engine<br/>(Keyboard & Gamepad Controller API)"]
        WAYPOINTS["Waypoint Sequencer<br/>(Record, Dwell, Loop, JSON Save/Load)"]
    end

    subgraph HostBackend["Host Control Backend (dashboard/main.py)"]
        FASTAPI["FastAPI Async Server<br/>(Port 8000 / Static Serving)"]
        KINEMATICS["Kinematics Engine (kinematics.py)<br/>(Closed-form IK/FK, Dual Polar Branches)"]
        CLIENT["ArmClient / Simulator (arm_client.py)<br/>(20 Hz Rate Limiter, 1 Hz Keep-Alive, 50 Hz Sim)"]
    end

    subgraph ESP32["ESP32 Microcontroller (Dual-Core FreeRTOS)"]
        subgraph Core0["Core 0 (Networking & Async I/O)"]
            NET["NetworkTask & AsyncWebServer<br/>(/ws @ 5 Hz Telemetry, HTTP OTA /update)"]
            WIFI["WiFiManager & Watchdog<br/>(Captive Portal & Exp. Backoff)"]
            SAFETY["SafetyTask<br/>(5000ms Inactivity Timeout & Stack Monitor)"]
        end
        subgraph Core1["Core 1 (Deterministic Control)"]
            SERVO["ServoControlTask (50 Hz)<br/>(motionUpdate() Exponential Easing)"]
        end
    end

    subgraph PhysicalHardware["Physical Hardware"]
        PCA["PCA9685 12-Bit PWM Driver (0x40 @ 400 kHz)"]
        OE["Hardware OE Pin (GPIO 5 Active-LOW)"]
        SERVOS["4x MG995 Servos (Base, Shoulder, Elbow, Wrist)"]
    end

    BrowserClient <== "WebSocket (/ui) @ <= 20 Hz" ==> HostBackend
    HostBackend <== "WebSocket (/ws) @ 5 Hz Telemetry / <= 20 Hz Cmds" ==> Core0
    Core0 <== "FreeRTOS IPC (g_commandQueue & g_stateMutex)" ==> Core1
    Core1 ==> "Fast I2C (GPIO 21 SDA / GPIO 22 SCL)" ==> PCA
    Core1 ==> "Pin Control" ==> OE
    PCA ==> SERVOS
```

---

## 2. System Architecture

### 2.1 Dual-Core FreeRTOS Topology (ESP32 Firmware)

The ESP32 features two Xtensa 32-bit LX6 cores operating at 240 MHz. The firmware explicitly binds tasks to specific cores using `xTaskCreatePinnedToCore()` to prevent network latency from disrupting servo pulse integrity.

```mermaid
graph TB
    subgraph Core0["Core 0 : Network, Safety & Management"]
        WMT["WifiManagerTask<br/>(Priority 1, Stack: 10KB)<br/>Captive Portal / NVS Setup"]
        WDT["WifiWatchdogTask<br/>(Priority 1, Stack: 3KB)<br/>Exp. Backoff Reconnect"]
        NET["NetworkTask<br/>(Priority 2, Stack: 8KB)<br/>AsyncWebServer & WebSocket /ws"]
        SAF["SafetyTask<br/>(Priority 1, Stack: 3KB)<br/>5s Inactivity Watchdog & Stack Mon"]
        STA["StatusTask<br/>(Priority 1, Stack: 4KB)<br/>5 Hz JSON Telemetry Broadcast"]
    end

    subgraph Core1["Core 1 : Real-Time Motion Execution"]
        SERVO["ServoControlTask<br/>(Priority 3, Stack: 4KB)<br/>Deterministic 50 Hz Control Loop"]
        LOOP["Arduino loopTask<br/>(Priority 1, Stack: 8KB)<br/>TWDT Reset Yield"]
    end

    subgraph IPC["FreeRTOS IPC Primitives"]
        CMD_Q[("g_commandQueue<br/>(Depth: 10, Size: CommandMsg)")]
        STATE_MUTEX[("g_stateMutex<br/>(Mutex Semaphore)")]
        EVT_GRP[("g_networkEventGroup<br/>(WIFI_CONNECTED_BIT)")]
    end

    subgraph Hardware["Physical Hardware Layer"]
        PCA["PCA9685 PWM Driver<br/>(I2C: 0x40 @ 400 kHz)"]
        OE_PIN["Hardware OE Pin<br/>(ESP32 GPIO 5 -> Active LOW)"]
        SERVOS["4x MG995 Servos<br/>(Ch 0: Base, 1: Shoulder, 2: Elbow, 3: Wrist)"]
        BOOT_BTN["BOOT Button<br/>(GPIO 0 -> 3s NVS Wipe)"]
    end

    %% Data and Control Flows
    WMT -. Sets bit .-> EVT_GRP
    WDT -. Reads/Reasserts .-> EVT_GRP
    EVT_GRP -. Unblocks .-> NET
    EVT_GRP -. Unblocks .-> STA

    NET -- Inbound WebSocket JSON --> CMD_Q
    CMD_Q -- Drains commands by-value --> SERVO
    
    SERVO -- Updates positions --> STATE_MUTEX
    STATE_MUTEX -- Reads snapshot --> STA
    STATE_MUTEX -- Checks timeout --> SAF
    
    STA -- Outbound WebSocket JSON --> NET
    SAF -. Timeout Trigger .-> CMD_Q

    SERVO -- Fast I2C (SDA:21, SCL:22) --> PCA
    SERVO -- Pin Control --> OE_PIN
    PCA --> SERVOS
    BOOT_BTN -. Hardware Reset .-> WMT
```

### 2.2 FreeRTOS Task Allocation Table

| Task Identifier | Core | Priority | Stack (Bytes) | Period / Trigger | Function & Responsibility |
|---|:---:|:---:|:---:|:---:|---|
| **`ServoControlTask`** | **1** | **3 (High)** | 4096 | Exactly 20 ms (50 Hz) | Dedicated real-time loop. Drains `g_commandQueue`, computes smooth motion interpolation, and updates PCA9685 PWM registers. |
| **`NetworkTask`** | **0** | **2 (Med)** | 8192 | Event-driven / 50 ms yield | Handles HTTP server requests, manages WebSocket clients, and parses inbound JSON commands. Serves ArduinoOTA when active. |
| **`WifiManagerTask`** | **0** | **1 (Normal)** | 10240 | Run-once at boot | Non-blocking captive portal provisioning (`RobotArm-Setup`). Destroys itself upon connection or timeout to free stack and port 80. |
| **`WifiWatchdog`** | **0** | **1 (Low)** | 3072 | 1000 ms periodic | Monitors `WIFI_CONNECTED_BIT`. If link drops, triggers exponential backoff reconnection (`2s -> 4s -> ... -> 60s`). |
| **`StatusTask`** | **0** | **1 (Low)** | 4096 | 200 ms (5 Hz) | Periodically snapshots `g_robotState` under mutex and broadcasts JSON telemetry over WebSocket to all connected web clients. |
| **`SafetyTask`** | **0** | **1 (Low)** | 3072 | 500 ms periodic | Evaluates command activity timeout (`COMMAND_TIMEOUT_MS`). Logs stack high-water diagnostics every 10 seconds. |
| **`loopTask`** | **1** | **1 (Low)** | 8192 | 1000 ms periodic | Default Arduino task; yields with `vTaskDelay()` to reset the ESP32 hardware Task Watchdog Timer (TWDT). |

---

## 3. Inter-Process Communication (IPC) Design

To ensure deterministic timing and prevent priority inversions or race conditions between network operations and servo execution, three FreeRTOS IPC primitives are used:

### 3.1 Inter-Task Command Queue (`g_commandQueue`)
- **Handle:** `QueueHandle_t g_commandQueue`
- **Depth:** `COMMAND_QUEUE_DEPTH = 10`
- **Element Size:** `sizeof(CommandMsg)`
- **Design Pattern:**
  - `NetworkTask` enqueues commands via non-blocking `xQueueSend(g_commandQueue, &msg, 0)`. A zero-tick timeout guarantees that network threads never block even if the queue saturates.
  - `ServoControlTask` drains all queued messages at the start of each 20 ms cycle via `while(xQueueReceive(...))`.
  - Messages are passed **by-value**, eliminating heap fragmentation and dynamic memory locks.

```cpp
struct CommandMsg {
    CommandType type;                    // CMD_MOVE, CMD_HOME, or CMD_ENABLE
    float       targetAngle[NUM_JOINTS]; // Requested angles in degrees
    float       speedPercent;            // Movement speed (1.0f - 100.0f)
    bool        enable;                  // Desired state for CMD_ENABLE
};
```

### 3.2 State Synchronization Mutex (`g_stateMutex`)
- **Handle:** `SemaphoreHandle_t g_stateMutex`
- **Protected Resource:** `RobotState g_robotState`
- **Design Pattern:**
  - `ServoControlTask` holds the mutex only for microsecond-scale copy operations to read targets and write back updated `currentAngle` and `moving` flags.
  - `StatusTask` takes the mutex for a snapshot copy, instantly releasing it **before** JSON string formatting and network transmission.
  - Holding locks during I2C or network communication is strictly forbidden.

```cpp
struct RobotState {
    float    currentAngle[NUM_JOINTS];   // Current filtered joint angles (deg)
    float    targetAngle[NUM_JOINTS];    // Target setpoint joint angles (deg)
    float    currentSpeedPercent;        // Active speed profile (1.0% - 100.0%)
    bool     enabled;                    // True if servos are energized (OE low)
    bool     moving;                     // True if interpolating towards setpoints
    uint32_t lastCommandTimestampMs;     // Millis timestamp of last valid command
};
```

### 3.3 Event Group Synchronization (`g_networkEventGroup`)
- **Handle:** `EventGroupHandle_t g_networkEventGroup`
- **Synchronized Bit:** `WIFI_CONNECTED_BIT = BIT0`
- **Design Pattern:**
  - ESP32 WiFi events (`ARDUINO_EVENT_WIFI_STA_GOT_IP` and `ARDUINO_EVENT_WIFI_STA_DISCONNECTED`) manipulate this bit.
  - `NetworkTask` blocks on `xEventGroupWaitBits()` without polling, preserving Core 0 CPU cycles until an IP is assigned.
  - `StatusTask` checks this bit before attempting WebSocket frame transmission.

---

## 4. Hardware Specifications & Electrical Layout

### 4.1 Pin Mapping Matrix

| ESP32 Pin | Direction | Signal Type | Connected Device | Function / Description |
|---|:---:|:---:|---|---|
| **GPIO 21** | In/Out | Open-Drain / Pullup | PCA9685 **SDA** | I2C Data line (400 kHz Fast-mode). Internal 45k pullup active. |
| **GPIO 22** | Output | Open-Drain / Pullup | PCA9685 **SCL** | I2C Clock line (400 kHz Fast-mode). |
| **GPIO 5**  | Output | Push-Pull | PCA9685 **OE** | Active-LOW Output Enable. HIGH = Servos de-energized, LOW = Enabled. |
| **GPIO 0**  | Input  | Pullup (Active LOW) | Onboard **BOOT** Button | Hardware reset: Hold for 3s during power-on to wipe WiFi NVS. |
| **3.3V**    | Power  | Direct Rail | PCA9685 **VCC** | Logic power supply for PCA9685 chip (Draws < 10 mA). |
| **GND**     | Power  | Common Ground | PCA9685 **GND** | System common ground reference. |

> [!CAUTION]
> **Power Isolation Rule:** Never power servos from ESP32 5V (V5/VIN) or 3.3V pins. 4x MG995 servos have a combined stall current exceeding 4.8 Amps. The servos must be powered via the PCA9685 green screw terminal from an external 5V/6V power supply (minimum 3A, recommended 5A). All grounds (Power Supply GND, PCA9685 GND, ESP32 GND) must be tied together.

### 4.2 PCA9685 Configuration & Pulse-Width Math

The PCA9685 is a 16-channel, 12-bit PWM generator driven by an internal 25 MHz oscillator:
- **Default I2C Address:** `0x40` (A0–A5 open/grounded).
- **PWM Frequency:** `50.0 Hz` ($\text{Period } T = \frac{1}{50\text{ Hz}} = 20\text{ ms} = 20,000\text{ }\mu\text{s}$).
- **Resolution:** 12-bit ($2^{12} = 4096$ counts per period).
- **Time per Tick:** $\frac{20,000\text{ }\mu\text{s}}{4096} \approx 4.8828\text{ }\mu\text{s/tick}$.

#### Angle to Tick Conversion Formula
Standard RC servos respond to pulse widths typically between 0.75 ms (150 counts) and 2.93 ms (600 counts):

$$\text{Angle Ratio} = \frac{\text{Effective Angle} - \text{Min Angle}}{\text{Max Angle} - \text{Min Angle}}$$

$$\text{Pulse Ticks} = \text{round}\left( \text{minTicks} + \text{Angle Ratio} \times (\text{maxTicks} - \text{minTicks}) \right)$$

$$\text{Hardware PWM Count} = \text{constrain}(\text{Pulse Ticks}, 0, 4095)$$

### 4.3 Joint Calibration Table

Configured in `src/config.h`:

| Joint Index | Joint Name | PCA9685 Channel | Min Pulse (Ticks) | Max Pulse (Ticks) | Min Angle | Max Angle | Home Angle | Inverted? |
|:---:|---|:---:|:---:|:---:|:---:|:---:|:---:|:---:|
| **0** | **Base** | Ch 0 | 150 | 600 | 0.0° | 180.0° | 90.0° | No |
| **1** | **Shoulder** | Ch 1 | 150 | 600 | 15.0° | 165.0° | 45.0° | No |
| **2** | **Elbow** | Ch 2 | 150 | 600 | 10.0° | 170.0° | 120.0° | No |
| **3** | **Wrist** | Ch 3 | 150 | 600 | 0.0° | 180.0° | 90.0° | No |

---

## 5. Motion Profile & Trajectory Smoothing Engine

Direct step changes in servo angle cause mechanical jerking, current surges, gear damage, and structural resonance. The firmware implements an exponential ease-out filter executed at a deterministic 50 Hz.

```mermaid
graph LR
    Target["Target Angle<br/>(from Queue)"] --> Subtraction["Difference = Target - Current"]
    Subtraction --> Scale["Step = Difference * SmoothingFactor"]
    Scale --> Add["Current += Step"]
    Add --> Deadband{"|Difference| < 0.5° ?"}
    Deadband -- Yes --> Snap["Current = Target<br/>Motion Complete"]
    Deadband -- No --> Clamp["Clamp to Min/Max Bounds"]
    Clamp --> Output["servoWriteAngle() -> PCA9685"]
```

### Mathematical Model (`src/motion.cpp`)
1. **Speed Scaling:** User speed is expressed as $S \in [1, 100]\%$. The smoothing factor $\alpha$ is dynamically computed:
   $$\alpha = \left(\frac{S}{100}\right) \times (\alpha_{\text{ref}} \times 2.0) = \left(\frac{S}{100}\right) \times 0.10$$
   $$\alpha_{\text{effective}} = \text{constrain}(\alpha, 0.005, 0.40)$$
2. **Exponential Interpolation:**
   $$\theta_{\text{current}}(k) = \theta_{\text{current}}(k-1) + \left(\theta_{\text{target}} - \theta_{\text{current}}(k-1)\right) \times \alpha_{\text{effective}}$$
3. **Deadband Settling:**
   $$\text{If } |\theta_{\text{target}} - \theta_{\text{current}}| < 0.5^\circ \implies \theta_{\text{current}} = \theta_{\text{target}}$$
   This prevents hunting around setpoints and eliminates motor coil humming.

---

## 6. Host Control Dashboard & 3D Digital Twin Subsystem (`dashboard/`)

The `dashboard/` directory contains a dedicated control and simulation suite built with modern web technologies and Python.

### 6.1 Subsystem Architecture & Responsibilities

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
|  - Exposes /api/config, /ui endpoints                        |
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

### 6.2 Module Breakdown

1. **`dashboard/main.py` (FastAPI Server):**
   - Serves `static/index.html` and vendor assets.
   - Manages browser WebSocket connections at `/ui`.
   - Relays telemetry from `ArmClient` to all connected browser clients.
   - Forwards client commands to `ArmClient` with safety rate limiting (`MAX_COMMAND_RATE_HZ = 20.0`).
   - Handles `ik_solve` requests and returns calculated joint poses or error diagnostics.
   - Saves and loads named waypoint sequence files in `dashboard/waypoints/`.
   - CLI flags: `--simulate`, `--arm-ip`, `--arm-port`, `--port`, `--l0`, `--l1`, `--l2`, `--l3`.

2. **`dashboard/arm_client.py` (Async Transport & Simulation Engine):**
   - Implements `ArmClient`, an asynchronous context manager running background network tasks.
   - **Auto-Reconnect with Exponential Backoff:** Reconnects on connection drops starting at 2.0s, doubling up to 60.0s cap.
   - **Keep-Alive Heartbeat:** Sends a 1 Hz keep-alive message to prevent the firmware's 5000 ms `SafetyTask` timeout from firing during idle periods.
   - **Embedded 50 Hz Simulation Engine:** When launched with `--simulate`, runs an internal 50 Hz linear interpolation task replicating `motion.cpp` easing mathematics and broadcasts state at 5 Hz. Allows full testing of kinematics, sequencer, and 3D twin without physical hardware.

3. **`dashboard/kinematics.py` (Kinematics & Geometry Engine):**
   - Forward Kinematics (FK) and analytical 2-link geometric Inverse Kinematics (IK).
   - Configurable link dimensions (defaults: $L_0 = 70\text{ mm}$, $L_1 = 105\text{ mm}$, $L_2 = 100\text{ mm}$, $L_3 = 70\text{ mm}$).
   - Joint limits, clamping, and geometric reachability validation.

4. **`dashboard/static/index.html` (Browser Application):**
   - **Three.js Digital Twin:** Renders the physical arm in dark industrial aesthetics. Renders a solid arm for live 5 Hz telemetry poses, a translucent ghost arm for target previews (slider dragging, gamepad jog, IK preview), and an interactive 200-point end-effector trail.
   - **Chart.js Telemetry:** 30-second rolling window graphs of Target vs. Actual joint angles, commanded speed %, and binary moving/idle status.
   - **Cartesian IK/FK Controller:** Interactive $(X, Y, Z, \phi)$ numerical inputs with real-time reachability feedback.
   - **Waypoint Sequencer:** Record, edit, reorder, delete, and loop through multi-point sequences with configurable dwell times (ms). Synchronizes replay by awaiting `moving == false` before initiating dwell.
   - **Direct Jogging Engine:** Keyboard controls (<kbd>W</kbd>/<kbd>S</kbd>, <kbd>A</kbd>/<kbd>D</kbd>, <kbd>↑</kbd>/<kbd>↓</kbd>, <kbd>←</kbd>/<kbd>→</kbd>, <kbd>Space</kbd> for E-Stop) and HTML5 Gamepad API integration (analog sticks, bumpers, buttons for waypoint capture and replay).

5. **`dashboard/test_kinematics.py` (Pytest Test Suite):**
   - 22 comprehensive unit tests verifying joint limit clamping, home angles, base quadrants, forward kinematics, inverse kinematics round-trips ($FK(IK(pose)) \approx pose$), unreachable coordinate rejection, and nearest-solution branch selection.

---

## 7. Kinematics & Mathematical Foundations

The arm is modeled as a 4-DOF articulated manipulator operating in cylindrical/spherical coordinates.

```
       [End-Effector / Wrist]
             o
            /  \ L3 (Wrist Pitch)
           /    \
          o      o
         / L2 (Elbow)
        /
       o L1 (Shoulder)
       |
       | L0 (Base Height)
      === (Base Yaw - Theta 0)
    [Ground]
```

### 7.1 Kinematic Parameter Definitions

- $\theta_0$: Base yaw rotation angle ($0^\circ \le \theta_0 \le 180^\circ$, neutral $= 90^\circ$).
- $\theta_1$: Shoulder pitch angle ($15^\circ \le \theta_1 \le 165^\circ$, neutral $= 45^\circ$).
- $\theta_2$: Elbow pitch angle ($10^\circ \le \theta_2 \le 170^\circ$, neutral $= 120^\circ$).
- $\theta_3$: Wrist pitch angle ($0^\circ \le \theta_3 \le 180^\circ$, neutral $= 90^\circ$).

Default physical link lengths:
- $L_0 = 70.0\text{ mm}$ (Base pedestal height to shoulder pivot)
- $L_1 = 105.0\text{ mm}$ (Shoulder to elbow link)
- $L_2 = 100.0\text{ mm}$ (Elbow to wrist link)
- $L_3 = 70.0\text{ mm}$ (Wrist to end-effector tip)

### 7.2 Forward Kinematics Formulation (Planar Coordinates)

Given joint angles $[\theta_0, \theta_1, \theta_2, \theta_3]$ in radians:

1. **Wrist Orientation Angle ($\phi$):**
   $$\phi = \theta_1 + \theta_2 + \theta_3 - \pi \quad (\text{Pitch Orientation in Arm Plane})$$

2. **Radial Reach ($r$) and Vertical Elevation ($z$):**
   $$r = L_1 \cos(\theta_1) + L_2 \cos(\theta_1 + \theta_2) + L_3 \cos(\phi)$$
   $$z = L_0 + L_1 \sin(\theta_1) + L_2 \sin(\theta_1 + \theta_2) + L_3 \sin(\phi)$$

3. **Cartesian Projection $(x, y)$:**
   $$x = r \cos(\theta_0)$$
   $$y = r \sin(\theta_0)$$

### 7.3 Closed-Form Analytical Inverse Kinematics (IK)

Given target $(x, y, z)$ in mm and wrist orientation pitch $\phi$ in degrees:

#### Step 1: Base Yaw Candidates ($\theta_0$)
Polar coordinates admit both forward reach ($r > 0$) and backward reach ($r < 0$, arm folding back over the pedestal):
- $r_{xy} = \sqrt{x^2 + y^2}$
- Forward candidate: $\theta_0^{\text{fwd}} = \text{atan2}(y, x)$ with $r = +r_{xy}$
- Reverse candidate: $\theta_0^{\text{rev}} = \theta_0^{\text{fwd}} \pm 180^\circ$ with $r = -r_{xy}$
- Each candidate is checked against base mechanical limits $[0^\circ, 180^\circ]$.

#### Step 2: Wrist Center Position Reduction
Subtract the wrist-link ($L_3$) contribution to obtain the wrist pivot point $(r_w, z_w)$:
$$z_{\text{rel}} = z - L_0$$
$$r_w = r - L_3 \cos(\phi)$$
$$z_w = z_{\text{rel}} - L_3 \sin(\phi)$$
$$d^2 = r_w^2 + z_w^2, \quad d = \sqrt{d^2}$$

#### Step 3: Law of Cosines for Elbow Angle ($\theta_2$)
$$\cos(\theta_2) = \frac{d^2 - L_1^2 - L_2^2}{2 L_1 L_2}$$
If $|\cos(\theta_2)| > 1$, the target is outside the 2-link reachable workspace.
Evaluating both branches:
$$\sin(\theta_2) = \pm \sqrt{1 - \cos^2(\theta_2)} \implies \theta_2 = \text{atan2}(\sin(\theta_2), \cos(\theta_2))$$
- $\text{sign} = +1$: Elbow-up configuration
- $\text{sign} = -1$: Elbow-down configuration

#### Step 4: Shoulder Angle ($\theta_1$) and Wrist Pitch ($\theta_3$)
$$\gamma = \text{atan2}(z_w, r_w)$$
$$\beta = \text{atan2}(L_2 \sin(\theta_2), L_1 + L_2 \cos(\theta_2))$$
$$\theta_1 = \gamma - \beta$$
$$\theta_3 = \phi - \theta_1 - \theta_2 + 180^\circ$$

#### Step 5: Boundary Clamping & Nearest-Solution Selection
Candidate solutions $[\theta_0, \theta_1, \theta_2, \theta_3]$ are verified against joint limits. Out of all valid geometric solutions, the algorithm selects the pose that minimizes Euclidean joint distance to the current pose:
$$\text{dist} = \sum_{i=0}^3 (\theta_i^{\text{candidate}} - \theta_i^{\text{current}})^2$$

---

## 8. Communication Protocols & WebSocket Specifications

### 8.1 ESP32 Firmware WebSocket Protocol (`ws://<ARM_IP>/ws`)

#### 1. Inbound Commands (Host $\rightarrow$ ESP32)

- **Move Command (`move`):**
  ```json
  {
    "cmd": "move",
    "joints": [90.0, 45.0, 120.0, 90.0],
    "speed": 65.0
  }
  ```
  - `joints`: Array of `NUM_JOINTS` angles in degrees. Clamped automatically to `JOINT_CONFIGS` bounds.
  - `speed`: Float between `1.0` and `100.0`. Optional (defaults to 50%).

- **Home Command (`home`):**
  ```json
  {
    "cmd": "home"
  }
  ```
  - Commands all joints to configured `homeAngle` poses at default speed.

- **Enable / Emergency Stop (`enable`):**
  ```json
  {
    "cmd": "enable",
    "value": false
  }
  ```
  - `value`: `true` drives GPIO 5 LOW (energizes servos); `false` drives GPIO 5 HIGH (de-energizes servos).

- **Enable OTA Service (`enable_ota`):**
  ```json
  {
    "cmd": "enable_ota"
  }
  ```
  - Activates ArduinoOTA port 3232 and returns network credentials.

#### 2. Outbound Telemetry (ESP32 $\rightarrow$ Host)

- **Real-Time State Broadcast (5 Hz):**
  ```json
  {
    "type": "state",
    "joints": [90.0, 45.0, 120.0, 90.0],
    "enabled": true,
    "moving": false,
    "speed": 65.0
  }
  ```

- **OTA Activation Notification:**
  ```json
  {
    "type": "ota_status",
    "enabled": true,
    "ip": "192.168.1.145",
    "port": 3232,
    "hostname": "esp32-robotarm"
  }
  ```

### 8.2 Dashboard UI WebSocket Protocol (`ws://<HOST>:8000/ui`)

In addition to transparently relaying firmware commands (`move`, `home`, `enable`), the dashboard server supports extended application messages:

- **State Broadcast to Browsers (5 Hz):**
  ```json
  {
    "type": "state",
    "joints": [90.0, 45.0, 120.0, 90.0],
    "target_joints": [90.0, 45.0, 120.0, 90.0],
    "enabled": true,
    "moving": false,
    "speed": 50.0,
    "connected": true
  }
  ```

- **Inverse Kinematics Request (`ik_solve`):**
  ```json
  {
    "cmd": "ik_solve",
    "x": 120.0,
    "y": 80.0,
    "z": 150.0,
    "phi": -30.0
  }
  ```
  *Response on Success:*
  ```json
  {
    "type": "ik_result",
    "success": true,
    "joints": [33.7, 52.1, 98.4, 39.5],
    "pose": {"x": 120.0, "y": 80.0, "z": 150.0, "phi": -30.0}
  }
  ```
  *Response on Error:*
  ```json
  {
    "type": "ik_result",
    "success": false,
    "error": "Target position (120.0, 80.0, 350.0) is unreachable or violates joint limits"
  }
  ```

- **Waypoint File REST API:**
  - `GET /api/config`: Returns link lengths and joint limits.
  - `GET /api/waypoints`: Lists saved JSON waypoint routines.
  - `POST /api/waypoints/{name}`: Persists waypoint array to disk.
  - `GET /api/waypoints/{name}`: Loads saved waypoint array.

---

## 9. Firmware Directory & Complete Codebase Layout

```
mini_project_arm_3rd year/
├── .pio/                             # PlatformIO build artifacts & toolchain libraries
├── dashboard/                        # Host Control Dashboard & 3D Digital Twin Subsystem
│   ├── main.py                       # FastAPI application & WebSocket broker
│   ├── arm_client.py                 # Async ESP32 transport, reconnect & 50 Hz simulator
│   ├── kinematics.py                 # Forward & analytical inverse kinematics engine
│   ├── test_kinematics.py            # 22 pytest unit tests for kinematics & bounds
│   ├── requirements.txt              # Python dependencies (FastAPI, uvicorn, websockets, pytest)
│   ├── README.md                     # Dashboard documentation & usage guide
│   ├── static/
│   │   └── index.html                # Three.js 3D twin, Chart.js telemetry, sequencer, gamepad
│   └── waypoints/                    # Persisted JSON waypoint routines (*.json)
├── include/                          # Global header include directory
├── src/                              # ESP32 FreeRTOS Embedded Firmware
│   ├── config.h                      # Hardware pins, I2C specs, calibration tables, task stacks
│   ├── types.h                       # CommandMsg, RobotState, CommandType data definitions
│   ├── main.cpp                      # Firmware entry point, reset diagnostics, setup() & loop()
│   ├── tasks.h                       # FreeRTOS task prototypes and IPC handle externs
│   ├── tasks.cpp                     # Core 1 50 Hz loop, Core 0 safety and telemetry tasks
│   ├── motion.h                      # Motion smoothing engine function declarations
│   ├── motion.cpp                    # Exponential ease-out interpolation and deadband logic
│   ├── servo_driver.h                # PCA9685 driver interface and angle-to-tick math
│   ├── servo_driver.cpp              # I2C driver implementation and OE GPIO toggle
│   ├── network.h                     # Network initialization, JSON parsing & broadcast
│   ├── network.cpp                   # AsyncWebServer, WebSocket, OTA endpoints & JSON parser
│   ├── wifi_manager_task.h           # Provisioning task and EventGroup definitions
│   ├── wifi_manager_task.cpp         # tzapu/WiFiManager captive portal and watchdog task
│   └── web_ui.h                      # Self-contained glassmorphic SPA HTML/CSS/JS in PROGMEM
├── platformio.ini                    # PlatformIO board definition, baud rate, and dependencies
├── README.md                         # Project documentation and quickstart instructions
└── CONTEXT.md                        # Master Technical Architecture & Context Document (This File)
```

---

## 10. Memory Architecture & Resource Utilization (ESP32)

### 10.1 SRAM Allocation Breakdown (320 KB Total)

| Component / Subsystem | Memory Type | Size / Allocation | Notes |
|---|:---:|:---:|---|
| **FreeRTOS Task Stacks** | Internal DRAM | ~33 KB | Statically & dynamically allocated task stacks |
| **FreeRTOS Queues & Mutexes** | Internal DRAM | < 1 KB | `g_commandQueue` (10 items), `g_stateMutex`, `g_networkEventGroup` |
| **AsyncTCP / Web Server Buffers** | Internal DRAM | ~12 KB | Socket receive buffers, WebSocket client context pools |
| **Arduino Core & WiFi Stack** | Internal DRAM | ~40 KB | LwIP stack, 802.11 MAC buffers, TLS/crypto buffers |
| **Available Free Heap** | Heap SRAM | **~230 KB** | Ample headroom, zero dynamic runtime fragmentation |

### 10.2 Flash Memory Map (4 MB Flash / 1.3 MB App Partition)

```
+-------------------------------------------------------------+
| Bootloader (0x1000 - 0x7FFF) ~ 28 KB                        |
+-------------------------------------------------------------+
| Partition Table (0x8000 - 0x8FFF) ~ 4 KB                    |
+-------------------------------------------------------------+
| NVS Storage (0x9000 - 0xDFFF) ~ 20 KB [WiFi Credentials]    |
+-------------------------------------------------------------+
| Application Partition app0 (0x10000 - 0x14FFFF) ~ 1.31 MB   |
|  - FreeRTOS Kernel & Arduino Core: ~ 450 KB                 |
|  - AsyncWebServer & WiFi Stack: ~ 380 KB                    |
|  - PROGMEM Embedded Web UI (web_ui.h): ~ 24 KB              |
|  - Robot Kinematics & Driver Code: ~ 170 KB                 |
|  - Current Binary Total: 1,027,333 Bytes (78.4% Partition)  |
+-------------------------------------------------------------+
| Application Partition app1 (OTA Update Slot) ~ 1.31 MB      |
+-------------------------------------------------------------+
| SPIFFS / LittleFS / Core Dumps ~ 1.34 MB                    |
+-------------------------------------------------------------+
```

---

## 11. Safety, Fault Tolerance & Diagnostics

1. **Hardware Output Enable (OE) Pin (GPIO 5):**
   - Active-LOW output enable control. Pulling GPIO 5 HIGH immediately forces all 16 PCA9685 PWM outputs into high-impedance mode, shutting off base drive to servo motors instantly.
   - De-energized during bootup, emergency stop commands, and throughout OTA flashing.
2. **Inactivity Safety Watchdog (`SafetyTask`):**
   - Monitors `lastCommandTimestampMs`. If time elapsed exceeds `COMMAND_TIMEOUT_MS` (5000 ms), logs warning and executes safety action (e.g. hold pose or return to home).
   - The host `ArmClient` sends 1 Hz keep-alives during normal connected operation to prevent false timeouts.
3. **Stack High-Water Mark Diagnostics:**
   - Every 10 seconds, `SafetyTask` queries `uxTaskGetStackHighWaterMark()` for all tasks:
     ```
     [STACK] Free Stack (Words) -> Net: 4120 | Servo: 2840 | Safety: 1980 | Status: 2750
     ```
4. **Brownout & Reset Cause Identification:**
   - At power-up, `printResetReason()` in `main.cpp` checks `esp_reset_reason()`:
     - `ESP_RST_BROWNOUT`: Signals insufficient current or lack of external servo power supply.
     - `ESP_RST_TASK_WDT`: Signals task starvation (e.g. tight loops not yielding to FreeRTOS).
5. **OTA Flashing Interlock:**
   - When an OTA flash starts (via web UI `/update` or ArduinoOTA), `servoSetHardwareEnable(false)` is immediately invoked, pulling OE HIGH to prevent sporadic servo motion while firmware sectors are overwritten.

---

## 12. Extensibility Guide: Adding a 5th DOF (Gripper)

The codebase is designed for modular scalability. To add a gripper or additional joint:

1. **Update Firmware in `src/config.h`:**
   ```cpp
   // 1. Increment joint count
   constexpr size_t NUM_JOINTS = 5;

   // 2. Add calibration entry to JOINT_CONFIGS
   constexpr JointConfig JOINT_CONFIGS[NUM_JOINTS] = {
       { 0, SERVO_MIN_TICKS, SERVO_MAX_TICKS,  0.0f, 180.0f,  90.0f, false }, // Base
       { 1, SERVO_MIN_TICKS, SERVO_MAX_TICKS, 15.0f, 165.0f,  45.0f, false }, // Shoulder
       { 2, SERVO_MIN_TICKS, SERVO_MAX_TICKS, 10.0f, 170.0f, 120.0f, false }, // Elbow
       { 3, SERVO_MIN_TICKS, SERVO_MAX_TICKS,  0.0f, 180.0f,  90.0f, false }, // Wrist
       { 4, SERVO_MIN_TICKS, SERVO_MAX_TICKS,  0.0f, 100.0f,  10.0f, false }  // Gripper (Ch 4)
   };

   // 3. Add friendly name
   static const char* const JOINT_NAMES[NUM_JOINTS] = {
       "Base", "Shoulder", "Elbow", "Wrist", "Gripper"
   };
   ```
2. **Update Embedded UI in `src/web_ui.h`:**
   - Add a 5th slider card markup block in `INDEX_HTML` for Channel 4 / Gripper.
   - Update JavaScript arrays `joints = [90, 45, 120, 90, 10]`.
3. **Update Dashboard in `dashboard/kinematics.py`:**
   - Update `JOINT_LIMITS` and `NUM_JOINTS = 5`.
   - Update 3D Digital Twin mesh in `dashboard/static/index.html` to add the gripper knuckle geometry.

---

## 13. Failure Modes and Effects Analysis (FMEA) & Troubleshooting

| Symptom / Failure Mode | Root Cause | Firmware / Dashboard Safeguard | Hardware Remedy |
|---|---|---|---|
| **Sudden ESP32 Reboot (`Brownout Reset`)** | Servo stall current causes instantaneous battery/5V rail voltage drop $< 2.7\text{V}$. | Firmware isolates ESP32 logic power from motor supply; `printResetReason()` logs diagnostic. | Install $1000\text{ }\mu\text{F}$ electrolytic capacitor across PCA9685 V+ and GND; use dedicated 5A power supply. |
| **Servo Jitter / Buzzing at Setpoint** | Continuous PWM hunting or signal noise on long servo leads. | Motion engine deadband ($0.5^\circ$ snap threshold) disables micro-stepping once reached. | Ensure common ground between PCA9685 and ESP32; twist PWM/V+/GND servo leads. |
| **I2C Bus Lockup (`0x40 not found`)** | SCL line held LOW by noise or hot-plugging. | `servoDriverInit()` detects failure and idles gracefully without crashing Core 1. | Add $4.7\text{ k}\Omega$ external pullup resistors on GPIO 21 and 22 if long jumper wires are used. |
| **Client Disconnection / Stale State** | WiFi packet loss or browser background tab sleeping. | `SafetyTask` warns after 5000 ms silence; `StatusTask` broadcasts 5 Hz heartbeat. | Automatic JavaScript WebSocket reconnection loop with exponential backoff on frontend. |
| **Memory Fragmentation** | Frequent JSON dynamic allocation (`String`, `malloc`). | All `JsonDocument` buffers and `CommandMsg` structs are allocated strictly on the FreeRTOS stack or queue. | Zero dynamic heap allocations in fast loop paths. |
| **Dashboard Connection Timeout** | Mismatched arm IP address or firewall blocking port 80. | Dashboard shows clear disconnection badge; auto-reconnect retries every 2–60s. | Check IP in serial monitor; test connectivity with `curl http://<ARM_IP>/`. |

---

## 14. Build, Verification & Execution Workflows

### 14.1 Firmware Workflow (PlatformIO)

- **Compile Firmware:**
  ```powershell
  pio run
  ```
- **Flash via USB Serial (115200 Baud):**
  ```powershell
  pio run -t upload
  ```
- **Serial Diagnostics Console:**
  ```powershell
  pio device monitor -b 115200
  ```
- **Over-The-Air Network Upload:**
  ```powershell
  pio run -t upload --upload-port <ESP32_IP_ADDRESS>
  ```

### 14.2 Host Dashboard Workflow (Python FastAPI)

1. **Install Dependencies:**
   ```powershell
   cd dashboard
   pip install -r requirements.txt
   ```
2. **Run Kinematics Unit Tests (22 Tests):**
   ```powershell
   pytest -v test_kinematics.py
   ```
3. **Run in Simulation Mode (No Physical Hardware Required):**
   ```powershell
   python main.py --simulate
   ```
   Open `http://localhost:8000` in Chrome/Edge/Firefox to test the 3D twin, gamepad, charts, and waypoints with the built-in 50 Hz simulator.
4. **Connect to Real Hardware Arm:**
   ```powershell
   python main.py --arm-ip 192.168.1.100
   ```
5. **Custom Link Lengths & Ports:**
   ```powershell
   python main.py --arm-ip 192.168.1.100 --arm-port 80 --port 8080 --l0 70 --l1 105 --l2 100 --l3 70
   ```

---

## 15. Technical Specifications Summary

| Feature | Embedded Firmware Specification | Dashboard & Host Specification |
|---|---|---|
| **Platform / Runtime** | ESP32-D0WDQ6 (Xtensa Dual-Core 32-bit LX6 @ 240 MHz) | Python 3.10+ (FastAPI / Uvicorn / WebSockets) |
| **PWM Controller** | PCA9685 16-Channel 12-Bit I2C PWM Driver | Emulated 1:1 in local 50 Hz simulator mode |
| **Control Loop Frequency** | 50.0 Hz (Deterministic 20.0 ms period via `vTaskDelayUntil`) | 50.0 Hz internal simulation, 20 Hz command rate limit |
| **I2C Clock Speed** | 400 kHz (Fast-mode I2C on GPIO 21 SDA / GPIO 22 SCL) | N/A (TCP/IP WebSocket transport) |
| **Resolution** | 12-Bit (4096 discrete steps, $\approx 4.88\text{ }\mu\text{s}$ per tick) | Floating-point degrees ($0.01^\circ$ precision) |
| **Motion Interpolation** | Dynamic Exponential Ease-Out with $0.5^\circ$ deadband | 50 Hz simulator matching `motion.cpp` |
| **Network Protocols** | 802.11 b/g/n (2.4 GHz), HTTP REST, WebSockets (`/ws`), ArduinoOTA | HTTP REST, WebSockets (`/ui`), Async WebSocket client (`/ws`) |
| **Telemetry Rate** | 5.0 Hz JSON state broadcast | 5.0 Hz JSON broadcast to Three.js / Chart.js |
| **Safety Interlocks** | Active-LOW Hardware OE (GPIO 5), 5000 ms Watchdog | 1.0s Keep-alive ping, emergency stop buttons & triggers |
| **User Interfaces** | ~24 KB PROGMEM Embedded Web UI | Three.js 3D Twin + Chart.js Rolling Telemetry + Gamepad API |
| **Kinematics Engine** | Actuator calibration & joint angle clamping | Analytical 2-link geometric IK/FK with dual polar branches |
