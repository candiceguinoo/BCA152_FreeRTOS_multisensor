<div align="center">

# 🌡️ FreeRTOS Real-Time Multisensor Room Monitor

![ESP32](https://img.shields.io/badge/ESP32-dual%20core-E7352C?logo=espressif&logoColor=white)
![ESP-IDF](https://img.shields.io/badge/ESP--IDF-6.0.1-E7352C?logo=espressif&logoColor=white)
![FreeRTOS](https://img.shields.io/badge/FreeRTOS-native%20APIs-3DA639)
![PlatformIO](https://img.shields.io/badge/PlatformIO-project-F5822A?logo=platformio&logoColor=white)
![Wokwi](https://img.shields.io/badge/Wokwi-simulated-00C2A8)
![Unit tests](https://img.shields.io/badge/unit%20tests-19%20passing-brightgreen)
![cppcheck](https://img.shields.io/badge/cppcheck-no%20defects-brightgreen)

[Overview](#project-overview) ·
[Architecture](#system-architecture) ·
[Tasks](#task-design) ·
[Communication](#inter-task-communication) ·
[State machine](#state-machine) ·
[Run it](#getting-started) ·
[Tests](#unit-testing) ·
[Verification](#functional-verification) ·
[Decisions](#engineering-decisions) ·
[Limits](#limitations)

⭐ *Built for BCA152 · simulated on Wokwi · scheduled by FreeRTOS* ⭐

</div>

---

## ⚡ At a Glance

| | |
|---|---|
| **Microcontroller** | Dual-core ESP32 using ESP-IDF 6.0.1 and FreeRTOS |
| **Sensors** | DHT22, LDR, and PIR |
| **Display** | SSD1306 OLED, 128x64 |
| **Navigation** | Rotary encoder for changing display pages |
| **Alarm** | Buzzer with two frequencies for temperature warnings |
| **Inactivity** | Enters INACTIVE mode after 15 seconds without motion |
| **Testing** | 19 unit tests and 10 functional tests passed |
| **Code Analysis** | cppcheck reported no defects after fixes |

> The badges and test results reflect the last verified run, not live CI results.

---
## 📌 Project Overview

The device monitors temperature, humidity, light, and motion, displaying the readings on a 128x64 OLED. The rotary encoder allows users to switch between the four display pages. The buzzer activates when the temperature goes below 18°C or above 30°C.

When no motion is detected for 15 seconds, the system enters INACTIVE mode, turning off the OLED and silencing the alarm while continuing to monitor motion. Once movement is detected, the system returns to ACTIVE mode.

The project also uses FreeRTOS tasks, queues, an event group, and a mutex to manage its operations and communication between tasks.

> **Note:** The system was developed and tested using the Wokwi simulator. No physical hardware was used.

### 👀 OLED Display

```text
 TEMPERATURE            HUMIDITY               LIGHT                  MOTION
┌──────────────────┐   ┌──────────────────┐   ┌──────────────────┐   ┌──────────────────┐
│ ROOM MONITOR     │   │ ROOM MONITOR     │   │ ROOM MONITOR     │   │ ROOM MONITOR     │
│                  │   │                  │   │                  │   │                  │
│ TEMP             │   │ HUMIDITY         │   │ LIGHT            │   │ MOTION           │
│                  │   │                  │   │                  │   │                  │
│ 24.0 C           │   │ 40 %             │   │ 75 %             │   │ DETECTED         │
└──────────────────┘   └──────────────────┘   └──────────────────┘   └──────────────────┘
   ⟳ turn the encoder clockwise ──▶ next page   ◀── counter-clockwise ⟲ previous page
```

*Illustrative layout of the four pages; the real display uses a pixel font.*


### 📜 Serial Monitor

The following is an excerpt from a Wokwi run showing the alarm, system inactivity, and wake-up behavior.

```text
Alarm State: HIGH_TEMPERATURE (61.7 C)
Buzzer: ON (2000 Hz)
   ...
MotionTask: NO MOTION - 15 SECOND TIMEOUT
System entering INACTIVE mode
EVENT_ACTIVE CLEARED
EVENT_ALARM CLEARED - system inactive
DisplayTask: OLED OFF - system INACTIVE
Buzzer: OFF - system inactive
   ...
MotionTask: MOTION DETECTED
EVENT_ACTIVE SET
System entering ACTIVE mode
EVENT_ALARM SET
Alarm State: HIGH_TEMPERATURE (61.7 C)
Buzzer: ON (2000 Hz)
```

The log shows that when motion is detected again, the system returns to ACTIVE mode and the alarm is re-evaluated immediately.

---
## ✨ Features

- Temperature and humidity monitoring every 2 seconds using `vTaskDelayUntil()`
- Light level monitoring using an LDR, mapped to 0–100%
- Motion detection using a PIR sensor, checked every 100 ms
- OLED display showing one measurement page at a time
- Rotary encoder for switching between pages in both directions
- Temperature alarm with two buzzer pitches, updated every 250 ms
- ACTIVE / INACTIVE state machine with a 15-second timeout and wake-up on motion
- Five FreeRTOS tasks pinned across two cores with assigned priorities
- Inter-task communication using queues, an event group, and a recursive mutex
- 19 unit tests running on a PC
- Static code analysis using cppcheck

---
## 🎯 Learning Objectives

This project aims to help us:

- Create an ESP-IDF project using PlatformIO and run it in Wokwi
- Work with sensors and actuators such as DHT22, ADC, PIR, rotary encoder, OLED, and buzzer
- Organize code into modules and create FreeRTOS tasks
- Understand task priorities and different task states
- Use queues, mutexes, and event groups for task communication and synchronization
- Use `vTaskDelayUntil()` for periodic tasks and implement a simple state machine
- Separate hardware-related code from logic and test it using PlatformIO
- Perform static code analysis and document the project

---
## 🏗️ System Architecture

The system uses four inputs to collect room data and user input. The ESP32 processes these inputs through its FreeRTOS tasks and controls the OLED display and buzzer.

```mermaid
flowchart LR
    subgraph Inputs["📡 Inputs"]
        DHT["DHT22<br/>Temperature + Humidity"]
        LDR["LDR Module<br/>Ambient Light"]
        PIR["PIR Sensor<br/>Motion"]
        ENC["Rotary Encoder<br/>Page Selection"]
    end

    subgraph ESP32["🧠 ESP32 · ESP-IDF + FreeRTOS"]
        FW["Firmware<br/>5 Tasks on 2 Cores"]
    end

    subgraph Outputs["📤 Outputs"]
        OLED["SSD1306 OLED<br/>One Measurement at a Time"]
        BUZ["Buzzer<br/>Temperature Alarm"]
    end

    DHT --> FW
    LDR --> FW
    PIR --> FW
    ENC --> FW
    FW --> OLED
    FW --> BUZ
```

*Figure 1. System architecture showing the inputs, ESP32 processing, and outputs.*

---
## 📡 FreeRTOS Architecture

Five tasks, pinned to the two cores. A priority only decides who runs when several tasks on the **same core** are Ready at once, so read the ladder per core:

```text
  CORE 0                          CORE 1
  ──────                          ──────
  priority 3   MotionTask         priority 3   InputTask
  priority 2   SensorTask         priority 2   AlarmTask
                                  priority 1   DisplayTask
```

Priorities express **scheduling urgency**, not importance:

| Task | Priority | Why |
|---|---|---|
| ⚡ MotionTask | 3 | A few microseconds of work every 100 ms; owns the inactivity timer, so it must never wait behind sensor work |
| 🎛️ InputTask | 3 | Serves a human; encoder events must be consumed before the 8-slot encoder queue overflows |
| 🌡️ SensorTask | 2 | A 2 s deadline that tolerates jitter, but it should still preempt screen drawing |
| 🔔 AlarmTask | 2 | Runs briefly per reading and should preempt a redraw so alarms are prompt |
| 🖥️ DisplayTask | 1 | The heaviest job (a redraw takes about 72 ms) and the least time-critical, so at the lowest priority it can never delay input or alarms |

> [!TIP]
> Measured in Wokwi: a DHT22 read takes about **4.9 ms** and a full OLED redraw about **66 to 77 ms**. That difference is exactly why the display gets the lowest priority.

---
## 🔧 Hardware / Simulated Components

The project uses the following components in the Wokwi simulation:

| Component | Purpose |
|---|---|
| ESP32 | Main microcontroller. |
| DHT22 | Measures temperature and humidity. |
| LDR | Detects ambient light levels. |
| PIR Sensor | Detects motion in the room. |
| SSD1306 OLED | Displays sensor readings and system information. |
| Rotary Encoder | Allows navigation between display pages. |
| Buzzer | Provides audible alerts for temperature conditions. |

> **Note:** All components were tested through the Wokwi simulation. No physical hardware was used.

<img width="1008" height="437" alt="image" src="https://github.com/user-attachments/assets/68f4899e-9653-434a-a0ff-279dda5e3b74" />

*Figure 2. The Wokwi circuit: every sensor and output is wired to a dedicated ESP32 pin.*

---
## 🔌 Pin Configuration

The following GPIO pins are assigned to the components used in the simulation.

| Component | GPIO Pin | Description |
|---|:---:|---|
| DHT22 | GPIO 4 | Temperature and humidity data |
| LDR | GPIO 34 | Analog light level input |
| PIR Sensor | GPIO 27 | Motion detection input |
| Rotary Encoder (CLK) | GPIO 18 | Encoder clock signal |
| Rotary Encoder (DT) | GPIO 19 | Encoder direction signal |
| Rotary Encoder (SW) | GPIO 21 | Encoder button input |
| OLED (SDA) | GPIO 21 | I2C data |
| OLED (SCL) | GPIO 22 | I2C clock |
| Buzzer | GPIO 25 | Buzzer control |

---

## 🧵 Task Design

Each task handles a specific part of the system. They are assigned different priorities and CPU cores depending on their workload and responsiveness requirements.

| Task | Responsibility | Trigger / Period | Priority | Core | Stack |
|---|---|---|:---:|:---:|:---:|
| SensorTask | Reads DHT22 and LDR data | Every 2 seconds | 2 | 0 | 6144 |
| MotionTask | Monitors PIR and manages inactivity | Every 100 ms | 3 | 0 | 4096 |
| InputTask | Processes rotary encoder events | Event-driven | 3 | 1 | 4096 |
| AlarmTask | Evaluates temperature and controls buzzer | Every 250 ms | 2 | 1 | 4096 |
| DisplayTask | Updates OLED and selected display page | Periodic / queue-driven | 1 | 1 | 4096 |
 
### Task Priorities

- **MotionTask (Priority 3):** Monitors motion and manages the inactivity timer.
- **InputTask (Priority 3):** Processes encoder events to maintain responsive page navigation.
- **SensorTask (Priority 2):** Periodically collects temperature, humidity, and light readings.
- **AlarmTask (Priority 2):** Evaluates temperature conditions and updates the alarm.
- **DisplayTask (Priority 1):** Updates the OLED and has the lowest priority because display operations take longer.

The tasks are pinned across the two ESP32 cores. Higher priorities help determine which ready task runs first when tasks on the same core compete for CPU time.

---
## 🔄 Inter-Task Communication

Tasks communicate through FreeRTOS queues and an event group to exchange sensor data, process user input, and coordinate system states. A mutex protects shared serial output.

### Communication Diagram

```mermaid
flowchart TD
    ISR["Encoder ISR"] -->|"int8_t direction"| EQ[("encoderQueue<br/>depth 8")]
    EQ --> IT["InputTask<br/>Core 1"]
    IT -->|"DisplayMode"| MQ[("modeQueue<br/>depth 1")]
    MQ --> DT["DisplayTask<br/>Core 1"]

    ST["SensorTask<br/>Core 0"] -->|"SensorData"| DQ[("displayQueue<br/>depth 1")]
    ST -->|"SensorData"| AQ[("alarmQueue<br/>depth 1")]
    DQ --> DT
    AQ --> AT["AlarmTask<br/>Core 1"]

    MT["MotionTask<br/>Core 0"] -->|"Set / clear bits"| EG{{"systemEvents<br/>Event Group"}}
    EG --> DT
    EG --> IT
    EG --> AT
    AT -->|"Set / clear ALARM"| EG

    DT --> OLED["SSD1306 OLED"]
    AT --> BUZ["Buzzer"]
```

*Figure 3. Inter-task communication showing the queues, event group, and task connections.*

### 📬 Queues

| Queue | Depth | Data | Producer | Consumer |
|---|:---:|---|---|---|
| `displayQueue` | 1 | `SensorData` | SensorTask | DisplayTask |
| `alarmQueue` | 1 | `SensorData` | SensorTask | AlarmTask |
| `modeQueue` | 1 | `DisplayMode` | InputTask | DisplayTask |
| `encoderQueue` | 8 | `int8_t` (+1 / -1) | Encoder ISR | InputTask |

Depth-1 queues use `xQueueOverwrite()` to keep the latest data available, while the encoder queue has a depth of 8 to accommodate incoming events.

### 🚦 Event Group

The `systemEvents` event group is used to communicate system conditions between tasks.

| Event Bit | Purpose |
|---|---|
| `EVENT_ACTIVE` | Indicates that the system is in the ACTIVE state. |
| `EVENT_MOTION` | Indicates detected motion. |
| `EVENT_ALARM` | Indicates an active temperature alarm. |

The MotionTask updates the motion and activity-related event bits. The AlarmTask updates the alarm bit, while other tasks use these event bits to determine how the system should behave.

### 🔒 Mutex

The `serialMutex` protects serial output shared by multiple tasks. It prevents messages from different tasks from overlapping or becoming difficult to read when printed to the console.

---


## 🔀 State Machine

The system uses a state machine to manage its behavior based on motion detection and temperature conditions. It switches between ACTIVE and IDLE states, while the alarm operates independently based on temperature readings.

### State Behavior

| State | Behavior |
|---|---|
| ACTIVE | The system responds to motion, updates the display, and monitors sensor readings. |
| IDLE | The system enters an inactive state after a period without detected motion. |
| ALARM | The buzzer activates when the temperature reaches the configured alarm threshold. |

### State Transitions

```mermaid
stateDiagram-v2
    [*] --> ACTIVE
    ACTIVE --> IDLE: No motion / inactivity timeout
    IDLE --> ACTIVE: Motion detected
    ACTIVE --> ALARM: Temperature threshold reached
    IDLE --> ALARM: Temperature threshold reached
    ALARM --> ACTIVE: Temperature returns to normal / motion detected
    ALARM --> IDLE: Temperature returns to normal / inactivity timeout
```

*Figure 4. State transitions based on motion, inactivity, and temperature conditions.*

---
## Repository Structure

The project is organized into folders for the source code, configuration, simulation, and testing files.

```text
.
├── include/
│   ├── alarm.h            AlarmState, evaluateTemperature(), alarmTask()
│   ├── display.h          displayTask()
│   ├── input.h            DisplayMode, nextDisplayMode(), previousDisplayMode(), inputTask()
│   ├── motion.h           motionTask()
│   ├── rtos_objects.h     queues, event group, serial mutex, priorities
│   ├── sensors.h          SensorData, sensorTask()
│   └── system_state.h     SystemState, evaluateSystemState()
├── src/
│   ├── main.cpp           hardware init, object creation, task creation
│   ├── alarm.cpp          alarm decision logic + buzzer driver + AlarmTask
│   ├── display.cpp        OLED driver, font, page drawing, DisplayTask
│   ├── input.cpp          page navigation + encoder ISR + InputTask
│   ├── motion.cpp         PIR handling + MotionTask
│   ├── rtos_objects.cpp   RTOS objects and serial output helpers
│   ├── sensors.cpp        DHT22 driver, LDR conversion, SensorTask
│   └── system_state.cpp   ACTIVE/INACTIVE decision logic
├── test/
│   ├── test_alarm/
│   ├── test_navigation/
│   └── test_system_state/
├── docs/
│   ├── images/            screenshots used in this README
│   └── pio-check-after.txt
├── platformio.ini
├── diagram.json           Wokwi circuit
├── wokwi.toml             Wokwi project configuration
└── README.md
```
---

## 🚀 Getting Started

To get started with the project, make sure the following tools are installed:

- [Visual Studio Code](https://code.visualstudio.com/)
- [PlatformIO IDE Extension](https://platformio.org/install/ide?install=vscode)
- [Wokwi Simulator](https://wokwi.com/)

### Prerequisites

1. Install Visual Studio Code.
2. Install the PlatformIO IDE extension in VS Code.
3. Set up Wokwi for ESP32 simulation.

Once the tools are installed, open the project folder in VS Code to proceed with building and running the simulation.

---

## 🔨 Building the Project

Build the firmware using PlatformIO in the VS Code terminal:

```bash
pio run
```

This compiles the project using the `esp32dev` environment and ESP-IDF. The first build may take several minutes as PlatformIO downloads the required tools. The compiled firmware is stored in `.pio/build/esp32dev/`.

---

## 🖥️ Running the Wokwi Simulation

1. Build the project using `pio run`.
2. In VS Code, press `F1` and select **Wokwi: Start Simulator**.
3. Open the Serial Monitor in the Wokwi panel to view the system logs.

### Testing the Simulated Components

| Component | Simulation Action |
|---|---|
| 🚶 PIR | Click the PIR and select **Simulate motion**. |
| 🌡️ DHT22 | Adjust the temperature and humidity sliders. |
| 💡 LDR | Adjust the light level slider. |
| 🎛️ Rotary Encoder | Rotate using the arrows to navigate display pages. |
| 🔔 Buzzer | Set the temperature above 30 °C or below 18 °C to trigger the alarm. |
| 😴 Inactivity | Leave the PIR inactive for 15 seconds. |

<img width="1013" height="472" alt="image" src="https://github.com/user-attachments/assets/a2ab033a-a084-4398-98a1-8009c1423e36" />

*Figure 5. Multisensor system running in the Wokwi simulation.*

---
## 🧪 Unit Testing

Unit tests are run on the host PC using PlatformIO's native environment and the Unity testing framework.

```bash
pio test -e native
```

> **Note:** Use `-e native` to run the tests on the PC instead of the ESP32 environment.

### Test Coverage

| Test Suite | Tests | Coverage |
|---|:---:|---|
| `test_alarm` | 6 | Temperature thresholds and boundary values. |
| `test_navigation` | 6 | Page navigation, transitions, and wraparound. |
| `test_system_state` | 7 | ACTIVE/INACTIVE conditions, motion, and timeout behavior. |

<text color="success" weight="medium">✅ Result: 19 out of 19 tests passed.</text>

The tests also check boundary conditions to help detect errors in the system's decision logic.

---

## 🔍 Static Code Analysis

Static code analysis was performed using cppcheck through PlatformIO to check the code for possible issues.

```bash
pio check
```

The first check found **13 minor issues and no defects**:

| Finding | Result | Fix |
|---|---|---|
| `unusedFunction` ×10 | 🟡 False positives. Cppcheck could not detect the function calls made in other files. All flagged functions are used in the project. | Suppressed in `platformio.ini` |
| `constVariable` (blank array in `oled_clear()`) | 🔧 Minor issue. The array was not modified. | Added `const` |
| `unreadVariable` ×2 (in `sensorTask`) | 🔧 Minor issue. The variables were already initialized to zero. | Removed redundant initialization |

After the fixes, cppcheck reported **No defects found** (`docs/pio-check-after.txt`). However, the `unusedFunction` check was suppressed, so that category is no longer checked.

---

## ✅ Functional Verification

Functional verification was performed in Wokwi to check if the system behaves as expected when different inputs and conditions are tested.

| Test | Expected Behavior | Result |
|---|---|:---:|
| Temperature | The displayed temperature updates when the input changes. | ✅ PASS |
| Humidity | The displayed humidity updates when the input changes. | ✅ PASS |
| Light Level | The light reading changes when the input is adjusted. | ✅ PASS |
| Encoder (Clockwise) | The display moves to the next page. | ✅ PASS |
| Encoder (Counter-clockwise) | The display moves to the previous page. | ✅ PASS |
| High Temperature | The alarm activates when the temperature goes above 30 °C. | ✅ PASS |
| Normal Temperature | The alarm stops when the temperature returns to normal. | ✅ PASS |
| Motion Detection | The system becomes ACTIVE when motion is detected. | ✅ PASS |
| Inactivity | The system becomes INACTIVE after 15 seconds without motion. | ✅ PASS |
| Wake-up | The system returns to ACTIVE when motion is detected while INACTIVE. | ✅ PASS |

<text color="success" weight="medium">✅ Result: 10 out of 10 functional tests passed.</text>

---

## 🧠 Engineering Decisions

The following design choices were made to keep the system organized, responsive, and easier to maintain.

### 🧵 Task Separation

The system uses five FreeRTOS tasks, each handling a specific function. This allows sensor readings, motion monitoring, user input, alarm control, and display updates to operate independently.

### 📬 Queue-Based Communication

Queues are used to pass sensor readings and user input between tasks. This helps tasks share information without directly depending on each other's operations.

### ⚡ Event Group

An event group is used to share system status, such as motion detection, ACTIVE/INACTIVE state, and alarm status. This allows different tasks to respond to changes in the system.

### 🔒 Mutex for Serial Output

A mutex protects Serial output when multiple tasks print messages. This helps prevent their output from overlapping or becoming difficult to read.

---

### 💥 Fault Experiments

Each experiment was intentionally performed in Wokwi to observe how changes affect task scheduling and system behavior. The original code was restored after each experiment.

| Experiment | Change | Observed Result |
|---|---|---|
| 1. Remove Blocking Delay | Removed `vTaskDelay()` from MotionTask. | Core 0 became occupied, preventing SensorTask from running. The other tasks were not created, the OLED remained blank, and the watchdog reported that IDLE0 was not running. |
| 2. Increase Task Priority | Raised DisplayTask priority from 1 to 10. | InputTask experienced longer delays during input processing. However, other tasks were not completely blocked because DisplayTask spends time waiting for I2C operations. |
| 3. Remove Mutex | Removed the mutex from `serialPrintf()`. | No overlapping or corrupted lines appeared during the 30-second test because ESP-IDF already protects individual `printf()` calls. |

> **Note:** The third experiment showed that the mutex was not needed to protect individual print calls. Its purpose was then changed to protect multi-line reports.
>
> After each experiment, the original code was restored using the following PowerShell command:
>
> ```powershell
> git restore .
> ```

---
## 🚀 Future Improvements

- 🧩 Add a dedicated **StateTask** to manage the ACTIVE/INACTIVE state instead of shared variables.
- 🔌 Replace the legacy I2C driver with the newer `i2c_master` driver.
- 🎚️ Add debouncing to the encoder and fix its button wiring.
- 📏 Calibrate the LDR to measure light in lux.
- 🔋 Reduce power consumption while INACTIVE using light sleep and PIR wake-up.
- ⚙️ Allow users to adjust temperature limits and inactivity timeout.
- 🛠️ Test the system on real hardware and compare its performance with Wokwi.
- 🤖 Automate unit tests and static code analysis using GitHub Actions.

---
## 📚 References and Acknowledgments

- Espressif, *ESP-IDF Programming Guide* for FreeRTOS, GPIO, ADC, LEDC, I2C, and Serial Output.
- *FreeRTOS Kernel Documentation* for tasks, queues, event groups, mutexes, and `vTaskDelayUntil()`.
- PlatformIO documentation for Unit Testing and Static Code Analysis.
- [Unity Test Framework](https://github.com/ThrowTheSwitch/Unity)
- Wokwi documentation for the ESP32, DHT22, SSD1306 OLED, KY-040 rotary encoder, and PIR sensor.
- Course materials for BCA152 Microcontrollers, Asst. Prof. Paul Rodolf P. Castor, M.Sc.

**Acknowledgments:** Thanks to our course instructor for the laboratory specification. AI assistance (Claude, by Anthropic) was used for design discussions, code review, test design, and documentation drafting. All code was built, run, tested, and verified by the author.

<div align="center">

⭐ *Built for BCA152 · Simulated on Wokwi · Scheduled by FreeRTOS* ⭐

</div>
