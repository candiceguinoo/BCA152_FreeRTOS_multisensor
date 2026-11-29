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
| 🧠 **Microcontroller** | Dual-core ESP32 using ESP-IDF 6.0.1 and FreeRTOS |
| 📡 **Sensors** | DHT22, LDR, and PIR |
| 🖥️ **Display** | SSD1306 OLED, 128x64 |
| 🎛️ **Navigation** | Rotary encoder for changing display pages |
| 🔔 **Alarm** | Buzzer with two frequencies for temperature warnings |
| 😴 **Inactivity** | Enters INACTIVE mode after 15 seconds without motion |
| 🧪 **Testing** | 19 unit tests and 10 functional tests passed |
| 🔍 **Code Analysis** | cppcheck reported no defects after fixes |

> The badges and test results reflect the last verified run, not live CI results.
