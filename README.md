<div align="center">

# Sign Language to Text Converter Smart Hand Glove

**Wearable ESP32 gesture-recognition glove with 4 flex sensors, MPU6050 IMU, Firebase Realtime Database sync, and a live web monitoring dashboard.**

![Platform](https://img.shields.io/badge/Platform-ESP32-E7352C?style=for-the-badge&logo=espressif&logoColor=white)
![Firmware](https://img.shields.io/badge/Firmware-Arduino%20C%2B%2B-00979D?style=for-the-badge&logo=arduino&logoColor=white)
![Sensors](https://img.shields.io/badge/Sensors-4x%20Flex%20%2B%20MPU6050-4A90E2?style=for-the-badge)
![Backend](https://img.shields.io/badge/Database-Firebase%20RTDB-FFCA28?style=for-the-badge&logo=firebase&logoColor=black)
![Frontend](https://img.shields.io/badge/Dashboard-HTML%20%2F%20CSS%20%2F%20JS-E34F26?style=for-the-badge&logo=html5&logoColor=white)
![License](https://img.shields.io/badge/License-MIT-22C55E?style=for-the-badge)

[Overview](#overview) • [Gallery](#hardware--dashboard-gallery) • [Architecture](#system-architecture) • [Hardware & Pinout](#hardware--pinout) • [Gesture Mapping](#gesture-mapping) • [Setup & Usage](#setup--usage) • [Docs](docs/ARCHITECTURE.md)

</div>

---

## Overview

The **Sign Language to Text Converter Smart Hand Glove** translates finger flex patterns and hand orientation into readable text in real time. An **ESP32** samples four finger-mounted flex sensors and an **MPU6050** 6-axis IMU at `10 Hz`, classifies static hand signs and motion editing commands on-device, and streams both raw telemetry and recognized text to **Firebase Realtime Database**. A standalone web dashboard (`index.html`, designed for static hosting such as GitHub Pages) subscribes to the database to display live sensor bars, flash the latest recognized gesture, and manage the accumulated text buffer.

### At-a-Glance Specifications

| Parameter | Value / Implementation | Source |
| :--- | :--- | :--- |
| **Microcontroller** | ESP32 Dev Board (Wi-Fi + 12-bit ADC1) | [`Firmware/Glove.ino`](Firmware/Glove.ino) |
| **Flex Inputs** | 4x Flex Sensors on `GPIO 34, 35, 33, 32` | [`Firmware/Glove.ino`](Firmware/Glove.ino#L13) |
| **Motion / Orientation** | MPU6050 (`±8G` accel, `±500°/s` gyro, `5 Hz` DLPF) | [`Firmware/Glove.ino`](Firmware/Glove.ino#L65-L67) |
| **Signal Filtering** | 10-sample moving average per flex channel (`1 ms` interval) | [`Firmware/Glove.ino`](Firmware/Glove.ino#L136-L141) |
| **Sampling & Cooldown** | `100 ms` loop interval · `1000 ms` gesture debounce | [`Firmware/Glove.ino`](Firmware/Glove.ino#L27-L48) |
| **Cloud Backend** | Firebase Realtime Database (anonymous auth via `Firebase_ESP_Client`) | [`Firmware/Glove.ino`](Firmware/Glove.ino#L79-L89) |
| **Web Dashboard** | Vanilla HTML/CSS/JS + Firebase JS SDK `9.22.2` (`compat`) | [`index.html`](index.html#L7-L8) |
| **Recognized Vocabulary** | 6 signs (`Hello`, `Bye`, `Thank you`, `Yes`, `No`, `OK`) + Space, Backspace, Clear | [`Firmware/Glove.ino`](Firmware/Glove.ino#L254-L300) |

---

## Hardware & Dashboard Gallery

<table>
  <tr>
    <td align="center" width="50%">
      <img src="Photograph/Smart%20Glove%20Project%20PhotoGraph.jpg" alt="Smart Glove with Live Dashboard" width="100%" />
      <br />
      <sub><b>Full System Setup:</b> Wearable glove streaming live gestures to the Gesture Glove Monitor dashboard.</sub>
    </td>
    <td align="center" width="50%">
      <img src="Photograph/Glove%20Circuit%20Photograph.jpg" alt="Glove Hardware Wiring" width="100%" />
      <br />
      <sub><b>Glove Circuitry:</b> 4 finger-mounted flex sensors, breadboard wiring, MPU6050, and ESP32 module.</sub>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="Photograph/Website.png" alt="Gesture Glove Monitor Web UI" width="100%" />
      <br />
      <sub><b>Web Dashboard:</b> Live recognized text box, flashing latest character badge, and sensor progress bars.</sub>
    </td>
    <td align="center" width="50%">
      <img src="Photograph/FireBase%20Realtime%20Database.png" alt="Firebase Realtime Database Tree" width="100%" />
      <br />
      <sub><b>Firebase RTDB Tree:</b> Real-time <code>/gesture</code> and <code>/sensor</code> nodes updated by the ESP32.</sub>
    </td>
  </tr>
</table>

---

## System Architecture

```mermaid
flowchart LR
    subgraph Glove["Wearable Glove Hardware"]
        F14["4x Flex Sensors (Index to Little)"]
        MPU["MPU6050 IMU (I2C)"]
    end

    subgraph ESP32["ESP32 Firmware (Glove.ino)"]
        AVG["10-Sample Moving Average"]
        ACC["Read Acceleration (m/s^2)"]
        DET["Threshold Change Detector"]
        CLS["Gesture & Motion Classifier"]
        SYNC["Firebase ESP Client"]
    end

    subgraph Firebase["Firebase Realtime Database"]
        RT_S["sensor/flex1..4 & acceleration_x..z"]
        RT_G["gesture/text & latest_char"]
    end

    subgraph Dashboard["Web Monitor (index.html)"]
        UI_T["Recognized Text & Latest Char Flash"]
        UI_B["Normalized Sensor Progress Bars"]
        UI_C["Clear Text Control"]
    end

    F14 --> AVG --> DET
    MPU --> ACC --> DET
    DET --> CLS --> SYNC
    AVG --> SYNC
    ACC --> SYNC
    SYNC --> RT_S --> UI_B
    SYNC --> RT_G --> UI_T
    UI_C -->|"Reset gesture/text"| RT_G
```

For full details on the `100 ms` loop timing, anonymous authentication flow, and RTDB schema, see [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).

---

## Hardware & Pinout

### ESP32 Pin Connections

| Component | Signal / Finger | ESP32 Pin | Interface | Notes |
| :--- | :--- | :---: | :--- | :--- |
| **Flex Sensor 1** | Index Finger | `GPIO 34` | `ADC1_CH6` | Input-only ADC pin |
| **Flex Sensor 2** | Middle Finger | `GPIO 35` | `ADC1_CH7` | Input-only ADC pin |
| **Flex Sensor 3** | Ring Finger | `GPIO 33` | `ADC1_CH5` | 12-bit ADC (`0–4095`) |
| **Flex Sensor 4** | Little Finger | `GPIO 32` | `ADC1_CH4` | 12-bit ADC (`0–4095`) |
| **MPU6050** | `SDA` / `SCL` | `GPIO 21` / `GPIO 22` | `I2C` (`Wire`) | Default ESP32 I2C bus via `mpu.begin()` |

### Calibrated Flex Sensor Thresholds

Each finger is classified as **bent** when its 10-sample averaged ADC reading exceeds `FLEX_MIN[i] + 0.5 * FLEX_RANGE[i]` (`50%` of calibrated span):

| Channel | Unbent (`FLEX_MIN`) | Bent (`FLEX_MAX`) | Span (`FLEX_RANGE`) | Bent Threshold |
| :--- | :---: | :---: | :---: | :---: |
| Flex 1 (`GPIO 34`) | `2080` | `2180` | `100` | `> 2130` |
| Flex 2 (`GPIO 35`) | `1920` | `1980` | `60` | `> 1950` |
| Flex 3 (`GPIO 33`) | `2220` | `2280` | `60` | `> 2250` |
| Flex 4 (`GPIO 32`) | `2150` | `2220` | `70` | `> 2185` |

> [!TIP]
> Flex sensor baseline values shift with resistor tolerances and glove fit. See [docs/HARDWARE_AND_CALIBRATION.md](docs/HARDWARE_AND_CALIBRATION.md) for the step-by-step Serial Monitor calibration workflow.

---

## Gesture Mapping

Gestures trigger when any flex channel changes by more than `FLEX_THRESHOLD` (`40`) or any accelerometer axis changes by more than `ACCEL_THRESHOLD` (`2.0 m/s²`), subject to a `1000 ms` cooldown (`gestureTimeout`):

| Gesture / Action | Finger 1 (Index) | Finger 2 (Middle) | Finger 3 (Ring) | Finger 4 (Little) | IMU Motion / Orientation Condition | Firmware Output |
| :--- | :---: | :---: | :---: | :---: | :--- | :--- |
| **Hello** | Straight | Straight | Straight | Straight | — | `"Hello "` |
| **Bye** | Bent | Bent | Straight | Straight | — | `"Bye "` |
| **Thank you** | Bent | Straight | Straight | Straight | — | `"Thank you "` |
| **Yes** | Straight | Bent | Straight | Straight | — | `"Yes "` |
| **No** | Straight | Straight | Bent | Straight | — | `"No "` |
| **OK** | Straight | Straight | Straight | Bent | — | ``"OK `"`` *(includes trailing backtick in current firmware)* |
| **Space** | Any other combination | — | — | — | `abs(accelY) > 7.0` (`palmForward`) | `" "` |
| **Backspace** | Any other combination | — | — | — | `accelZ < -5.0 && abs(accelX) > 5.0` | Removes last character from `recognizedText` |
| **Clear Text** | Any other combination | — | — | — | `abs(accelX) > 8.0 && abs(accelY) > 8.0` | Clears `recognizedText` to `""` |

---

## Repository Structure

```text
SignLanguage_to_Text_Converter_Smart_Hand_Glove/
├── .gitignore
├── LICENSE
├── README.md
├── index.html                                     # Live Firebase RTDB web monitor dashboard
├── Firmware/
│   └── Glove.ino                                  # ESP32 firmware (ADC filtering, MPU6050, Firebase sync)
├── Photograph/
│   ├── FireBase Realtime Database.png             # Firebase RTDB data tree screenshot
│   ├── Glove Circuit Photograph.jpg               # Glove hardware wiring & sensor placement
│   ├── Smart Glove Project PhotoGraph.jpg         # Complete prototype operating with live web UI
│   └── Website.png                                # Web dashboard screenshot
└── docs/
    ├── ARCHITECTURE.md                            # Firmware loop, Firebase schema & web dashboard flow
    └── HARDWARE_AND_CALIBRATION.md                # BOM, pinout, ADC filtering & calibration guide
```

---

## Setup & Usage

### 1. Configure Firebase Realtime Database

1. Create a project in the [Firebase Console](https://console.firebase.google.com/) and enable **Realtime Database**.
2. Enable **Anonymous Authentication** under **Authentication → Sign-in method** (used by `Firebase.signUp(&config, &auth, "", "")` in `Firmware/Glove.ino`).
3. Note your **Web API Key**, **Realtime Database URL**, and **Project ID**.

### 2. Flash the ESP32 Firmware

1. Open [`Firmware/Glove.ino`](Firmware/Glove.ino) in **Arduino IDE** with the **ESP32 board package** installed.
2. Install the required libraries via Library Manager:
   - `Adafruit MPU6050`
   - `Adafruit Unified Sensor` (`Adafruit_Sensor`)
   - `Firebase Arduino Client Library for ESP8266 and ESP32` (`Firebase_ESP_Client` by Mobizt)
3. Replace the Wi-Fi and Firebase defines at the top of `Firmware/Glove.ino` with your own credentials:
   ```cpp
   #define WIFI_SSID "<YOUR_WIFI_SSID>"
   #define WIFI_PASSWORD "<YOUR_WIFI_PASSWORD>"
   #define API_KEY "<YOUR_FIREBASE_API_KEY>"
   #define DATABASE_URL "<YOUR_FIREBASE_DATABASE_URL>"
   ```
4. Select your ESP32 Dev Module board and COM port, upload the sketch, and open the Serial Monitor at **`115200` baud** to verify MPU6050 detection, Wi-Fi connection, and sensor calibration output.

### 3. Launch the Web Dashboard

1. Open [`index.html`](index.html) and update `firebaseConfig` with your own Firebase credentials:
   ```javascript
   const firebaseConfig = {
       apiKey: "<YOUR_FIREBASE_API_KEY>",
       databaseURL: "<YOUR_FIREBASE_DATABASE_URL>",
       projectId: "<YOUR_FIREBASE_PROJECT_ID>",
   };
   ```
2. Open `index.html` via a local dev server (such as VS Code Live Server) or deploy the repository with **GitHub Pages**.
3. Confirm the status banner displays **`Connected to Firebase`**.

> [!WARNING]
> **Security Notice:** Existing source files in this repository contain committed Wi-Fi and Firebase configuration literals for demonstration. Rotate your credentials and move them into untracked local config files before deploying publicly or sharing your Firebase database with open rules.

---

## Engineering Highlights & Planned Enhancements

### Engineering Highlights
- **Wi-Fi-Safe ADC Channel Selection**: Uses ESP32 `ADC1` pins (`GPIO 32–35`) exclusively so analog flex readings remain conflict-free while the Wi-Fi radio is active.
- **Noise-Resilient Sampling & Debouncing**: Combines a 10-sample moving average per flex channel with a `1000 ms` gesture cooldown and delta thresholds (`FLEX_THRESHOLD = 40`, `ACCEL_THRESHOLD = 2.0 m/s²`) to prevent repeated triggers on a held sign.
- **Hybrid Static + Motion Grammar**: Pairs discrete finger-bend patterns for core phrases with accelerometer orientation/shake gestures for text editing (`Space`, `Backspace`, `Clear`).
- **Event-Driven Cloud Push**: Streams telemetry every `2000 ms` during idle periods while pushing immediately whenever a new character is recognized.

### Planned Enhancements
- Externalize Wi-Fi and Firebase credentials into an untracked header/config file (`secrets.h` / `firebase_config.js`).
- Add a dedicated thumb flex sensor (`5th` channel) and gyroscope-assisted dynamic ASL letter recognition.
- Add an automated startup calibration routine to compute `FLEX_MIN` and `FLEX_MAX` dynamically instead of relying on hardcoded thresholds.
- Add Web Speech API text-to-speech playback on the web dashboard for spoken output.
- Migrate from breadboard jumper wiring to a custom glove-mounted PCB with battery power management.

---

<div align="center">

Built by **Ocean Bhatnagar** · Licensed under the [MIT License](LICENSE)

</div>
