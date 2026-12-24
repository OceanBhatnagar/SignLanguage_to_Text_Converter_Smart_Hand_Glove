<div align="center">

# Sign Language to Text Converter Smart Hand Glove

**Wearable ESP32 gesture-recognition glove with 4 flex sensors, MPU6050 IMU, Firebase Realtime Database sync, and a live web monitoring dashboard.**

![Platform](https://img.shields.io/badge/Platform-ESP32-E7352C?style=for-the-badge&logo=espressif&logoColor=white)
![Firmware](https://img.shields.io/badge/Firmware-Arduino%20C%2B%2B-00979D?style=for-the-badge&logo=arduino&logoColor=white)
![Sensors](https://img.shields.io/badge/Sensors-4x%20Flex%20%2B%20MPU6050-4A90E2?style=for-the-badge)
![Backend](https://img.shields.io/badge/Database-Firebase%20RTDB-FFCA28?style=for-the-badge&logo=firebase&logoColor=black)
![Frontend](https://img.shields.io/badge/Dashboard-HTML%20%2F%20CSS%20%2F%20JS-E34F26?style=for-the-badge&logo=html5&logoColor=white)
![License](https://img.shields.io/badge/License-MIT-22C55E?style=for-the-badge)

[Overview](#overview) • [Gallery](#hardware--dashboard-gallery) • [Architecture](#system-architecture) • [Hardware & Pinout](#hardware--pinout) • [Gesture Mapping](#gesture-mapping) • [Setup & Usage](#setup--usage) • [Docs](#reference-architecture)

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

<p align="center">
  <img src="docs/images/architecture_roadmap.png" alt="System Architecture & Engineering Stack" width="100%" />
</p>


For full details on the `100 ms` loop timing, anonymous authentication flow, and RTDB schema, see [docs/ARCHITECTURE.md](#reference-architecture).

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
> Flex sensor baseline values shift with resistor tolerances and glove fit. See [docs/HARDWARE_AND_CALIBRATION.md](#reference-hardware-and-calibration) for the step-by-step Serial Monitor calibration workflow.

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


<a id="reference-architecture"></a>
<details>
<summary>Engineering reference — Architecture</summary>

# System Architecture & Data Flow

This document details the end-to-end software architecture of the **Sign Language to Text Converter Smart Hand Glove**, spanning the ESP32 firmware ([`Firmware/Glove.ino`](Firmware/Glove.ino)), Firebase Realtime Database, and the live web monitor ([`index.html`](index.html)).

---

## End-to-End Pipeline


- 4x Flex Sensors (GPIO 34, 35, 33, 32) → 10-Sample Moving Average → Change Detection (1000 ms Cooldown)
- MPU6050 IMU (I2C) → Accelerometer Read (m/s^2) → Change Detection (1000 ms Cooldown)
- Change Detection (1000 ms Cooldown) → Gesture Interpreter → Firebase ESP Client (Anonymous Auth)
- 10-Sample Moving Average → Firebase ESP Client (Anonymous Auth)
- Accelerometer Read (m/s^2) → Firebase ESP Client (Anonymous Auth)
- Firebase ESP Client (Anonymous Auth) → /sensor/* (flex1..4, acceleration_x..z)
- Firebase ESP Client (Anonymous Auth) → /gesture/* (text, latest_char)
- /sensor/* (flex1..4, acceleration_x..z) → Sensor Bars & Readouts
- /gesture/* (text, latest_char) → Recognized Text & Flash Card
- Firebase Realtime Database → .info/connected Listener
- Clear Text Button → "set ''"  /gesture/* (text, latest_char)



---

## Firmware Execution Lifecycle

[`Firmware/Glove.ino`](Firmware/Glove.ino) runs a non-blocking `millis()`-timed main loop at `sampleInterval = 100` ms (`10 Hz`):

1. **Initialization (`setup`)**:
   - Opens serial debug output at `115200` baud.
   - Initializes the `Adafruit_MPU6050` sensor over `Wire` (I2C) and sets the accelerometer range (`±8G`), gyroscope range (`±500°/s`), and DLPF bandwidth (`5 Hz`).
   - Connects to Wi-Fi (`WiFi.begin(...)`) with auto-reconnect enabled (`Firebase.reconnectWiFi(true)`).
   - Performs anonymous authentication via `Firebase.signUp(&config, &auth, "", "")` with `tokenStatusCallback`, then starts `Firebase.begin(&config, &auth)`.

2. **Sensor Acquisition (`loop`)**:
   - `readFlexSensors()` stores the previous readings in `lastFlexValues[4]`, averages 10 consecutive `analogRead()` samples (`1 ms` apart) per channel into `flexValues[4]`, and prints raw ADC and constrained bend percentages (`0–100%`) to Serial.
   - `readAccelerometer()` stores `lastAccelX/Y/Z` and reads `a.acceleration.x/y/z` (in `m/s²`) from `mpu.getEvent(&a, &g, &temp)`.

3. **Gesture Detection & Debounce (`detectGesture`)**:
   - Flags `flexChanged = true` if any channel satisfies `abs(flexValues[i] - lastFlexValues[i]) > FLEX_THRESHOLD` (`40` ADC counts).
   - Flags `accelChanged = true` if any axis changes by more than `ACCEL_THRESHOLD` (`2.0 m/s²`).
   - When `(flexChanged || accelChanged)` and `millis() - lastGestureTime > gestureTimeout` (`1000 ms`), sets `newGestureDetected = true` and `gestureProcessed = false`.

4. **Gesture Interpretation (`interpretGesture`)**:
   - Evaluates `isFingerBent(i)` against the 50% midpoint of each finger's calibrated range.
   - Evaluates orientation flags from acceleration (`palmDown`, `palmUp`, `palmForward`).
   - Matches finger patterns first, then motion-based editing commands (Space, Backspace, Clear), appending matched words/characters to `recognizedText` and `currentCharacter`.

5. **Cloud Synchronization (`updateFirebase`)**:
   - Runs when `Firebase.ready() && signupOK` and either `> 2000 ms` has elapsed since the last upload or `currentCharacter != ""` (immediate push on new gesture).

---

## Firebase Realtime Database Schema

The firmware writes to and the web dashboard subscribes to the following JSON tree:

```json
{
  "sensor": {
    "flex1": 2175,
    "flex2": 1808,
    "flex3": 1961,
    "flex4": 2077,
    "acceleration_x": -4.13479,
    "acceleration_y": -0.01437,
    "acceleration_z": 7.69257
  },
  "gesture": {
    "text": "Hello Yes ",
    "latest_char": "Yes "
  }
}
```

| Path | Type | Producer | Consumer | Update Trigger |
| :--- | :--- | :--- | :--- | :--- |
| `sensor/flex1` – `sensor/flex4` | `int` | ESP32 | Web Dashboard | Every 2 s or on new gesture |
| `sensor/acceleration_x` / `y` / `z` | `float` | ESP32 | Web Dashboard | Every 2 s or on new gesture |
| `gesture/text` | `string` | ESP32 / Web (`Clear Text`) | Web Dashboard | When `recognizedText != ""` (or cleared to `""` by user) |
| `gesture/latest_char` | `string` | ESP32 | Web Dashboard | Immediately when a new gesture is detected, then cleared locally |

---

## Web Dashboard Behavior (`index.html`)

- **SDK**: Firebase JS SDK `9.22.2` (`firebase-app-compat.min.js` and `firebase-database-compat.min.js`).
- **Connection Indicator**: Subscribes to `.info/connected` to toggle between `"Connected to Firebase"` and `"Disconnected from Firebase"`.
- **Progress Bar Normalization**:
  - Flex sensors normalize raw 12-bit ADC values across `[0, 4095]` into `0–100%` bar widths.
  - Acceleration values normalize across `[-10, +10] m/s²` into `0–100%` bar widths and display `toFixed(2)` numerical readouts.
- **Latest Character Visual Feedback**: Whenever `gesture/latest_char` changes from `previousChar`, the UI updates `#latest-char` and applies `.char-flash` for `500 ms`.
- **Remote Clear Action**: Clicking **Clear Text** prompts for confirmation and executes `database.ref('gesture/text').set("")`.


</details>


<a id="reference-hardware-and-calibration"></a>
<details>
<summary>Engineering reference — Hardware And Calibration</summary>

# Hardware Wiring & Sensor Calibration

This guide documents the physical hardware mapping, MPU6050 configuration, and calibration parameters defined in [`Firmware/Glove.ino`](Firmware/Glove.ino).

---

## Bill of Materials

| Component | Qty | Role in System |
| :--- | :---: | :--- |
| **ESP32 Dev Board** | 1 | Dual-core MCU with 12-bit SAR ADC and integrated Wi-Fi |
| **Flex Sensors** | 4 | Variable resistors mounted on Index, Middle, Ring, and Little fingers |
| **MPU6050 6-Axis IMU** | 1 | 3-axis accelerometer + 3-axis gyroscope over I2C for hand orientation & motion |
| **Breadboard & Jumper Wires** | — | Sensor signal routing and voltage-divider prototyping on the glove |
| **Wearable Glove** | 1 | Mechanical mount for the 4 flex sensors, breadboard, and ESP32 |

---

## ESP32 Pinout & Sensor Mapping

### Flex Sensors (12-bit ADC1 Inputs)

All four flex channels are assigned to **ADC1** GPIOs (`34, 35, 33, 32`), which remain available while Wi-Fi is active (unlike ADC2 on the ESP32).

| Array Index | Firmware Variable | Finger | ESP32 GPIO | ADC Channel |
| :---: | :--- | :--- | :---: | :--- |
| `0` | `flexPins[0]` / `flex1` | Index | `GPIO 34` | ADC1_CH6 (Input-only) |
| `1` | `flexPins[1]` / `flex2` | Middle | `GPIO 35` | ADC1_CH7 (Input-only) |
| `2` | `flexPins[2]` / `flex3` | Ring | `GPIO 33` | ADC1_CH5 |
| `3` | `flexPins[3]` / `flex4` | Little | `GPIO 32` | ADC1_CH4 |

### MPU6050 IMU (I2C)

The firmware calls `mpu.begin()` using the default ESP32 `Wire` I2C bus:

| MPU6050 Pin | ESP32 Default I2C Pin | Notes |
| :--- | :--- | :--- |
| `VCC` | `3V3` / `VIN` | Power supply matching module regulator |
| `GND` | `GND` | Common ground reference |
| `SDA` | `GPIO 21` (default `Wire` SDA) | I2C data line |
| `SCL` | `GPIO 22` (default `Wire` SCL) | I2C clock line |

### MPU6050 Register Configuration

Configured in `setup()` via the `Adafruit_MPU6050` library:

| Setting | Firmware Enum | Effective Value |
| :--- | :--- | :--- |
| Accelerometer Range | `MPU6050_RANGE_8_G` | `±8 g` |
| Gyroscope Range | `MPU6050_RANGE_500_DEG` | `±500 °/s` |
| Filter Bandwidth | `MPU6050_BAND_5_HZ` | `5 Hz` DLPF |

---

## Flex Sensor Calibration & Filtering

### Moving Average Filter

Each `readFlexSensors()` call averages `10` consecutive ADC reads separated by `1 ms` per channel (`~40 ms` total across 4 sensors) to suppress ADC noise before gesture evaluation.

### Hardcoded Calibration Table

From `FLEX_MIN`, `FLEX_MAX`, and `FLEX_RANGE` in [`Firmware/Glove.ino`](Firmware/Glove.ino):

| Sensor | Unbent (`FLEX_MIN`) | Bent (`FLEX_MAX`) | Span (`FLEX_RANGE`) | Bent Decision Threshold (`MIN + 0.5 * RANGE`) |
| :--- | :---: | :---: | :---: | :---: |
| Flex 1 (Index) | `2080` | `2180` | `100` | `> 2130` |
| Flex 2 (Middle) | `1920` | `1980` | `60` | `> 1950` |
| Flex 3 (Ring) | `2220` | `2280` | `60` | `> 2250` |
| Flex 4 (Little) | `2150` | `2220` | `70` | `> 2185` |

### Recalibrating for a New Glove or Divider Resistor

Because flex sensor baseline resistance varies by sensor batch and voltage-divider resistor value:

1. Flash [`Firmware/Glove.ino`](Firmware/Glove.ino) and open the Arduino Serial Monitor at **`115200` baud**.
2. Hold your hand flat (all fingers straight) and record the printed `Sensor 1`–`Sensor 4` ADC values as `FLEX_MIN[4]`.
3. Bend each finger fully and record the peak ADC readings as `FLEX_MAX[4]`.
4. Update `FLEX_MIN`, `FLEX_MAX`, and `FLEX_RANGE` (`FLEX_MAX[i] - FLEX_MIN[i]`) at the top of `Firmware/Glove.ino`.
5. Tune `FLEX_THRESHOLD` (currently `40` ADC counts) and `ACCEL_THRESHOLD` (currently `2.0 m/s²`) if gestures trigger prematurely or fail to register.

---

## IMU Orientation & Motion Thresholds

In `interpretGesture()`, the firmware derives orientation flags from linear acceleration (`m/s²`):

| Condition Variable | Formula | Purpose |
| :--- | :--- | :--- |
| `palmDown` | `accelZ < -5.0` | Combined with `abs(accelX) > 5.0` for **Backspace** |
| `palmUp` | `accelZ > 5.0` | Computed orientation state |
| `palmForward` | `abs(accelY) > 7.0` | Combined with `abs(accelY) > 6.0` for **Space** |
| Shake Gesture | `abs(accelX) > 8.0 && abs(accelY) > 8.0` | Clears `recognizedText` |


</details>
