# System Architecture & Data Flow

This document details the end-to-end software architecture of the **Sign Language to Text Converter Smart Hand Glove**, spanning the ESP32 firmware ([`Firmware/Glove.ino`](../Firmware/Glove.ino)), Firebase Realtime Database, and the live web monitor ([`index.html`](../index.html)).

---

## End-to-End Pipeline

```mermaid
flowchart LR
    subgraph Glove["Wearable Glove Hardware"]
        F["4x Flex Sensors (GPIO 34, 35, 33, 32)"]
        M["MPU6050 IMU (I2C)"]
    end

    subgraph ESP32["ESP32 Firmware (100 ms Loop)"]
        ADC["10-Sample Moving Average"]
        IMU["Accelerometer Read (m/s^2)"]
        DET["Change Detection (1000 ms Cooldown)"]
        MAP["Gesture Interpreter"]
        FB["Firebase ESP Client (Anonymous Auth)"]
    end

    subgraph Cloud["Firebase Realtime Database"]
        S["/sensor/* (flex1..4, acceleration_x..z)"]
        G["/gesture/* (text, latest_char)"]
    end

    subgraph Web["Live Web Dashboard (index.html)"]
        CON[".info/connected Listener"]
        BARS["Sensor Bars & Readouts"]
        TXT["Recognized Text & Flash Card"]
        CLR["Clear Text Button"]
    end

    F --> ADC --> DET
    M --> IMU --> DET
    DET --> MAP --> FB
    ADC --> FB
    IMU --> FB
    FB --> S
    FB --> G
    S --> BARS
    G --> TXT
    Cloud --> CON
    CLR -->|"set ''"| G
```

---

## Firmware Execution Lifecycle

[`Firmware/Glove.ino`](../Firmware/Glove.ino) runs a non-blocking `millis()`-timed main loop at `sampleInterval = 100` ms (`10 Hz`):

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
