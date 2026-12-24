# Hardware Wiring & Sensor Calibration

This guide documents the physical hardware mapping, MPU6050 configuration, and calibration parameters defined in [`Firmware/Glove.ino`](../Firmware/Glove.ino).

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

From `FLEX_MIN`, `FLEX_MAX`, and `FLEX_RANGE` in [`Firmware/Glove.ino`](../Firmware/Glove.ino):

| Sensor | Unbent (`FLEX_MIN`) | Bent (`FLEX_MAX`) | Span (`FLEX_RANGE`) | Bent Decision Threshold (`MIN + 0.5 * RANGE`) |
| :--- | :---: | :---: | :---: | :---: |
| Flex 1 (Index) | `2080` | `2180` | `100` | `> 2130` |
| Flex 2 (Middle) | `1920` | `1980` | `60` | `> 1950` |
| Flex 3 (Ring) | `2220` | `2280` | `60` | `> 2250` |
| Flex 4 (Little) | `2150` | `2220` | `70` | `> 2185` |

### Recalibrating for a New Glove or Divider Resistor

Because flex sensor baseline resistance varies by sensor batch and voltage-divider resistor value:

1. Flash [`Firmware/Glove.ino`](../Firmware/Glove.ino) and open the Arduino Serial Monitor at **`115200` baud**.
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
