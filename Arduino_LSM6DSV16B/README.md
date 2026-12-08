# LSM6DSV16B

Arduino library for the STMicroelectronics **LSM6DSV16B** 6-axis IMU
(3-axis accelerometer + 3-axis gyroscope), with the embedded hardware
functions and the low-power sensor-fusion block.

The library is a thin, Arduino-friendly wrapper around the official ST
platform-independent driver (PID) `lsm6dsv16b_reg.c` / `lsm6dsv16b_reg.h`,
which is bundled in `src/`.

---

## ⚠ LSM6DSV16B is **not** the LSM6DSV16BX

These two parts are sold under similar names but they are **different
devices** with different register maps:

| | LSM6DSV16B | LSM6DSV16BX |
|---|---|---|
| WHO_AM_I (0Fh) | **0x71** | 0x70 |
| MLC (machine learning core) | **no** | yes |
| AH-QVAR electrostatic sensing | **no** | yes |
| Register map | DS14172 | different datasheet |

The MLC and the QVAR channel simply **do not exist** in the LSM6DSV16B:
the word "MLC" appears zero times and "QVAR" zero times in the ST PID driver
header and in DS14172 Rev 2. If you copy an example that uses
`lsm6dsv16bx_...` or reads the AH-QVAR registers, it will not work here.

This library targets the **LSM6DSV16B only**.

---

## Installation

### Arduino IDE 2.x / 1.8.x

* **Sketch → Include Library → Manage Libraries…**, search for
  `LSM6DSV16B` and install it; or
* unzip the library into the `libraries` folder of your sketchbook
  (`~/Documents/Arduino/libraries` on Windows). The folder name **must**
  stay `LSM6DSV16B`, because the Arduino IDE matches it against the
  `name=` field of `library.properties`.

The library then shows up under **File → Examples → LSM6DSV16B → …**.

---

## Wiring (I2C mode)

| LSM6DSV16B | board |
|---|---|
| VDD | 3V3 |
| GND | GND |
| SDA | SDA |
| SCL | SCL |
| SA0 | GND → **0x6A**, VCC → **0x6B** |

The 7-bit I2C address of the part is `110101xb`:

| SA0 | 7-bit address | ST PID constant (8-bit) |
|---|---|---|
| GND | **0x6A** | `LSM6DSV16B_I2C_ADD_L` = 0xD5 |
| VCC | **0x6B** | `LSM6DSV16B_I2C_ADD_H` = 0xD7 |

**This library uses the 7-bit address**, exactly like the Arduino `Wire`
library expects. (Some other vendor libraries for this sensor use the 8-bit
form 0xD5/0xD7 – do not mix them up.)

---

## Quick start

```cpp
#include <Wire.h>
#include <LSM6DSV16B.h>

LSM6DSV16B imu;

void setup()
{
  Serial.begin(115200);
  Wire.begin();                       // the library does not call Wire.begin()

  if (imu.begin(LSM6DSV16B::I2C_ADDRESS_HIGH) != LSM6DSV16B_OK) {
    Serial.println(F("LSM6DSV16B not found"));
    while (1) { }
  }

  imu.setAccelODR(104.0f);            // rounded up to 120 Hz
  imu.setGyroODR(104.0f);
  imu.enableAccelerometer();
  imu.enableGyroscope();
}

void loop()
{
  float ax, ay, az, gx, gy, gz;
  imu.readMotion(&ax, &ay, &az, &gx, &gy, &gz);
  Serial.print(ax); Serial.print(' ');
  Serial.print(ay); Serial.print(' ');
  Serial.print(az); Serial.print(' ');
  Serial.print(gx); Serial.print(' ');
  Serial.print(gy); Serial.print(' ');
  Serial.println(gz);
  delay(100);
}
```

---

## Examples

| Example | What it does |
|---|---|
| `LSM6DSV16B_I2C_DataLog` | probes 0x6A/0x6B, identifies the chip, prints acceleration (mg), angular rate (dps) and temperature (°C) as a table |
| `LSM6DSV16B_I2C_SelfTest` | runs the accelerometer and gyroscope self tests and prints the measured change against the datasheet window |
| `LSM6DSV16B_I2C_Features` | enables the pedometer, tilt, tap, free-fall, wake-up, 6D and significant-motion detectors, shows the FIFO status and the SFLP output |

---

## API overview

### Setup

| Function | Description |
|---|---|
| `begin(address = 0)` | verify WHO_AM_I (0x71), enable BDU + IF_INC, read the current sensitivities. `address` = 0 keeps the current one |
| `reset()` | software reset (CTRL3 SW_RESET) and re-read the configuration |
| `readDeviceId(&id)` | raw WHO_AM_I |
| `isReady()` | true after a successful `begin()` |
| `getAddress()` | the 7-bit address in use |

### Measurement

| Function | Unit |
|---|---|
| `readAcceleration(&x,&y,&z)` | mg |
| `readGyroscope(&x,&y,&z)` | dps |
| `readMotion(ax,ay,az,gx,gy,gz)` | mg and dps |
| `readTemperature(&t)` | °C (`25 + raw/256`, DS14172 Table 5) |
| `getTimestamp(&ts)` | 32-bit device timestamp |
| `getDataReadyStatus(&xl,&gy)` | new-sample flags |
| `getEventStatus(&events)` | all hardware event flags at once |

### Configuration

| Function | Notes |
|---|---|
| `enableAccelerometer()` / `disableAccelerometer()` | ODR on/off |
| `enableGyroscope()` / `disableGyroscope()` | ODR on/off |
| `setAccelODR(odr, mode)` | rounds **up** to the next supported rate (104 Hz → 120 Hz); the ODR is clamped to what the mode supports |
| `setGyroODR(odr, mode)` | same rule |
| `getAccelODR(&hz)` / `getGyroODR(&hz)` | the effective rate |
| `setAccelFS(LSM6DSV16B_ACCEL_FS_2G …)` | ±2/4/8/16 g, the sensitivity follows automatically |
| `setGyroFS(LSM6DSV16B_GYRO_FS_125DPS …)` | ±125 … ±4000 dps |
| `getAccelSensitivity(&s)` | mg/LSB |
| `getGyroSensitivity(&s)` | mdps/LSB |

### Embedded functions

`enablePedometer(pin)`, `getStepCount(&steps)`, `resetStepCount()`,
`enableTiltDetection(pin)`, `enableSingleTapDetection(pin)`,
`enableDoubleTapDetection(pin)`, `enableFreeFallDetection(pin)`,
`enableWakeUpDetection(pin)`, `enable6DOrientation(pin)`,
`enableSignificantMotion(pin)`.

`pin` is `LSM6DSV16B_INT1_PIN` or `LSM6DSV16B_INT2_PIN`.

### Sensor fusion (SFLP)

`enableSensorFusion()`, `enableRotationVector()`,
`setSflpDataRate(LSM6DSV16B_SFLP_RATE_60HZ)`,
`setSflpFifoBatching(gameRotation, gravity, gbias)`,
`setGyroscopeBiasOffset(x,y,z)`, `getFifoStatus(...)`, `readFifoTag(&tag,&data)`.

The fusion results (rotation vector, gravity vector, gyroscope bias) are
delivered **through the FIFO**, tagged with 0x13 / 0x17 / 0x16 – that is how
the part works, there is no dedicated output register for them.

### Self test

`testAccelerometer(&changeMg)` and `testGyroscope(&changeDps)` return
`LSM6DSV16B_OK` when the measured change is inside the datasheet window:

| Test | Condition | Acceptance window |
|---|---|---|
| accelerometer | FS = ±2 g | 20 mg … 1700 mg |
| gyroscope | FS = ±2000 dps | 150 dps … 700 dps |

Both functions restore the previous measurement configuration when they are
done. Keep the board flat and untouched while the test runs.

### Low level

`readRegister(reg, data, len)` / `writeRegister(reg, data)` work on the
**main** memory bank; `readEmbeddedRegister()` / `writeEmbeddedRegister()`
work on the **embedded-function** bank (04h/05h = EMB_FUNC_EN_A/B,
62h/63h = step counter, 64h = EMB_FUNC_SRC, 66h/67h = EMB_FUNC_INIT_A/B,
6Eh…73h = SFLP game gyroscope bias). The bank is switched and restored
automatically.

`getContext()` returns the underlying `stmdev_ctx_t` for advanced use.

---

## Reference data used by the library

All values are taken from **DS14172 Rev 2**.

### Output data rates

| Accelerometer (CTRL1) | | Gyroscope (CTRL2) | |
|---|---|---|---|
| 0000 | power-down | 0000 | power-down |
| 0001 | 1.875 Hz (low power only) | 0010 | 7.5 Hz |
| 0010 | 7.5 Hz | 0011 | 15 Hz |
| 0011 | 15 Hz | 0100 | 30 Hz |
| 0100 | 30 Hz | 0101 | 60 Hz |
| 0101 | 60 Hz | 0110 | 120 Hz |
| 0110 | 120 Hz | 0111 | 240 Hz |
| 0111 | 240 Hz | 1000 | 480 Hz |
| 1000 | 480 Hz | 1001 | 960 Hz |
| 1001 | 960 Hz | 1010 | 1.92 kHz |
| 1010 | 1.92 kHz | 1011 | 3.84 kHz |
| 1011 | 3.84 kHz | 1100 | 7.68 kHz |
| 1100 | 7.68 kHz | | |

Low-power modes only support up to 240 Hz; 480 Hz and above need
high-performance mode.

### Sensitivity

| Accelerometer | mg/LSB | Gyroscope | mdps/LSB |
|---|---|---|---|
| ±2 g | 0.061 | ±125 dps | 4.375 |
| ±4 g | 0.122 | ±250 dps | 8.75 |
| ±8 g | 0.244 | ±500 dps | 17.5 |
| ±16 g | 0.488 | ±1000 dps | 35 |
| | | ±2000 dps | 70 |
| | | ±4000 dps | 140 |

---

## Verification

The library and all three examples were compiled and linked with
`arm-none-eabi-gcc/g++` (warnings enabled, `-Wall -Wextra`) against a
minimal Arduino API stub, which proves that the sources are valid C++ and
that every symbol resolves. The behavioural check still has to be done on
real hardware.

---

## License

BSD 3-Clause. The bundled ST driver files (`src/lsm6dsv16b_reg.c` and
`src/lsm6dsv16b_reg.h`) are Copyright (c) STMicroelectronics and are
distributed under the same license – see `LICENSE`.
