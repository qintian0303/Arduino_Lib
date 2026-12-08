/**
 ******************************************************************************
 * @file    LSM6DSV16B.h
 * @author  LSM6DSV16B evaluation project (Let's design! #5)
 * @version V1.0.0
 * @date    December 2026
 * @brief   Arduino library for the ST LSM6DSV16B 6-axis IMU
 *          (3-axis accelerometer + 3-axis gyroscope) with embedded
 *          functions (pedometer, tilt, tap, free-fall, wake-up, 6D) and
 *          the low-power sensor-fusion (SFLP) block.
 *
 * @note    IMPORTANT - LSM6DSV16B vs LSM6DSV16BX
 *          This library targets the **LSM6DSV16B** only.
 *          The LSM6DSV16BX is a *different* device: it additionally provides
 *          the MLC (Machine Learning Core) and the AH-QVAR electrostatic
 *          sensing channel, and its register map differs.
 *          Do not mix up the two datasheets or the two drivers.
 *
 * @note    The low-level register access is provided by the official
 *          STMicroelectronics platform-independent driver (PID)
 *          "lsm6dsv16b_reg.c / lsm6dsv16b_reg.h", which is bundled in src/.
 *
 * @note    I2C addressing
 *          This library uses the **7-bit** I2C address, as required by the
 *          Arduino Wire library:
 *            0x6A - SA0 tied to GND
 *            0x6B - SA0 tied to VCC (default)
 *          The ST PID driver constants (LSM6DSV16B_I2C_ADD_L = 0xD5 and
 *          LSM6DSV16B_I2C_ADD_H = 0xD7) are the same addresses in 8-bit
 *          (shifted) form: 0xD5 >> 1 = 0x6A, 0xD7 >> 1 = 0x6B.
 *
 * @attention
 *          Copyright (c) 2024 STMicroelectronics.
 *          The bundled ST driver files are licensed under BSD 3-Clause.
 ******************************************************************************
 */

#ifndef LSM6DSV16B_H
#define LSM6DSV16B_H

#include <Arduino.h>
#include <Wire.h>
#include "lsm6dsv16b_reg.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Return codes used by this library. */
typedef enum {
  LSM6DSV16B_OK      =  0,  /**< Function completed successfully          */
  LSM6DSV16B_ERROR   = -1,  /**< Function failed                        */
  LSM6DSV16B_TIMEOUT = -2,  /**< I2C transaction failed / timed out       */
} LSM6DSV16B_Status_t;

/** Accelerometer operating mode (CTRL1, OP_MODE_XL[2:0]). */
typedef enum {
  LSM6DSV16B_XL_HIGH_PERFORMANCE = 0x0,  /**< High performance mode (default)  */
  LSM6DSV16B_XL_HIGH_PERFORMANCE_TDM = 0x2, /**< High performance + TDM channel */
  LSM6DSV16B_XL_LOW_POWER_1       = 0x4,  /**< Low power mode 1 (2 mean)      */
  LSM6DSV16B_XL_LOW_POWER_2       = 0x5,  /**< Low power mode 2 (4 mean)      */
  LSM6DSV16B_XL_LOW_POWER_3       = 0x6,  /**< Low power mode 3 (8 mean)      */
} LSM6DSV16B_AccelMode_t;

/** Gyroscope operating mode (CTRL2, OP_MODE_G[2:0]). */
typedef enum {
  LSM6DSV16B_GY_HIGH_PERFORMANCE = 0x0,  /**< High performance mode (default)  */
  LSM6DSV16B_GY_SLEEP             = 0x4,  /**< Sleep mode (2 Hz)              */
  LSM6DSV16B_GY_LOW_POWER         = 0x5,  /**< Low power mode                 */
} LSM6DSV16B_GyroMode_t;

/** Accelerometer full scale (CTRL8, FS_XL[1:0]). */
typedef enum {
  LSM6DSV16B_ACCEL_FS_2G  = 0x0,  /**< +/- 2 g  , 0.061 mg/LSB  */
  LSM6DSV16B_ACCEL_FS_4G  = 0x1,  /**< +/- 4 g  , 0.122 mg/LSB  */
  LSM6DSV16B_ACCEL_FS_8G  = 0x2,  /**< +/- 8 g  , 0.244 mg/LSB  */
  LSM6DSV16B_ACCEL_FS_16G = 0x3,  /**< +/- 16 g , 0.488 mg/LSB  */
} LSM6DSV16B_AccelFS_t;

/** Gyroscope full scale (CTRL6, FS_G[3:0]). */
typedef enum {
  LSM6DSV16B_GYRO_FS_125DPS  = 0x0,  /**< +/- 125 dps  , 4.375 mdps/LSB  */
  LSM6DSV16B_GYRO_FS_250DPS  = 0x1,  /**< +/- 250 dps  , 8.75  mdps/LSB  */
  LSM6DSV16B_GYRO_FS_500DPS  = 0x2,  /**< +/- 500 dps  , 17.5  mdps/LSB  */
  LSM6DSV16B_GYRO_FS_1000DPS = 0x3,  /**< +/- 1000 dps , 35    mdps/LSB  */
  LSM6DSV16B_GYRO_FS_2000DPS = 0x4,  /**< +/- 2000 dps , 70    mdps/LSB  */
  LSM6DSV16B_GYRO_FS_4000DPS = 0xc,  /**< +/- 4000 dps , 140   mdps/LSB  */
} LSM6DSV16B_GyroFS_t;

/** Interrupt pin selection. */
typedef enum {
  LSM6DSV16B_INT1_PIN = 0,
  LSM6DSV16B_INT2_PIN = 1,
} LSM6DSV16B_IntPin_t;

/** Interrupt sources that can be routed to the INT1 / INT2 pins. */
typedef enum {
  LSM6DSV16B_INT_SRC_DRDY_XL = 0,
  LSM6DSV16B_INT_SRC_DRDY_GY,
  LSM6DSV16B_INT_SRC_SIX_D,
  LSM6DSV16B_INT_SRC_DOUBLE_TAP,
  LSM6DSV16B_INT_SRC_FREE_FALL,
  LSM6DSV16B_INT_SRC_WAKE_UP,
  LSM6DSV16B_INT_SRC_SINGLE_TAP,
  LSM6DSV16B_INT_SRC_SLEEP_CHANGE,
  LSM6DSV16B_INT_SRC_SLEEP_STATUS,
  LSM6DSV16B_INT_SRC_STEP_DETECTOR,
  LSM6DSV16B_INT_SRC_STEP_COUNT_OVERFLOW,
  LSM6DSV16B_INT_SRC_TILT,
  LSM6DSV16B_INT_SRC_SIG_MOT,
} LSM6DSV16B_IntSource_t;

/** SFLP (sensor fusion) output data rate. */
typedef enum {
  LSM6DSV16B_SFLP_RATE_15HZ  = 0x0,
  LSM6DSV16B_SFLP_RATE_30HZ  = 0x1,
  LSM6DSV16B_SFLP_RATE_60HZ  = 0x2,
  LSM6DSV16B_SFLP_RATE_120HZ = 0x3,
  LSM6DSV16B_SFLP_RATE_240HZ = 0x4,
  LSM6DSV16B_SFLP_RATE_480HZ = 0x5,
} LSM6DSV16B_SflpRate_t;

/** Event flags reported by getEventStatus(). */
typedef struct {
  bool freeFall;         /**< Free-fall event detected                   */
  bool wakeUp;           /**< Wake-up event detected                     */
  bool tap;              /**< Single tap detected                        */
  bool doubleTap;        /**< Double tap detected                        */
  bool step;             /**< Step detected                              */
  bool tilt;             /**< Tilt detected                              */
  bool sixD;             /**< 6D orientation change detected              */
  bool sleepChange;      /**< Sleep status change                        */
  bool significantMotion; /**< Significant motion detected                */
  bool accelReady;       /**< New accelerometer sample available          */
  bool gyroReady;        /**< New gyroscope sample available             */
} LSM6DSV16B_Events_t;

/**
 * @brief Driver class for the ST LSM6DSV16B 6-axis IMU.
 *
 * Typical use:
 * @code
 *   #include <LSM6DSV16B.h>
 *
 *   LSM6DSV16B imu;
 *
 *   void setup() {
 *     Wire.begin();
 *     // SA0 pulled up on the board -> 0x6B
 *     if (imu.begin(LSM6DSV16B_I2C_ADDRESS_HIGH) != LSM6DSV16B_OK) {
 *       Serial.println("LSM6DSV16B not found");
 *       while (1);
 *     }
 *     imu.setAccelODR(104.0f);       // rounded up to 120 Hz
 *     imu.setGyroODR(104.0f);
 *     imu.enableAccelerometer();
 *     imu.enableGyroscope();
 *   }
 *
 *   void loop() {
 *     float ax, ay, az, gx, gy, gz;
 *     imu.readMotion(&ax, &ay, &az, &gx, &gy, &gz);
 *     Serial.print(ax); Serial.print(' ');
 *     // ...
 *   }
 * @endcode
 */
class LSM6DSV16B {
  public:
    /** 7-bit I2C address, SA0 tied to GND. */
    static const uint8_t I2C_ADDRESS_LOW  = 0x6A;
    /** 7-bit I2C address, SA0 tied to VCC (default on the review board). */
    static const uint8_t I2C_ADDRESS_HIGH = 0x6B;

    /** Expected WHO_AM_I (0Fh) value. */
    static const uint8_t WHO_AM_I_VALUE = 0x71;

    /**
     * @brief Constructor.
     * @param wire    Pointer to the TwoWire instance to use (default: &Wire)
     * @param address 7-bit I2C address (default: 0x6B, SA0 high)
     */
    explicit LSM6DSV16B(TwoWire *wire = &Wire, uint8_t address = I2C_ADDRESS_HIGH);

    /**
     * @brief Initialise the device and verify its identity.
     *
     * Reads WHO_AM_I and compares it with 0x71. Also enables the register
     * auto-increment (IF_INC) and block-data-update (BDU) features, which are
     * required for a coherent multi-byte read of the output registers.
     *
     * @param address Optional 7-bit address to switch to (0 = keep current)
     * @return LSM6DSV16B_OK on success
     */
    LSM6DSV16B_Status_t begin(uint8_t address = 0);

    /** @brief Reset the device to its power-on state and re-read its settings. */
    LSM6DSV16B_Status_t reset();

    /** @brief Read the WHO_AM_I register. */
    LSM6DSV16B_Status_t readDeviceId(uint8_t *id);

    /** @brief True if the last begin() succeeded and the ID matched. */
    bool isReady() const { return _ready; }

    /** @brief The 7-bit I2C address currently in use. */
    uint8_t getAddress() const { return _address; }

    /** @brief Read the accelerometer output (mg) and gyroscope output (dps). */
    LSM6DSV16B_Status_t readAcceleration(float *x, float *y, float *z);
    LSM6DSV16B_Status_t readGyroscope(float *x, float *y, float *z);

    /** @brief Read both sensors in one call. */
    LSM6DSV16B_Status_t readMotion(float *ax, float *ay, float *az,
                                    float *gx, float *gy, float *gz);

    /** @brief Read the internal temperature sensor (degrees Celsius). */
    LSM6DSV16B_Status_t readTemperature(float *temperature);

    /** @brief Enable / disable the accelerometer. */
    LSM6DSV16B_Status_t enableAccelerometer();
    LSM6DSV16B_Status_t disableAccelerometer();

    /** @brief Enable / disable the gyroscope. */
    LSM6DSV16B_Status_t enableGyroscope();
    LSM6DSV16B_Status_t disableGyroscope();

    /**
     * @brief Set the accelerometer output data rate.
     * @param odr  Requested rate in Hz. The lowest supported rate that is
     *             greater than or equal to the request is selected, so
     *             104 Hz becomes 120 Hz. Pass 0 to power the sensor down.
     * @param mode Accelerometer operating mode. The ODR is clamped to the
     *             range that the selected mode supports.
     */
    LSM6DSV16B_Status_t setAccelODR(float odr,
                                     LSM6DSV16B_AccelMode_t mode = LSM6DSV16B_XL_HIGH_PERFORMANCE);

    /** @brief Set the gyroscope output data rate (Hz). Same rounding rule. */
    LSM6DSV16B_Status_t setGyroODR(float odr,
                                    LSM6DSV16B_GyroMode_t mode = LSM6DSV16B_GY_HIGH_PERFORMANCE);

    /** @brief Get the currently configured accelerometer ODR (Hz). */
    LSM6DSV16B_Status_t getAccelODR(float *odr);

    /** @brief Get the currently configured gyroscope ODR (Hz). */
    LSM6DSV16B_Status_t getGyroODR(float *odr);

    /** @brief Set the accelerometer full scale range. */
    LSM6DSV16B_Status_t setAccelFS(LSM6DSV16B_AccelFS_t fs);

    /** @brief Set the gyroscope full scale range. */
    LSM6DSV16B_Status_t setGyroFS(LSM6DSV16B_GyroFS_t fs);

    /** @brief Get the accelerometer sensitivity (mg/LSB). */
    LSM6DSV16B_Status_t getAccelSensitivity(float *sensitivity);

    /** @brief Get the gyroscope sensitivity (mdps/LSB). */
    LSM6DSV16B_Status_t getGyroSensitivity(float *sensitivity);

    /** @brief Check the data-ready status of each sensor. */
    LSM6DSV16B_Status_t getDataReadyStatus(bool *accelReady, bool *gyroReady);

    /** @brief Collect the status of the hardware event detectors. */
    LSM6DSV16B_Status_t getEventStatus(LSM6DSV16B_Events_t *events);

    /** @brief Read the 32-bit timestamp counter. */
    LSM6DSV16B_Status_t getTimestamp(uint32_t *timestamp);

    /* ---- Embedded functions ---- */

    /** @brief Enable the pedometer and route step detection to an interrupt pin. */
    LSM6DSV16B_Status_t enablePedometer(LSM6DSV16B_IntPin_t pin);

    /** @brief Read the step counter. */
    LSM6DSV16B_Status_t getStepCount(uint16_t *steps);

    /** @brief Reset the step counter to zero. */
    LSM6DSV16B_Status_t resetStepCount();

    /** @brief Enable tilt detection on the given interrupt pin. */
    LSM6DSV16B_Status_t enableTiltDetection(LSM6DSV16B_IntPin_t pin);

    /** @brief Enable single-tap detection on the given interrupt pin. */
    LSM6DSV16B_Status_t enableSingleTapDetection(LSM6DSV16B_IntPin_t pin);

    /** @brief Enable double-tap detection on the given interrupt pin. */
    LSM6DSV16B_Status_t enableDoubleTapDetection(LSM6DSV16B_IntPin_t pin);

    /** @brief Enable free-fall detection on the given interrupt pin. */
    LSM6DSV16B_Status_t enableFreeFallDetection(LSM6DSV16B_IntPin_t pin);

    /** @brief Enable wake-up detection on the given interrupt pin. */
    LSM6DSV16B_Status_t enableWakeUpDetection(LSM6DSV16B_IntPin_t pin);

    /** @brief Enable 6D orientation detection on the given interrupt pin. */
    LSM6DSV16B_Status_t enable6DOrientation(LSM6DSV16B_IntPin_t pin);

    /** @brief Enable significant-motion detection on the given interrupt pin. */
    LSM6DSV16B_Status_t enableSignificantMotion(LSM6DSV16B_IntPin_t pin);

    /* ---- Sensor fusion (SFLP) ---- */

    /** @brief Enable the low-power sensor-fusion algorithm (game rotation vector). */
    LSM6DSV16B_Status_t enableSensorFusion();

    /** @brief Enable the SFLP game-rotation-vector output. */
    LSM6DSV16B_Status_t enableRotationVector();

    /** @brief Set the SFLP output data rate. */
    LSM6DSV16B_Status_t setSflpDataRate(LSM6DSV16B_SflpRate_t rate);

    /**
     * @brief Select which SFLP outputs are batched into the FIFO.
     *
     * The LSM6DSV16B delivers the fusion results (rotation vector, gravity
     * vector, gyroscope bias) through the FIFO stream, tagged with
     * 0x13 / 0x17 / 0x16.
     */
    LSM6DSV16B_Status_t setSflpFifoBatching(bool gameRotation, bool gravity, bool gbias);

    /** @brief Set the gyroscope-bias offset used by the SFLP block (dps). */
    LSM6DSV16B_Status_t setGyroscopeBiasOffset(float x, float y, float z);

    /** @brief Read the FIFO status (level, full, overrun, watermark). */
    LSM6DSV16B_Status_t getFifoStatus(uint16_t *level, bool *full, bool *overrun,
                                      bool *watermark);

    /**
     * @brief Read one raw FIFO record: its tag plus up to 6 payload bytes.
     * @param tag  FIFO_DATA_OUT_TAG byte (see lsm6dsv16b_fifo_out_raw_t)
     * @param data Destination buffer (6 bytes)
     */
    LSM6DSV16B_Status_t readFifoTag(uint8_t *tag, uint8_t *data);

    /* ---- Self test ---- */

    /**
     * @brief Run the accelerometer self test (CTRL10, ST_XL).
     * @param change Measured self-test output change in mg.
     * @return LSM6DSV16B_OK when the change is inside the datasheet window
     *         (20 mg ... 1700 mg, DS14172 Rev 2, Table 3).
     */
    LSM6DSV16B_Status_t testAccelerometer(float *change);

    /**
     * @brief Run the gyroscope self test (CTRL10, ST_G).
     * @param change Measured self-test output change in dps.
     * @return LSM6DSV16B_OK when the change is inside the datasheet window
     *         (150 dps ... 700 dps at FS = +/-2000 dps, DS14172 Rev 2, Table 3).
     */
    LSM6DSV16B_Status_t testGyroscope(float *change);

    /* ---- Low level access ---- */

    /**
     * @brief Read a raw register of the main memory bank.
     *
     * The LSM6DSV16B has two register maps. The embedded-function map shares
     * the same address space, so the bank has to be selected explicitly -
     * use readEmbeddedRegister() for that map.
     */
    LSM6DSV16B_Status_t readRegister(uint8_t reg, uint8_t *data, uint16_t len);

    /** @brief Write a raw register of the main memory bank (single byte). */
    LSM6DSV16B_Status_t writeRegister(uint8_t reg, uint8_t data);

    /**
     * @brief Read a raw register of the embedded-function memory bank.
     *
     * The bank is switched before and restored after the access, so the
     * main map stays selected for the rest of the program.
     * Embedded map landmarks: 04h/05h = EMB_FUNC_EN_A/B, 62h/63h = step
     * counter, 64h = EMB_FUNC_SRC, 66h/67h = EMB_FUNC_INIT_A/B,
     * 6Eh..73h = SFLP game gyroscope bias.
     */
    LSM6DSV16B_Status_t readEmbeddedRegister(uint8_t reg, uint8_t *data, uint16_t len);

    /** @brief Write a raw register of the embedded-function memory bank. */
    LSM6DSV16B_Status_t writeEmbeddedRegister(uint8_t reg, uint8_t data);

    /** @brief Underlying ST driver context (for advanced use). */
    stmdev_ctx_t *getContext() { return &_ctx; }

  private:
    TwoWire *_wire;
    uint8_t _address;
    bool _ready;
    stmdev_ctx_t _ctx;

    float _accel_sensitivity;
    float _gyro_sensitivity;

    /* I2C glue expected by the ST driver */
    int32_t _io_write(void *handle, uint8_t reg, const uint8_t *buf, uint16_t len);
    int32_t _io_read(void *handle, uint8_t reg, uint8_t *buf, uint16_t len);

    /* C callbacks with the signature the ST driver expects */
    static int32_t _io_write_cb(void *handle, uint8_t reg, const uint8_t *buf, uint16_t len);
    static int32_t _io_read_cb(void *handle, uint8_t reg, uint8_t *buf, uint16_t len);
    static void _delay_cb(uint32_t ms);

    LSM6DSV16B_Status_t _updateAccelSensitivity();
    LSM6DSV16B_Status_t _updateGyroSensitivity();
    LSM6DSV16B_Status_t _routeInterrupt(LSM6DSV16B_IntPin_t pin,
                                        LSM6DSV16B_IntSource_t source,
                                        bool enable);
};

#ifdef __cplusplus
}
#endif

#endif /* LSM6DSV16B_H */
