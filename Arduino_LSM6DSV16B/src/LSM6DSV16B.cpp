/**
 ******************************************************************************
 * @file    LSM6DSV16B.cpp
 * @author  LSM6DSV16B evaluation project (Let's design! #5)
 * @version V1.0.0
 * @date    December 2026
 * @brief   Arduino library for the ST LSM6DSV16B 6-axis IMU.
 *
 * All the register-level work is delegated to the STMicroelectronics
 * platform-independent driver (lsm6dsv16b_reg.c) bundled in this folder;
 * this file only provides the Arduino / Wire glue and a friendlier API.
 *
 * Reference documents:
 *   - DS14172 Rev 2 (LSM6DSV16B datasheet)
 *   - ST PID driver lsm6dsv16b_reg.h
 ******************************************************************************
 */

#include "LSM6DSV16B.h"

/* Out-of-class definitions for the in-class initialised static constants.
   They are needed by every toolchain that does not support C++17 inline
   variables, and they also avoid a linker error when the constants are
   odr-used (for instance when their address is taken). */
const uint8_t LSM6DSV16B::I2C_ADDRESS_LOW;
const uint8_t LSM6DSV16B::I2C_ADDRESS_HIGH;
const uint8_t LSM6DSV16B::WHO_AM_I_VALUE;

/* ------------------------------------------------------------------------- */
/* Static tables                                                             */
/* ------------------------------------------------------------------------- */

/* Accelerometer ODR, index = CTRL1 ODR_XL[3:0] code (DS14172 Table 48) */
static const float kXlOdrTable[] = {
  0.0f,      /* 0x0 power-down */
  1.875f,    /* 0x1 low power mode only */
  7.5f,      /* 0x2 */
  15.0f,     /* 0x3 */
  30.0f,     /* 0x4 */
  60.0f,     /* 0x5 */
  120.0f,    /* 0x6 */
  240.0f,    /* 0x7 */
  480.0f,    /* 0x8 */
  960.0f,    /* 0x9 */
  1920.0f,   /* 0xA */
  3840.0f,   /* 0xB */
  7680.0f    /* 0xC */
};
#define XL_ODR_TABLE_SIZE (sizeof(kXlOdrTable) / sizeof(kXlOdrTable[0]))

/* Gyroscope ODR, index = CTRL2 ODR_G[3:0] code (DS14172 Table 51) */
static const float kGyOdrTable[] = {
  0.0f,      /* 0x0 power-down */
  0.0f,      /* 0x1 reserved */
  7.5f,      /* 0x2 */
  15.0f,     /* 0x3 */
  30.0f,     /* 0x4 */
  60.0f,     /* 0x5 */
  120.0f,    /* 0x6 */
  240.0f,    /* 0x7 */
  480.0f,    /* 0x8 */
  960.0f,    /* 0x9 */
  1920.0f,   /* 0xA */
  3840.0f,   /* 0xB */
  7680.0f    /* 0xC */
};
#define GY_ODR_TABLE_SIZE (sizeof(kGyOdrTable) / sizeof(kGyOdrTable[0]))

/* Accelerometer sensitivity, index = CTRL8 FS_XL[1:0] (DS14172 Table 3) */
static const float kAccelSensTable[] = {
  0.061f,    /* +/- 2  g */
  0.122f,    /* +/- 4  g */
  0.244f,    /* +/- 8  g */
  0.488f     /* +/- 16 g */
};

/* Gyroscope sensitivity, index = CTRL6 FS_G[3:0] (DS14172 Table 3) */
static const float kGyroSensTable[] = {
  4.375f,    /* 0x0 +/- 125  dps */
  8.75f,     /* 0x1 +/- 250  dps */
  17.5f,     /* 0x2 +/- 500  dps */
  35.0f,     /* 0x3 +/- 1000 dps */
  70.0f,     /* 0x4 +/- 2000 dps */
  0.0f,      /* 0x5 reserved */
  0.0f,      /* 0x6 reserved */
  0.0f,      /* 0x7 reserved */
  0.0f,      /* 0x8 reserved */
  0.0f,      /* 0x9 reserved */
  0.0f,      /* 0xA reserved */
  0.0f,      /* 0xB reserved */
  140.0f     /* 0xC +/- 4000 dps */
};
#define GY_SENS_TABLE_SIZE (sizeof(kGyroSensTable) / sizeof(kGyroSensTable[0]))

/* Temperature sensor: 256 LSB/degC, 0 LSB at 25 degC (DS14172 Table 5) */
#define TEMP_LSB_PER_DEG_C   (256.0f)
#define TEMP_ZERO_DEG_C      (25.0f)

/* Self-test acceptance windows (DS14172 Rev 2, Table 3) */
#define XL_ST_MIN_MG         (20.0f)
#define XL_ST_MAX_MG         (1700.0f)
#define GY_ST_MIN_DPS        (150.0f)
#define GY_ST_MAX_DPS        (700.0f)

/* ------------------------------------------------------------------------- */
/* Local helpers                                                             */
/* ------------------------------------------------------------------------- */

static void intSourceSet(lsm6dsv16b_pin_int_route_t &route,
                          LSM6DSV16B_IntSource_t source, bool enable)
{
  switch (source) {
    case LSM6DSV16B_INT_SRC_DRDY_XL:             route.drdy_xl = enable;             break;
    case LSM6DSV16B_INT_SRC_DRDY_GY:             route.drdy_gy = enable;             break;
    case LSM6DSV16B_INT_SRC_SIX_D:               route.six_d = enable;               break;
    case LSM6DSV16B_INT_SRC_DOUBLE_TAP:          route.double_tap = enable;          break;
    case LSM6DSV16B_INT_SRC_FREE_FALL:           route.free_fall = enable;           break;
    case LSM6DSV16B_INT_SRC_WAKE_UP:             route.wake_up = enable;             break;
    case LSM6DSV16B_INT_SRC_SINGLE_TAP:          route.single_tap = enable;          break;
    case LSM6DSV16B_INT_SRC_SLEEP_CHANGE:        route.sleep_change = enable;        break;
    case LSM6DSV16B_INT_SRC_SLEEP_STATUS:        route.sleep_status = enable;        break;
    case LSM6DSV16B_INT_SRC_STEP_DETECTOR:       route.step_detector = enable;       break;
    case LSM6DSV16B_INT_SRC_STEP_COUNT_OVERFLOW: route.step_count_overflow = enable; break;
    case LSM6DSV16B_INT_SRC_TILT:                route.tilt = enable;                break;
    case LSM6DSV16B_INT_SRC_SIG_MOT:             route.sig_mot = enable;             break;
  }
}

/* Pick the lowest ODR code that is >= the requested rate and that the
   selected operating mode actually supports. */
static uint8_t selectXlOdr(float odr, LSM6DSV16B_AccelMode_t mode)
{
  bool lowPower = (mode == LSM6DSV16B_XL_LOW_POWER_1) ||
                  (mode == LSM6DSV16B_XL_LOW_POWER_2) ||
                  (mode == LSM6DSV16B_XL_LOW_POWER_3);

  if (odr <= 0.0f) {
    return LSM6DSV16B_XL_ODR_OFF;
  }

  for (uint8_t i = 1; i < XL_ODR_TABLE_SIZE; i++) {
    float rate = kXlOdrTable[i];
    if (rate <= 0.0f) {
      continue;
    }
    if (lowPower && rate > 240.0f) {
      continue;                       /* 480 Hz and above need high performance */
    }
    if (!lowPower && rate < 7.5f) {
      continue;                       /* 1.875 Hz is a low-power-only rate      */
    }
    if (rate >= odr) {
      return i;
    }
  }
  return lowPower ? LSM6DSV16B_XL_ODR_AT_240Hz : LSM6DSV16B_XL_ODR_AT_7680Hz;
}

static uint8_t selectGyOdr(float odr, LSM6DSV16B_GyroMode_t mode)
{
  bool lowPower = (mode == LSM6DSV16B_GY_LOW_POWER);

  if (odr <= 0.0f) {
    return LSM6DSV16B_GY_ODR_OFF;
  }

  for (uint8_t i = 2; i < GY_ODR_TABLE_SIZE; i++) {
    float rate = kGyOdrTable[i];
    if (lowPower && rate > 240.0f) {
      continue;                       /* 480 Hz and above need high performance */
    }
    if (rate >= odr) {
      return i;
    }
  }
  return lowPower ? LSM6DSV16B_GY_ODR_AT_240Hz : LSM6DSV16B_GY_ODR_AT_7680Hz;
}

/* ------------------------------------------------------------------------- */
/* Construction and low level I2C glue                                      */
/* ------------------------------------------------------------------------- */

LSM6DSV16B::LSM6DSV16B(TwoWire *wire, uint8_t address)
  : _wire(wire),
    _address(address),
    _ready(false),
    _accel_sensitivity(kAccelSensTable[0]),
    _gyro_sensitivity(kGyroSensTable[0])
{
  _ctx.write_reg  = &_io_write_cb;
  _ctx.read_reg   = &_io_read_cb;
  _ctx.mdelay     = &_delay_cb;
  _ctx.handle     = this;
  _ctx.priv_data  = NULL;
}

int32_t LSM6DSV16B::_io_write(void *handle, uint8_t reg, const uint8_t *buf, uint16_t len)
{
  (void)handle;

  if (_wire == NULL || buf == NULL) {
    return -1;
  }

  _wire->beginTransmission(_address);
  _wire->write((uint8_t)reg);
  for (uint16_t i = 0; i < len; i++) {
    _wire->write((uint8_t)buf[i]);
  }
  if (_wire->endTransmission(true) != 0) {
    return -2;
  }
  return 0;
}

int32_t LSM6DSV16B::_io_read(void *handle, uint8_t reg, uint8_t *buf, uint16_t len)
{
  (void)handle;

  if (_wire == NULL || buf == NULL) {
    return -1;
  }
  if (len == 0) {
    return 0;
  }
  if (len > 255) {
    return -1;
  }

  _wire->beginTransmission(_address);
  _wire->write((uint8_t)reg);
  if (_wire->endTransmission(false) != 0) {
    return -2;                        /* no acknowledge from the device */
  }

  uint8_t received = _wire->requestFrom((uint8_t)_address, (uint8_t)len);
  if (received != (uint8_t)len) {
    return -2;
  }
  for (uint16_t i = 0; i < len; i++) {
    buf[i] = _wire->read();
  }
  return 0;
}


int32_t LSM6DSV16B::_io_write_cb(void *handle, uint8_t reg, const uint8_t *buf, uint16_t len)
{
  if (handle == NULL) {
    return -1;
  }
  return static_cast<LSM6DSV16B *>(handle)->_io_write(handle, reg, buf, len);
}

int32_t LSM6DSV16B::_io_read_cb(void *handle, uint8_t reg, uint8_t *buf, uint16_t len)
{
  if (handle == NULL) {
    return -1;
  }
  return static_cast<LSM6DSV16B *>(handle)->_io_read(handle, reg, buf, len);
}

void LSM6DSV16B::_delay_cb(uint32_t ms)
{
  delay(ms);
}

/* ------------------------------------------------------------------------- */
/* Initialisation                                                            */
/* ------------------------------------------------------------------------- */

LSM6DSV16B_Status_t LSM6DSV16B::begin(uint8_t address)
{
  _ready = false;

  if (address != 0) {
    _address = address;
  }
  if (_wire == NULL) {
    return LSM6DSV16B_ERROR;
  }

  uint8_t id = 0;
  if (readDeviceId(&id) != LSM6DSV16B_OK) {
    return LSM6DSV16B_ERROR;
  }
  if (id != WHO_AM_I_VALUE) {
    return LSM6DSV16B_ERROR;
  }

  /* BDU keeps the output registers coherent while they are read,
     IF_INC lets a multi-byte read walk through consecutive registers. */
  lsm6dsv16b_block_data_update_set(&_ctx, 1);
  lsm6dsv16b_auto_increment_set(&_ctx, 1);

  _updateAccelSensitivity();
  _updateGyroSensitivity();

  _ready = true;
  return LSM6DSV16B_OK;
}

LSM6DSV16B_Status_t LSM6DSV16B::reset()
{
  if (lsm6dsv16b_reset_set(&_ctx, LSM6DSV16B_GLOBAL_RST) != 0) {
    return LSM6DSV16B_ERROR;
  }
  delay(20);

  lsm6dsv16b_block_data_update_set(&_ctx, 1);
  lsm6dsv16b_auto_increment_set(&_ctx, 1);

  _updateAccelSensitivity();
  _updateGyroSensitivity();
  return LSM6DSV16B_OK;
}

LSM6DSV16B_Status_t LSM6DSV16B::readDeviceId(uint8_t *id)
{
  if (id == NULL) {
    return LSM6DSV16B_ERROR;
  }
  if (lsm6dsv16b_device_id_get(&_ctx, id) != 0) {
    return LSM6DSV16B_TIMEOUT;
  }
  return LSM6DSV16B_OK;
}

/* ------------------------------------------------------------------------- */
/* Measurement                                                               */
/* ------------------------------------------------------------------------- */

LSM6DSV16B_Status_t LSM6DSV16B::readAcceleration(float *x, float *y, float *z)
{
  if (x == NULL || y == NULL || z == NULL) {
    return LSM6DSV16B_ERROR;
  }

  int16_t raw[3] = {0, 0, 0};
  if (lsm6dsv16b_acceleration_raw_get(&_ctx, raw) != 0) {
    return LSM6DSV16B_TIMEOUT;
  }

  *x = (float)raw[0] * _accel_sensitivity;
  *y = (float)raw[1] * _accel_sensitivity;
  *z = (float)raw[2] * _accel_sensitivity;
  return LSM6DSV16B_OK;
}

LSM6DSV16B_Status_t LSM6DSV16B::readGyroscope(float *x, float *y, float *z)
{
  if (x == NULL || y == NULL || z == NULL) {
    return LSM6DSV16B_ERROR;
  }

  int16_t raw[3] = {0, 0, 0};
  if (lsm6dsv16b_angular_rate_raw_get(&_ctx, raw) != 0) {
    return LSM6DSV16B_TIMEOUT;
  }

  /* the table holds mdps/LSB, the API works in dps */
  *x = (float)raw[0] * _gyro_sensitivity * 0.001f;
  *y = (float)raw[1] * _gyro_sensitivity * 0.001f;
  *z = (float)raw[2] * _gyro_sensitivity * 0.001f;
  return LSM6DSV16B_OK;
}

LSM6DSV16B_Status_t LSM6DSV16B::readMotion(float *ax, float *ay, float *az,
                                            float *gx, float *gy, float *gz)
{
  LSM6DSV16B_Status_t st = readAcceleration(ax, ay, az);
  if (st != LSM6DSV16B_OK) {
    return st;
  }
  return readGyroscope(gx, gy, gz);
}

LSM6DSV16B_Status_t LSM6DSV16B::readTemperature(float *temperature)
{
  if (temperature == NULL) {
    return LSM6DSV16B_ERROR;
  }

  int16_t raw = 0;
  if (lsm6dsv16b_temperature_raw_get(&_ctx, &raw) != 0) {
    return LSM6DSV16B_TIMEOUT;
  }

  *temperature = TEMP_ZERO_DEG_C + ((float)raw / TEMP_LSB_PER_DEG_C);
  return LSM6DSV16B_OK;
}

/* ------------------------------------------------------------------------- */
/* Power / mode / ODR / full scale                                           */
/* ------------------------------------------------------------------------- */

LSM6DSV16B_Status_t LSM6DSV16B::enableAccelerometer()
{
  lsm6dsv16b_xl_data_rate_t code = LSM6DSV16B_XL_ODR_OFF;
  if (lsm6dsv16b_xl_data_rate_get(&_ctx, &code) != 0) {
    return LSM6DSV16B_ERROR;
  }
  if (code == LSM6DSV16B_XL_ODR_OFF) {
    return setAccelODR(104.0f);       /* -> 120 Hz */
  }

  lsm6dsv16b_xl_mode_t mode = LSM6DSV16B_XL_HIGH_PERFORMANCE_MD;
  lsm6dsv16b_xl_mode_get(&_ctx, &mode);
  return setAccelODR(kXlOdrTable[code], (LSM6DSV16B_AccelMode_t)mode);
}

LSM6DSV16B_Status_t LSM6DSV16B::disableAccelerometer()
{
  if (lsm6dsv16b_xl_data_rate_set(&_ctx, LSM6DSV16B_XL_ODR_OFF) != 0) {
    return LSM6DSV16B_ERROR;
  }
  return LSM6DSV16B_OK;
}

LSM6DSV16B_Status_t LSM6DSV16B::enableGyroscope()
{
  lsm6dsv16b_gy_data_rate_t code = LSM6DSV16B_GY_ODR_OFF;
  if (lsm6dsv16b_gy_data_rate_get(&_ctx, &code) != 0) {
    return LSM6DSV16B_ERROR;
  }
  if (code == LSM6DSV16B_GY_ODR_OFF) {
    return setGyroODR(104.0f);        /* -> 120 Hz */
  }

  lsm6dsv16b_gy_mode_t mode = LSM6DSV16B_GY_HIGH_PERFORMANCE_MD;
  lsm6dsv16b_gy_mode_get(&_ctx, &mode);
  return setGyroODR(kGyOdrTable[code], (LSM6DSV16B_GyroMode_t)mode);
}

LSM6DSV16B_Status_t LSM6DSV16B::disableGyroscope()
{
  if (lsm6dsv16b_gy_data_rate_set(&_ctx, LSM6DSV16B_GY_ODR_OFF) != 0) {
    return LSM6DSV16B_ERROR;
  }
  return LSM6DSV16B_OK;
}

LSM6DSV16B_Status_t LSM6DSV16B::setAccelODR(float odr, LSM6DSV16B_AccelMode_t mode)
{
  /* The mode is written first because the available ODR range depends on it. */
  if (lsm6dsv16b_xl_mode_set(&_ctx, (lsm6dsv16b_xl_mode_t)mode) != 0) {
    return LSM6DSV16B_ERROR;
  }

  uint8_t code = selectXlOdr(odr, mode);
  if (lsm6dsv16b_xl_data_rate_set(&_ctx, (lsm6dsv16b_xl_data_rate_t)code) != 0) {
    return LSM6DSV16B_ERROR;
  }
  return LSM6DSV16B_OK;
}

LSM6DSV16B_Status_t LSM6DSV16B::setGyroODR(float odr, LSM6DSV16B_GyroMode_t mode)
{
  if (lsm6dsv16b_gy_mode_set(&_ctx, (lsm6dsv16b_gy_mode_t)mode) != 0) {
    return LSM6DSV16B_ERROR;
  }

  uint8_t code = selectGyOdr(odr, mode);
  if (lsm6dsv16b_gy_data_rate_set(&_ctx, (lsm6dsv16b_gy_data_rate_t)code) != 0) {
    return LSM6DSV16B_ERROR;
  }
  return LSM6DSV16B_OK;
}

LSM6DSV16B_Status_t LSM6DSV16B::getAccelODR(float *odr)
{
  if (odr == NULL) {
    return LSM6DSV16B_ERROR;
  }

  lsm6dsv16b_xl_data_rate_t code = LSM6DSV16B_XL_ODR_OFF;
  if (lsm6dsv16b_xl_data_rate_get(&_ctx, &code) != 0) {
    return LSM6DSV16B_ERROR;
  }
  if ((uint8_t)code >= XL_ODR_TABLE_SIZE) {
    return LSM6DSV16B_ERROR;
  }
  *odr = kXlOdrTable[code];
  return LSM6DSV16B_OK;
}

LSM6DSV16B_Status_t LSM6DSV16B::getGyroODR(float *odr)
{
  if (odr == NULL) {
    return LSM6DSV16B_ERROR;
  }

  lsm6dsv16b_gy_data_rate_t code = LSM6DSV16B_GY_ODR_OFF;
  if (lsm6dsv16b_gy_data_rate_get(&_ctx, &code) != 0) {
    return LSM6DSV16B_ERROR;
  }
  if ((uint8_t)code >= GY_ODR_TABLE_SIZE) {
    return LSM6DSV16B_ERROR;
  }
  *odr = kGyOdrTable[code];
  return LSM6DSV16B_OK;
}

LSM6DSV16B_Status_t LSM6DSV16B::setAccelFS(LSM6DSV16B_AccelFS_t fs)
{
  if (lsm6dsv16b_xl_full_scale_set(&_ctx, (lsm6dsv16b_xl_full_scale_t)fs) != 0) {
    return LSM6DSV16B_ERROR;
  }
  return _updateAccelSensitivity();
}

LSM6DSV16B_Status_t LSM6DSV16B::setGyroFS(LSM6DSV16B_GyroFS_t fs)
{
  if (lsm6dsv16b_gy_full_scale_set(&_ctx, (lsm6dsv16b_gy_full_scale_t)fs) != 0) {
    return LSM6DSV16B_ERROR;
  }
  return _updateGyroSensitivity();
}

LSM6DSV16B_Status_t LSM6DSV16B::_updateAccelSensitivity()
{
  lsm6dsv16b_xl_full_scale_t fs = LSM6DSV16B_2g;
  if (lsm6dsv16b_xl_full_scale_get(&_ctx, &fs) != 0) {
    return LSM6DSV16B_ERROR;
  }
  if ((uint8_t)fs >= (sizeof(kAccelSensTable) / sizeof(kAccelSensTable[0]))) {
    return LSM6DSV16B_ERROR;
  }
  _accel_sensitivity = kAccelSensTable[fs];
  return LSM6DSV16B_OK;
}

LSM6DSV16B_Status_t LSM6DSV16B::_updateGyroSensitivity()
{
  lsm6dsv16b_gy_full_scale_t fs = LSM6DSV16B_125dps;
  if (lsm6dsv16b_gy_full_scale_get(&_ctx, &fs) != 0) {
    return LSM6DSV16B_ERROR;
  }
  if ((uint8_t)fs >= GY_SENS_TABLE_SIZE || kGyroSensTable[fs] == 0.0f) {
    return LSM6DSV16B_ERROR;
  }
  _gyro_sensitivity = kGyroSensTable[fs];
  return LSM6DSV16B_OK;
}

LSM6DSV16B_Status_t LSM6DSV16B::getAccelSensitivity(float *sensitivity)
{
  if (sensitivity == NULL) {
    return LSM6DSV16B_ERROR;
  }
  *sensitivity = _accel_sensitivity;
  return LSM6DSV16B_OK;
}

LSM6DSV16B_Status_t LSM6DSV16B::getGyroSensitivity(float *sensitivity)
{
  if (sensitivity == NULL) {
    return LSM6DSV16B_ERROR;
  }
  *sensitivity = _gyro_sensitivity;
  return LSM6DSV16B_OK;
}

/* ------------------------------------------------------------------------- */
/* Status                                                                    */
/* ------------------------------------------------------------------------- */

LSM6DSV16B_Status_t LSM6DSV16B::getDataReadyStatus(bool *accelReady, bool *gyroReady)
{
  lsm6dsv16b_data_ready_t drdy = {};
  if (lsm6dsv16b_flag_data_ready_get(&_ctx, &drdy) != 0) {
    return LSM6DSV16B_ERROR;
  }
  if (accelReady != NULL) {
    *accelReady = (drdy.drdy_xl != 0);
  }
  if (gyroReady != NULL) {
    *gyroReady = (drdy.drdy_gy != 0);
  }
  return LSM6DSV16B_OK;
}

LSM6DSV16B_Status_t LSM6DSV16B::getEventStatus(LSM6DSV16B_Events_t *events)
{
  if (events == NULL) {
    return LSM6DSV16B_ERROR;
  }

  lsm6dsv16b_all_sources_t src = {};
  if (lsm6dsv16b_all_sources_get(&_ctx, &src) != 0) {
    return LSM6DSV16B_ERROR;
  }

  events->freeFall          = (src.free_fall != 0);
  events->wakeUp            = (src.wake_up != 0);
  events->tap               = (src.single_tap != 0);
  events->doubleTap         = (src.double_tap != 0);
  events->step              = (src.step_detector != 0);
  events->tilt              = (src.tilt != 0);
  events->sixD              = (src.six_d != 0);
  events->sleepChange       = (src.sleep_change != 0);
  events->significantMotion = (src.sig_mot != 0);
  events->accelReady        = (src.drdy_xl != 0);
  events->gyroReady         = (src.drdy_gy != 0);
  return LSM6DSV16B_OK;
}

LSM6DSV16B_Status_t LSM6DSV16B::getTimestamp(uint32_t *timestamp)
{
  if (timestamp == NULL) {
    return LSM6DSV16B_ERROR;
  }
  if (lsm6dsv16b_timestamp_raw_get(&_ctx, timestamp) != 0) {
    return LSM6DSV16B_ERROR;
  }
  return LSM6DSV16B_OK;
}

/* ------------------------------------------------------------------------- */
/* Embedded functions                                                        */
/* ------------------------------------------------------------------------- */

LSM6DSV16B_Status_t LSM6DSV16B::_routeInterrupt(LSM6DSV16B_IntPin_t pin,
                                                LSM6DSV16B_IntSource_t source,
                                                bool enable)
{
  lsm6dsv16b_pin_int_route_t route = {};
  int32_t ret;

  if (pin == LSM6DSV16B_INT1_PIN) {
    ret = lsm6dsv16b_pin_int1_route_get(&_ctx, &route);
  } else {
    ret = lsm6dsv16b_pin_int2_route_get(&_ctx, &route);
  }
  if (ret != 0) {
    return LSM6DSV16B_ERROR;
  }

  intSourceSet(route, source, enable);

  if (pin == LSM6DSV16B_INT1_PIN) {
    ret = lsm6dsv16b_pin_int1_route_set(&_ctx, route);
  } else {
    ret = lsm6dsv16b_pin_int2_route_set(&_ctx, route);
  }
  return (ret == 0) ? LSM6DSV16B_OK : LSM6DSV16B_ERROR;
}

LSM6DSV16B_Status_t LSM6DSV16B::enablePedometer(LSM6DSV16B_IntPin_t pin)
{
  lsm6dsv16b_stpcnt_mode_t mode = {};
  mode.step_counter_enable = 1;
  mode.false_step_rej     = 1;

  if (lsm6dsv16b_stpcnt_mode_set(&_ctx, mode) != 0) {
    return LSM6DSV16B_ERROR;
  }
  /* embedded events have to pulse, otherwise the INT line stays asserted */
  lsm6dsv16b_int_notification_set(&_ctx, LSM6DSV16B_BASE_LATCHED_EMB_PULSED);

  return _routeInterrupt(pin, LSM6DSV16B_INT_SRC_STEP_DETECTOR, true);
}

LSM6DSV16B_Status_t LSM6DSV16B::getStepCount(uint16_t *steps)
{
  if (steps == NULL) {
    return LSM6DSV16B_ERROR;
  }
  if (lsm6dsv16b_stpcnt_steps_get(&_ctx, steps) != 0) {
    return LSM6DSV16B_ERROR;
  }
  return LSM6DSV16B_OK;
}

LSM6DSV16B_Status_t LSM6DSV16B::resetStepCount()
{
  if (lsm6dsv16b_stpcnt_rst_step_set(&_ctx, 1) != 0) {
    return LSM6DSV16B_ERROR;
  }
  return LSM6DSV16B_OK;
}

LSM6DSV16B_Status_t LSM6DSV16B::enableTiltDetection(LSM6DSV16B_IntPin_t pin)
{
  if (lsm6dsv16b_tilt_mode_set(&_ctx, 1) != 0) {
    return LSM6DSV16B_ERROR;
  }
  lsm6dsv16b_int_notification_set(&_ctx, LSM6DSV16B_BASE_LATCHED_EMB_PULSED);
  return _routeInterrupt(pin, LSM6DSV16B_INT_SRC_TILT, true);
}

LSM6DSV16B_Status_t LSM6DSV16B::enableSingleTapDetection(LSM6DSV16B_IntPin_t pin)
{
  lsm6dsv16b_tap_detection_t detection = {};
  detection.tap_x_en = 1;
  detection.tap_y_en = 1;
  detection.tap_z_en = 1;

  if (lsm6dsv16b_tap_detection_set(&_ctx, detection) != 0) {
    return LSM6DSV16B_ERROR;
  }
  if (lsm6dsv16b_tap_mode_set(&_ctx, LSM6DSV16B_ONLY_SINGLE) != 0) {
    return LSM6DSV16B_ERROR;
  }
  lsm6dsv16b_int_notification_set(&_ctx, LSM6DSV16B_BASE_LATCHED_EMB_PULSED);
  return _routeInterrupt(pin, LSM6DSV16B_INT_SRC_SINGLE_TAP, true);
}

LSM6DSV16B_Status_t LSM6DSV16B::enableDoubleTapDetection(LSM6DSV16B_IntPin_t pin)
{
  lsm6dsv16b_tap_detection_t detection = {};
  detection.tap_x_en = 1;
  detection.tap_y_en = 1;
  detection.tap_z_en = 1;

  if (lsm6dsv16b_tap_detection_set(&_ctx, detection) != 0) {
    return LSM6DSV16B_ERROR;
  }
  if (lsm6dsv16b_tap_mode_set(&_ctx, LSM6DSV16B_BOTH_SINGLE_DOUBLE) != 0) {
    return LSM6DSV16B_ERROR;
  }
  lsm6dsv16b_int_notification_set(&_ctx, LSM6DSV16B_BASE_LATCHED_EMB_PULSED);
  return _routeInterrupt(pin, LSM6DSV16B_INT_SRC_DOUBLE_TAP, true);
}

LSM6DSV16B_Status_t LSM6DSV16B::enableFreeFallDetection(LSM6DSV16B_IntPin_t pin)
{
  if (lsm6dsv16b_ff_thresholds_set(&_ctx, LSM6DSV16B_500_mg) != 0) {
    return LSM6DSV16B_ERROR;
  }
  /* 1 LSB = 1/ODR_XL, four samples give a usable free-fall window */
  if (lsm6dsv16b_ff_time_windows_set(&_ctx, 4) != 0) {
    return LSM6DSV16B_ERROR;
  }
  lsm6dsv16b_int_notification_set(&_ctx, LSM6DSV16B_BASE_LATCHED_EMB_PULSED);
  return _routeInterrupt(pin, LSM6DSV16B_INT_SRC_FREE_FALL, true);
}

LSM6DSV16B_Status_t LSM6DSV16B::enableWakeUpDetection(LSM6DSV16B_IntPin_t pin)
{
  lsm6dsv16b_act_thresholds_t thresholds = {};
  thresholds.wk_ths_mg    = 4000;
  thresholds.inact_ths_mg = 1000;

  if (lsm6dsv16b_act_thresholds_set(&_ctx, thresholds) != 0) {
    return LSM6DSV16B_ERROR;
  }
  /* the accelerometer has to run in low power while the gyro keeps running */
  if (lsm6dsv16b_act_mode_set(&_ctx, LSM6DSV16B_XL_LOW_POWER_GY_NOT_AFFECTED) != 0) {
    return LSM6DSV16B_ERROR;
  }
  lsm6dsv16b_int_notification_set(&_ctx, LSM6DSV16B_BASE_LATCHED_EMB_PULSED);
  return _routeInterrupt(pin, LSM6DSV16B_INT_SRC_WAKE_UP, true);
}

LSM6DSV16B_Status_t LSM6DSV16B::enable6DOrientation(LSM6DSV16B_IntPin_t pin)
{
  if (lsm6dsv16b_6d_threshold_set(&_ctx, LSM6DSV16B_DEG_60) != 0) {
    return LSM6DSV16B_ERROR;
  }
  lsm6dsv16b_int_notification_set(&_ctx, LSM6DSV16B_BASE_LATCHED_EMB_PULSED);
  return _routeInterrupt(pin, LSM6DSV16B_INT_SRC_SIX_D, true);
}

LSM6DSV16B_Status_t LSM6DSV16B::enableSignificantMotion(LSM6DSV16B_IntPin_t pin)
{
  if (lsm6dsv16b_sigmot_mode_set(&_ctx, 1) != 0) {
    return LSM6DSV16B_ERROR;
  }
  lsm6dsv16b_int_notification_set(&_ctx, LSM6DSV16B_BASE_LATCHED_EMB_PULSED);
  return _routeInterrupt(pin, LSM6DSV16B_INT_SRC_SIG_MOT, true);
}

/* ------------------------------------------------------------------------- */
/* Sensor fusion (SFLP)                                                      */
/* ------------------------------------------------------------------------- */

LSM6DSV16B_Status_t LSM6DSV16B::enableSensorFusion()
{
  if (lsm6dsv16b_sflp_configure(&_ctx) != 0) {
    return LSM6DSV16B_ERROR;
  }
  if (lsm6dsv16b_sflp_data_rate_set(&_ctx, LSM6DSV16B_SFLP_60Hz) != 0) {
    return LSM6DSV16B_ERROR;
  }
  return enableRotationVector();
}

LSM6DSV16B_Status_t LSM6DSV16B::enableRotationVector()
{
  if (lsm6dsv16b_sflp_game_rotation_set(&_ctx, 1) != 0) {
    return LSM6DSV16B_ERROR;
  }
  return LSM6DSV16B_OK;
}

LSM6DSV16B_Status_t LSM6DSV16B::setSflpDataRate(LSM6DSV16B_SflpRate_t rate)
{
  if (lsm6dsv16b_sflp_data_rate_set(&_ctx, (lsm6dsv16b_sflp_data_rate_t)rate) != 0) {
    return LSM6DSV16B_ERROR;
  }
  return LSM6DSV16B_OK;
}

LSM6DSV16B_Status_t LSM6DSV16B::setSflpFifoBatching(bool gameRotation, bool gravity, bool gbias)
{
  lsm6dsv16b_fifo_sflp_raw_t batch = {};
  batch.game_rotation = gameRotation ? 1 : 0;
  batch.gravity       = gravity ? 1 : 0;
  batch.gbias         = gbias ? 1 : 0;

  if (lsm6dsv16b_fifo_sflp_batch_set(&_ctx, batch) != 0) {
    return LSM6DSV16B_ERROR;
  }
  return LSM6DSV16B_OK;
}

LSM6DSV16B_Status_t LSM6DSV16B::setGyroscopeBiasOffset(float x, float y, float z)
{
  lsm6dsv16b_sflp_gbias_t gbias;
  gbias.gbias_x = x;
  gbias.gbias_y = y;
  gbias.gbias_z = z;

  if (lsm6dsv16b_sflp_game_gbias_set(&_ctx, &gbias) != 0) {
    return LSM6DSV16B_ERROR;
  }
  return LSM6DSV16B_OK;
}

LSM6DSV16B_Status_t LSM6DSV16B::getFifoStatus(uint16_t *level, bool *full, bool *overrun,
                                              bool *watermark)
{
  lsm6dsv16b_fifo_status_t status = {};
  if (lsm6dsv16b_fifo_status_get(&_ctx, &status) != 0) {
    return LSM6DSV16B_ERROR;
  }
  if (level != NULL) {
    *level = status.fifo_level;
  }
  if (full != NULL) {
    *full = (status.fifo_full != 0);
  }
  if (overrun != NULL) {
    *overrun = (status.fifo_ovr != 0);
  }
  if (watermark != NULL) {
    *watermark = (status.fifo_th != 0);
  }
  return LSM6DSV16B_OK;
}

LSM6DSV16B_Status_t LSM6DSV16B::readFifoTag(uint8_t *tag, uint8_t *data)
{
  lsm6dsv16b_fifo_out_raw_t raw = {};
  if (lsm6dsv16b_fifo_out_raw_get(&_ctx, &raw) != 0) {
    return LSM6DSV16B_ERROR;
  }
  if (tag != NULL) {
    *tag = (uint8_t)raw.tag;
  }
  if (data != NULL) {
    for (uint8_t i = 0; i < 6; i++) {
      data[i] = raw.data[i];
    }
  }
  return LSM6DSV16B_OK;
}

/* ------------------------------------------------------------------------- */
/* Self test                                                                 */
/* ------------------------------------------------------------------------- */

LSM6DSV16B_Status_t LSM6DSV16B::testAccelerometer(float *change)
{
  lsm6dsv16b_xl_full_scale_t savedFs = LSM6DSV16B_2g;
  lsm6dsv16b_xl_data_rate_t savedOdr = LSM6DSV16B_XL_ODR_AT_60Hz;
  lsm6dsv16b_xl_mode_t savedMode = LSM6DSV16B_XL_HIGH_PERFORMANCE_MD;
  int16_t rawOffset[3] = {0, 0, 0};
  int16_t rawTest[3]   = {0, 0, 0};
  float worst = 0.0f;
  bool withinLimits = true;

  lsm6dsv16b_xl_full_scale_get(&_ctx, &savedFs);
  lsm6dsv16b_xl_data_rate_get(&_ctx, &savedOdr);
  lsm6dsv16b_xl_mode_get(&_ctx, &savedMode);

  /* the self test is specified at +/- 2 g with the accelerometer running */
  lsm6dsv16b_xl_full_scale_set(&_ctx, LSM6DSV16B_2g);
  lsm6dsv16b_xl_mode_set(&_ctx, LSM6DSV16B_XL_HIGH_PERFORMANCE_MD);
  lsm6dsv16b_xl_data_rate_set(&_ctx, LSM6DSV16B_XL_ODR_AT_60Hz);
  delay(100);

  /* XL_ST_OFFSET = 1 -> only the offset is measured */
  lsm6dsv16b_xl_self_test_set(&_ctx, LSM6DSV16B_XL_ST_OFFSET_POS);
  delay(20);
  lsm6dsv16b_acceleration_raw_get(&_ctx, rawOffset);

  /* XL_ST_OFFSET = 0 -> offset plus the positive self-test signal */
  lsm6dsv16b_xl_self_test_set(&_ctx, LSM6DSV16B_XL_ST_POSITIVE);
  delay(20);
  lsm6dsv16b_acceleration_raw_get(&_ctx, rawTest);

  /* restore the previous configuration */
  lsm6dsv16b_xl_self_test_set(&_ctx, LSM6DSV16B_XL_ST_DISABLE);
  lsm6dsv16b_xl_full_scale_set(&_ctx, savedFs);
  lsm6dsv16b_xl_mode_set(&_ctx, savedMode);
  lsm6dsv16b_xl_data_rate_set(&_ctx, savedOdr);
  _updateAccelSensitivity();

  for (int i = 0; i < 3; i++) {
    float delta = (float)(rawTest[i] - rawOffset[i]) * kAccelSensTable[0];
    if (delta < 0.0f) {
      delta = -delta;
    }
    if (delta > worst) {
      worst = delta;
    }
    if (delta < XL_ST_MIN_MG || delta > XL_ST_MAX_MG) {
      withinLimits = false;
    }
  }

  if (change != NULL) {
    *change = worst;
  }
  return withinLimits ? LSM6DSV16B_OK : LSM6DSV16B_ERROR;
}

LSM6DSV16B_Status_t LSM6DSV16B::testGyroscope(float *change)
{
  lsm6dsv16b_gy_full_scale_t savedFs = LSM6DSV16B_2000dps;
  lsm6dsv16b_gy_data_rate_t savedOdr = LSM6DSV16B_GY_ODR_AT_240Hz;
  lsm6dsv16b_gy_mode_t savedMode = LSM6DSV16B_GY_HIGH_PERFORMANCE_MD;
  int16_t rawBase[3] = {0, 0, 0};
  int16_t rawTest[3] = {0, 0, 0};
  float worst = 0.0f;
  bool withinLimits = true;

  lsm6dsv16b_gy_full_scale_get(&_ctx, &savedFs);
  lsm6dsv16b_gy_data_rate_get(&_ctx, &savedOdr);
  lsm6dsv16b_gy_mode_get(&_ctx, &savedMode);

  /* the datasheet window (150...700 dps) is specified at +/- 2000 dps */
  lsm6dsv16b_gy_full_scale_set(&_ctx, LSM6DSV16B_2000dps);
  lsm6dsv16b_gy_mode_set(&_ctx, LSM6DSV16B_GY_HIGH_PERFORMANCE_MD);
  lsm6dsv16b_gy_data_rate_set(&_ctx, LSM6DSV16B_GY_ODR_AT_240Hz);
  delay(100);

  lsm6dsv16b_gy_self_test_set(&_ctx, LSM6DSV16B_GY_ST_DISABLE);
  delay(20);
  lsm6dsv16b_angular_rate_raw_get(&_ctx, rawBase);

  lsm6dsv16b_gy_self_test_set(&_ctx, LSM6DSV16B_GY_ST_POSITIVE);
  delay(20);
  lsm6dsv16b_angular_rate_raw_get(&_ctx, rawTest);

  lsm6dsv16b_gy_self_test_set(&_ctx, LSM6DSV16B_GY_ST_DISABLE);
  lsm6dsv16b_gy_full_scale_set(&_ctx, savedFs);
  lsm6dsv16b_gy_mode_set(&_ctx, savedMode);
  lsm6dsv16b_gy_data_rate_set(&_ctx, savedOdr);
  _updateGyroSensitivity();

  for (int i = 0; i < 3; i++) {
    float delta = (float)(rawTest[i] - rawBase[i]) * kGyroSensTable[4] * 0.001f;
    if (delta < 0.0f) {
      delta = -delta;
    }
    if (delta > worst) {
      worst = delta;
    }
    if (delta < GY_ST_MIN_DPS || delta > GY_ST_MAX_DPS) {
      withinLimits = false;
    }
  }

  if (change != NULL) {
    *change = worst;
  }
  return withinLimits ? LSM6DSV16B_OK : LSM6DSV16B_ERROR;
}

/* ------------------------------------------------------------------------- */
/* Low level access                                                          */
/* ------------------------------------------------------------------------- */

LSM6DSV16B_Status_t LSM6DSV16B::readRegister(uint8_t reg, uint8_t *data, uint16_t len)
{
  if (data == NULL || len == 0) {
    return LSM6DSV16B_ERROR;
  }
  return (lsm6dsv16b_read_reg(&_ctx, reg, data, len) == 0) ? LSM6DSV16B_OK
                                                           : LSM6DSV16B_TIMEOUT;
}

LSM6DSV16B_Status_t LSM6DSV16B::writeRegister(uint8_t reg, uint8_t data)
{
  return (lsm6dsv16b_write_reg(&_ctx, reg, &data, 1) == 0) ? LSM6DSV16B_OK
                                                           : LSM6DSV16B_TIMEOUT;
}

LSM6DSV16B_Status_t LSM6DSV16B::readEmbeddedRegister(uint8_t reg, uint8_t *data, uint16_t len)
{
  if (data == NULL || len == 0) {
    return LSM6DSV16B_ERROR;
  }
  if (lsm6dsv16b_mem_bank_set(&_ctx, LSM6DSV16B_EMBED_FUNC_MEM_BANK) != 0) {
    return LSM6DSV16B_ERROR;
  }
  int32_t ret = lsm6dsv16b_read_reg(&_ctx, reg, data, len);
  lsm6dsv16b_mem_bank_set(&_ctx, LSM6DSV16B_MAIN_MEM_BANK);
  return (ret == 0) ? LSM6DSV16B_OK : LSM6DSV16B_TIMEOUT;
}

LSM6DSV16B_Status_t LSM6DSV16B::writeEmbeddedRegister(uint8_t reg, uint8_t data)
{
  if (lsm6dsv16b_mem_bank_set(&_ctx, LSM6DSV16B_EMBED_FUNC_MEM_BANK) != 0) {
    return LSM6DSV16B_ERROR;
  }
  int32_t ret = lsm6dsv16b_write_reg(&_ctx, reg, &data, 1);
  lsm6dsv16b_mem_bank_set(&_ctx, LSM6DSV16B_MAIN_MEM_BANK);
  return (ret == 0) ? LSM6DSV16B_OK : LSM6DSV16B_TIMEOUT;
}
