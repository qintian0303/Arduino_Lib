/*
  ============================================================================
  LSM6DSV16B - I2C self test
  ============================================================================

  Runs the two hardware self tests of the LSM6DSV16B and prints the measured
  output change together with the acceptance window taken from the datasheet
  (DS14172 Rev 2, Table 3):

    accelerometer : 20 mg ... 1700 mg  (measured at FS = +/- 2 g)
    gyroscope     : 150 dps ... 700 dps (measured at FS = +/- 2000 dps)

  The device must lie flat on a table and must not be touched while the test
  runs. The self test is destructive for the measurement configuration, so the
  library restores the previous settings when the test is over.

  Open the Serial Monitor at 115200 baud.
  ============================================================================
*/

#include <Wire.h>
#include <LSM6DSV16B.h>

LSM6DSV16B imu;

static const uint8_t  ADDRESS_CANDIDATES[2] = {
  LSM6DSV16B::I2C_ADDRESS_LOW,    /* 0x6A, SA0 = GND */
  LSM6DSV16B::I2C_ADDRESS_HIGH    /* 0x6B, SA0 = VCC */
};

static const float XL_ST_MIN_MG  = 20.0f;
static const float XL_ST_MAX_MG  = 1700.0f;
static const float GY_ST_MIN_DPS = 150.0f;
static const float GY_ST_MAX_DPS = 700.0f;

void setup()
{
  Serial.begin(115200);
  while (!Serial && millis() < 3000) {
    ;
  }
  delay(100);

  Serial.println();
  Serial.println(F("=================================================="));
  Serial.println(F(" ST LSM6DSV16B - hardware self test"));
  Serial.println(F("=================================================="));

  Wire.begin();

  uint8_t deviceAddress = 0;
  for (uint8_t i = 0; i < 2; i++) {
    Wire.beginTransmission(ADDRESS_CANDIDATES[i]);
    if (Wire.endTransmission() == 0) {
      deviceAddress = ADDRESS_CANDIDATES[i];
      break;
    }
  }

  if (deviceAddress == 0) {
    Serial.println(F("[ERROR] No device answered at 0x6A or 0x6B."));
    while (true) {
      delay(1000);
    }
  }

  Serial.print(F("[OK]   Device answered at 0x"));
  Serial.println(deviceAddress, HEX);

  if (imu.begin(deviceAddress) != LSM6DSV16B_OK) {
    Serial.println(F("[ERROR] begin() failed - WHO_AM_I did not match 0x71."));
    while (true) {
      delay(1000);
    }
  }

  /* The self test needs the sensors running at a known rate. */
  imu.setAccelODR(104.0f);
  imu.setGyroODR(104.0f);
  imu.enableAccelerometer();
  imu.enableGyroscope();
  delay(500);

  Serial.println(F("Keep the board flat and do not touch it during the test."));
  Serial.println();

  /* ---------------- accelerometer ---------------- */
  float accelChange = 0.0f;
  LSM6DSV16B_Status_t accelStatus = imu.testAccelerometer(&accelChange);

  Serial.print(F("Accelerometer self test (FS = +/- 2 g) : "));
  Serial.print(accelChange, 1);
  Serial.print(F(" mg   window "));
  Serial.print(XL_ST_MIN_MG, 0);
  Serial.print(F(" ... "));
  Serial.print(XL_ST_MAX_MG, 0);
  Serial.print(F(" mg  ->  "));
  if (accelStatus == LSM6DSV16B_OK) {
    Serial.println(F("PASS"));
  } else {
    Serial.println(F("FAIL"));
  }

  /* ---------------- gyroscope ---------------- */
  float gyroChange = 0.0f;
  LSM6DSV16B_Status_t gyroStatus = imu.testGyroscope(&gyroChange);

  Serial.print(F("Gyroscope self test     (FS = +/- 2000 dps): "));
  Serial.print(gyroChange, 1);
  Serial.print(F(" dps  window "));
  Serial.print(GY_ST_MIN_DPS, 0);
  Serial.print(F(" ... "));
  Serial.print(GY_ST_MAX_DPS, 0);
  Serial.print(F(" dps ->  "));
  if (gyroStatus == LSM6DSV16B_OK) {
    Serial.println(F("PASS"));
  } else {
    Serial.println(F("FAIL"));
  }

  Serial.println();
  if (accelStatus == LSM6DSV16B_OK && gyroStatus == LSM6DSV16B_OK) {
    Serial.println(F("RESULT: both self tests passed."));
  } else {
    Serial.println(F("RESULT: at least one self test failed."));
  }
}

void loop()
{
  /* everything happens in setup() */
  delay(1000);
}
