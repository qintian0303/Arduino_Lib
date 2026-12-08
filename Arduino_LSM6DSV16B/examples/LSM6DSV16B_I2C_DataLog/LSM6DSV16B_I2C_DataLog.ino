/*
  ============================================================================
  LSM6DSV16B - I2C data logger
  ============================================================================

  Reads the accelerometer (mg), the gyroscope (dps) and the internal
  temperature sensor (degC) from an LSM6DSV16B over I2C and prints them on
  the serial port at a fixed rate.

  The sketch also probes both possible 7-bit I2C addresses (0x6A with SA0
  tied to GND, 0x6B with SA0 tied to VCC) so it works on boards where the
  SA0 jumper is in either position.

  Wiring (I2C mode):
    LSM6DSV16B VDD   -> 3V3
    LSM6DSV16B GND   -> GND
    LSM6DSV16B SDA   -> SDA
    LSM6DSV16B SCL   -> SCL
    LSM6DSV16B SA0   -> GND (0x6A) or VCC (0x6B)

  Open the Serial Monitor at 115200 baud.
  ============================================================================
*/

#include <Wire.h>
#include <LSM6DSV16B.h>

LSM6DSV16B imu;

/* Requested output data rate. The LSM6DSV16B only offers discrete rates,
   so 104 Hz is rounded up to the next supported one (120 Hz). */
static const float REQUESTED_ODR_HZ = 104.0f;

/* Print one line every 100 ms (10 lines per second). */
static const uint32_t PRINT_INTERVAL_MS = 100;

void setup()
{
  Serial.begin(115200);
  while (!Serial && millis() < 3000) {
    ; /* wait for the USB CDC port to come up on boards that need it */
  }
  delay(100);

  Serial.println();
  Serial.println(F("=================================================="));
  Serial.println(F(" ST LSM6DSV16B - I2C data logger"));
  Serial.println(F("=================================================="));

  Wire.begin();

  /* --- 1. find the device on the bus --- */
  const uint8_t candidates[2] = {
    LSM6DSV16B::I2C_ADDRESS_LOW,   /* 0x6A, SA0 = GND */
    LSM6DSV16B::I2C_ADDRESS_HIGH   /* 0x6B, SA0 = VCC */
  };

  uint8_t deviceAddress = 0;
  for (uint8_t i = 0; i < 2; i++) {
    Wire.beginTransmission(candidates[i]);
    if (Wire.endTransmission() == 0) {
      deviceAddress = candidates[i];
      break;
    }
  }

  if (deviceAddress == 0) {
    Serial.println(F("[ERROR] No device answered at 0x6A or 0x6B."));
    Serial.println(F("        Check the wiring and that the board is in I2C mode."));
    while (true) {
      delay(1000);
    }
  }

  Serial.print(F("[OK]   Device answered at 0x"));
  Serial.println(deviceAddress, HEX);

  /* --- 2. identify the chip --- */
  if (imu.begin(deviceAddress) != LSM6DSV16B_OK) {
    Serial.println(F("[ERROR] begin() failed - WHO_AM_I did not match 0x71."));
    while (true) {
      delay(1000);
    }
  }

  uint8_t whoAmI = 0;
  imu.readDeviceId(&whoAmI);
  Serial.print(F("[OK]   WHO_AM_I = 0x"));
  Serial.println(whoAmI, HEX);
  Serial.println(F("       (LSM6DSV16B = 0x71, LSM6DSV16BX = 0x70)"));

  /* --- 3. configure the sensors --- */
  imu.setAccelODR(REQUESTED_ODR_HZ);
  imu.setGyroODR(REQUESTED_ODR_HZ);
  imu.enableAccelerometer();
  imu.enableGyroscope();

  float accelOdr = 0.0f, gyroOdr = 0.0f;
  float accelSens = 0.0f, gyroSens = 0.0f;
  imu.getAccelODR(&accelOdr);
  imu.getGyroODR(&gyroOdr);
  imu.getAccelSensitivity(&accelSens);
  imu.getGyroSensitivity(&gyroSens);

  Serial.print(F("[CFG]  Accelerometer ODR = "));
  Serial.print(accelOdr, 1);
  Serial.print(F(" Hz, sensitivity = "));
  Serial.print(accelSens, 3);
  Serial.println(F(" mg/LSB"));

  Serial.print(F("[CFG]  Gyroscope     ODR = "));
  Serial.print(gyroOdr, 1);
  Serial.print(F(" Hz, sensitivity = "));
  Serial.print(gyroSens, 3);
  Serial.println(F(" mdps/LSB"));

  Serial.println();
  Serial.println(F(" t(ms)     ax(mg)     ay(mg)     az(mg)     gx(dps)    gy(dps)    gz(dps)   temp(C)  drdy"));
  Serial.println(F("-------------------------------------------------------------------------------"));

  delay(500);
}

void loop()
{
  static uint32_t lastPrint = 0;

  if ((millis() - lastPrint) < PRINT_INTERVAL_MS) {
    return;
  }
  lastPrint = millis();

  bool accelReady = false;
  bool gyroReady = false;
  imu.getDataReadyStatus(&accelReady, &gyroReady);

  float ax = 0.0f, ay = 0.0f, az = 0.0f;
  float gx = 0.0f, gy = 0.0f, gz = 0.0f;
  float temperature = 0.0f;

  if (imu.readMotion(&ax, &ay, &az, &gx, &gy, &gz) != LSM6DSV16B_OK) {
    Serial.println(F("[ERROR] I2C read failed."));
    return;
  }
  if (imu.readTemperature(&temperature) != LSM6DSV16B_OK) {
    temperature = 0.0f;
  }

  Serial.print(millis());
  Serial.print('\t');
  Serial.print(ax, 2);  Serial.print('\t');
  Serial.print(ay, 2);  Serial.print('\t');
  Serial.print(az, 2);  Serial.print('\t');
  Serial.print(gx, 3);  Serial.print('\t');
  Serial.print(gy, 3);  Serial.print('\t');
  Serial.print(gz, 3);  Serial.print('\t');
  Serial.print(temperature, 2);  Serial.print('\t');
  Serial.print(accelReady ? '1' : '0');
  Serial.print(gyroReady ? '1' : '0');
  Serial.println();
}
