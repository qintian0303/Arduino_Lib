/*
  ============================================================================
  LSM6DSV16B - embedded features over I2C
  ============================================================================

  Demonstrates the hardware features that live inside the LSM6DSV16B:

    - pedometer (step counter) with the step detector routed to INT1
    - tilt detection
    - single and double tap detection
    - free-fall detection
    - wake-up detection
    - 6D orientation change
    - significant motion
    - FIFO status and raw FIFO tag reading
    - the low-power sensor fusion (SFLP) game rotation vector

  The INT1 line is wired to D2 on an UNO-style board, so every step produces
  an interrupt; the event flags themselves are polled over I2C.

  Open the Serial Monitor at 115200 baud.
  ============================================================================
*/

#include <string.h>
#include <Wire.h>
#include <LSM6DSV16B.h>

LSM6DSV16B imu;

static const uint8_t ADDRESS_CANDIDATES[2] = {
  LSM6DSV16B::I2C_ADDRESS_LOW,    /* 0x6A, SA0 = GND */
  LSM6DSV16B::I2C_ADDRESS_HIGH    /* 0x6B, SA0 = VCC */
};

/* INT1 of the sensor -> D2 of the board */
#define SENSOR_INT1_PIN 2

volatile uint32_t stepInterruptCount = 0;

void onStepInterrupt()
{
  stepInterruptCount++;
}

void setup()
{
  Serial.begin(115200);
  while (!Serial && millis() < 3000) {
    ;
  }
  delay(100);

  Serial.println();
  Serial.println(F("=================================================="));
  Serial.println(F(" ST LSM6DSV16B - embedded features"));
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

  imu.setAccelODR(104.0f);
  imu.setGyroODR(104.0f);
  imu.enableAccelerometer();
  imu.enableGyroscope();
  delay(200);

  /* ---- embedded functions ---- */
  imu.enablePedometer(LSM6DSV16B_INT1_PIN);
  imu.enableTiltDetection(LSM6DSV16B_INT2_PIN);
  imu.enableSingleTapDetection(LSM6DSV16B_INT2_PIN);
  imu.enableDoubleTapDetection(LSM6DSV16B_INT2_PIN);
  imu.enableFreeFallDetection(LSM6DSV16B_INT2_PIN);
  imu.enableWakeUpDetection(LSM6DSV16B_INT2_PIN);
  imu.enable6DOrientation(LSM6DSV16B_INT2_PIN);
  imu.enableSignificantMotion(LSM6DSV16B_INT2_PIN);
  Serial.println(F("[OK]   Pedometer, tilt, tap, free-fall, wake-up, 6D and sig-mot enabled."));

  /* ---- sensor fusion ---- */
  if (imu.enableSensorFusion() == LSM6DSV16B_OK) {
    imu.setSflpDataRate(LSM6DSV16B_SFLP_RATE_60HZ);
    imu.setSflpFifoBatching(true, true, true);
    Serial.println(F("[OK]   SFLP game rotation vector enabled at 60 Hz."));
  } else {
    Serial.println(F("[WARN] SFLP could not be configured."));
  }

  attachInterrupt(digitalPinToInterrupt(SENSOR_INT1_PIN), onStepInterrupt, RISING);
  Serial.print(F("[OK]   INT1 routed to D"));
  Serial.println(SENSOR_INT1_PIN);

  Serial.println();
  Serial.println(F(" step  int  ff  wu   tap  dbl  tilt  6D   sig  fifo(level/full/ovr)"));
  Serial.println(F("------------------------------------------------------------------------------"));
}

void loop()
{
  static uint32_t lastPrint = 0;
  if ((millis() - lastPrint) < 500) {
    return;
  }
  lastPrint = millis();

  LSM6DSV16B_Events_t events;
  memset(&events, 0, sizeof(events));
  imu.getEventStatus(&events);

  uint16_t steps = 0;
  imu.getStepCount(&steps);

  uint16_t fifoLevel = 0;
  bool fifoFull = false;
  bool fifoOverrun = false;
  bool fifoWatermark = false;
  imu.getFifoStatus(&fifoLevel, &fifoFull, &fifoOverrun, &fifoWatermark);

  Serial.print(steps);
  Serial.print('\t');
  Serial.print(stepInterruptCount);
  Serial.print('\t');
  Serial.print(events.freeFall ? '1' : '0');
  Serial.print('\t');
  Serial.print(events.wakeUp ? '1' : '0');
  Serial.print('\t');
  Serial.print(events.tap ? '1' : '0');
  Serial.print('\t');
  Serial.print(events.doubleTap ? '1' : '0');
  Serial.print('\t');
  Serial.print(events.tilt ? '1' : '0');
  Serial.print('\t');
  Serial.print(events.sixD ? '1' : '0');
  Serial.print('\t');
  Serial.print(events.significantMotion ? '1' : '0');
  Serial.print('\t');
  Serial.print(fifoLevel);
  Serial.print('/');
  Serial.print(fifoFull ? '1' : '0');
  Serial.print('/');
  Serial.print(fifoOverrun ? '1' : '0');
  Serial.println();

  /* raw FIFO tag peek - the SFLP results travel through the FIFO stream */
  if (fifoLevel > 0) {
    uint8_t tag = 0;
    uint8_t payload[6] = {0};
    if (imu.readFifoTag(&tag, payload) == LSM6DSV16B_OK) {
      Serial.print(F("       FIFO tag 0x"));
      Serial.print(tag, HEX);
      Serial.print(F(" : "));
      for (uint8_t i = 0; i < 6; i++) {
        Serial.print(payload[i]);
        Serial.print(' ');
      }
      Serial.println();
    }
  }
}
