// MPU-6500 on ESP32: interrupt-driven gyro sampling + bias calibration + integrated yaw
// Wiring: VCC->3V3, GND->GND, SDA->GPIO21, SCL->GPIO22, AD0->GND, INT->GPIO19
#include <Wire.h>

#define SDA_PIN  21
#define SCL_PIN  22
#define INT_PIN  19
#define MPU_ADDR 0x68

// Registers
#define REG_SMPLRT_DIV   0x19
#define REG_CONFIG       0x1A
#define REG_GYRO_CONFIG  0x1B
#define REG_ACCEL_CONFIG 0x1C
#define REG_ACCEL_CFG2   0x1D
#define REG_INT_PIN_CFG  0x37
#define REG_INT_ENABLE   0x38
#define REG_ACCEL_XOUT_H 0x3B
#define REG_PWR_MGMT_1   0x6B
#define REG_WHO_AM_I     0x75

// Scales for the ranges configured below
const float GYRO_LSB_PER_DPS = 65.5f;     // +-500 dps
const float ACCEL_LSB_PER_G  = 16384.0f;  // +-2 g

const int   CAL_SAMPLES  = 500;           // 5 s at 100 Hz
const float DEADBAND_DPS = 0.05f;         // ignore tiny residual rate

float gyroBias[3] = {0, 0, 0};            // dps
float yawDeg = 0;

// ---- Interrupt shared state ----
portMUX_TYPE imuMux = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t isrTimeUs = 0;          // time of the latest data-ready pulse
volatile uint32_t isrCount  = 0;          // number of pulses so far

uint32_t handledCount = 0;                // pulses we have processed
uint32_t lastSampleUs = 0;                // timestamp of previous processed sample
uint32_t missedSamples = 0;
uint32_t lastPrintMs = 0;

void IRAM_ATTR onImuInt() {
  portENTER_CRITICAL_ISR(&imuMux);
  isrTimeUs = micros();
  isrCount++;
  portEXIT_CRITICAL_ISR(&imuMux);
}

void writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

bool readRegs(uint8_t reg, uint8_t *buf, size_t len) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)len) != len) return false;
  for (size_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}

// Fills v[0..5] = ax, ay, az (g), gx, gy, gz (dps, bias NOT removed)
bool readImu(float *v) {
  uint8_t b[14];
  if (!readRegs(REG_ACCEL_XOUT_H, b, 14)) return false;
  auto s16 = [&](int i) { return (int16_t)((b[i] << 8) | b[i + 1]); };
  v[0] = s16(0)  / ACCEL_LSB_PER_G;
  v[1] = s16(2)  / ACCEL_LSB_PER_G;
  v[2] = s16(4)  / ACCEL_LSB_PER_G;
  // b[6..7] is temperature
  v[3] = s16(8)  / GYRO_LSB_PER_DPS;
  v[4] = s16(10) / GYRO_LSB_PER_DPS;
  v[5] = s16(12) / GYRO_LSB_PER_DPS;
  return true;
}

void initMpu() {
  writeReg(REG_PWR_MGMT_1, 0x80);   // reset
  delay(100);
  writeReg(REG_PWR_MGMT_1, 0x01);   // wake, PLL clock from gyro X
  delay(50);
  writeReg(REG_CONFIG, 0x03);       // gyro DLPF ~41 Hz, 1 kHz internal rate
  writeReg(REG_SMPLRT_DIV, 9);      // 1 kHz / (1+9) = 100 Hz
  writeReg(REG_GYRO_CONFIG, 0x08);  // +-500 dps
  writeReg(REG_ACCEL_CONFIG, 0x00); // +-2 g
  writeReg(REG_ACCEL_CFG2, 0x03);   // accel DLPF ~44 Hz
  writeReg(REG_INT_PIN_CFG, 0x00);  // INT: active high, push-pull, 50 us pulse
  writeReg(REG_INT_ENABLE, 0x01);   // RAW_RDY_EN: pulse on every new sample
  delay(100);
}

// Returns true if a new data-ready pulse has arrived since the last call.
// tUs receives that pulse's timestamp; skipped receives pulses we missed.
bool newSample(uint32_t &tUs, uint32_t &skipped) {
  uint32_t t, c;
  portENTER_CRITICAL(&imuMux);
  t = isrTimeUs;
  c = isrCount;
  portEXIT_CRITICAL(&imuMux);

  if (c == handledCount) return false;
  skipped = c - handledCount - 1;   // pulses beyond the one we are handling
  handledCount = c;
  tUs = t;
  return true;
}

// Average gyro readings while the robot is perfectly still.
// Repeats if the board was moved during calibration.
void calibrateGyro() {
  while (true) {
    Serial.println("Calibrating gyro: keep the board still...");
    delay(1000);

    double sum[3] = {0, 0, 0}, sumSq[3] = {0, 0, 0};
    int n = 0;
    while (n < CAL_SAMPLES) {
      uint32_t t, skipped;
      if (newSample(t, skipped)) {
        float v[6];
        if (readImu(v)) {
          for (int i = 0; i < 3; i++) {
            float g = v[3 + i];
            sum[i]   += g;
            sumSq[i] += g * g;
          }
          n++;
        }
      }
    }

    float stdMax = 0;
    for (int i = 0; i < 3; i++) {
      float mean = sum[i] / n;
      float var  = sumSq[i] / n - mean * mean;
      float sd   = sqrtf(var > 0 ? var : 0);
      gyroBias[i] = mean;
      if (sd > stdMax) stdMax = sd;
    }

    if (stdMax < 0.5f) {  // dps; larger means it moved
      Serial.printf("Bias (dps): X=%.4f Y=%.4f Z=%.4f  (noise sd max %.3f)\n",
                    gyroBias[0], gyroBias[1], gyroBias[2], stdMax);
      return;
    }
    Serial.println("Board moved during calibration, retrying.");
  }
}

uint32_t i2cFails = 0;        // consecutive failures
uint32_t i2cErrorsTotal = 0;  // running total

void recoverI2c() {
  Wire.end();
  delay(5);
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);
}

void setup() {
  
  Serial.begin(115200);
  delay(500);
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);

  uint8_t who = 0;
  readRegs(REG_WHO_AM_I, &who, 1);
  Serial.printf("WHO_AM_I: 0x%02X\n", who);
  if (who != 0x70 && who != 0x71 && who != 0x68) {
    Serial.println("MPU not found. Check wiring/power.");
    while (true) delay(1000);
  }

  pinMode(INT_PIN, INPUT_PULLDOWN);
  attachInterrupt(digitalPinToInterrupt(INT_PIN), onImuInt, RISING);

  initMpu();

  // Verify that interrupt pulses are actually arriving
  delay(200);
  if (isrCount == 0) {
    Serial.println("No INT pulses on GPIO19. Check the INT wire.");
    while (true) delay(1000);
  }

  calibrateGyro();

  // Discard backlog and start timing from the next fresh sample
  uint32_t t, skipped;
  while (!newSample(t, skipped)) {}
  lastSampleUs = t;
  yawDeg = 0;
  Serial.println("Running. Yaw starts at 0.");
}

void loop() {
  uint32_t t, skipped;
  if (!newSample(t, skipped)) return;
  missedSamples += skipped;

  float v[6];
  if (!readImu(v)) {
    i2cErrorsTotal++;
    if (++i2cFails >= 5) {      // 5 failures in a row: restart the bus
      recoverI2c();
      i2cFails = 0;
    }
    return;                     // lastSampleUs not updated, so next dt covers the gap
  }
  i2cFails = 0;

  float dt = (uint32_t)(t - lastSampleUs) * 1e-6f;
  lastSampleUs = t;
  if (dt <= 0 || dt > 0.1f) return;

  float rateZ = v[5] - gyroBias[2];
  if (fabsf(rateZ) < DEADBAND_DPS) rateZ = 0;

  yawDeg += rateZ * dt;
  if (yawDeg > 180.0f)  yawDeg -= 360.0f;
  if (yawDeg < -180.0f) yawDeg += 360.0f;

  if (millis() - lastPrintMs >= 50) {
    lastPrintMs = millis();
    Serial.printf("yaw_deg:%.2f rate_dps:%.2f missed:%u i2c_err:%u\n",
                  yawDeg, rateZ, missedSamples, i2cErrorsTotal);
  }
}