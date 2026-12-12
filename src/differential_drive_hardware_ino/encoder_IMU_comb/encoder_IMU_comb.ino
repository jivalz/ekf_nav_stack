#include <Arduino.h>
#include <Wire.h>
#include "soc/gpio_struct.h"
#include "soc/gpio_reg.h"

// ================= ROBOT PHYSICAL PARAMETERS =================
#define WHEEL_RADIUS_M  0.0367f   // r: Calibrated wheel radius in metres
#define TRACK_WIDTH_M   0.239f    // s: Calibrated track width in metres
#define ENCODER_PPR     3510.0f   // Pulses per output shaft revolution (1x decoding)
#define MAX_MOTOR_RPM   60.0f     // Rated RPM at 12V

// ================= MOTOR 1 (LEFT) PINOUT =====================
#define M1_PWM_PIN      18
#define M1_DIR_PIN      13
#define M1_ENC_A        32        // GPIO Bank 1 (>=32)
#define M1_ENC_B        33        // GPIO Bank 1 (>=32)

// ================= MOTOR 2 (RIGHT) PINOUT ====================
#define M2_PWM_PIN      4
#define M2_DIR_PIN      15
#define M2_ENC_A        27        // GPIO Bank 0 (<32)
#define M2_ENC_B        26        // GPIO Bank 0 (<32)

// ================= IMU PINOUTS & CONFIG ======================
#define SDA_PIN         21
#define SCL_PIN         22
#define INT_PIN         19
#define MPU_ADDR        0x68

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

const float GYRO_LSB_PER_DPS = 65.5f;     // +-500 dps
const float ACCEL_LSB_PER_G  = 16384.0f;  // +-2 g
const int   CAL_SAMPLES      = 500;       // 5 s at 100 Hz
const float DEADBAND_DPS     = 0.05f;     // Ignore tiny residual rate

float gyroBias[3] = {0, 0, 0};
volatile float imuYawDeg = 0.0f;          // Pure IMU Yaw (degrees)

// ================= CONTROL LAW GAINS =========================
#define DEADZONE_L      8.0f      // Measured Left breakaway PWM
#define DEADZONE_R      11.0f     // Measured Right breakaway PWM

const float K_FF_L = (255.0f - DEADZONE_L) / MAX_MOTOR_RPM;
const float K_FF_R = (255.0f - DEADZONE_R) / MAX_MOTOR_RPM;

float Kp = 2.0f;                  // Proportional velocity gain
float Ki = 10.0f;                 // Integral velocity gain
float K_sync = 0.25f;             // Cross-coupled tick synchronization gain
#define INTEGRAL_MAX    60.0f     // Anti-windup clamp (in PWM units)
#define SYNC_MAX_PWM    30.0f     // Max PWM trim allowed from tick sync

// ================= TIMING & PWM SETTINGS =====================
#define PWM_FREQ        20000
#define PWM_RES         8
#define SAMPLE_TIME_MS  20        // 20ms (50Hz)
#define ZERO_TIMEOUT_US 150000    // 150ms timeout
// =============================================================

enum ControlMode {
  MODE_STOP,
  MODE_RAW_PWM,
  MODE_VELOCITY_PI
};

ControlMode currentMode = MODE_STOP;

struct WheelState {
  volatile long pos = 0;
  volatile uint32_t lastPulseUs = 0;
  volatile int dir = 1;
  
  long prevPos = 0;
  uint32_t prevSyncUs = 0;
  
  float rpm_MT = 0.0f;
  float omega_rad_s = 0.0f;
  
  float targetRpm = 0.0f;
  float integralTerm = 0.0f;
  int rawPwm = 0;
  int appliedPwm = 0;

  long syncStartPos = 0;
};

WheelState encL, encR;
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

float x_pos = 0.0f;
float y_pos = 0.0f;
float theta_rad = 0.0f;           // Pure Wheel Odometry Heading (radians)
float V_body = 0.0f;
float W_body = 0.0f;

uint32_t prevSampleTimeUs = 0;

// ---- IMU Interrupt shared state ----
portMUX_TYPE imuMux = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t isrTimeUs = 0;
volatile uint32_t isrCount  = 0;
uint32_t handledCount = 0;
uint32_t lastSampleUs = 0;
uint32_t i2cFails = 0;

// -------------------- ISRs FOR MOTOR 1, 2 & IMU --------------
void IRAM_ATTR isrMotor1() {
  uint32_t nowUs = micros();
  int bState = (REG_READ(GPIO_IN1_REG) >> (M1_ENC_B - 32)) & 0x1;
  int d = (bState == 0) ? 1 : -1; 

  portENTER_CRITICAL_ISR(&mux);
  encL.lastPulseUs = nowUs;
  encL.pos += d;
  encL.dir = d;
  portEXIT_CRITICAL_ISR(&mux);
}

void IRAM_ATTR isrMotor2() {
  uint32_t nowUs = micros();
  int bState = (REG_READ(GPIO_IN_REG) >> M2_ENC_B) & 0x1;
  int d = (bState == 0) ? 1 : -1;

  portENTER_CRITICAL_ISR(&mux);
  encR.lastPulseUs = nowUs;
  encR.pos += d;
  encR.dir = d;
  portEXIT_CRITICAL_ISR(&mux);
}

void IRAM_ATTR onImuInt() {
  portENTER_CRITICAL_ISR(&imuMux);
  isrTimeUs = micros();
  isrCount++;
  portEXIT_CRITICAL_ISR(&imuMux);
}

// -------------------- IMU I2C FUNCTIONS ----------------------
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

bool readImu(float *v) {
  uint8_t b[14];
  if (!readRegs(REG_ACCEL_XOUT_H, b, 14)) return false;
  auto s16 = [&](int i) { return (int16_t)((b[i] << 8) | b[i + 1]); };
  v[0] = s16(0)  / ACCEL_LSB_PER_G;
  v[1] = s16(2)  / ACCEL_LSB_PER_G;
  v[2] = s16(4)  / ACCEL_LSB_PER_G;
  v[3] = s16(8)  / GYRO_LSB_PER_DPS;
  v[4] = s16(10) / GYRO_LSB_PER_DPS;
  v[5] = s16(12) / GYRO_LSB_PER_DPS;
  return true;
}

void initMpu() {
  writeReg(REG_PWR_MGMT_1, 0x80); delay(100);
  writeReg(REG_PWR_MGMT_1, 0x01); delay(50);
  writeReg(REG_CONFIG, 0x03);
  writeReg(REG_SMPLRT_DIV, 9);
  writeReg(REG_GYRO_CONFIG, 0x08);
  writeReg(REG_ACCEL_CONFIG, 0x00);
  writeReg(REG_ACCEL_CFG2, 0x03);
  writeReg(REG_INT_PIN_CFG, 0x00);
  writeReg(REG_INT_ENABLE, 0x01);
  delay(100);
}

bool newSample(uint32_t &tUs) {
  uint32_t t, c;
  portENTER_CRITICAL(&imuMux);
  t = isrTimeUs;
  c = isrCount;
  portEXIT_CRITICAL(&imuMux);
  if (c == handledCount) return false;
  handledCount = c;
  tUs = t;
  return true;
}

void calibrateGyro() {
  while (true) {
    Serial.println("Calibrating gyro: keep the board still...");
    delay(1000);
    double sum[3] = {0, 0, 0}, sumSq[3] = {0, 0, 0};
    int n = 0;
    while (n < CAL_SAMPLES) {
      uint32_t t;
      if (newSample(t)) {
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
    if (stdMax < 0.5f) {
      Serial.println("Gyro calibration complete.");
      return;
    }
    Serial.println("Board moved during calibration, retrying.");
  }
}

void recoverI2c() {
  Wire.end();
  delay(5);
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);
}

// -------------------- MOTOR CONTROL ---------------------------
void setMotors(int pwmL, int pwmR) {
  pwmL = constrain(pwmL, -255, 255);
  pwmR = constrain(pwmR, -255, 255);
  encL.appliedPwm = pwmL;
  encR.appliedPwm = pwmR;

  digitalWrite(M1_DIR_PIN, (pwmL >= 0) ? LOW : HIGH);
  digitalWrite(M2_DIR_PIN, (pwmR >= 0) ? LOW : HIGH);

  #if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
    ledcWrite(M1_PWM_PIN, abs(pwmL));
    ledcWrite(M2_PWM_PIN, abs(pwmR));
  #else
    ledcWrite(0, abs(pwmL));
    ledcWrite(1, abs(pwmR));
  #endif
}

void stopAll() {
  currentMode = MODE_STOP;
  encL.targetRpm = 0.0f;
  encR.targetRpm = 0.0f;
  encL.integralTerm = 0.0f;
  encR.integralTerm = 0.0f;
  setMotors(0, 0);
}

void handleSerialCommands() {
  if (Serial.available() > 0) {
    String input = Serial.readStringUntil('\n');
    input.trim();
    if (input.length() == 0) return;

    if (input == "0") {
      stopAll();
      return;
    }

    char cmd = tolower(input.charAt(0));

    if (cmd == 'z') {
      portENTER_CRITICAL(&mux);
      encL.pos = 0;
      encR.pos = 0;
      portEXIT_CRITICAL(&mux);
      encL.prevPos = 0;
      encR.prevPos = 0;
      x_pos = 0.0f;
      y_pos = 0.0f;
      theta_rad = 0.0f;
      imuYawDeg = 0.0f;
      return;
    }

    long curL, curR;
    portENTER_CRITICAL(&mux);
    curL = encL.pos;
    curR = encR.pos;
    portEXIT_CRITICAL(&mux);

    if (cmd == 'r') {
      String args = input.substring(1);
      int comma = args.indexOf(',');
      if (comma > 0) {
        encL.targetRpm = args.substring(0, comma).toFloat();
        encR.targetRpm = args.substring(comma + 1).toFloat();
      } else {
        float r = args.toFloat();
        encL.targetRpm = r;
        encR.targetRpm = r;
      }
      encL.syncStartPos = curL;
      encR.syncStartPos = curR;
      encL.integralTerm = 0.0f;
      encR.integralTerm = 0.0f;
      currentMode = MODE_VELOCITY_PI;
      return;
    }

    if (cmd == 'v') {
      String args = input.substring(1);
      int comma = args.indexOf(',');
      if (comma > 0) {
        float targetVb = args.substring(0, comma).toFloat();
        float targetWb = args.substring(comma + 1).toFloat();

        float vL = targetVb + (0.5f * TRACK_WIDTH_M * targetWb);
        float vR = targetVb - (0.5f * TRACK_WIDTH_M * targetWb);

        encL.targetRpm = (vL / (2.0f * PI * WHEEL_RADIUS_M)) * 60.0f;
        encR.targetRpm = (vR / (2.0f * PI * WHEEL_RADIUS_M)) * 60.0f;
        encL.syncStartPos = curL;
        encR.syncStartPos = curR;
        encL.integralTerm = 0.0f;
        encR.integralTerm = 0.0f;
        currentMode = MODE_VELOCITY_PI;
      }
      return;
    }

    String pwmArgs = (cmd == 'p') ? input.substring(1) : input;
    int commaIdx = pwmArgs.indexOf(',');
    if (commaIdx > 0) {
      encL.rawPwm = pwmArgs.substring(0, commaIdx).toInt();
      encR.rawPwm = pwmArgs.substring(commaIdx + 1).toInt();
    } else {
      int pwmBoth = pwmArgs.toInt();
      encL.rawPwm = pwmBoth;
      encR.rawPwm = pwmBoth;
    }
    currentMode = MODE_RAW_PWM;
    setMotors(encL.rawPwm, encR.rawPwm);
  }
}

// Exact working PI law from your calibrated sketch (w.targetRpm - w.rpm_MT)
float computeWheelPI(WheelState &w, float deadzone, float k_ff, float dtSec) {
  if (abs(w.targetRpm) < 0.05f) {
    w.integralTerm = 0.0f;
    return 0.0f;
  }

  float sign = (w.targetRpm > 0.0f) ? 1.0f : -1.0f;
  float u_ff = (deadzone * sign) + (k_ff * w.targetRpm);

  float err = w.targetRpm - w.rpm_MT;
  w.integralTerm += Ki * err * dtSec;
  w.integralTerm = constrain(w.integralTerm, -INTEGRAL_MAX, INTEGRAL_MAX);

  return u_ff + (Kp * err) + w.integralTerm;
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(5);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);

  pinMode(M1_ENC_A, INPUT_PULLUP);
  pinMode(M1_ENC_B, INPUT_PULLUP);
  pinMode(M2_ENC_A, INPUT_PULLUP);
  pinMode(M2_ENC_B, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(M1_ENC_A), isrMotor1, RISING);
  attachInterrupt(digitalPinToInterrupt(M2_ENC_A), isrMotor2, RISING);

  pinMode(M1_DIR_PIN, OUTPUT);
  pinMode(M2_DIR_PIN, OUTPUT);

  #if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
    ledcAttach(M1_PWM_PIN, PWM_FREQ, PWM_RES);
    ledcAttach(M2_PWM_PIN, PWM_FREQ, PWM_RES);
  #else
    ledcSetup(0, PWM_FREQ, PWM_RES);
    ledcAttachPin(M1_PWM_PIN, 0);
    ledcSetup(1, PWM_FREQ, PWM_RES);
    ledcAttachPin(M2_PWM_PIN, 1);
  #endif

  stopAll();

  // Initialize and Calibrate MPU-6500
  uint8_t who = 0;
  readRegs(REG_WHO_AM_I, &who, 1);
  if (who != 0x70 && who != 0x71 && who != 0x68) {
    Serial.println("MPU not found. Check wiring/power.");
    while (true) delay(1000);
  }

  pinMode(INT_PIN, INPUT_PULLDOWN);
  attachInterrupt(digitalPinToInterrupt(INT_PIN), onImuInt, RISING);
  initMpu();

  delay(200);
  if (isrCount == 0) {
    Serial.println("No INT pulses on GPIO19. Check the INT wire.");
    while (true) delay(1000);
  }

  calibrateGyro();

  uint32_t t;
  while (!newSample(t)) {}
  lastSampleUs = t;
  imuYawDeg = 0.0f;

  uint32_t now = micros();
  prevSampleTimeUs = now;
  encL.prevSyncUs = now;
  encR.prevSyncUs = now;
}

void loop() {
  handleSerialCommands();

  // 1. FAST LOOP: Integrate IMU Gyro at 100Hz
  uint32_t tImu;
  if (newSample(tImu)) {
    float v[6];
    if (readImu(v)) {
      i2cFails = 0;
      float dtImu = (uint32_t)(tImu - lastSampleUs) * 1e-6f;
      lastSampleUs = tImu;
      if (dtImu > 0 && dtImu <= 0.1f) {
        float rateZ = v[5] - gyroBias[2];
        if (fabsf(rateZ) >= DEADBAND_DPS) {
          imuYawDeg += rateZ * dtImu;
          if (imuYawDeg > 180.0f)  imuYawDeg -= 360.0f;
          if (imuYawDeg < -180.0f) imuYawDeg += 360.0f;
        }
      }
    } else {
      if (++i2cFails >= 5) {
        recoverI2c();
        i2cFails = 0;
      }
    }
  }

  // 2. 50Hz LOOP: Odometry & Motor Control
  uint32_t currentTimeUs = micros();

  if ((currentTimeUs - prevSampleTimeUs) >= (SAMPLE_TIME_MS * 1000UL)) {
    float dtSec = (currentTimeUs - prevSampleTimeUs) / 1000000.0f;
    
    long posL, posR;
    uint32_t pulseUsL, pulseUsR;

    portENTER_CRITICAL(&mux);
    posL = encL.pos;
    pulseUsL = encL.lastPulseUs;
    posR = encR.pos;
    pulseUsR = encR.lastPulseUs;
    portEXIT_CRITICAL(&mux);

    long dTicksL = posL - encL.prevPos;
    long dTicksR = posR - encR.prevPos;

    // STEP A: M/T Velocity Calculation (Exact match to your working sketch)
    bool stoppedL = (currentTimeUs - pulseUsL) > ZERO_TIMEOUT_US;
    uint32_t syncUsL = pulseUsL - encL.prevSyncUs;
    encL.rpm_MT = (!stoppedL && dTicksL != 0 && syncUsL > 0) 
                  ? (dTicksL * 60.0f * 1000000.0f) / (ENCODER_PPR * syncUsL) : 0.0f;
    encL.omega_rad_s = -encL.rpm_MT * (2.0f * PI / 60.0f);

    bool stoppedR = (currentTimeUs - pulseUsR) > ZERO_TIMEOUT_US;
    uint32_t syncUsR = pulseUsR - encR.prevSyncUs;
    encR.rpm_MT = (!stoppedR && dTicksR != 0 && syncUsR > 0) 
                  ? (dTicksR * 60.0f * 1000000.0f) / (ENCODER_PPR * syncUsR) : 0.0f;
    encR.omega_rad_s = -encR.rpm_MT * (2.0f * PI / 60.0f);

    V_body = (WHEEL_RADIUS_M * 0.5f) * (encL.omega_rad_s + encR.omega_rad_s);
    W_body = (WHEEL_RADIUS_M / TRACK_WIDTH_M) * (encL.omega_rad_s - encR.omega_rad_s);

    // STEP B: Exact RK2 Midpoint Pose Integration
    float distPerTick = (2.0f * PI * WHEEL_RADIUS_M) / ENCODER_PPR;
    float dL = -dTicksL * distPerTick;
    float dR = -dTicksR * distPerTick;

    float dCenter = 0.5f * (dR + dL);
    float dTheta  = (dL - dR) / TRACK_WIDTH_M;

    float thetaMid = theta_rad + (0.5f * dTheta);

    x_pos     += dCenter * cosf(thetaMid);
    y_pos     += dCenter * sinf(thetaMid);
    theta_rad += dTheta;

    if (theta_rad > PI)  theta_rad -= 2.0f * PI;
    if (theta_rad < -PI) theta_rad += 2.0f * PI;

    // STEP C: Closed-Loop PI + Feedforward + Generalized Ratio Tick-Sync
    if (currentMode == MODE_VELOCITY_PI) {
      float uL = computeWheelPI(encL, DEADZONE_L, K_FF_L, dtSec);
      float uR = computeWheelPI(encR, DEADZONE_R, K_FF_R, dtSec);

      float absTargetL = abs(encL.targetRpm);
      float absTargetR = abs(encR.targetRpm);
      float maxTarget  = max(absTargetL, absTargetR);

      // Generalized Cross-Coupled Sync for ANY (V, W) combination where both wheels move
      if (absTargetL > 0.05f && absTargetR > 0.05f) {
        float magL = (float)abs(posL - encL.syncStartPos);
        float magR = (float)abs(posR - encR.syncStartPos);

        // Cross-multiplied ratio error: 0 when magL/magR == absTargetL/absTargetR
        // Reduces to exact (magL - magR) when absTargetL == absTargetR!
        float magDiff = (magL * absTargetR - magR * absTargetL) / maxTarget;
        float syncTrim = constrain(K_sync * magDiff, -SYNC_MAX_PWM, SYNC_MAX_PWM);

        float signL = (encL.targetRpm > 0.0f) ? 1.0f : -1.0f;
        float signR = (encR.targetRpm > 0.0f) ? 1.0f : -1.0f;

        uL -= syncTrim * signL;
        uR += syncTrim * signR;
      }

      setMotors((int)roundf(uL), (int)roundf(uR));
    }

    encL.prevPos = posL;
    encR.prevPos = posR;
    if (dTicksL != 0) encL.prevSyncUs = pulseUsL;
    if (dTicksR != 0) encR.prevSyncUs = pulseUsR;
    prevSampleTimeUs = currentTimeUs;

    // SERIAL TELEMETRY OUTPUT (Odom vs IMU Comparison)
    Serial.print("Deg_Odom:"); Serial.print(theta_rad * 180.0f / PI, 1);
    Serial.print(",Deg_IMU:"); Serial.print(imuYawDeg, 1);
    Serial.print(",X:");       Serial.print(x_pos, 3);
    Serial.print(",Y:");       Serial.print(y_pos, 3);
    Serial.print(",Vb:");      Serial.print(V_body, 3);
    Serial.print(",Wb:");      Serial.println(W_body, 3);
  }
}