#include <Arduino.h>
#include <Wire.h>
#include "soc/gpio_struct.h"
#include "soc/gpio_reg.h"

// =====================================================================
// full_lower_log.ino  --  TEST/LOGGING BUILD of full_lower.ino
// Control law, EKF and gains are IDENTICAL to full_lower.ino.
// Added only (all marked [LOG]):
//   1. CSV telemetry line at 50 Hz with time stamp and all signals
//   2. pure-odometry x_odom, y_odom (for the square / L-path test)
//   3. gyro bias and noise printed after calibration
//   4. slip-gate flag in the log
//   5. compile switch USE_SINGLE_LINE_FF (Test 2b only, default 0)
// Run at 921600 baud if the USB-serial adapter allows it (else 115200).
// =====================================================================
#define LOG_BAUD            921600   // [LOG] set to 115200 if 921600 fails
#define USE_SINGLE_LINE_FF  0        // [LOG] 1 = old single-line feed-forward (Test 2b only)

// ================= ROBOT PHYSICAL PARAMETERS =================
#define WHEEL_RADIUS_M  0.0367f   // r: Calibrated wheel radius in metres
#define TRACK_WIDTH_M   0.239f    // s: Calibrated track width in metres
#define ENCODER_PPR     3510.0f   // Pulses per output shaft revolution (1x decoding)
#define MAX_MOTOR_RPM   60.0f     // Rated RPM at 12V

// ================= MOTOR PINOUTS =====================
#define M1_PWM_PIN      18
#define M1_DIR_PIN      13
#define M1_ENC_A        32        // GPIO Bank 1
#define M1_ENC_B        33        // GPIO Bank 1

#define M2_PWM_PIN      4
#define M2_DIR_PIN      15
#define M2_ENC_A        27        // GPIO Bank 0
#define M2_ENC_B        26        // GPIO Bank 0

// ================= IMU PINOUTS & CONFIG ======================
#define SDA_PIN         21
#define SCL_PIN         22
#define INT_PIN         19
#define MPU_ADDR        0x68
#define IMU_Z_SIGN      1.0f      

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

const float GYRO_LSB_PER_DPS = 65.5f;     
const float ACCEL_LSB_PER_G  = 16384.0f;  
const int   CAL_SAMPLES      = 500;       
const float DEADBAND_DPS     = 0.05f;     

float gyroBias[3] = {0, 0, 0};
float imuRawYawDeg = 0.0f;                
float imuDeltaRadAccum = 0.0f;            
uint32_t imuSamplesInWindow = 0;

// ================= INNER-LOOP WHEEL PI GAINS =================
float Kp = 0.8f;                  
float Ki = 5.0f;                 
#define INTEGRAL_MAX    60.0f     

// Set to 0.95f so feedforward provides 95% of effort and PI smoothly closes the final 5%
#define FF_TRIM  0.95f  

// ================= OUTER-LOOP EKF HEADING PD GAINS ===========
float Kp_theta = 9.0f;            
float Kd_theta = 0.3f;           
#define MAX_W_CORR      2.0f      
#define HEADING_DEADBAND_RAD 0.005f 

// ================= EKF COVARIANCE & NOISE TUNING =============
float P[3][3] = {
  {0.0f, 0.0f, 0.0f},
  {0.0f, 0.0f, 0.0f},
  {0.0f, 0.0f, 0.0f}
};

const float Q_DIST_ERR  = 0.002f; 
const float Q_DRIFT_ERR = 0.05f; 
const float Q_TURN_ERR  = 0.080f; 
const float R_IMU_DELTA = 0.000005f; 

// ================= TIMING & PWM SETTINGS =====================
#define PWM_FREQ        20000
#define PWM_RES         8
#define SAMPLE_TIME_MS  20        
#define ZERO_TIMEOUT_US 150000    

// ================= STATE STRUCTURES (Must be defined early) ==
enum ControlMode {
  MODE_STOP,
  MODE_RAW_PWM,
  MODE_INNER_RPM,      
  MODE_CASCADED_EKF    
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
};

WheelState encL, encR;
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

// Fused EKF Pose State
float x_ekf = 0.0f;
float y_ekf = 0.0f;
float theta_ekf = 0.0f;
float theta_odom_only = 0.0f;
float x_odom = 0.0f;              // [LOG] pure encoder odometry position
float y_odom = 0.0f;              // [LOG]
int   slipFlag = 0;               // [LOG] 1 when the slip gate fired this tick
float gyroSdMax = 0.0f;           // [LOG] max gyro std-dev from calibration (deg/s)

// Outer-loop targets
float cmdVb = 0.0f;               
float cmdWb = 0.0f;               
float targetThetaRad = 0.0f;      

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

// -------------------- HELPER FUNCTIONS ----------------------
float wrapToPi(float angleRad) {
  while (angleRad > PI)  angleRad -= 2.0f * PI;
  while (angleRad < -PI) angleRad += 2.0f * PI;
  return angleRad;
}

// -------------------- 3-SEGMENT PIECEWISE FEEDFORWARD ---------
float getFeedforwardPWM_L(float targetRpm) {
  float r = fabsf(targetRpm);
  if (r < 0.05f) return 0.0f;

  float pwm = 0.0f;
  if (r <= 14.5f) {
    pwm = 7.0f + (r / 14.5f) * (40.0f - 7.0f);
  } else if (r <= 43.3f) {
    pwm = 40.0f + ((r - 14.5f) / (43.3f - 14.5f)) * (140.0f - 40.0f);
  } else {
    pwm = 140.0f + ((r - 43.3f) / (73.0f - 43.3f)) * (255.0f - 140.0f);
  }

  pwm *= FF_TRIM;
  if (pwm < 7.0f) pwm = 7.0f; // Ensure breakaway clearance
  return (targetRpm > 0.0f) ? pwm : -pwm;
}

float getFeedforwardPWM_R(float targetRpm) {
  float r = fabsf(targetRpm);
  if (r < 0.05f) return 0.0f;

  float pwm = 0.0f;
  if (r <= 10.8f) {
    pwm = 11.0f + (r / 10.8f) * (40.0f - 11.0f);
  } else if (r <= 38.3f) {
    pwm = 40.0f + ((r - 10.8f) / (38.3f - 10.8f)) * (140.0f - 40.0f);
  } else {
    pwm = 140.0f + ((r - 38.3f) / (67.0f - 38.3f)) * (255.0f - 140.0f);
  }

  pwm *= FF_TRIM;
  if (pwm < 11.0f) pwm = 11.0f; // Ensure breakaway clearance
  return (targetRpm > 0.0f) ? pwm : -pwm;
}

// -------------------- WHEEL PI CONTROLLER --------------------
float computeWheelPI(WheelState &w, bool isLeft, float dtSec) {
  if (fabsf(w.targetRpm) < 0.05f) {
    w.integralTerm = 0.0f;
    return 0.0f;
  }

#if USE_SINGLE_LINE_FF
  // [LOG] Old single-line model from full_encoder.ino: u = DZ + (255-DZ)/60 * rpm
  float dz   = isLeft ? 8.0f : 11.0f;
  float sgn  = (w.targetRpm > 0.0f) ? 1.0f : -1.0f;
  float u_ff = dz * sgn + ((255.0f - dz) / MAX_MOTOR_RPM) * w.targetRpm;
#else
  float u_ff = isLeft ? getFeedforwardPWM_L(w.targetRpm) : getFeedforwardPWM_R(w.targetRpm);
#endif

  float err = w.targetRpm - w.rpm_MT;
  w.integralTerm += Ki * err * dtSec;
  w.integralTerm = constrain(w.integralTerm, -INTEGRAL_MAX, INTEGRAL_MAX);

  return u_ff + (Kp * err) + w.integralTerm;
}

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
      gyroSdMax = stdMax;
      Serial.printf("# Gyro calibration complete. bias_z=%.4f dps  sd_max=%.4f dps  samples=%d\n",
                    gyroBias[2], stdMax, n);   // [LOG]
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
  cmdVb = 0.0f;
  cmdWb = 0.0f;
  encL.targetRpm = 0.0f;
  encR.targetRpm = 0.0f;
  encL.integralTerm = 0.0f;
  encR.integralTerm = 0.0f;
  setMotors(0, 0);
}

void resetEkfState() {
  portENTER_CRITICAL(&mux);
  encL.pos = 0;
  encR.pos = 0;
  portEXIT_CRITICAL(&mux);
  encL.prevPos = 0;
  encR.prevPos = 0;

  x_ekf = 0.0f;
  y_ekf = 0.0f;
  theta_ekf = 0.0f;
  theta_odom_only = 0.0f;
  x_odom = 0.0f;                  // [LOG]
  y_odom = 0.0f;                  // [LOG]
  targetThetaRad = 0.0f;
  imuRawYawDeg = 0.0f;
  imuDeltaRadAccum = 0.0f;
  imuSamplesInWindow = 0;

  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      P[i][j] = 0.0f;
    }
  }
}

// -------------------- SERIAL COMMAND PARSER ------------------
void handleSerialCommands() {
  if (Serial.available() > 0) {
    String input = Serial.readStringUntil('\n');
    input.trim();
    if (input.length() == 0) return;

    if (input == "0") {
      stopAll();
      return;
    }

    String lower = input;
    lower.toLowerCase();

    // Live Gain Tuning Commands
    if (lower.startsWith("kpt")) {
      Kp_theta = input.substring(3).toFloat();
      return;
    }
    if (lower.startsWith("kdt")) {
      Kd_theta = input.substring(3).toFloat();
      return;
    }
    if (lower.startsWith("kp")) {
      Kp = input.substring(2).toFloat();
      return;
    }
    if (lower.startsWith("ki")) {
      Ki = input.substring(2).toFloat();
      return;
    }

    char cmd = lower.charAt(0);

    if (cmd == 'z') {
      resetEkfState();
      return;
    }

    if (cmd == 'v') {
      String args = input.substring(1);
      int comma = args.indexOf(',');
      if (comma > 0) {
        cmdVb = args.substring(0, comma).toFloat();
        cmdWb = args.substring(comma + 1).toFloat();

        if (currentMode != MODE_CASCADED_EKF) {
          targetThetaRad = theta_ekf;
          encL.integralTerm = 0.0f;
          encR.integralTerm = 0.0f;
        }
        currentMode = MODE_CASCADED_EKF;
      }
      return;
    }

    if (cmd == 'h') {
      float targetDeg = input.substring(1).toFloat();
      cmdVb = 0.0f;
      cmdWb = 0.0f;
      targetThetaRad = wrapToPi(targetDeg * (PI / 180.0f));
      if (currentMode != MODE_CASCADED_EKF) {
        encL.integralTerm = 0.0f;
        encR.integralTerm = 0.0f;
      }
      currentMode = MODE_CASCADED_EKF;
      return;
    }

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
      encL.integralTerm = 0.0f;
      encR.integralTerm = 0.0f;
      currentMode = MODE_INNER_RPM;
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

// -------------------- MAIN SETUP --------------------
void setup() {
  Serial.setTxBufferSize(1024);  // [LOG] so the longer log line never blocks the loop
  Serial.begin(LOG_BAUD);        // [LOG]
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
  resetEkfState();

  uint32_t now = micros();
  prevSampleTimeUs = now;
}

// -------------------- MAIN LOOP --------------------
void loop() {
  handleSerialCommands();

  // 1. FAST 100Hz IMU LOOP: Pre-integrate incremental angle dTheta_IMU
  uint32_t tImu;
  if (newSample(tImu)) {
    float v[6];
    if (readImu(v)) {
      i2cFails = 0;
      float dtImu = (uint32_t)(tImu - lastSampleUs) * 1e-6f;
      lastSampleUs = tImu;
      if (dtImu > 0.0f && dtImu <= 0.1f) {
        float rateZ_dps = IMU_Z_SIGN * (v[5] - gyroBias[2]);
        if (fabsf(rateZ_dps) < DEADBAND_DPS) rateZ_dps = 0.0f;

        float dYawDeg = rateZ_dps * dtImu;

        imuDeltaRadAccum += dYawDeg * (PI / 180.0f);
        imuSamplesInWindow++;

        imuRawYawDeg += dYawDeg;
        if (imuRawYawDeg > 180.0f)  imuRawYawDeg -= 360.0f;
        if (imuRawYawDeg < -180.0f) imuRawYawDeg += 360.0f;
      }
    } else {
      if (++i2cFails >= 5) {
        recoverI2c();
        i2cFails = 0;
      }
    }
  }

  // 2. 50Hz LOOP: Odometry + 3x3 EKF + Outer Heading PD + Inner Wheel PI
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

    slipFlag = 0;                                     // [LOG] reset every tick
    long dTicksL = posL - encL.prevPos;
    long dTicksR = posR - encR.prevPos;

    // STEP A: M/T Wheel Velocity Calculation
    bool stoppedL = (currentTimeUs - pulseUsL) > ZERO_TIMEOUT_US;
    uint32_t syncUsL = pulseUsL - encL.prevSyncUs;
    encL.rpm_MT = (!stoppedL && dTicksL != 0 && syncUsL > 0) 
                  ? (dTicksL * 60.0f * 1000000.0f) / (ENCODER_PPR * syncUsL) : 0.0f;
    encL.omega_rad_s = encL.rpm_MT * (2.0f * PI / 60.0f);

    bool stoppedR = (currentTimeUs - pulseUsR) > ZERO_TIMEOUT_US;
    uint32_t syncUsR = pulseUsR - encR.prevSyncUs;
    encR.rpm_MT = (!stoppedR && dTicksR != 0 && syncUsR > 0) 
                  ? (dTicksR * 60.0f * 1000000.0f) / (ENCODER_PPR * syncUsR) : 0.0f;
    encR.omega_rad_s = encR.rpm_MT * (2.0f * PI / 60.0f);

    V_body = (WHEEL_RADIUS_M * 0.5f) * (encL.omega_rad_s + encR.omega_rad_s);

    float distPerTick = (2.0f * PI * WHEEL_RADIUS_M) / ENCODER_PPR;
    float dL = dTicksL * distPerTick;
    float dR = dTicksR * distPerTick;

    float dCenter     = 0.5f * (dR + dL);
    float dTheta_odom = (dR - dL) / TRACK_WIDTH_M;

    // [LOG] pure encoder odometry (RK2 midpoint), same model as the EKF prediction
    float thMidOdom = theta_odom_only + 0.5f * dTheta_odom;
    x_odom += dCenter * cosf(thMidOdom);
    y_odom += dCenter * sinf(thMidOdom);
    theta_odom_only = wrapToPi(theta_odom_only + dTheta_odom);

    // STEP B: 3x3 EKF PREDICTION STEP
    float thetaMid = theta_ekf + (0.5f * dTheta_odom);
    float cosMid   = cosf(thetaMid);
    float sinMid   = sinf(thetaMid);

    float x_pred     = x_ekf + dCenter * cosMid;
    float y_pred     = y_ekf + dCenter * sinMid;
    float theta_pred = theta_ekf + dTheta_odom;

    float F02 = -dCenter * sinMid;
    float F12 =  dCenter * cosMid;

    float absDist = fabsf(dCenter);
    float absTurn = fabsf(dTheta_odom);
    float q_xx = Q_DIST_ERR * absDist * cosMid * cosMid + 1e-8f;
    float q_yy = Q_DIST_ERR * absDist * sinMid * sinMid + 1e-8f;
    float q_tt = (Q_DRIFT_ERR * absDist) + (Q_TURN_ERR * absTurn);

    float p00 = P[0][0], p01 = P[0][1], p02 = P[0][2];
    float p10 = P[1][0], p11 = P[1][1], p12 = P[1][2];
    float p20 = P[2][0], p21 = P[2][1], p22 = P[2][2];

    P[0][0] = p00 + F02 * (p20 + p02) + F02 * F02 * p22 + q_xx;
    P[0][1] = p01 + F02 * p21 + F12 * (p02 + F02 * p22);
    P[0][2] = p02 + F02 * p22;

    P[1][0] = P[0][1];
    P[1][1] = p11 + F12 * (p21 + p12) + F12 * F12 * p22 + q_yy;
    P[1][2] = p12 + F12 * p22;

    P[2][0] = P[0][2];
    P[2][1] = P[1][2];
    P[2][2] = p22 + q_tt;

    // STEP C: 3x3 EKF UPDATE STEP (Option 2: Incremental Gyro Fusion)
    if (imuSamplesInWindow > 0) {
      float dTheta_imu = imuDeltaRadAccum;
      imuDeltaRadAccum = 0.0f;
      imuSamplesInWindow = 0;

      float y_res = wrapToPi(dTheta_imu - dTheta_odom);
      if (fabsf(y_res) > 0.005f) {
        P[2][2] += (y_res * y_res) * 10.0f;
        slipFlag = 1;                                 // [LOG]
      }
      float S = P[2][2] + R_IMU_DELTA;

      float K0 = P[0][2] / S;
      float K1 = P[1][2] / S;
      float K2 = P[2][2] / S;

      float dTheta_fused = dTheta_odom + (K2 * y_res);
      float thetaMid_fused = theta_ekf + (0.5f * dTheta_fused);

      x_ekf     = x_ekf + dCenter * cosf(thetaMid_fused) + (K0 * y_res);
      y_ekf     = y_ekf + dCenter * sinf(thetaMid_fused) + (K1 * y_res);
      theta_ekf = wrapToPi(theta_pred + (K2 * y_res));

      W_body = dTheta_fused / dtSec;

      float p20_old = P[2][0], p21_old = P[2][1], p22_old = P[2][2];

      P[0][0] -= K0 * p20_old;
      P[0][1] -= K0 * p21_old;
      P[0][2] -= K0 * p22_old;

      P[1][0] -= K1 * p20_old;
      P[1][1] -= K1 * p21_old;
      P[1][2] -= K1 * p22_old;

      P[2][0] -= K2 * p20_old;
      P[2][1] -= K2 * p21_old;
      P[2][2] -= K2 * p22_old;
    } else {
      x_ekf     = x_pred;
      y_ekf     = y_pred;
      theta_ekf = wrapToPi(theta_pred);
      W_body    = dTheta_odom / dtSec;
    }

    // STEP D: CASCADED OUTER-LOOP EKF HEADING PD + INNER-LOOP WHEEL PI
    if (currentMode == MODE_CASCADED_EKF) {
      targetThetaRad = wrapToPi(targetThetaRad + (cmdWb * dtSec));

      float errTheta = wrapToPi(targetThetaRad - theta_ekf);
      float errW     = cmdWb - W_body;

      if (fabsf(cmdVb) < 0.005f && fabsf(cmdWb) < 0.005f && fabsf(errTheta) < HEADING_DEADBAND_RAD) {
        encL.targetRpm = 0.0f;
        encR.targetRpm = 0.0f;
      } else {
        float wCorrection = constrain((Kp_theta * errTheta) + (Kd_theta * errW), -MAX_W_CORR, MAX_W_CORR);
        float totalWCmd   = cmdWb + wCorrection;

        float vL = cmdVb - (0.5f * TRACK_WIDTH_M * totalWCmd);
        float vR = cmdVb + (0.5f * TRACK_WIDTH_M * totalWCmd);

        encL.targetRpm = (vL / (2.0f * PI * WHEEL_RADIUS_M)) * 60.0f;
        encR.targetRpm = (vR / (2.0f * PI * WHEEL_RADIUS_M)) * 60.0f;
      }

      float uL = computeWheelPI(encL, true, dtSec);
      float uR = computeWheelPI(encR, false, dtSec);
      setMotors((int)roundf(uL), (int)roundf(uR));
    }
    else if (currentMode == MODE_INNER_RPM) {
      float uL = computeWheelPI(encL, true, dtSec);
      float uR = computeWheelPI(encR, false, dtSec);
      setMotors((int)roundf(uL), (int)roundf(uR));
    }

    encL.prevPos = posL;
    encR.prevPos = posR;
    if (dTicksL != 0) encL.prevSyncUs = pulseUsL;
    if (dTicksR != 0) encR.prevSyncUs = pulseUsR;
    prevSampleTimeUs = currentTimeUs;

    // [LOG] SERIAL TELEMETRY: one CSV row per 20 ms tick.
    // Columns (header printed by run_test.py):
    // t_ms,mode,tgt_deg,ekf_deg,odom_deg,imu_deg,x_ekf,y_ekf,x_odom,y_odom,
    // tgt_rpm_L,tgt_rpm_R,rpm_L,rpm_R,pwm_L,pwm_R,v_b,w_b,P22,slip
    Serial.printf("%lu,%d,%.2f,%.2f,%.2f,%.2f,%.4f,%.4f,%.4f,%.4f,%.2f,%.2f,%.2f,%.2f,%d,%d,%.4f,%.4f,%.3e,%d\n",
      (unsigned long)(currentTimeUs / 1000UL), (int)currentMode,
      targetThetaRad * 180.0f / PI, theta_ekf * 180.0f / PI,
      theta_odom_only * 180.0f / PI, imuRawYawDeg,
      x_ekf, y_ekf, x_odom, y_odom,
      encL.targetRpm, encR.targetRpm, encL.rpm_MT, encR.rpm_MT,
      encL.appliedPwm, encR.appliedPwm, V_body, W_body, P[2][2], slipFlag);
  }
}