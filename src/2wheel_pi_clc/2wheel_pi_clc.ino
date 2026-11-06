#include <Arduino.h>
#include <Wire.h>
#include "soc/gpio_struct.h"
#include "soc/gpio_reg.h"

// ─── micro-ROS ────────────────────────────────────────────────────────────────
#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rcl/error_handling.h>
#include <rclc/executor.h>
#include <geometry_msgs/msg/twist.h>
#include <nav_msgs/msg/odometry.h>
#include <std_msgs/msg/float32_multi_array.h>

// ─── micro-ROS Handles & Messages ─────────────────────────────────────────────
rcl_subscription_t cmd_vel_sub;
rcl_publisher_t    odom_pub;
rcl_publisher_t    ref_rpm_pub;
rcl_publisher_t    act_rpm_pub;

rclc_executor_t    executor;
rcl_allocator_t    allocator;
rclc_support_t     support;
rcl_node_t         node;

geometry_msgs__msg__Twist        cmd_msg;
nav_msgs__msg__Odometry          odom_msg;
std_msgs__msg__Float32MultiArray ref_rpm_msg;
std_msgs__msg__Float32MultiArray act_rpm_msg;

float ref_rpm_data[2];
float act_rpm_data[2];
char  frame_id_str[]       = "odom";
char  child_frame_id_str[] = "base_link";

#define RCCHECK(fn)     { rcl_ret_t rc = fn; if (rc != RCL_RET_OK) error_loop(); }
#define RCSOFTCHECK(fn) { rcl_ret_t rc = fn; if (rc != RCL_RET_OK) {} }

// Forward declarations for Arduino auto-prototype ordering
struct WheelState;
float computeWheelPI(WheelState &w, float deadzone, float k_ff, float dtSec);

// ─── HIGH-SPEED / EXPANDED BUFFER SERIAL TRANSPORT ───────────────────────────
// 1. Expand TX/RX ring buffers from 256B to 2048B so Odometry frames never block.
// 2. Default to 115200 baud (set to 921600 if launching agent with -b 921600).
#define MICROROS_BAUD_RATE 115200

extern "C" bool arduino_transport_open(struct uxrCustomTransport * transport)
{
  Serial.setRxBufferSize(2048);
  Serial.setTxBufferSize(2048);
  Serial.begin(MICROROS_BAUD_RATE);
  return true;
}

// ================= ROBOT PHYSICAL PARAMETERS =================
#define WHEEL_RADIUS_M  0.0367f   // r: Calibrated wheel radius in metres
#define TRACK_WIDTH_M   0.239f    // s: Calibrated track width in metres
#define ENCODER_PPR     3510.0f   // Pulses per output shaft revolution (1x decoding)
#define MAX_MOTOR_RPM   60.0f     // Rated RPM at 12V
#define LED_PIN         2         // Built-in status LED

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

const float GYRO_LSB_PER_DPS = 65.5f;     // +-500 dps
const float ACCEL_LSB_PER_G  = 16384.0f;  // +-2 g
const int   CAL_SAMPLES      = 500;       // 5 s at 100 Hz
const float DEADBAND_DPS     = 0.05f;     // Ignore tiny residual rate

float gyroBias[3] = {0, 0, 0};
float imuRawYawDeg = 0.0f;                // Unfused IMU yaw
float imuDeltaRadAccum = 0.0f;            // 20ms incremental gyro angle (radians)
uint32_t imuSamplesInWindow = 0;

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

// ================= EKF COVARIANCE & NOISE TUNING =============
// 3x3 State Covariance Matrix P for state [x, y, theta]^T
float P[3][3] = {
  {0.0f, 0.0f, 0.0f},
  {0.0f, 0.0f, 0.0f},
  {0.0f, 0.0f, 0.0f}
};

// Motion-scaled process noise constants (Q=0 when wheels are stopped)
const float Q_DIST_ERR  = 0.002f; // Translational slip variance per metre driven
const float Q_DRIFT_ERR = 0.015f; // Heading slip variance per metre driven
const float Q_TURN_ERR  = 0.080f; // Heading slip variance per radian of wheel turn

// IMU incremental measurement noise variance over a 20ms window (rad^2)
const float R_IMU_DELTA = 0.0001f; 

// ================= TIMING & PWM SETTINGS =====================
#define PWM_FREQ        20000
#define PWM_RES         8
#define SAMPLE_TIME_MS  20        // 20ms (50Hz control & EKF loop)
#define ZERO_TIMEOUT_US 150000    // 150ms timeout

// ================= SAFETY WATCHDOG ===========================
#define CMD_VEL_TIMEOUT_US 500000UL // Stop motors if no cmd_vel1 for 500ms
volatile uint32_t lastCmdVelUs = 0;
bool rosCmdActive = false;

enum ControlMode {
  MODE_STOP,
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
  int appliedPwm = 0;

  long syncStartPos = 0;
};

WheelState encL, encR;
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

// Fused EKF Pose State [x, y, theta]^T
float x_ekf = 0.0f;
float y_ekf = 0.0f;
float theta_ekf = 0.0f;

// Pure Wheel Odometry Heading (for internal comparison)
float theta_odom_only = 0.0f;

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

float wrapToPi(float angleRad) {
  while (angleRad > PI)  angleRad -= 2.0f * PI;
  while (angleRad < -PI) angleRad += 2.0f * PI;
  return angleRad;
}

// ─── ERROR LOOP ───────────────────────────────────────────────────────────────
void error_loop() {
  while (1) {
    digitalWrite(LED_PIN, HIGH); delay(100);
    digitalWrite(LED_PIN, LOW);  delay(100);
  }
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
    // Blink LED to indicate calibration active (keep robot still!)
    digitalWrite(LED_PIN, HIGH);
    delay(400);
    digitalWrite(LED_PIN, LOW);
    delay(400);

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
      // Gyro calibration complete
      return;
    }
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
  currentMode       = MODE_STOP;
  encL.targetRpm    = 0.0f;
  encR.targetRpm    = 0.0f;
  encL.integralTerm = 0.0f;
  encR.integralTerm = 0.0f;
  rosCmdActive      = false;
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
  imuRawYawDeg = 0.0f;
  imuDeltaRadAccum = 0.0f;
  imuSamplesInWindow = 0;

  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      P[i][j] = 0.0f;
    }
  }
}

// ─── micro-ROS COMMAND VELOCITY CALLBACK ──────────────────────────────────────
// Receives geometry_msgs/Twist from /cmd_vel1 (published by teleop.cpp)
//   linear.x  = vb [m/s]
//   angular.z = wb [rad/s]
void cmd_vel_callback(const void *msgin)
{
  const geometry_msgs__msg__Twist *msg =
      (const geometry_msgs__msg__Twist *)msgin;

  float targetVb = (float)msg->linear.x;
  float targetWb = (float)msg->angular.z;

  lastCmdVelUs = micros();
  rosCmdActive = true;

  long curL, curR;
  portENTER_CRITICAL(&mux);
  curL = encL.pos;
  curR = encR.pos;
  portEXIT_CRITICAL(&mux);

  // Differential drive: +targetWb drives Right wheel forward (+) and Left wheel backward (-)
  // producing Counter-Clockwise (CCW) rotation and positive yaw (REP-103)
  float vL = targetVb - (0.5f * TRACK_WIDTH_M * targetWb);
  float vR = targetVb + (0.5f * TRACK_WIDTH_M * targetWb);

  float newRpmL = (vL / (2.0f * PI * WHEEL_RADIUS_M)) * 60.0f;
  float newRpmR = (vR / (2.0f * PI * WHEEL_RADIUS_M)) * 60.0f;

  if ((newRpmL * encL.targetRpm) < 0.0f) encL.integralTerm = 0.0f;
  if ((newRpmR * encR.targetRpm) < 0.0f) encR.integralTerm = 0.0f;

  encL.targetRpm    = newRpmL;
  encR.targetRpm    = newRpmR;
  encL.syncStartPos = curL;
  encR.syncStartPos = curR;
  currentMode       = MODE_VELOCITY_PI;
}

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

// ─── SETUP ────────────────────────────────────────────────────────────────────
void setup() {
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH); // LED ON during hardware init & calibration

  // Encoder inputs
  pinMode(M1_ENC_A, INPUT_PULLUP);
  pinMode(M1_ENC_B, INPUT_PULLUP);
  pinMode(M2_ENC_A, INPUT_PULLUP);
  pinMode(M2_ENC_B, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(M1_ENC_A), isrMotor1, RISING);
  attachInterrupt(digitalPinToInterrupt(M2_ENC_A), isrMotor2, RISING);

  // Motor direction pins
  pinMode(M1_DIR_PIN, OUTPUT);
  pinMode(M2_DIR_PIN, OUTPUT);

  // PWM setup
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

  // IMU I2C setup
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);

  uint8_t who = 0;
  readRegs(REG_WHO_AM_I, &who, 1);
  if (who != 0x70 && who != 0x71 && who != 0x68) {
    error_loop(); // MPU not found
  }

  pinMode(INT_PIN, INPUT_PULLDOWN);
  attachInterrupt(digitalPinToInterrupt(INT_PIN), onImuInt, RISING);
  initMpu();

  delay(200);
  if (isrCount == 0) {
    error_loop(); // No INT pulses on GPIO19
  }

  // Calibrate Gyro (keep robot still on floor)
  calibrateGyro();

  uint32_t t;
  while (!newSample(t)) {}
  lastSampleUs = t;
  resetEkfState();

  // ── micro-ROS Transports & Node Init ────────────────────────────────────────
  set_microros_transports();
  delay(1000); // Wait for micro-ROS agent connection

  allocator = rcl_get_default_allocator();
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, "drive_ctrl", "", &support));

  // Subscriber: /cmd_vel1
  RCCHECK(rclc_subscription_init_default(
      &cmd_vel_sub, &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
      "/cmd_vel1"));

  // Publishers: /odom1, /reference_rpm, /actual_rpm
  RCCHECK(rclc_publisher_init_default(
      &odom_pub, &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry),
      "/odom1"));

  RCCHECK(rclc_publisher_init_default(
      &ref_rpm_pub, &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray),
      "/reference_rpm"));

  RCCHECK(rclc_publisher_init_default(
      &act_rpm_pub, &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray),
      "/actual_rpm"));

  // Pre-configure message buffers
  memset(&odom_msg, 0, sizeof(odom_msg));
  odom_msg.header.frame_id.data     = frame_id_str;
  odom_msg.header.frame_id.size     = strlen(frame_id_str);
  odom_msg.header.frame_id.capacity = strlen(frame_id_str) + 1;

  odom_msg.child_frame_id.data      = child_frame_id_str;
  odom_msg.child_frame_id.size      = strlen(child_frame_id_str);
  odom_msg.child_frame_id.capacity  = strlen(child_frame_id_str) + 1;

  memset(&ref_rpm_msg, 0, sizeof(ref_rpm_msg));
  ref_rpm_msg.data.data     = ref_rpm_data;
  ref_rpm_msg.data.size     = 2;
  ref_rpm_msg.data.capacity = 2;

  memset(&act_rpm_msg, 0, sizeof(act_rpm_msg));
  act_rpm_msg.data.data     = act_rpm_data;
  act_rpm_msg.data.size     = 2;
  act_rpm_msg.data.capacity = 2;

  RCCHECK(rclc_executor_init(&executor, &support.context, 1, &allocator));
  RCCHECK(rclc_executor_add_subscription(
      &executor, &cmd_vel_sub, &cmd_msg,
      &cmd_vel_callback, ON_NEW_DATA));

  uint32_t now = micros();
  prevSampleTimeUs = now;
  encL.prevSyncUs  = now;
  encR.prevSyncUs  = now;
  lastCmdVelUs     = now;

  digitalWrite(LED_PIN, LOW); // ✅ Node ready & active
}

// ─── LOOP ─────────────────────────────────────────────────────────────────────
void loop() {
  // 1. Pump micro-ROS executor (1 ms timeout avoids stalling CPU)
  RCSOFTCHECK(rclc_executor_spin_some(&executor, RCL_MS_TO_NS(1)));

  // 2. Safety watchdog — stop if /cmd_vel1 goes silent
  if (rosCmdActive && (micros() - lastCmdVelUs) > CMD_VEL_TIMEOUT_US) {
    stopAll();
  }

  // ------------------------------------------------------------------
  // 3. FAST 100Hz IMU LOOP: Pre-integrate incremental angle dTheta_IMU
  // ------------------------------------------------------------------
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

  // ------------------------------------------------------------------
  // 4. 50Hz LOOP: Wheel Odometry + Full 3x3 Option-2 EKF + PI Control
  // ------------------------------------------------------------------
  uint32_t currentTimeUs = micros();
  if ((currentTimeUs - prevSampleTimeUs) < (SAMPLE_TIME_MS * 1000UL)) return;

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

  // Wheel displacements
  float distPerTick = (2.0f * PI * WHEEL_RADIUS_M) / ENCODER_PPR;
  float dL = dTicksL * distPerTick;
  float dR = dTicksR * distPerTick;

  float dCenter     = 0.5f * (dR + dL);
  float dTheta_odom = (dR - dL) / TRACK_WIDTH_M; // CCW = Positive (+)

  theta_odom_only = wrapToPi(theta_odom_only + dTheta_odom);

  // ------------------------------------------------------------------
  // STEP B: 3x3 EKF PREDICTION STEP (Driven by Wheel Encoders)
  // ------------------------------------------------------------------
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

  // ------------------------------------------------------------------
  // STEP C: 3x3 EKF UPDATE STEP (Option 2: Incremental Gyro Fusion)
  // ------------------------------------------------------------------
  if (imuSamplesInWindow > 0) {
    float dTheta_imu = imuDeltaRadAccum;
    imuDeltaRadAccum = 0.0f;
    imuSamplesInWindow = 0;

    float y_res = wrapToPi(dTheta_imu - dTheta_odom);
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

  // ------------------------------------------------------------------
  // STEP D: Closed-Loop PI + Feedforward + Generalized Ratio Tick-Sync
  // ------------------------------------------------------------------
  if (currentMode == MODE_VELOCITY_PI) {
    float uL = computeWheelPI(encL, DEADZONE_L, K_FF_L, dtSec);
    float uR = computeWheelPI(encR, DEADZONE_R, K_FF_R, dtSec);

    float absTargetL = abs(encL.targetRpm);
    float absTargetR = abs(encR.targetRpm);
    float maxTarget  = max(absTargetL, absTargetR);

    if (absTargetL > 0.05f && absTargetR > 0.05f) {
      float magL = (float)abs(posL - encL.syncStartPos);
      float magR = (float)abs(posR - encR.syncStartPos);

      float magDiff = (magL * absTargetR - magR * absTargetL) / maxTarget;
      float syncTrim = constrain(K_sync * magDiff, -SYNC_MAX_PWM, SYNC_MAX_PWM);

      float signL = (encL.targetRpm > 0.0f) ? 1.0f : -1.0f;
      float signR = (encR.targetRpm > 0.0f) ? 1.0f : -1.0f;

      uL -= syncTrim * signL;
      uR += syncTrim * signR;
    }

    setMotors((int)roundf(uL), (int)roundf(uR));
  }

  // ------------------------------------------------------------------
  // STEP E: micro-ROS TELEMETRY PUBLISHING AT 10 Hz (every 5th loop tick)
  // ------------------------------------------------------------------
  static uint8_t pub_count = 0;
  if (++pub_count >= 5) {
    pub_count = 0;

    // 1. Publish Fused EKF Odometry (/odom1)
    odom_msg.header.stamp.sec = (int32_t)(currentTimeUs / 1000000UL);
    odom_msg.header.stamp.nanosec = (uint32_t)((currentTimeUs % 1000000UL) * 1000UL);

    odom_msg.pose.pose.position.x = x_ekf;
    odom_msg.pose.pose.position.y = y_ekf;
    odom_msg.pose.pose.position.z = 0.0f;
    odom_msg.pose.pose.orientation.x = 0.0f;
    odom_msg.pose.pose.orientation.y = 0.0f;
    odom_msg.pose.pose.orientation.z = sinf(theta_ekf * 0.5f);
    odom_msg.pose.pose.orientation.w = cosf(theta_ekf * 0.5f);

    // Populate 6x6 pose covariance matrix from real-time 3x3 EKF state covariance P
    odom_msg.pose.covariance[0]  = P[0][0]; // Var(x)
    odom_msg.pose.covariance[1]  = P[0][1]; // Cov(x, y)
    odom_msg.pose.covariance[5]  = P[0][2]; // Cov(x, yaw)
    odom_msg.pose.covariance[6]  = P[1][0]; // Cov(y, x)
    odom_msg.pose.covariance[7]  = P[1][1]; // Var(y)
    odom_msg.pose.covariance[11] = P[1][2]; // Cov(y, yaw)
    odom_msg.pose.covariance[30] = P[2][0]; // Cov(yaw, x)
    odom_msg.pose.covariance[31] = P[2][1]; // Cov(yaw, y)
    odom_msg.pose.covariance[35] = P[2][2]; // Var(yaw)

    odom_msg.twist.twist.linear.x  = V_body;
    odom_msg.twist.twist.angular.z = W_body;

    RCSOFTCHECK(rcl_publish(&odom_pub, &odom_msg, NULL));

    // 2. Publish Reference RPM (/reference_rpm): [Left, Right]
    ref_rpm_data[0] = encL.targetRpm;
    ref_rpm_data[1] = encR.targetRpm;
    RCSOFTCHECK(rcl_publish(&ref_rpm_pub, &ref_rpm_msg, NULL));

    // 3. Publish Actual Measured RPM (/actual_rpm): [Left, Right]
    act_rpm_data[0] = encL.rpm_MT;
    act_rpm_data[1] = encR.rpm_MT;
    RCSOFTCHECK(rcl_publish(&act_rpm_pub, &act_rpm_msg, NULL));
  }

  encL.prevPos = posL;
  encR.prevPos = posR;
  if (dTicksL != 0) encL.prevSyncUs = pulseUsL;
  if (dTicksR != 0) encR.prevSyncUs = pulseUsR;
  prevSampleTimeUs = currentTimeUs;
}
