#include <Arduino.h>
#include "soc/gpio_struct.h"
#include "soc/gpio_reg.h"

// ================= ROBOT PHYSICAL PARAMETERS =================
#define WHEEL_RADIUS_M  0.0367f   // r: Wheel radius in metres
#define TRACK_WIDTH_M   0.239f   // s: Measured track width (245mm)
#define ENCODER_PPR     3510.0f  // Pulses per output shaft revolution (1x decoding)
#define MAX_MOTOR_RPM   60.0f    // Rated RPM at 12V

// ================= MOTOR 1 (LEFT) PINOUT =====================
#define M1_PWM_PIN      18
#define M1_DIR_PIN      13
#define M1_ENC_A        32       // GPIO Bank 1 (>=32)
#define M1_ENC_B        33       // GPIO Bank 1 (>=32)

// ================= MOTOR 2 (RIGHT) PINOUT ====================
#define M2_PWM_PIN      4
#define M2_DIR_PIN      15
#define M2_ENC_A        27       // GPIO Bank 0 (<32)
#define M2_ENC_B        26       // GPIO Bank 0 (<32)

// ================= CONTROL LAW GAINS =========================
#define DEADZONE_L      8.0f     // Measured Left breakaway PWM
#define DEADZONE_R      11.0f    // Measured Right breakaway PWM

const float K_FF_L = (255.0f - DEADZONE_L) / MAX_MOTOR_RPM;
const float K_FF_R = (255.0f - DEADZONE_R) / MAX_MOTOR_RPM;

float Kp = 2.0f;                 // Proportional velocity gain
float Ki = 10.0f;                // Integral velocity gain
float K_sync = 0.25f;            // Cross-coupled tick synchronization gain
#define INTEGRAL_MAX    60.0f    // Anti-windup clamp (in PWM units)
#define SYNC_MAX_PWM    30.0f    // Max PWM trim allowed from tick sync

// ================= TIMING & PWM SETTINGS =====================
#define PWM_FREQ        20000
#define PWM_RES         8
#define SAMPLE_TIME_MS  20       // 20ms (50Hz)
#define ZERO_TIMEOUT_US 150000   // 150ms timeout (better for very slow 5 RPM creep)
// =============================================================

enum ControlMode {
  MODE_STOP,
  MODE_RAW_PWM,
  MODE_VELOCITY_PI,
  MODE_CALIB_REVS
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
  long calibTargetTicks = 0;
  bool calibDone = false;
};

WheelState encL, encR;
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

float x_pos = 0.0f;
float y_pos = 0.0f;
float theta_rad = 0.0f;
float V_body = 0.0f;
float W_body = 0.0f;

uint32_t prevSampleTimeUs = 0;

// -------------------- ISRs FOR MOTOR 1 & 2 --------------------
// Restored (bState == 0) ? 1 : -1 so forward motion gives POSITIVE ticks (+pos)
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
      return;
    }

    long curL, curR;
    portENTER_CRITICAL(&mux);
    curL = encL.pos;
    curR = encR.pos;
    portEXIT_CRITICAL(&mux);

    if (cmd == 'c') {
      float revs = input.substring(1).toFloat();
      if (abs(revs) > 0.01f) {
        long targetTicks = (long)(abs(revs) * ENCODER_PPR);
        float dirSign = (revs > 0) ? 1.0f : -1.0f;

        encL.syncStartPos = curL;
        encR.syncStartPos = curR;
        encL.calibTargetTicks = targetTicks;
        encR.calibTargetTicks = targetTicks;
        encL.calibDone = false;
        encR.calibDone = false;

        encL.targetRpm = 15.0f * dirSign;
        encR.targetRpm = 15.0f * dirSign;
        encL.integralTerm = 0.0f;
        encR.integralTerm = 0.0f;
        currentMode = MODE_CALIB_REVS;
      }
      return;
    }

    // Spin-in-place calibration command: e.g., "t360" (1 turn) or "t1080" (3 turns)
    if (cmd == 't') {
      float targetDeg = input.substring(1).toFloat();
      if (abs(targetDeg) > 1.0f) {
        float targetRad = abs(targetDeg) * (PI / 180.0f);
        // Ticks = (s * targetRad * PPR) / (4 * PI * r)
        long targetTicks = (long)((TRACK_WIDTH_M * targetRad * ENCODER_PPR) / (4.0f * PI * WHEEL_RADIUS_M));
        float dirSign = (targetDeg > 0) ? 1.0f : -1.0f;

        encL.syncStartPos = curL;
        encR.syncStartPos = curR;
        encL.calibTargetTicks = targetTicks;
        encR.calibTargetTicks = targetTicks;
        encL.calibDone = false;
        encR.calibDone = false;

        // Opposite wheel speeds for pure in-place rotation
        encL.targetRpm =  15.0f * dirSign;
        encR.targetRpm = -15.0f * dirSign;
        encL.integralTerm = 0.0f;
        encR.integralTerm = 0.0f;
        currentMode = MODE_CALIB_REVS;
      }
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
  uint32_t now = micros();
  prevSampleTimeUs = now;
  encL.prevSyncUs = now;
  encR.prevSyncUs = now;
}

void loop() {
  handleSerialCommands();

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

    // STEP A: M/T Velocity Calculation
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

    // STEP C: Closed-Loop PI + Feedforward + Clamped Tick-Sync
    if (currentMode == MODE_VELOCITY_PI || currentMode == MODE_CALIB_REVS) {
      
      if (currentMode == MODE_CALIB_REVS) {
        long traveledL = abs(posL - encL.syncStartPos);
        long traveledR = abs(posR - encR.syncStartPos);

        if (traveledL >= encL.calibTargetTicks) {
          encL.targetRpm = 0.0f;
          encL.calibDone = true;
        }
        if (traveledR >= encR.calibTargetTicks) {
          encR.targetRpm = 0.0f;
          encR.calibDone = true;
        }
        if (encL.calibDone && encR.calibDone) {
          stopAll();
        }
      }

      float uL = computeWheelPI(encL, DEADZONE_L, K_FF_L, dtSec);
      float uR = computeWheelPI(encR, DEADZONE_R, K_FF_R, dtSec);

      // Case 1: Straight-line sync (targetRpm_L == targetRpm_R)
      if (abs(encL.targetRpm - encR.targetRpm) < 0.01f && abs(encL.targetRpm) > 0.05f) {
        long deltaL = posL - encL.syncStartPos;
        long deltaR = posR - encR.syncStartPos;
        // Since your encoders count negatively for positive targetRpm:
        float magDiff = (float)(abs(deltaL) - abs(deltaR));
        float signL = (encL.targetRpm > 0) ? 1.0f : -1.0f;
        float syncTrim = constrain(K_sync * magDiff, -SYNC_MAX_PWM, SYNC_MAX_PWM);

        uL -= syncTrim * signL;
        uR += syncTrim * signL;
      }
      // Case 2: Spin-in-place sync (targetRpm_L == -targetRpm_R)
      else if (abs(encL.targetRpm + encR.targetRpm) < 0.01f && abs(encL.targetRpm) > 0.05f) {
        long magL = abs(posL - encL.syncStartPos);
        long magR = abs(posR - encR.syncStartPos);
        float magDiff = (float)(magL - magR);
        float syncTrim = constrain(K_sync * magDiff, -SYNC_MAX_PWM, SYNC_MAX_PWM);

        float signL = (encL.targetRpm > 0) ? 1.0f : -1.0f;
        float signR = (encR.targetRpm > 0) ? 1.0f : -1.0f;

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

    // SERIAL TELEMETRY OUTPUT
    Serial.print("RPM_L:");   Serial.print(encL.rpm_MT, 1);
    Serial.print(",RPM_R:");  Serial.print(encR.rpm_MT, 1);
    Serial.print(",X:");      Serial.print(x_pos, 3);
    Serial.print(",Deg:");    Serial.print(theta_rad * 180.0f / PI, 1);
    Serial.print(",Vb:");     Serial.print(V_body, 3);
    Serial.print(",Wb:");     Serial.println(W_body, 3);
  }
}