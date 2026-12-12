#include <Arduino.h>
#include "soc/gpio_struct.h"
#include "soc/gpio_reg.h"

// ================= MOTOR 1 PINOUT & CONFIG =================
#define MOTOR_PWM_PIN 18        // Motor Driver PWM input
#define MOTOR_DIR_PIN 13        // Motor Driver DIR input
#define ENCODER_PIN_A 32        // Yellow Wire (Channel A - GPIO 32)
#define ENCODER_PIN_B 33        // White Wire  (Channel B - GPIO 33)

// 14,040 CPR (4x) / 4 = 3,510 Pulses Per Output Shaft Revolution (1x)
#define ENCODER_PPR   3510.0f   

// PWM Settings (20 kHz, 8-bit: 0-255)
#define PWM_FREQ      20000
#define PWM_RES       8
#define PWM_CHANNEL   0         // Used if on ESP32 Arduino Core v2.x

#define SAMPLE_TIME_MS 20       // 50ms window (20Hz update rate)
#define ZERO_SPEED_TIMEOUT_US 100000 // 100ms timeout for zero-speed detection
// ===========================================================

volatile long encoderPosition = 0;
volatile uint32_t lastPulseTimeUs = 0;
volatile uint32_t pulsePeriodUs = 0;
volatile int lastDirection = 1;

portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

long prevEncoderPosition = 0;
uint32_t prevSampleTimeUs = 0;
uint32_t prevSyncPulseTimeUs = 0;

// Motor control state variables
int currentPwmCommand = 0;      // Range: -255 to +255
bool autoSweepMode = false;
int sweepStep = 5;

void setMotorSpeed(int speed) {
  speed = constrain(speed, -255, 255);
  currentPwmCommand = speed;

  if (speed >= 0) {
    digitalWrite(MOTOR_DIR_PIN, LOW);
  } else {
    digitalWrite(MOTOR_DIR_PIN, HIGH);
  }

  uint32_t duty = abs(speed);

  #if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
    ledcWrite(MOTOR_PWM_PIN, duty);
  #else
    ledcWrite(PWM_CHANNEL, duty);
  #endif
}

void handleSerialCommands() {
  if (Serial.available() > 0) {
    String input = Serial.readStringUntil('\n');
    input.trim();
    if (input.length() > 0) {
      if (input.equalsIgnoreCase("s")) {
        autoSweepMode = !autoSweepMode;
        if (!autoSweepMode) {
          setMotorSpeed(0);
        }
      } else {
        autoSweepMode = false;
        int targetPwm = input.toInt();
        setMotorSpeed(targetPwm);
      }
    }
  }
}

void IRAM_ATTR readEncoderISR() {
  uint32_t nowUs = micros();
  
  // Fast hardware register read for GPIO Bank 1 (pins 32-39)
  int bState = (REG_READ(GPIO_IN1_REG) >> (ENCODER_PIN_B - 32)) & 0x1;
  int dir = (bState == 0) ? 1 : -1;

  portENTER_CRITICAL_ISR(&mux);
  if (lastPulseTimeUs > 0) {
    pulsePeriodUs = nowUs - lastPulseTimeUs;
  }
  lastPulseTimeUs = nowUs;
  encoderPosition += dir;
  lastDirection = dir;
  portEXIT_CRITICAL_ISR(&mux);
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(5);

  pinMode(ENCODER_PIN_A, INPUT_PULLUP);
  pinMode(ENCODER_PIN_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCODER_PIN_A), readEncoderISR, RISING);

  pinMode(MOTOR_DIR_PIN, OUTPUT);
  
  #if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
    ledcAttach(MOTOR_PWM_PIN, PWM_FREQ, PWM_RES);
  #else
    ledcSetup(PWM_CHANNEL, PWM_FREQ, PWM_RES);
    ledcAttachPin(MOTOR_PWM_PIN, PWM_CHANNEL);
  #endif

  setMotorSpeed(0);

  prevSampleTimeUs = micros();
  prevSyncPulseTimeUs = micros();
}

void loop() {
  handleSerialCommands();

  uint32_t currentTimeUs = micros();

  if ((currentTimeUs - prevSampleTimeUs) >= (SAMPLE_TIME_MS * 1000UL)) {
    
    if (autoSweepMode) {
      int nextPwm = currentPwmCommand + sweepStep;
      if (nextPwm >= 255 || nextPwm <= -255) {
        sweepStep = -sweepStep;
      }
      setMotorSpeed(nextPwm);
    }

    long currentPos;
    uint32_t latestPulseTimeUs;
    uint32_t latestPeriodUs;
    int currentDir;

    portENTER_CRITICAL(&mux);
    currentPos = encoderPosition;
    latestPulseTimeUs = lastPulseTimeUs;
    latestPeriodUs = pulsePeriodUs;
    currentDir = lastDirection;
    portEXIT_CRITICAL(&mux);

    long deltaPulses = currentPos - prevEncoderPosition;
    float windowDurationSec = (currentTimeUs - prevSampleTimeUs) / 1000000.0f;

    // 1. M-Method
    float rpm_M = (deltaPulses * 60.0f) / (ENCODER_PPR * windowDurationSec);

    // 2. T-Method
    float rpm_T = 0.0f;
    bool isStopped = (currentTimeUs - latestPulseTimeUs) > ZERO_SPEED_TIMEOUT_US;
    
    if (!isStopped && latestPeriodUs > 0) {
      rpm_T = (currentDir * 60.0f * 1000000.0f) / (ENCODER_PPR * latestPeriodUs);
    }

    // 3. M/T-Method
    float rpm_MT = 0.0f;
    uint32_t syncElapsedUs = latestPulseTimeUs - prevSyncPulseTimeUs;

    if (!isStopped && deltaPulses != 0 && syncElapsedUs > 0) {
      rpm_MT = (deltaPulses * 60.0f * 1000000.0f) / (ENCODER_PPR * syncElapsedUs);
    }

    prevEncoderPosition = currentPos;
    prevSampleTimeUs = currentTimeUs;
    if (deltaPulses != 0) {
      prevSyncPulseTimeUs = latestPulseTimeUs;
    }

    float scaledPwmRef = (currentPwmCommand / (255.0f-7.0)) * 73.0f;

    Serial.print("PWM_Ref:");
    Serial.print(scaledPwmRef, 1);
    Serial.print(",RPM_M:");
    Serial.print(rpm_M, 2);
    Serial.print(",RPM_T:");
    Serial.print(rpm_T, 2);
    Serial.print(",RPM_MT:");
    Serial.println(rpm_MT, 2);
  }
}