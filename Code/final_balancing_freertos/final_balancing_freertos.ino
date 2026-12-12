#include <Arduino.h>
#include <STM32FreeRTOS.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <math.h>

// =====================================================
// FreeRTOS version of the balancing controller
//
// Tasks:
//   balanceTask  - high priority, 200 Hz (vTaskDelayUntil)
//                  reads MPU, encoders, runs PID, drives motors
//   telemetryTask - low priority, 5 Hz, prints to Serial
//
// Data from balance -> telemetry goes through a 1-slot
// queue (mailbox) with xQueueOverwrite, so printing can
// never block or slow down the control loop.
//
// Requires library: "STM32duino FreeRTOS" (STM32FreeRTOS.h)
// Default tick = 1 kHz, so 5 ms period = 5 ticks.
// =====================================================

// =====================================================
// MPU6050
// =====================================================

Adafruit_MPU6050 mpu;

#define MPU_SDA PB9
#define MPU_SCL PB8

float gyroXOffset = 0.0f;

float filteredAngle = 0.0f;
float targetAngle = 0.0f;

// Set to -1 if gyro X has the opposite sign
// to the change in the calculated pitch angle.
// Check: tilt forward -> ANGLE increases AND gyroRate is positive.
const float GYRO_SIGN = 1.0f;

// =====================================================
// TB6612FNG MOTOR PINS
// =====================================================

#define PWMA D5
#define AIN1 D7
#define AIN2 D8

#define PWMB D6
#define BIN1 D4
#define BIN2 D3

#define STBY D2

// =====================================================
// ENCODER PINS
// Each pin must use a DIFFERENT EXTI line on STM32:
//   D9  = PC7 -> line 7
//   D10 = PB6 -> line 6
//   A0  = PA0 -> line 0
//   A1  = PA1 -> line 1
// =====================================================

// Left encoder
#define ENC_L_A D9
#define ENC_L_B D10

// Right encoder
#define ENC_R_A A0
#define ENC_R_B A1

// Change to -1 if an encoder counts backwards
// when its wheel moves forward.
const int LEFT_ENCODER_SIGN = 1;
const int RIGHT_ENCODER_SIGN = 1;

// =====================================================
// ENCODER VARIABLES
// =====================================================

volatile int32_t leftEncoderCount = 0;
volatile int32_t rightEncoderCount = 0;

volatile uint8_t leftEncoderState = 0;
volatile uint8_t rightEncoderState = 0;

// Quadrature transition lookup table
const int8_t encoderTable[16] = {
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0
};

// ISRs do not call any FreeRTOS API, so they are safe
// at any interrupt priority.
void leftEncoderISR() {
  uint8_t a = digitalRead(ENC_L_A);
  uint8_t b = digitalRead(ENC_L_B);

  uint8_t newState = (a << 1) | b;
  uint8_t index = (leftEncoderState << 2) | newState;

  leftEncoderCount += encoderTable[index];
  leftEncoderState = newState;
}

void rightEncoderISR() {
  uint8_t a = digitalRead(ENC_R_A);
  uint8_t b = digitalRead(ENC_R_B);

  uint8_t newState = (a << 1) | b;
  uint8_t index = (rightEncoderState << 2) | newState;

  rightEncoderCount += encoderTable[index];
  rightEncoderState = newState;
}

// =====================================================
// PID PARAMETERS
// THESE ARE STARTING VALUES, NOT FINAL TUNED GAINS
//
// TUNING ORDER:
// 1. SPEED_KP = SPEED_KI = 0 (angle loop only)
// 2. Raise ANGLE_KP until fast oscillation, back off ~40%
// 3. Raise ANGLE_KD until oscillation is damped
// 4. Trim targetAngle (TARGET_TRIM) until it doesn't drift
// 5. Re-enable speed loop with small values
// =====================================================

// Inner angle PID
float ANGLE_KP = 18.0f;
float ANGLE_KI = 0.0f;
float ANGLE_KD = 0.4f;

// Outer wheel speed PI (set both to 0 for first tests)
float SPEED_KP = 0.002f;
float SPEED_KI = 0.00005f;

// If the robot runs away FASTER once the speed loop is on, set to -1.0f
const float SPEED_SIGN = 1.0f;

// Low-pass filter for wheel speed (0..1, smaller = smoother)
const float SPEED_FILTER = 0.15f;

// Manual trim of the balance point in degrees
float TARGET_TRIM = 0.0f;

// =====================================================
// OUTPUT DIRECTION
// Tilt forward must make the wheels drive FORWARD.
// If the robot gets worse (falls faster), set to +1.0f.
// =====================================================
const float MOTOR_SIGN = -1.0f;

// =====================================================
// CONTROLLER LIMITS
// =====================================================

const float MAX_ANGLE_INTEGRAL = 20.0f;
const float MAX_SPEED_INTEGRAL = 10000.0f;

const float MAX_DESIRED_ANGLE = 6.0f;

const int MAX_PWM = 200;   // raise toward 255 if it can't recover
const int MIN_PWM = 15;    // motor dead zone compensation (tune 10-40)
const int DEADBAND = 3;    // commands smaller than this are ignored

const float FALL_ANGLE = 35.0f;

// =====================================================
// RTOS CONFIG
// =====================================================

const TickType_t CONTROL_PERIOD   = pdMS_TO_TICKS(5);    // 200 Hz
const TickType_t TELEMETRY_PERIOD = pdMS_TO_TICKS(200);  // 5 Hz

// Set to false to disable serial output entirely
const bool DEBUG_PRINT = true;

#define BALANCE_TASK_PRIORITY    (tskIDLE_PRIORITY + 3)
#define TELEMETRY_TASK_PRIORITY  (tskIDLE_PRIORITY + 1)

#define BALANCE_STACK_WORDS      512
#define TELEMETRY_STACK_WORDS    512

// Snapshot of controller state, sent to the telemetry task
struct Telemetry {
  float tilt;
  float gyroRate;
  float desiredAngle;
  float speedIntegral;
  float speed;
  int   motorCommand;
  uint32_t loopTimeUs;   // how long one control step took
  bool  fallen;
};

QueueHandle_t telemetryQueue = NULL;

// =====================================================
// MOTOR CONTROL
// Positive command = forward, negative = backward.
// Right motor polarity is reversed electrically because
// the motors are mounted as mirror images.
// =====================================================

void motorsStop() {
  analogWrite(PWMA, 0);
  analogWrite(PWMB, 0);

  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, LOW);
  digitalWrite(BIN1, LOW);
  digitalWrite(BIN2, LOW);
}

void motorDrive(int command) {

  // Dead zone compensation (only when a command exists)
  if (command > 0) {
    command += MIN_PWM;
  } else if (command < 0) {
    command -= MIN_PWM;
  }

  command = constrain(command, -MAX_PWM, MAX_PWM);

  if (command > 0) {
    // Left forward
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, LOW);
    // Right forward (reversed electrical polarity)
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, HIGH);

    analogWrite(PWMA, command);
    analogWrite(PWMB, command);
  }
  else if (command < 0) {
    // Left backward
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, HIGH);
    // Right backward
    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, LOW);

    analogWrite(PWMA, -command);
    analogWrite(PWMB, -command);
  }
  else {
    motorsStop();
  }
}

// =====================================================
// MPU6050 CALIBRATION
// Runs in setup() BEFORE the scheduler starts,
// so plain delay() is fine here.
// Keep robot upright and stationary during calibration.
// =====================================================

void calibrateMPU() {

  sensors_event_t accel, gyro, temp;

  float angleSum = 0.0f;
  float gyroSum = 0.0f;

  const int samples = 500;

  Serial.println("Hold robot UPRIGHT and STILL. Calibrating in 3 seconds...");
  delay(3000);

  for (int i = 0; i < samples; i++) {

    mpu.getEvent(&accel, &gyro, &temp);

    float accelAngle =
      atan2(accel.acceleration.y,
            accel.acceleration.z) * 180.0f / PI;

    angleSum += accelAngle;
    gyroSum += gyro.gyro.x;

    delay(5);
  }

  targetAngle = angleSum / samples;
  filteredAngle = targetAngle;
  gyroXOffset = gyroSum / samples;

  Serial.print("Target angle: ");
  Serial.println(targetAngle);

  Serial.print("Gyro X offset: ");
  Serial.println(gyroXOffset);
}

// =====================================================
// BALANCE TASK - 200 Hz, highest priority
// =====================================================

void balanceTask(void *pvParameters) {
  (void)pvParameters;

  float angleIntegral = 0.0f;
  float speedIntegral = 0.0f;
  float speedCountsPerSecond = 0.0f;

  int32_t previousLeftCount = 0;
  int32_t previousRightCount = 0;

  uint32_t previousMicros = micros();
  TickType_t lastWakeTime = xTaskGetTickCount();

  // Enable motor driver only once the loop is running
  digitalWrite(STBY, HIGH);

  for (;;) {

    // Fixed-rate wait: wakes exactly every CONTROL_PERIOD,
    // regardless of how long the loop body took.
    vTaskDelayUntil(&lastWakeTime, CONTROL_PERIOD);

    uint32_t now = micros();
    float dt = (now - previousMicros) / 1000000.0f;
    previousMicros = now;

    // Guard against a bogus dt (e.g. first iteration)
    if (dt <= 0.0f || dt > 0.05f) dt = 0.005f;

    // -------------------------------------------------
    // 1. READ MPU6050
    // -------------------------------------------------

    sensors_event_t accel, gyro, temp;
    mpu.getEvent(&accel, &gyro, &temp);

    float accelAngle =
      atan2(accel.acceleration.y,
            accel.acceleration.z) * 180.0f / PI;

    float gyroRate =
      (gyro.gyro.x - gyroXOffset) * 180.0f / PI * GYRO_SIGN;

    // Complementary filter
    const float alpha = 0.98f;

    filteredAngle =
      alpha * (filteredAngle + gyroRate * dt) +
      (1.0f - alpha) * accelAngle;

    // Tilt relative to the balance point (positive = leaning forward)
    float tilt = filteredAngle - (targetAngle + TARGET_TRIM);

    // -------------------------------------------------
    // 2. SAFETY CUTOFF
    // -------------------------------------------------

    if (fabs(tilt) > FALL_ANGLE) {

      motorsStop();
      digitalWrite(STBY, LOW);

      // Tell telemetry task, then park this task forever
      Telemetry t = {};
      t.tilt = tilt;
      t.gyroRate = gyroRate;
      t.fallen = true;
      xQueueOverwrite(telemetryQueue, &t);

      vTaskSuspend(NULL);
    }

    // -------------------------------------------------
    // 3. READ BOTH ENCODERS
    // -------------------------------------------------

    int32_t leftCount;
    int32_t rightCount;

    // Very short section; plain interrupt disable is fine
    noInterrupts();
    leftCount = leftEncoderCount;
    rightCount = rightEncoderCount;
    interrupts();

    int32_t deltaLeft =
      (leftCount - previousLeftCount) * LEFT_ENCODER_SIGN;

    int32_t deltaRight =
      (rightCount - previousRightCount) * RIGHT_ENCODER_SIGN;

    previousLeftCount = leftCount;
    previousRightCount = rightCount;

    float averageDelta = (deltaLeft + deltaRight) * 0.5f;
    float rawSpeed = averageDelta / dt;

    speedCountsPerSecond +=
      SPEED_FILTER * (rawSpeed - speedCountsPerSecond);

    // -------------------------------------------------
    // 4. OUTER SPEED PI CONTROLLER (desired speed = 0)
    // -------------------------------------------------

    float speedError = -speedCountsPerSecond * SPEED_SIGN;

    speedIntegral += speedError * dt;
    speedIntegral = constrain(speedIntegral,
                              -MAX_SPEED_INTEGRAL,
                               MAX_SPEED_INTEGRAL);

    float desiredAngle =
      SPEED_KP * speedError +
      SPEED_KI * speedIntegral;

    desiredAngle = constrain(desiredAngle,
                             -MAX_DESIRED_ANGLE,
                              MAX_DESIRED_ANGLE);

    // -------------------------------------------------
    // 5. INNER ANGLE PID CONTROLLER
    // -------------------------------------------------

    float angleError = desiredAngle - tilt;

    angleIntegral += angleError * dt;
    angleIntegral = constrain(angleIntegral,
                              -MAX_ANGLE_INTEGRAL,
                               MAX_ANGLE_INTEGRAL);

    // Derivative on measurement to reduce derivative kick
    float angleOutput =
      ANGLE_KP * angleError +
      ANGLE_KI * angleIntegral -
      ANGLE_KD * gyroRate;

    int motorCommand =
      constrain((int)(MOTOR_SIGN * angleOutput), -MAX_PWM, MAX_PWM);

    if (abs(motorCommand) < DEADBAND) motorCommand = 0;

    // -------------------------------------------------
    // 6. DRIVE MOTORS
    // -------------------------------------------------

    motorDrive(motorCommand);

    // -------------------------------------------------
    // 7. PUBLISH TELEMETRY (non-blocking, latest value wins)
    // -------------------------------------------------

    if (DEBUG_PRINT) {
      Telemetry t;
      t.tilt = tilt;
      t.gyroRate = gyroRate;
      t.desiredAngle = desiredAngle;
      t.speedIntegral = speedIntegral;
      t.speed = speedCountsPerSecond;
      t.motorCommand = motorCommand;
      t.loopTimeUs = micros() - now;
      t.fallen = false;
      xQueueOverwrite(telemetryQueue, &t);
    }
  }
}

// =====================================================
// TELEMETRY TASK - 5 Hz, low priority
// Serial printing here can never delay the control loop,
// because balanceTask preempts it.
// =====================================================

void telemetryTask(void *pvParameters) {
  (void)pvParameters;

  TickType_t lastWakeTime = xTaskGetTickCount();
  Telemetry t;

  for (;;) {
    vTaskDelayUntil(&lastWakeTime, TELEMETRY_PERIOD);

    if (xQueuePeek(telemetryQueue, &t, 0) != pdTRUE) {
      continue;   // nothing published yet
    }

    if (t.fallen) {
      Serial.print("FALL DETECTED - MOTORS DISABLED (angle ");
      Serial.print(t.tilt);
      Serial.println(")");

      // Nothing more to report; stop this task too
      vTaskSuspend(NULL);
    }

    if (!DEBUG_PRINT) continue;

    Serial.print("ANGLE: ");
    Serial.print(t.tilt);

    Serial.print(" | GYRO: ");
    Serial.print(t.gyroRate);

    Serial.print(" | TARGET: ");
    Serial.print(t.desiredAngle);

    Serial.print(" | INT: ");
    Serial.print(t.speedIntegral);

    Serial.print(" | SPEED: ");
    Serial.print(t.speed);

    Serial.print(" | OUTPUT: ");
    Serial.print(t.motorCommand);

    Serial.print(" | LOOP us: ");
    Serial.println(t.loopTimeUs);
  }
}

// =====================================================
// SETUP - hardware init, calibration, then start RTOS
// =====================================================

void setup() {

  Serial.begin(115200);
  delay(1500);

  // Motor pins
  pinMode(PWMA, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);

  pinMode(PWMB, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);

  pinMode(STBY, OUTPUT);

  digitalWrite(STBY, LOW);
  motorsStop();

  // Encoder pins
  pinMode(ENC_L_A, INPUT_PULLUP);
  pinMode(ENC_L_B, INPUT_PULLUP);

  pinMode(ENC_R_A, INPUT_PULLUP);
  pinMode(ENC_R_B, INPUT_PULLUP);

  leftEncoderState =
    (digitalRead(ENC_L_A) << 1) | digitalRead(ENC_L_B);

  rightEncoderState =
    (digitalRead(ENC_R_A) << 1) | digitalRead(ENC_R_B);

  attachInterrupt(digitalPinToInterrupt(ENC_L_A), leftEncoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_L_B), leftEncoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R_A), rightEncoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R_B), rightEncoderISR, CHANGE);

  // MPU6050 I2C
  Wire.setSDA(MPU_SDA);
  Wire.setSCL(MPU_SCL);
  Wire.begin();
  Wire.setClock(400000);

  if (!mpu.begin(0x68, &Wire)) {
    Serial.println("MPU6050 not found!");
    while (1) {
      motorsStop();
      delay(100);
    }
  }

  mpu.setAccelerometerRange(MPU6050_RANGE_2_G);
  mpu.setGyroRange(MPU6050_RANGE_250_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_94_HZ);

  calibrateMPU();

  // Reset encoder counts after calibration
  noInterrupts();
  leftEncoderCount = 0;
  rightEncoderCount = 0;
  interrupts();

  // 1-slot mailbox for telemetry
  telemetryQueue = xQueueCreate(1, sizeof(Telemetry));

  BaseType_t ok1 = xTaskCreate(balanceTask, "Balance",
                               BALANCE_STACK_WORDS, NULL,
                               BALANCE_TASK_PRIORITY, NULL);

  BaseType_t ok2 = xTaskCreate(telemetryTask, "Telemetry",
                               TELEMETRY_STACK_WORDS, NULL,
                               TELEMETRY_TASK_PRIORITY, NULL);

  if (telemetryQueue == NULL || ok1 != pdPASS || ok2 != pdPASS) {
    Serial.println("RTOS init failed (out of heap?)");
    while (1) {
      motorsStop();
      delay(100);
    }
  }

  Serial.println("Balancing controller ready - starting scheduler");

  vTaskStartScheduler();   // never returns

  // Only reached if the scheduler couldn't start
  Serial.println("Scheduler failed to start");
  while (1) {
    motorsStop();
  }
}

// Not used: all work happens in tasks.
void loop() {
}
