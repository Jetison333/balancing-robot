#include <Wire.h>

const int MPU = 0x68;
float accX, accY, accZ;
float gyroX, gyroY, gyroZ;

const int DIR_PIN_1  = 3;
const int STEP_PIN_1 = 46;
const int DIR_PIN_2  = 4;
const int STEP_PIN_2 = 5;

// PID gains
const float Kp        = 0.0002;
const float Ki        = -0.000002;
const float Kd        = -0.00002;
const float DEAD_ZONE = 1.0;

const float Balance        = 1.5;
const float gyroCalibration = 0.7;

// PID state
float filteredPitch = 0.0;
float integral      = 0.0;
float prevPitch     = 0.0;
const float INTEGRAL_LIMIT = 50.0;
const float ALPHA          = 0.98;

unsigned long lastTime = 0;

volatile bool motorRunning = false;

hw_timer_t   *stepTimer = NULL;
portMUX_TYPE  timerMux  = portMUX_INITIALIZER_UNLOCKED;

void IRAM_ATTR onStepTimer() {
  if (!motorRunning) return;
  static bool pinState = false;
  pinState = !pinState;
  if (pinState) {
    REG_WRITE(GPIO_OUT_W1TS_REG,  1 << STEP_PIN_2);
    REG_WRITE(GPIO_OUT1_W1TS_REG, 1 << (STEP_PIN_1 - 32));
  } else {
    REG_WRITE(GPIO_OUT_W1TC_REG,  1 << STEP_PIN_2);
    REG_WRITE(GPIO_OUT1_W1TC_REG, 1 << (STEP_PIN_1 - 32));
  }
}

void setup() {
  Serial.begin(115200);
  Wire.begin(45, 35);

  pinMode(DIR_PIN_1,  OUTPUT);
  pinMode(STEP_PIN_1, OUTPUT);
  pinMode(DIR_PIN_2,  OUTPUT);
  pinMode(STEP_PIN_2, OUTPUT);

  Wire.beginTransmission(MPU);
  Wire.write(0x6B);
  Wire.write(0x00);
  Wire.endTransmission(true);
  Wire.setClock(400000);

  stepTimer = timerBegin(1000000);
  timerAttachInterrupt(stepTimer, &onStepTimer);
  timerAlarm(stepTimer, 1000, true, 0);

  lastTime = micros();
}

void loop() {
  Wire.beginTransmission(MPU);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU, 14, true);

  accX  = (int16_t)(Wire.read() << 8 | Wire.read()) / 16384.0;
  accY  = (int16_t)(Wire.read() << 8 | Wire.read()) / 16384.0;
  accZ  = (int16_t)(Wire.read() << 8 | Wire.read()) / 16384.0;
  Wire.read(); Wire.read();
  gyroX = (int16_t)(Wire.read() << 8 | Wire.read()) / 131.0;
  gyroY = (int16_t)(Wire.read() << 8 | Wire.read()) / 131.0;
  gyroZ = (int16_t)(Wire.read() << 8 | Wire.read()) / 131.0;

  gyroY += gyroCalibration;

  unsigned long now = micros();
  float dt = (now - lastTime) / 1000000.0;
  lastTime = now;

  float accelPitch = (atan2(-accZ, accX) * 180.0 / PI) - 180.0;
  if (accelPitch < -180.0) accelPitch += 360.0;

  filteredPitch = ALPHA * (filteredPitch + gyroY * dt) + (1.0 - ALPHA) * accelPitch;

  float derivative = gyroY;

  float error = filteredPitch + Balance;

  if (abs(error) > DEAD_ZONE && abs(error) < 45) {
    integral += error * dt;
    integral  = constrain(integral, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);

    float output = (Kp * error) + (Ki * integral) + (Kd * derivative);

    int  pulseDelay = (int)constrain((1.0 / abs(output)), 350, 100000);
    bool forward    = output > 0;

    digitalWrite(DIR_PIN_1, forward);
    digitalWrite(DIR_PIN_2, forward);

    timerAlarm(stepTimer, pulseDelay, true, 0);

    portENTER_CRITICAL(&timerMux);
    motorRunning = true;
    portEXIT_CRITICAL(&timerMux);
  } else {
    integral = 0.0;
    portENTER_CRITICAL(&timerMux);
    motorRunning = false;
    portEXIT_CRITICAL(&timerMux);
  }
}