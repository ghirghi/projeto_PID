#include <Servo.h>
#include <Wire.h>
#include "Adafruit_VL53L0X.h"

/* ----------------- Hardware ----------------- */
const int servoPin = 9;

const int potSetpoint = A3;
const int potKp       = A0;
const int potKi       = A1;
const int potKd       = A2;

/* ----------------- Servo ----------------- */
const int SERVO_MIN_ANGLE = 45;
const int SERVO_MAX_ANGLE = 135;
int servoAngle = 90;

/* ----------------- PID ----------------- */
double Kp = 2.0, Ki = 0.3, Kd = 0.2;
double setpoint_cm = 40.0;
double input_cm = 0.0;
double output_control = 0.0;

double error = 0.0, prevError = 0.0;
double integral = 0.0;
double derivative = 0.0, derivative_prev = 0.0;

const double INTEGRAL_MIN = -200.0;
const double INTEGRAL_MAX =  200.0;
const double ERROR_DEADBAND_CM = 0.3;
const double SERVO_CENTER_TOLERANCE = 0.5;

/* ----------------- Timing ----------------- */
const unsigned long SAMPLE_TIME_MS = 50;
unsigned long lastTime = 0;

/* ----------------- Objects ----------------- */
Servo myServo;
Adafruit_VL53L0X lox = Adafruit_VL53L0X();

/* ----------------- Utilities ----------------- */
double mapDouble(long x, long in_min, long in_max, double out_min, double out_max) {
  return (double)(x - in_min) * (out_max - out_min) / (double)(in_max - in_min) + out_min;
}

/* ----------------- Functions ----------------- */

// 1. Read pots
void readPots() {
  setpoint_cm = mapDouble(analogRead(potSetpoint), 0, 1023, 0.0, 40.0);
  Kp = mapDouble(analogRead(potKp), 0, 1023, 0.0, 10.0);
  Ki = mapDouble(analogRead(potKi), 0, 1023, 0.0,  2.0);
  Kd = mapDouble(analogRead(potKd), 0, 1023, 0.0,  2.0);
}

// 2. Measure distance with VL53L0X
void measureDistance() {
  VL53L0X_RangingMeasurementData_t measure;
  lox.rangingTest(&measure, false); // false = no debug print

  if (measure.RangeStatus != 4) {   // 4 = out of range
    input_cm = measure.RangeMilliMeter / 10.0; // convert mm → cm
  } else {
    input_cm = 400; // max fallback
  }

  if (input_cm < 2)   input_cm = 2;
  if (input_cm > 400) input_cm = 400;
}

// 3. Compute PID
void computePID(double dt) {
  error = setpoint_cm - input_cm;
  if (fabs(error) < ERROR_DEADBAND_CM) error = 0.0;

  if (fabs(error) <= SERVO_CENTER_TOLERANCE) {
    servoAngle = 90;
    integral = 0.0;
    derivative_prev = 0.0;
    output_control = 0.0;
    return;
  }

  if (servoAngle > SERVO_MIN_ANGLE && servoAngle < SERVO_MAX_ANGLE) {
    integral += error * dt;
    if (integral > INTEGRAL_MAX) integral = INTEGRAL_MAX;
    if (integral < INTEGRAL_MIN) integral = INTEGRAL_MIN;
  }

  double rawDerivative = (error - prevError) / dt;
  double alpha = 0.7;
  derivative = alpha * derivative_prev + (1 - alpha) * rawDerivative;
  derivative_prev = derivative;

  prevError = error;

  output_control = Kp * error + Ki * integral + Kd * derivative;
}

// 4. Apply servo update
void applyServo() {
  double maxStep = mapDouble(fabs(error), 0, 40, 1.0, 6.0);
  double step = output_control;
  if (step >  maxStep) step =  maxStep;
  if (step < -maxStep) step = -maxStep;

  servoAngle = (int)(servoAngle + step);
  if (servoAngle < SERVO_MIN_ANGLE) servoAngle = SERVO_MIN_ANGLE;
  if (servoAngle > SERVO_MAX_ANGLE) servoAngle = SERVO_MAX_ANGLE;

  myServo.write(servoAngle);
}

// 5. Serial Plotter logging
void logData() {
  Serial.print(setpoint_cm); Serial.print(" ");
     Serial.print(" ");
  Serial.print(servoAngle);  Serial.print(" ");
  Serial.print("potKp");Serial.print(potKp);  Serial.print(" ");
  Serial.print("potKi");Serial.print(potKi);  Serial.print(" ");
  Serial.print("potKd");Serial.print(potKd);  Serial.print(" ");
  Serial.println(output_control);
}

/* ----------------- Setup ----------------- */
void setup() {
  Serial.begin(115200);
  Wire.begin();

  if (!lox.begin()) {
    Serial.println("Failed to find VL53L0X sensor!");
    while (1);
  }

  myServo.attach(servoPin);
  myServo.write(servoAngle);

  lastTime = millis();

  Serial.println("SP PV Servo U");
}

/* ----------------- Main Loop ----------------- */
void loop() {
  unsigned long now = millis();
  if (now - lastTime < SAMPLE_TIME_MS) return;
  double dt = (now - lastTime) / 1000.0;
  lastTime = now;

  readPots();
  measureDistance();
  computePID(dt);
  applyServo();
  logData();
}