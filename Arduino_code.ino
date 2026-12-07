#include <LiquidCrystal.h>
#include <AccelStepper.h>
#include <Servo.h>

// LCD: LiquidCrystal(rs, enable, d4, d5, d6, d7)
LiquidCrystal lcd(7, 6, 5, 4, 3, 2);

// SERVO
const int SERVO_PIN = 0;
Servo servo;

// ==> STEPPER
// Stepper driver pins
const int L1_STEP_PIN = 8;
const int L1_DIR_PIN  = 9;

const int L2_STEP_PIN = 10;
const int L2_DIR_PIN  = 11;

const int L3_STEP_PIN = 12;
const int L3_DIR_PIN  = 13;



AccelStepper stepper1(AccelStepper::DRIVER, L1_STEP_PIN, L1_DIR_PIN);
AccelStepper stepper2(AccelStepper::DRIVER, L2_STEP_PIN, L2_DIR_PIN);
AccelStepper stepper3(AccelStepper::DRIVER, L3_STEP_PIN, L3_DIR_PIN);

const long FULL_STEPS_PER_REV = 200; // NEMA 11 is usually 200 full steps per rev (1.8 deg)
const int  MICROSTEPS         = 16;  // must match the MS1/MS2/MS3 wiring
const long STEPS_PER_REV      = FULL_STEPS_PER_REV * MICROSTEPS;
const float RPM = 10.0;

const float STEPPER_MAXSPEED      = RPM * STEPS_PER_REV / 60.0;
const float STEPPER_ACCELERATION  = 2000;


// Resistance meter
const float ANALOG_MAX = 1023.0;
const float V_SUPPLY   = 5.0;
const float R_KNOWN    = 1000.0;

int   analogPin     = A0;
int   analogReading = 0;
float vMeasured     = 0;
float rUnknown      = 0;

float measureAndShow() {
  analogReading = analogRead(analogPin);

  lcd.setCursor(0, 1);
  if (analogReading == 0) {
    lcd.print("      Open      ");
  } else {
    vMeasured = analogReading * V_SUPPLY / ANALOG_MAX;
    rUnknown = R_KNOWN * (V_SUPPLY / vMeasured - 1);

    if (rUnknown > 999.99) {
      lcd.print(rUnknown / 1000.0);
      lcd.print(" K Ohm   ");
      return rUnknown
    } else {
      lcd.print(rUnknown);
      lcd.print(" Ohm     ");
    }
  }
  return -1.0
}

void moveSteps(AccelStepper stepper, long steps) {
  stepper.move(steps);
  stepper.runToPosition();
}

// void enableMotor(bool on) {
//   digitalWrite(EN_PIN, on ? LOW : HIGH);
// }

void setup() {
  // pinMode(EN_PIN, OUTPUT);
  // enableMotor(false);
  stepper1.setMaxSpeed(STEPPER_MAXSPEED);
  stepper1.setAcceleration(STEPPER_ACCELERATION);

  stepper2.setMaxSpeed(STEPPER_MAXSPEED);
  stepper2.setAcceleration(STEPPER_ACCELERATION);

  stepper3.setMaxSpeed(STEPPER_MAXSPEED);
  stepper3.setAcceleration(STEPPER_ACCELERATION);

  // Each motor moves independently
  // stepper1.moveTo(3200);
  // stepper2.moveTo(-3200);
  // stepper3.moveTo(1600);

  lcd.begin(16, 2);
  lcd.setCursor(0, 0);
  lcd.print("Resistance Meter");

  servo.attach(SERVO_PIN);
  servo.write(90);          // start position
}

void loop() {
  moveSteps(stepper1, STEPS_PER_REV);
  moveSteps(stepper2, STEPS_PER_REV);
  moveSteps(stepper3, STEPS_PER_REV);

  delay(1000);
  measureAndShow();
}