#include <LiquidCrystal.h>
#include <AccelStepper.h>
#include <Servo.h>

// ---------- Sorting types (must be above all functions) ----------
struct Layer {
  float lo;          // lower bound (ohms)
  float hi;          // upper bound of the bounded range (ohms)
  bool  openEnded;   // bin 7 catches everything above hi
};

//                lo    hi    open
Layer L1 = {0,    200,  false};   // 7 bins of 28.57
Layer L2 = {201,  1001, false};   // 7 bins of 114.29
Layer L3 = {1001, 7001, true};    // 6 bins of 1000, bin 7 open-ended

// ---------- LCD ----------
// LiquidCrystal(rs, enable, d4, d5, d6, d7)
LiquidCrystal lcd(7, 6, 5, 4, 3, 2);

// ---------- Servo ----------
const int SERVO_PIN    = A4;

const int OPEN_ANGLE   = 90;
const int THROW_ANGLE  = 0;
const int PRESS_ANGLE  = 180;
const int START_ANGLE  = OPEN_ANGLE;

const int SERVO_STEP   = 2;   // degrees per update
const int SERVO_DELAY  = 30;  // ms between updates (normal speed)
const int THROW_DELAY  = 10;  // ms between updates when throwing (lower = faster)

Servo servo;
int currentAngle = START_ANGLE;

// ---------- Steppers ----------
const int NUM_LAYERS = 3;

const long  FULL_STEPS_PER_REV = 200;  // NEMA 11, 1.8 deg
const int   MICROSTEPS         = 16;   // must match MS1/MS2/MS3 wiring
const long  STEPS_PER_REV      = FULL_STEPS_PER_REV * MICROSTEPS;
const float RPM                = 10.0;

const float STEPPER_MAX_SPEED    = RPM * STEPS_PER_REV / 60.0;
const float STEPPER_ACCELERATION = 2000;

const int  USABLE_BINS     = 7;                                  // bins 1 to 7
const int  SLOTS_PER_LAYER = 8;                                  // bin 0 is dead
const long STEPS_PER_SLOT  = STEPS_PER_REV;                      // 1 motor revolution = 1 bin (gears)
const long STEPS_PER_CIRCLE = STEPS_PER_SLOT * SLOTS_PER_LAYER;  // one full turn of the layer

// layers[0] = L1, layers[1] = L2, layers[2] = L3
AccelStepper layers[NUM_LAYERS] = {
  AccelStepper(AccelStepper::DRIVER, 8, 9),    // L1: STEP_PIN, DIR_PIN
  AccelStepper(AccelStepper::DRIVER, 10, 11),  // L2
  AccelStepper(AccelStepper::DRIVER, 12, 13)   // L3
};

// ---------- Conveyor (loads resistors) ----------
const int  CONVEYOR_STEP_PIN       = A5;             // DIR is wired to 5V, so it only turns one way
const int  RESISTORS_PER_TURN      = 12;
const float CONVEYOR_RPM           = 10.0;
const unsigned int CONVEYOR_HALF_STEP_US = 30000000.0 / (CONVEYOR_RPM * STEPS_PER_REV);
const int  DROP_TIME               = 500;            // ms for the resistor to land

// ---------- Limit switches (homing) ----------
// Order matches layers[]: L1, L2, L3
const int LIMIT_PINS[NUM_LAYERS] = {A1, A2, A3};

// What the switch output reads while the switch is PRESSED.
// If homing fails with "stuck pressed" although nothing is pressed, change this to HIGH.
const int LIMIT_PRESSED = LOW;

// Direction each layer turns to find its switch: -1 or +1 (+1 = towards higher bins)
const int HOME_DIR[NUM_LAYERS] = {-1, -1, -1};

// Steps from the switch trigger point to the centre of the dead slot (bin 0).
// Positive = towards higher bins. 3200 steps = 1 bin, about 71 steps = 1 degree.
const long HOME_OFFSET[NUM_LAYERS] = {0, 0, 0};

const float HOME_FAST_SPEED = STEPPER_MAX_SPEED;        // steps/s, first search
const float HOME_SLOW_SPEED = 100.0;                    // steps/s, precise second touch
const long  HOME_CLEARANCE  = 100;                      // extra steps after the switch releases
const long  HOME_MAX_SEARCH = STEPS_PER_CIRCLE + STEPS_PER_SLOT;  // give up after this
const long  HOME_MAX_RELEASE = STEPS_PER_SLOT;          // switch must release within 1 bin

// ---------- Resistance meter ----------
const int   ANALOG_PIN = A0;
const float ANALOG_MAX = 1023.0;
const float V_SUPPLY   = 5.0;
const float R_KNOWN    = 1000.0;
const float NO_READING = -1.0;

// Returns resistance in ohms, or NO_READING if the circuit is open.
float readResistance() {
  int reading = analogRead(ANALOG_PIN);
  if (reading == 0) return NO_READING;

  float vMeasured = reading * V_SUPPLY / ANALOG_MAX;
  return R_KNOWN * (V_SUPPLY / vMeasured - 1);
}

void showResistance(float ohm) {
  lcd.setCursor(0, 1);
  if (ohm == NO_READING) {
    lcd.print("      Open      ");
  } else if (ohm > 999.99) {
    lcd.print(ohm / 1000.0);
    lcd.print(" K Ohm   ");
  } else {
    lcd.print(ohm);
    lcd.print(" Ohm     ");
  }
}

const float STABLE_WITHIN_PERCENT = 2.0;   // readings must differ by less than this %
const int   STABLE_READINGS       = 5;     // how many times in a row

float measureAndShow() {
  lcd.setCursor(0, 0);
  lcd.print("Measuring...     ");

  float last = readResistance();
  int stable = 0;

  for (int tries = 0; tries < 60 && stable < STABLE_READINGS; tries++) {
    delay(500);
    float now = readResistance();
    showResistance(now);

    if (now == NO_READING) { continue; }

    float changePercent = abs(now - last) / last * 100.0;

    if (changePercent < STABLE_WITHIN_PERCENT) stable++;
    else stable = 0;

    last = now;
  }

  return last;
}

// ---------- Sorting ----------
// Which layer a resistor belongs to (1 to 3)
int layerFor(float ohms) {
  if (ohms <= 200)  return 1;
  if (ohms <= 1000) return 2;
  return 3;
}

// Returns the bin number 1 to 7 (bin 0 is never returned)
int binFor(const Layer &L, float ohms) {
  int rangeBins = L.openEnded ? USABLE_BINS - 1 : USABLE_BINS;

  float width = (L.hi - L.lo) / rangeBins;
  int idx = (int)((ohms - L.lo) / width);
  if (idx < 0) idx = 0;
  if (idx >= rangeBins) idx = L.openEnded ? rangeBins : rangeBins - 1;

  return idx + 1;   // shift up so bin 0 is skipped
}

// The bin number is the slot number
long stepsForBin(int bin) {
  return (long)bin * STEPS_PER_SLOT;
}

// Moves a layer to a bin by the shortest way around the circle.
void moveToBin(AccelStepper &stepper, int bin) {
  long diff = (stepsForBin(bin) - stepper.currentPosition()) % STEPS_PER_CIRCLE;
  if (diff >  STEPS_PER_CIRCLE / 2) diff -= STEPS_PER_CIRCLE;
  if (diff < -STEPS_PER_CIRCLE / 2) diff += STEPS_PER_CIRCLE;
  stepper.move(diff);
}

void showSortedTo(int layer, int bin) {
  lcd.setCursor(0, 0);
  if (layer == 0 || bin == 0) {
    lcd.print("Not sorted      ");
  } else {
    lcd.print("Sorting L");
    lcd.print(layer);
    lcd.print(" Bin ");
    lcd.print(bin);
    lcd.print(" ");              // "Sorted L2 Bin 3" is 15 chars, +1 = 16
  }
}

// Sets the targets. Does not move anything yet.
void sortResistor(float ohm) {
  if (ohm == NO_READING) { showSortedTo(0, 0); return; }

  int layer = layerFor(ohm);
  const Layer &L = (layer == 1) ? L1 : (layer == 2) ? L2 : L3;
  int bin = binFor(L, ohm);

  moveToBin(layers[layer - 1], bin);

  // home all higher layers (layer 1 homes 2 and 3, layer 2 homes 3)
  for (int i = layer; i < NUM_LAYERS; i++) moveToBin(layers[i], 0);

  showSortedTo(layer, bin);
}

// ---------- Motion helpers ----------
// Runs all layers at the same time until each reaches its target.
void runAllToPosition() {
  bool moving = true;
  while (moving) {
    moving = false;
    for (int i = 0; i < NUM_LAYERS; i++) {
      if (layers[i].distanceToGo() != 0) {
        layers[i].run();
        moving = true;
      }
    }
  }
}

// Moves the servo gradually to the target angle. msg is optional.
void moveAngle(int angle, int stepDelay = SERVO_DELAY) {
  angle = constrain(angle, 0, 180);

  while (currentAngle != angle) {
    // clamp the last step so odd differences cannot overshoot and loop forever
    currentAngle += constrain(angle - currentAngle, -SERVO_STEP, SERVO_STEP);
    servo.write(currentAngle);
    delay(stepDelay);
  }
}

void showLine(int row, const char* msg) {
  lcd.setCursor(0, row);
  lcd.print(msg);
  for (int i = strlen(msg); i < 16; i++) lcd.print(' ');
}

void servoOpen()  { showLine(0, "Opening..."); showLine(1, ""); moveAngle(OPEN_ANGLE); }
void servoThrow() { showLine(0, "Throwing..."); moveAngle(THROW_ANGLE, THROW_DELAY);} // throw it off faster than regular speed
void servoPress() { showLine(0, "Pressing..."); moveAngle(PRESS_ANGLE); }

// ---------- Conveyor ----------
// Turns the conveyor 1/12 turn, which drops one resistor onto the ohmmeter.
void dropResistor() {
  static int  drops    = 0;   // resistors dropped in this turn
  static long position = 0;   // steps made in this turn

  showLine(0, "Loading...");
  showLine(1, "");

  // 3200 / 12 is not a whole number, so aim for the exact place of each drop.
  // This way the rounding never adds up.
  drops++;
  long target = drops * STEPS_PER_REV / RESISTORS_PER_TURN;

  while (position < target) {
    digitalWrite(CONVEYOR_STEP_PIN, HIGH);
    delayMicroseconds(CONVEYOR_HALF_STEP_US);
    digitalWrite(CONVEYOR_STEP_PIN, LOW);
    delayMicroseconds(CONVEYOR_HALF_STEP_US);
    position++;
  }

  if (drops == RESISTORS_PER_TURN) { drops = 0; position = 0; }   // full turn done

  delay(DROP_TIME);
}

// ---------- Homing ----------
// True if the switch is in the wanted state. Reads twice to ignore short noise spikes.
bool switchIs(int layer, bool pressed) {
  if ((digitalRead(LIMIT_PINS[layer]) == LIMIT_PRESSED) != pressed) return false;
  delayMicroseconds(500);
  return (digitalRead(LIMIT_PINS[layer]) == LIMIT_PRESSED) == pressed;
}

// Shows which layer failed and stops the machine, so nothing gets sorted into wrong bins.
void homingFailed(int layer, const char* reason) {
  showLine(0, "Homing failed L");
  lcd.setCursor(15, 0);
  lcd.print(layer + 1);
  showLine(1, reason);
  while (true) { }   // fix the problem, then press reset
}

// Turns all layers at the same time until each switch is pressed (or released).
// towardSwitch: true = search direction, false = back away.
void runUntilSwitch(bool pressed, bool towardSwitch, float speed, long maxSteps, const char* failReason) {
  bool done[NUM_LAYERS];
  for (int i = 0; i < NUM_LAYERS; i++) {
    done[i] = false;
    layers[i].setCurrentPosition(0);   // count the steps of this move from 0
    layers[i].setSpeed((towardSwitch ? HOME_DIR[i] : -HOME_DIR[i]) * speed);
  }

  int remaining = NUM_LAYERS;
  while (remaining > 0) {
    for (int i = 0; i < NUM_LAYERS; i++) {
      if (done[i]) continue;

      if (switchIs(i, pressed)) {
        layers[i].setCurrentPosition(layers[i].currentPosition());   // stop here
        done[i] = true;
        remaining--;
      } else if (labs(layers[i].currentPosition()) >= maxSteps) {
        homingFailed(i, failReason);
      } else {
        layers[i].runSpeed();
      }
    }
  }
}

// Backs all layers off their switches, plus a little clearance.
void releaseSwitches() {
  runUntilSwitch(false, false, HOME_FAST_SPEED, HOME_MAX_RELEASE, "stuck pressed");
  for (int i = 0; i < NUM_LAYERS; i++) layers[i].move(-HOME_DIR[i] * HOME_CLEARANCE);
  runAllToPosition();
}

// Finds the dead slot (bin 0) of every layer and makes it position 0.
void homeAll() {
  showLine(0, "Homing...");
  showLine(1, "");

  releaseSwitches();   // in case a layer already sits on its switch
  runUntilSwitch(true, true, HOME_FAST_SPEED, HOME_MAX_SEARCH, "switch not found");
  releaseSwitches();
  runUntilSwitch(true, true, HOME_SLOW_SPEED, HOME_MAX_RELEASE, "switch not found");

  // go from the switch to the centre of the dead slot
  for (int i = 0; i < NUM_LAYERS; i++) layers[i].move(HOME_OFFSET[i]);
  runAllToPosition();
  for (int i = 0; i < NUM_LAYERS; i++) layers[i].setCurrentPosition(0);

  showLine(0, "Homing done");
  delay(500);
}

// ---------- Arduino entry points ----------
void setup() {
  pinMode(CONVEYOR_STEP_PIN, OUTPUT);

  for (int i = 0; i < NUM_LAYERS; i++) {
    layers[i].setMaxSpeed(STEPPER_MAX_SPEED);
    layers[i].setAcceleration(STEPPER_ACCELERATION);
    // pull-up keeps the pin from floating; not used for modules that go HIGH when pressed
    pinMode(LIMIT_PINS[i], LIMIT_PRESSED == LOW ? INPUT_PULLUP : INPUT);
  }

  lcd.begin(16, 2);
  lcd.setCursor(0, 0);
  lcd.print("Resistance Meter");

  servo.attach(SERVO_PIN);
  servo.write(START_ANGLE);  // jumps to start position at full speed
  delay(1000);                // let it arrive

  homeAll();                  // find bin 0 on every layer
}

void loop() {
  // drop one resistor onto the ohmmeter (the servo is open here)
  dropResistor();

  // measure resistor and display measurement
  servoPress();
  delay(500);
  float ohm = measureAndShow();

  // set the target for the right layer, then move it there
  sortResistor(ohm);
  runAllToPosition();

  // // servo lifts and throws the resistor to the bin
  servoThrow();
  delay(1000);  // let it fall off

  // // open servo again for the next resistor
  servoOpen();
  delay(500);
}