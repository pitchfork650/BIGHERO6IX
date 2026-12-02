/* ************************************************************************************************* */
// UCSD ECE 5 Lab 4: Line Following Robot with PID
// Team: Big Hero 6ix (Simar Singh, Gavin Huang, John Barojas, Paresh Prabhu Raj)
// Based on ECE 5 Lab 4 V 4.0 by MingWei Yeoh, Korey Huynh, and Karcher Morris
/* ************************************************************************************************* */

#include <Arduino.h>
#include <L298NX2.h>

// Robot Settings
#define PRINTALLDATA        0   // 0 for track run, 1 for serial debug
#define NOMINALSPEED        80  // Base motor speed
#define MAX_SPEED           200 // Maximum motor PWM speed
#define MIN_FORWARD_SPEED   80  // Minimum forward command when centered/going straight
#define MIN_ACTIVE_SPEED    70  // Minimum PWM magnitude when any motor command is non-zero
#define REVERSE_SPEED       90  // Reverse PWM speed when robot goes off track
#define REVERSE_TURN_BIAS   15  // Extra reverse PWM on outer wheel to arc back toward the line (0 for straight reverse)
#define LOST_LINE_CYCLES    4   // Consecutive off-line readings (~20 ms) before triggering reverse

// Motor driver pins (Left: ENA, IN1, IN2 | Right: ENB, IN3, IN4)
L298NX2 DriveMotors(42, 41, 40, 37, 39, 38);

enum side {LEFT, RIGHT};

// 7 photoresistors from left to right (IO8 to IO2)
int LDR_Pin[] = {8, 7, 6, 5, 4, 3, 2};

// Potentiometer pins
const int S_pin = 13; // Speed
const int P_pin = 12; // Proportional
const int I_pin = 11; // Integral
const int D_pin = 10; // Derivative

int led_Pins[] = {46}; // Calibration LED

// Potentiometer readings
int SpRead = 0;
int kPRead = 0;
int kIRead = 0;
int kDRead = 0;

// Calibration and sensor variables
float Mn[20];
float Mx[20];
float LDRf[20];
int LDR[20];
int rawPResistorData[20];
int totalPhotoResistors = sizeof(LDR_Pin) / sizeof(LDR_Pin[0]);
int numLEDs = sizeof(led_Pins) / sizeof(led_Pins[0]);
int MxRead;
float CriteriaForMax;
int leftHighestPR, highestPResistor, rightHighestPR;
float AveRead, WeightedAve;

// Motor control, PID, and off-track recovery variables
int M1SpeedtoMotor, M2SpeedtoMotor;
int Turn, M1P = 0, M2P = 0;
float error = 0, lasterror = 0, sumerror = 0;
float last_valid_error = 0;
float kP, kI, kD;
unsigned long lastPrintTime = 0;
bool hasSeenLine = false;
bool isOffTrack = false;
int lostLineCount = 0;

// Forward declarations
void Calibrate();
void CalibrateHelper(int numberOfMeasurements, boolean ifCalibratingBlack);
void setLeds(int x);
void ReadPotentiometers();
int ReadPotentiometerHelper(int pin, int min_res, int max_res, int min_val, int max_val);
void ReadPhotoResistors();
void RunMotors();
void runMotorAtSpeed(side _side, int speed);
void CalcError();
void PID_Turn();
void Print();

void setup() {
#if PRINTALLDATA
  Serial.begin(115200);
#endif

  for (int i = 0; i < numLEDs; i++) {
    pinMode(led_Pins[i], OUTPUT);
  }

  runMotorAtSpeed(LEFT, 0);
  runMotorAtSpeed(RIGHT, 0);

  Calibrate();

  ReadPotentiometers();
}

void loop() {
  ReadPotentiometers();
  ReadPhotoResistors();
  CalcError();
  PID_Turn();
  RunMotors();

#if PRINTALLDATA
  Print();
#else
  delay(5);
#endif
}

// Calibration routine
void Calibrate() {
  int numberOfMeasurements = 20;

  CalibrateHelper(numberOfMeasurements, false); // White

  setLeds(0);
  delay(2000);

  CalibrateHelper(numberOfMeasurements, true);  // Black

#if PRINTALLDATA
  Serial.print("White Vals: ");
  for (int i = 0; i < totalPhotoResistors; i++) {
    Serial.print(String(Mn[i]) + " ");
  }
  Serial.println();

  Serial.print("Black Vals: ");
  for (int i = 0; i < totalPhotoResistors; i++) {
    Serial.print(String(Mx[i]) + " ");
  }
  Serial.println();

  Serial.print("Delta Vals: ");
  for (int i = 0; i < totalPhotoResistors; i++) {
    Serial.print(String(Mx[i] - Mn[i]) + " ");
  }
  Serial.println();
#endif

  setLeds(1);
  delay(1500);
  setLeds(0);
}

void CalibrateHelper(int numberOfMeasurements, boolean ifCalibratingBlack) {
#if PRINTALLDATA
  if (ifCalibratingBlack)
    Serial.println("\nCalibrating Black");
  else
    Serial.println("\nCalibrating White");
#endif

  for (int i = 0; i < 4; i++) {
    setLeds(1);
    delay(250);
    setLeds(0);
    delay(250);
  }

  setLeds(1);
  delay(250);

  for (int i = 0; i < numberOfMeasurements; i++) {
    for (int pin = 0; pin < totalPhotoResistors; pin++) {
      LDRf[pin] = LDRf[pin] + (float)analogRead(LDR_Pin[pin]);
      delay(2);
    }
#if PRINTALLDATA
    Serial.print(". ");
#endif
  }

  for (int pin = 0; pin < totalPhotoResistors; pin++) {
    if (ifCalibratingBlack) {
      Mx[pin] = round(LDRf[pin] / (float)numberOfMeasurements);
    } else {
      Mn[pin] = round(LDRf[pin] / (float)numberOfMeasurements);
    }
    LDRf[pin] = 0.0;
  }

#if PRINTALLDATA
  Serial.println(" Done!");
#endif
  setLeds(0);
  delay(250);
}

void setLeds(int x) {
  for (int i = 0; i < numLEDs; i++) {
    digitalWrite(led_Pins[i], x);
  }
}

// Read potentiometers
void ReadPotentiometers() {
  SpRead = ReadPotentiometerHelper(S_pin, 0, 4095, 0, MAX_SPEED - NOMINALSPEED);
  kPRead = ReadPotentiometerHelper(P_pin, 0, 4095, 0, 100);
  kIRead = ReadPotentiometerHelper(I_pin, 0, 4095, 0, 100);
  kDRead = ReadPotentiometerHelper(D_pin, 0, 4095, 0, 100);
}

int ReadPotentiometerHelper(int pin, int min_res, int max_res, int min_val, int max_val) {
  return constrain(map(analogRead(pin), min_res, max_res, min_val, max_val), min_val, max_val);
}

// Read photoresistors and normalize
void ReadPhotoResistors() {
  for (int i = 0; i < totalPhotoResistors; i++) {
    rawPResistorData[i] = analogRead(LDR_Pin[i]);
    if (Mx[i] != Mn[i]) {
      LDR[i] = map(rawPResistorData[i], Mn[i], Mx[i], 0, 100);
    } else {
      LDR[i] = 50;
    }
    LDR[i] = constrain(LDR[i], 0, 100);
  }
}

// Drive motors
void RunMotors() {
  if (isOffTrack) {
    // Reverse back toward the line; bias gently toward the side where the line was last seen
    int leftRev = -REVERSE_SPEED;
    int rightRev = -REVERSE_SPEED;

    if (last_valid_error > 0.1) {
      // Line exited to the right: reverse left wheel slightly faster to swing nose right while backing up
      leftRev -= REVERSE_TURN_BIAS;
    } else if (last_valid_error < -0.1) {
      // Line exited to the left: reverse right wheel slightly faster to swing nose left while backing up
      rightRev -= REVERSE_TURN_BIAS;
    }

    M1SpeedtoMotor = constrain(leftRev, -MAX_SPEED, MAX_SPEED);
    M2SpeedtoMotor = constrain(rightRev, -MAX_SPEED, MAX_SPEED);
  } else {
    int baseSpeed = NOMINALSPEED + SpRead;
    int leftTarget = baseSpeed + M1P;
    int rightTarget = baseSpeed + M2P;

    if (leftTarget >= 0 && leftTarget < MIN_FORWARD_SPEED) {
      leftTarget = MIN_FORWARD_SPEED;
    }
    if (rightTarget >= 0 && rightTarget < MIN_FORWARD_SPEED) {
      rightTarget = MIN_FORWARD_SPEED;
    }

    M1SpeedtoMotor = constrain(leftTarget, -MAX_SPEED, MAX_SPEED);
    M2SpeedtoMotor = constrain(rightTarget, -MAX_SPEED, MAX_SPEED);
  }

  runMotorAtSpeed(LEFT, M1SpeedtoMotor);
  runMotorAtSpeed(RIGHT, M2SpeedtoMotor);
}

void runMotorAtSpeed(side _side, int speed) {
  int mag = abs(speed);
  if (mag > 0 && mag < MIN_ACTIVE_SPEED) {
    mag = MIN_ACTIVE_SPEED;
  }
  mag = constrain(mag, 0, MAX_SPEED);

  if (_side == LEFT) {
    DriveMotors.setSpeedA(mag);
    if (speed > 0)
      DriveMotors.forwardA();
    else if (speed < 0)
      DriveMotors.backwardA();
    else
      DriveMotors.stopA();
  }
  if (_side == RIGHT) {
    DriveMotors.setSpeedB(mag);
    if (speed > 0)
      DriveMotors.forwardB();
    else if (speed < 0)
      DriveMotors.backwardB();
    else
      DriveMotors.stopB();
  }
}

// Calculate error from line sensor array
void CalcError() {
  MxRead = -99;
  AveRead = 0.0;
  for (int i = 0; i < totalPhotoResistors; i++) {
    if (MxRead < LDR[i]) {
      MxRead = LDR[i];
      highestPResistor = i;
    }
    AveRead = AveRead + (float)LDR[i] / (float)totalPhotoResistors;
  }

  CriteriaForMax = 1.25;
  if (MxRead > CriteriaForMax * AveRead && MxRead > 15) {
    // Line detected
    hasSeenLine = true;
    lostLineCount = 0;
    isOffTrack = false;

    if (highestPResistor != 0)
      leftHighestPR = highestPResistor - 1;
    else
      leftHighestPR = highestPResistor;

    if (highestPResistor != totalPhotoResistors - 1)
      rightHighestPR = highestPResistor + 1;
    else
      rightHighestPR = highestPResistor;

    float numerator = (float)(LDR[leftHighestPR] * leftHighestPR) +
                      (float)(LDR[highestPResistor] * highestPResistor) +
                      (float)(LDR[rightHighestPR] * rightHighestPR);
    float denominator = (float)LDR[leftHighestPR] +
                        (float)LDR[highestPResistor] +
                        (float)LDR[rightHighestPR];

    if (denominator > 0) {
      WeightedAve = numerator / denominator;
      error = WeightedAve - 3.0;
      last_valid_error = error;
    }
  } else {
    // No line detected under any photoresistor
    if (hasSeenLine) {
      lostLineCount++;
      if (lostLineCount >= LOST_LINE_CYCLES) {
        isOffTrack = true;
      }
    }

    if (last_valid_error > 0.1) {
      error = 3.0;
    } else if (last_valid_error < -0.1) {
      error = -3.0;
    } else {
      error = 0.0;
    }
  }
}

// PID steering controller
void PID_Turn() {
  kP = (float)kPRead * 1.2;
  kI = (float)kIRead * 0.002;
  kD = (float)kDRead * 0.2;

  if (isOffTrack || abs(error) < 0.25) {
    sumerror = 0;
  } else {
    sumerror = constrain(sumerror + error, -10.0f, 10.0f);
  }

  float deriverror = error - lasterror;
  Turn = (int)round(error * kP + sumerror * kI + deriverror * kD);

  M1P = Turn;
  M2P = -Turn;

  lasterror = error;
}

// Telemetry output for debugging
void Print() {
  unsigned long now = millis();
  if (now - lastPrintTime >= 100) {
    lastPrintTime = now;
    Serial.print("Sp: " + String(SpRead) +
                 " P: " + String(kP) +
                 " I: " + String(kI) +
                 " D: " + String(kD) +
                 " LDR: ");

    for (int i = 0; i < totalPhotoResistors; i++) {
      Serial.print(String(LDR[i]) + " ");
    }

    Serial.print("Err: " + String(error, 2) +
                 " Turn: " + String(Turn));
    if (isOffTrack) {
      Serial.print(" [OFF-TRACK REV]");
    }
    Serial.println(" LMotor: " + String(M1SpeedtoMotor) +
                   " RMotor: " + String(M2SpeedtoMotor));

    setLeds(1);
  }
}