#include <Servo.h>
#include <math.h>

// 1. SERVO AND SENSOR CONFIGURATION

Servo baseServo;
Servo shoulderServo;
Servo elbowServo;
Servo gripperServo;

const int basePin = 6;
const int shoulderPin = 9;
const int elbowPin = 10;
const int gripperPin = 11;

const int trigPin = 3;
const int echoPin = 5;

// 2. ROBOT ARM GEOMETRY

const float L1 = 10.1;
const float L2 = 18.0;

const float X_OFFSET = 11.08;
const float TARGET_Y = -0.3;

// 3. BASE POSITIONS

const int BASE_HOME = 90;
const int BASE_DROP = 135;

const int SCAN_MIN = 0;
const int SCAN_MAX = 180;
const int SCAN_STEP = 2;

// 4. ARM POSITIONS

// Scanning/resting position
const int SCAN_SHOULDER = 130;
const int SCAN_ELBOW = 160;

// Lifting position
const int LIFT_SHOULDER = 80;
const int LIFT_ELBOW = 150;

// Fixed drop position
const int DROP_SHOULDER = 25;
const int DROP_ELBOW = 170;

// Gripper
const int GRIPPER_OPEN = 160;
const int GRIPPER_CLOSED = 110;

// 5. DETECTION SETTINGS

const float MAX_PICKUP_DISTANCE = 15.0;

const int STABLE_SAMPLES = 7;
const int SCAN_DELAY = 35;

// 6. CURRENT SERVO POSITIONS

int currentBase = BASE_HOME;
int currentShoulder = SCAN_SHOULDER;
int currentElbow = SCAN_ELBOW;

// 7. SHOULDER CALIBRATION

const int shoulderCount = 8;

const float shoulderPhysical[shoulderCount] = {
  25, 37, 42, 53, 60, 70, 80, 85
};

const float shoulderCalibration[shoulderCount] = {
  20, 30, 40, 50, 60, 70, 80, 90
};

// 8. ELBOW CALIBRATION

const int elbowCount = 14;

const float elbowPhysical[elbowCount] = {
  77, 88, 95, 105, 120, 126, 140,
  148, 153, 160, 170, 183, 196, 214
};

const float elbowCalibration[elbowCount] = {
  180, 170, 160, 150, 140, 130, 120,
  110, 100, 90, 80, 70, 60, 50
};

// 9. ULTRASONIC SENSOR

float readDistance() {

  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);

  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  long duration = pulseIn(echoPin, HIGH, 30000);

  if (duration == 0) {
    return -1;
  }

  return duration * 0.0343 / 2.0;
}

// 10. MEDIAN DISTANCE READING

float getStableDistance() {

  float readings[STABLE_SAMPLES];

  int count = 0;
  int attempts = 0;

  while (count < STABLE_SAMPLES && attempts < 20) {

    float d = readDistance();

    if (d > 0) {
      readings[count] = d;
      count++;
    }

    attempts++;
    delay(35);
  }

  if (count < STABLE_SAMPLES) {
    return -1;
  }

  // Sort readings
  for (int i = 0; i < count - 1; i++) {

    for (int j = 0; j < count - i - 1; j++) {

      if (readings[j] > readings[j + 1]) {

        float temp = readings[j];
        readings[j] = readings[j + 1];
        readings[j + 1] = temp;
      }
    }
  }

  return readings[count / 2];
}

// 11. SERVO INTERPOLATION

float interpolate (float target, const float input[], const float output[], int count, bool &valid) {

  valid = false;

  if (target < input[0] || target > input[count - 1]) {
    return 0;
  }

  for (int i = 0; i < count - 1; i++) {

    if (target >= input[i] && target <= input[i + 1]) {

      float fraction = (target - input[i]) / (input[i + 1] - input[i]);

      valid = true;

      return output[i] + fraction * (output[i + 1] - output[i]);
    }
  }

  return 0;
}

// 12. SMOOTH BASE MOVEMENT

void moveBaseSmooth(int target) {

  target = constrain(target, 0, 180);

  int direction = (target > currentBase) ? 1 : -1;

  while (currentBase != target) {

    currentBase += direction;

    baseServo.write(currentBase);

    delay(15);
  }
}

// 13. SMOOTH SHOULDER AND ELBOW MOVEMENT

void moveArmSmooth(int targetShoulder, int targetElbow) {

  targetShoulder = constrain(targetShoulder, 0, 180);
  targetElbow = constrain(targetElbow, 0, 180);

  int startShoulder = currentShoulder;
  int startElbow = currentElbow;

  int steps = max( abs(targetShoulder - startShoulder), abs(targetElbow - startElbow));

  if (steps == 0) return;

  for (int i = 1; i <= steps; i++) {

    float fraction = (float)i / steps;

    int shoulderPosition = startShoulder + (targetShoulder - startShoulder) * fraction;

    int elbowPosition = startElbow + (targetElbow - startElbow) * fraction;

    shoulderServo.write(shoulderPosition);
    elbowServo.write(elbowPosition);

    delay(20);
  }

  currentShoulder = targetShoulder;
  currentElbow = targetElbow;
}

// 14. INVERSE KINEMATICS

bool calculateIK (float distance, int &shoulderCommand, int &elbowCommand) {

  float x = distance + X_OFFSET;
  float y = TARGET_Y;

  float rSquared = x * x + y * y;

  float D = (rSquared - L1 * L1 - L2 * L2) / (2.0 * L1 * L2);

  if (D < -1.0 || D > 1.0) {
    Serial.println("Target outside theoretical reach.");
    return false;
  }

  // Elbow-up configuration
  float sinElbow = -sqrt(1.0 - D * D);

  float theta2 = atan2(sinElbow, D);

  float theta1 = atan2(y, x) - atan2(L2 * sinElbow, L1 + L2 * D);

  float theta1Deg = theta1 * 180.0 / PI;
  float theta2Deg = theta2 * 180.0 / PI;

  float beta = 180.0 - fabs(theta2Deg);

  bool shoulderValid;
  bool elbowValid;

  float shoulderAngle = interpolate(theta1Deg, shoulderPhysical, shoulderCalibration, shoulderCount, shoulderValid);

  float elbowAngle = interpolate(beta, elbowPhysical, elbowCalibration, elbowCount, elbowValid);

  Serial.println();
  Serial.println("===== INVERSE KINEMATICS =====");

  Serial.print("Distance: ");
  Serial.println(distance);

  Serial.print("Target X: ");
  Serial.println(x);

  Serial.print("Link 1 angle: ");
  Serial.println(theta1Deg);

  Serial.print("Link 2 angle: ");
  Serial.println((theta1Deg + theta2Deg));

  Serial.print("Internal elbow angle: ");
  Serial.println(beta);

  if (!shoulderValid || !elbowValid) {

    Serial.println("ERROR: Outside calibrated servo range.");
    return false;
  }

  shoulderCommand = round(shoulderAngle);
  elbowCommand = round(elbowAngle);

  Serial.print("Shoulder servo: ");
  Serial.println(shoulderCommand);

  Serial.print("Elbow servo: ");
  Serial.println(elbowCommand);

  return true;
}

// 15. SCAN FOR CAR

bool scanForCar(float &detectedDistance) {

  Serial.println();
  Serial.println("SCANNING FOR CAR...");

  // Sweep from 0 to 180
  for (int angle = SCAN_MIN; angle <= SCAN_MAX; angle += SCAN_STEP) {

    currentBase = angle;
    baseServo.write(currentBase);

    delay(SCAN_DELAY);

    float d = readDistance();

    if (d > 0 && d <= MAX_PICKUP_DISTANCE) {

      Serial.println("Possible object detected.");

      delay(250);

      float stableDistance = getStableDistance();

      if (stableDistance > 0 && stableDistance <= MAX_PICKUP_DISTANCE) {

        detectedDistance = stableDistance;

        Serial.print("CAR DETECTED AT BASE ANGLE: ");
        Serial.println(currentBase);

        Serial.print("STABLE DISTANCE: ");
        Serial.println(detectedDistance);

        return true;
      }
    }
  }

  // Sweep back from 180 to 0
  for (int angle = SCAN_MAX; angle >= SCAN_MIN; angle -= SCAN_STEP) {

    currentBase = angle;
    baseServo.write(currentBase);

    delay(SCAN_DELAY);

    float d = readDistance();

    if (d > 0 && d <= MAX_PICKUP_DISTANCE) {

      Serial.println("Possible object detected.");

      delay(250);

      float stableDistance = getStableDistance();

      if (stableDistance > 0 && stableDistance <= MAX_PICKUP_DISTANCE) {

        detectedDistance = stableDistance;

        Serial.print("CAR DETECTED AT BASE ANGLE: ");
        Serial.println(currentBase);

        Serial.print("STABLE DISTANCE: ");
        Serial.println(detectedDistance);

        return true;
      }
    }
  }

  return false;
}

// 16. PICKUP SEQUENCE

void pickupCar(int shoulderTarget, int elbowTarget) {

  Serial.println();
  Serial.println("===== PICKUP SEQUENCE =====");

  // Ensure gripper is open
  gripperServo.write(GRIPPER_OPEN);
  delay(500);

  // Move to calculated pickup position
  moveArmSmooth(shoulderTarget, elbowTarget);

  delay(500);

  // Grip the car
  Serial.println("GRIPPING CAR");

  gripperServo.write(GRIPPER_CLOSED);
  delay(1000);

  // Lift the car
  Serial.println("LIFTING CAR");

  moveArmSmooth(
    LIFT_SHOULDER,
    LIFT_ELBOW
  );

  delay(700);
}

// 17. DROP SEQUENCE

void dropCar() {

  Serial.println();
  Serial.println("===== DROP SEQUENCE =====");

  // Rotate base to fixed drop position
  Serial.println("ROTATING BASE");

  moveBaseSmooth(BASE_DROP);

  delay(500);

  // Move arm to experimentally tested drop position
  Serial.println("MOVING TO DROP POSITION");

  moveArmSmooth(
    DROP_SHOULDER,
    DROP_ELBOW
  );

  delay(500);

  // Release car
  Serial.println("RELEASING CAR");

  gripperServo.write(GRIPPER_OPEN);

  delay(1000);
}

// 18. RESET ROBOT

void resetRobot() {

  Serial.println();
  Serial.println("===== RESETTING ROBOT =====");

  // Return arm to scanning posture
  moveArmSmooth(
    SCAN_SHOULDER,
    SCAN_ELBOW
  );

  delay(300);

  // Return base to straight ahead
  moveBaseSmooth(BASE_HOME);

  delay(500);

  gripperServo.write(GRIPPER_OPEN);

  Serial.println("READY TO SCAN AGAIN.");
}

// 19. COMPLETE PICKUP AND DROP

void performOperation(float distance) {

  int shoulderTarget;
  int elbowTarget;

  // Calculate pickup position
  if (!calculateIK(distance, shoulderTarget, elbowTarget)) {

    Serial.println("Pickup cancelled.");
    return;
  }

  // Pickup
  pickupCar(shoulderTarget, elbowTarget);

  // Drop
  dropCar();

  // Reset
  resetRobot();
}

// 20. SETUP

void setup() {

  Serial.begin(9600);

  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);

  digitalWrite(trigPin, LOW);

  baseServo.attach(basePin);
  shoulderServo.attach(shoulderPin);
  elbowServo.attach(elbowPin);
  gripperServo.attach(gripperPin);

  // Initial commanded positions
  baseServo.write(BASE_HOME);
  shoulderServo.write(SCAN_SHOULDER);
  elbowServo.write(SCAN_ELBOW);
  gripperServo.write(GRIPPER_OPEN);

  currentBase = BASE_HOME;
  currentShoulder = SCAN_SHOULDER;
  currentElbow = SCAN_ELBOW;

  delay(1500);

  Serial.println();
  Serial.println("================================");
  Serial.println("      ROBOT ARM SYSTEM");
  Serial.println("================================");

  Serial.println("Base scanning range: 0-180");
  Serial.println("Base home: 90");
  Serial.println("Pickup: INVERSE KINEMATICS");
  Serial.println("Lift: 80 / 150");
  Serial.println("Drop: 25 / 170");
  Serial.println("Gripper open: 160");
  Serial.println("Gripper closed: 110");

  Serial.println("SYSTEM READY.");
}

// 21. MAIN LOOP

void loop() {

  float detectedDistance = -1;

  bool found = scanForCar(detectedDistance);

  if (found) {

    Serial.println();
    Serial.println("CAR FOUND. STARTING OPERATION.");

    // Allow sensor and robot to settle
    delay(500);

    // Recheck distance before moving
    float finalDistance = getStableDistance();

    if (finalDistance > 0 &&
        finalDistance <= MAX_PICKUP_DISTANCE) {

      performOperation(finalDistance);

    } else {

      Serial.println("Object lost. Returning to scan.");
    }
  }
}