#include <math.h>

//PIN DEFINITIONS
// Ultrasonic Sensor Pins
const int trig1Pin = 8;
const int echo1Pin = 9;
const int trig2Pin = 7;
const int echo2Pin = 6;

// IR Sensor Pins
const int irPin1 = A1;
const int irPin2 = A4;
const int irPin3 = A7;
const int irPin4 = A6;
const int irPin5 = A2;

// Motor Driver Pins
const int motor1Pin1 = 4;
const int motor1Pin2 = 5;
const int motor2Pin1 = 2;
const int motor2Pin2 = 3;
const int ENA = 10;
const int ENB = 11;

// SETTINGS & CONSTANTS 
bool Debug = false;

// LINE THRESHOLD
int BLACK_THRESHOLD = 500;

// Distance threshold (in cm) to trigger ultrasonic wall/obstacle navigation
const float obstacleThreshold = 30.0; 

// Ultrasonic Control Settings
int usBaseSpeed = 75;
float usK1 = 1.5;
float usK2 = 0.5;
float usPreviousError = 0;

// IR Line-Following Control Settings
float irK1 = 0.06;
float irK2 = 0.20;
float irPreviousError = 0;
float maxSpeed = 75;
float minSpeed = 30;

// FUNCTIONS
// Read ultrasonic distance in cm
float getDistance(int trigPin, int echoPin)
{
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  unsigned long duration = pulseIn(echoPin, HIGH, 25000);

  if (duration == 0)
  {
    return -1; // No echo received (out of range)
  }

  return duration * 0.0343 / 2.0;
}

// Weighted IR sensor calculation
float calculateIrTurn(float s1, float s2, float s3, float s4, float s5)
{
  return ((-0.65 * s1) + (-0.53 * s2) + (0 * s3) + (0.53 * s4) + (0.65 * s5));
}

//SETUP
void setup()
{
  Serial.begin(9600);

  // Ultrasonic Pins
  pinMode(trig1Pin, OUTPUT);
  pinMode(trig2Pin, OUTPUT);
  pinMode(echo1Pin, INPUT);
  pinMode(echo2Pin, INPUT);

  // IR Pins
  pinMode(irPin1, INPUT);
  pinMode(irPin2, INPUT);
  pinMode(irPin3, INPUT);
  pinMode(irPin4, INPUT);
  pinMode(irPin5, INPUT);

  // Motor Pins
  pinMode(motor1Pin1, OUTPUT);
  pinMode(motor1Pin2, OUTPUT);
  pinMode(motor2Pin1, OUTPUT);
  pinMode(motor2Pin2, OUTPUT);
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
}

// MAIN LOOP 
void loop()
{
  // 1. Read ultrasonic sensors sequentially to avoid crosstalk
  float distance1 = getDistance(trig1Pin, echo1Pin);
  delay(5);
  float distance2 = getDistance(trig2Pin, echo2Pin);

  // Check if a valid object is within the threshold distance
  bool leftObjectClose = (distance1 > 0 && distance1 < obstacleThreshold);
  bool rightObjectClose = (distance2 > 0 && distance2 < obstacleThreshold);

  int Vm1 = 0;
  int Vm2 = 0;

  // 2. Choose navigation mode based on ultrasonic readings
  if (leftObjectClose || rightObjectClose)
  {
    // --- MODE A: ULTRASONIC NAVIGATION ---
    // Treat out-of-range (-1) readings as a max distance for error math
    float d1 = (distance1 < 0) ? 100.0 : distance1;
    float d2 = (distance2 < 0) ? 100.0 : distance2;

    float error = d1 - d2;
    error = constrain(error, -70, 70);

    Vm1 = constrain(usBaseSpeed + error, 0, 255);
    Vm2 = constrain(usBaseSpeed - error, 0, 255);

    usPreviousError = error;

    if (Debug)
    {
      Serial.print("[ULTRASONIC] L: ");
      Serial.print(distance1);
      Serial.print(" | R: ");
      Serial.print(distance2);
      Serial.print(" | Err: ");
      Serial.print(error);
      Serial.print(" | M1: ");
      Serial.print(Vm1);
      Serial.print(" | M2: ");
      Serial.println(Vm2);
    }
  }
  else
  {
    // --- MODE B: IR LINE-FOLLOWING NAVIGATION ---
    int s1 = analogRead(irPin1);
    int s2 = analogRead(irPin2);
    int s3 = analogRead(irPin3);
    int s4 = analogRead(irPin4);
    int s5 = analogRead(irPin5);

    float error = calculateIrTurn(s1, s2, s3, s4, s5);
    float diff = error - irPreviousError;
    float correction = (irK1 * error) + (irK2 * diff);
  

    irPreviousError = error;

    // Dynamic base speed control
    float curveFactor = constrain(abs(error) / 350.0, 0.0, 1.0);
    float baseSpeed = maxSpeed - (curveFactor * (maxSpeed - minSpeed));
    bool finished = ((s1 + s2 + s3 + s4 + s5) > 2500);

    Vm1 = constrain(baseSpeed + correction, 0, 255);
    Vm2 = constrain(baseSpeed - correction, 0, 255);

    Vm1 = Vm1 * finished;
    Vm2 = Vm2 * finished;

    if (Debug)
    {
      Serial.print("[IR MODE] Err: ");
      Serial.print(error);
      Serial.print(" | Corr: ");
      Serial.print(correction);
      Serial.print(" | Base: ");
      Serial.print(baseSpeed);
      Serial.print(" | M1: ");
      Serial.print(Vm1);
      Serial.print(" | M2: ");
      Serial.println(Vm2);
    }
  // T - JUNCTION DETECTION
  /*bool junctionDetected =
      (s1 < BLACK_THRESHOLD &&
       s2 < BLACK_THRESHOLD &&
       s3 < BLACK_THRESHOLD &&
       s4 < BLACK_THRESHOLD &&
       s5 < BLACK_THRESHOLD);


  // STOP AT T_JUNCTION
  if (junctionDetected)
  {
    Vm1 = 0;
    Vm2 = 0;
  }*/

  }

  // 3. Drive Motors Forward with Calculated Speeds
  digitalWrite(motor1Pin1, HIGH);
  digitalWrite(motor1Pin2, LOW);
  digitalWrite(motor2Pin1, HIGH);
  digitalWrite(motor2Pin2, LOW);

  analogWrite(ENA, Vm1);
  analogWrite(ENB, Vm2);

  delay(15);
}