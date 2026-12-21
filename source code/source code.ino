#include <Servo.h>

// Wheel motor driver
#define ENA 5
#define ENB 6
#define IN1 7
#define IN2 8
#define IN3 9
#define IN4 10

// Sponge motor
#define SPONGE_IN1 2
#define SPONGE_IN2 12

// Vacuum motor
#define VAC_IN3 A1
#define VAC_IN4 A2

// Ultrasonic and servo
#define TRIG 4
#define ECHO 3
#define SERVO_PIN 11

// Adjustable parameters
#define SPEED 128
#define TURN_SPEED 128
#define REVERSE_SPEED 128

#define TURN_TIME 1000
#define REVERSE_TIME 500
#define MAX_REVERSE_ATTEMPTS 3

#define SAFE_DISTANCE 30
#define SERVO_TIME 400
#define SCAN_INTERVAL 100
#define SAMPLE_SIZE 5

Servo scanner;

int angles[] = {60, 75, 90, 105, 120, 105, 90, 75};

int scanIndex = 0;
int clearCount = 0;

bool moving = false;
bool blocked = false;

unsigned long lastScan = 0;

// ==============================
// SETUP
// ==============================

void setup() {

  Serial.begin(115200);

  // Wheel motors
  for (int i = 5; i <= 10; i++) {
    digitalWrite(i, LOW);
    pinMode(i, OUTPUT);
  }

  // Sponge motor
  pinMode(SPONGE_IN1, OUTPUT);
  pinMode(SPONGE_IN2, OUTPUT);

  digitalWrite(SPONGE_IN1, HIGH);
  digitalWrite(SPONGE_IN2, LOW);

  // Vacuum motor
  pinMode(VAC_IN3, OUTPUT);
  pinMode(VAC_IN4, OUTPUT);

  digitalWrite(VAC_IN3, LOW);
  digitalWrite(VAC_IN4, HIGH);

  // Ultrasonic sensor
  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);

  // Servo
  scanner.attach(SERVO_PIN);
  scanner.write(angles[0]);

  randomSeed(analogRead(A0));

  delay(500);

  lastScan = millis();

  Serial.println("ARDUINO RESTARTED");
  Serial.println("Vacuum ON");
  Serial.println("Sponge ON");
  Serial.println("Robot Ready");
}

// ==============================
// MAIN LOOP
// ==============================

void loop() {

  // Stop driving if escape attempts failed
  if (blocked) {
    stopMotors();
    return;
  }

  if (millis() - lastScan < SCAN_INTERVAL) {
    return;
  }

  float distance = getDistance();

  Serial.print("Angle: ");
  Serial.print(angles[scanIndex]);
  Serial.print(" | Distance: ");
  Serial.println(distance);

  // Invalid reading
  if (distance == -1) {

    stopMotors();
    clearCount = 0;

    lastScan = millis();
    return;
  }

  // Possible obstacle
  if (distance <= SAFE_DISTANCE) {

    stopMotors();
    clearCount = 0;

    delay(65);

    float confirmation = getDistance();

    if (confirmation >= 2 &&
        confirmation <= SAFE_DISTANCE) {

      Serial.println("Obstacle confirmed");

      avoidObstacle();
      return;
    }

    if (confirmation == -1) {

      lastScan = millis();
      return;
    }
  }

  // Clear path
  else {

    if (clearCount < 8) {
      clearCount++;
    }

    if (clearCount >= 8) {
      forward();
    }
  }

  // Continuous servo scanning
  scanIndex = (scanIndex + 1) % 8;

  scanner.write(angles[scanIndex]);

  lastScan = millis();
}

// ==============================
// ULTRASONIC SENSOR
// ==============================

float getDistance() {

  digitalWrite(TRIG, LOW);
  delayMicroseconds(2);

  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);

  unsigned long duration =
      pulseIn(ECHO, HIGH, 30000);

  // No echo = assumed open space
  if (duration == 0) {
    return 400;
  }

  float distance = duration / 58.0;

  if (distance < 2) {

    Serial.print("Invalid echo: ");
    Serial.println(distance);

    return -1;
  }

  if (distance > 400) {
    return 400;
  }

  return distance;
}

// ==============================
// DIRECTION SCANNING
// ==============================

float scan(int angle) {

  scanner.write(angle);

  delay(SERVO_TIME);

  float sum = 0;
  int validCount = 0;

  for (int i = 0; i < SAMPLE_SIZE; i++) {

    float distance = getDistance();

    if (distance >= 2 &&
        distance <= SAFE_DISTANCE) {

      return 0;
    }

    if (distance > SAFE_DISTANCE) {

      sum += distance;
      validCount++;
    }

    delay(65);
  }

  if (validCount < 3) {
    return 0;
  }

  return sum / validCount;
}

// ==============================
// OBSTACLE AVOIDANCE
// ==============================

void avoidObstacle() {

  stopMotors();

  delay(200);

  int reverseAttempts = 0;

  while (true) {

    // Scan right
    Serial.println("Scanning Right");

    float rightDistance = scan(30);

    // Scan left
    Serial.println("Scanning Left");

    float leftDistance = scan(150);

    // Return servo to centre
    scanner.write(90);

    delay(SERVO_TIME);

    Serial.print("Left: ");
    Serial.println(leftDistance);

    Serial.print("Right: ");
    Serial.println(rightDistance);

    // BOTH SIDES BLOCKED
    if (leftDistance <= SAFE_DISTANCE &&
        rightDistance <= SAFE_DISTANCE) {

      Serial.println("Both sides blocked");

      if (reverseAttempts >= MAX_REVERSE_ATTEMPTS) {

        Serial.println("Unable to escape");
        Serial.println("Robot stopped");

        stopMotors();

        blocked = true;

        return;
      }

      // Reverse
      Serial.println("Reversing");

      backward();

      delay(REVERSE_TIME);

      stopMotors();

      delay(300);

      reverseAttempts++;

      Serial.println("Scanning again");

      continue;
    }

    // AT LEAST ONE SIDE IS CLEAR

    bool chooseLeft;

    if (leftDistance == rightDistance) {

      chooseLeft = random(2) == 0;
    }

    else {

      chooseLeft = leftDistance > rightDistance;
    }

    if (chooseLeft) {

      Serial.println("Turning Left");

      left();
    }

    else {

      Serial.println("Turning Right");

      right();
    }

    delay(TURN_TIME);

    stopMotors();

    delay(200);

    break;
  }

  // Restart continuous scanning
  clearCount = 0;
  scanIndex = 0;

  scanner.write(angles[scanIndex]);

  delay(SERVO_TIME);

  lastScan = millis();
}

// ==============================
// WHEEL MOTOR CONTROL
// ==============================

void move(int a, int b, int c, int d, int speed) {

  digitalWrite(ENA, LOW);
  digitalWrite(ENB, LOW);

  digitalWrite(IN1, a);
  digitalWrite(IN2, b);
  digitalWrite(IN3, c);
  digitalWrite(IN4, d);

  analogWrite(ENA, speed);
  analogWrite(ENB, speed);
}

void forward() {

  if (moving) return;

  move(1, 0, 0, 1, SPEED);

  moving = true;

  Serial.println("Forward");
}

void backward() {

  move(0, 1, 1, 0, REVERSE_SPEED);
}

void left() {

  move(0, 1, 0, 1, TURN_SPEED);
}

void right() {

  move(1, 0, 1, 0, TURN_SPEED);
}

void stopMotors() {

  digitalWrite(ENA, LOW);
  digitalWrite(ENB, LOW);

  moving = false;
}