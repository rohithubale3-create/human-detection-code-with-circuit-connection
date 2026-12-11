// 4-Wheel Obstacle Avoiding Robot Car
// Arduino Uno + L298N Motor Driver + HC-SR04 Ultrasonic Sensor

// L298N Motor Driver Pins
const int ENA = 6;   // Left Motors PWM
const int IN1 = 2;   // Left Motors
const int IN2 = 3;
const int IN3 = 4;   // Right Motors
const int IN4 = 5;
const int ENB = 11;  // Right Motors PWM

// HC-SR04 Ultrasonic Sensor Pins
const int TRIG_PIN = 9;
const int ECHO_PIN = 10;

// Settings
const int STOP_DISTANCE_CM = 20;  // Stop & turn distance
const int MOTOR_SPEED = 160;      // Forward speed (0 - 255)
const int TURN_SPEED = 200;       // Turning speed (0 - 255)

void setup() {
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENB, OUTPUT);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(LED_BUILTIN, OUTPUT);

  digitalWrite(TRIG_PIN, LOW);
  stopMotors();

  Serial.begin(9600);
  Serial.println("=== Robot Car Started ===");
  delay(1000);
}

void loop() {
  int distance = getDistanceCm();

  Serial.print("Distance: ");
  Serial.print(distance);
  Serial.println(" cm");

  // If an obstacle is detected within threshold
  if (distance > 0 && distance <= STOP_DISTANCE_CM) {
    digitalWrite(LED_BUILTIN, HIGH);

    // 1. Smooth stop
    stopMotors();
    delay(200);

    // 2. Reverse slightly
    moveBackward();
    delay(350);
    stopMotors();
    delay(150);

    // 3. Turn right to clear obstacle
    turnRight();
    delay(450);  // Adjust timing to achieve ~90 degree turn
    stopMotors();
    delay(150);

    digitalWrite(LED_BUILTIN, LOW);
  } else {
    digitalWrite(LED_BUILTIN, LOW);
    moveForward();
  }

  delay(30);
}

// Single ultrasonic read
int readDistanceOnce() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  // Timeout after 18000 microseconds (~300 cm max range)
  long duration = pulseIn(ECHO_PIN, HIGH, 18000);

  // 0 means timeout (nothing detected or out of range)
  if (duration == 0) {
    return 999;
  }

  int cm = (int)(duration * 0.0343 / 2.0);
  return cm;
}

// Median of 3 readings (eliminates noise spikes)
int getDistanceCm() {
  int a = readDistanceOnce();
  delay(10);
  int b = readDistanceOnce();
  delay(10);
  int c = readDistanceOnce();

  // Sort and pick the median (middle) value
  if ((a <= b && b <= c) || (c <= b && b <= a)) return b;
  if ((b <= a && a <= c) || (c <= a && a <= b)) return a;
  return c;
}

// --- Movement Functions ---

void moveForward() {
  analogWrite(ENA, MOTOR_SPEED);
  analogWrite(ENB, MOTOR_SPEED);
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
}

void moveBackward() {
  analogWrite(ENA, MOTOR_SPEED);
  analogWrite(ENB, MOTOR_SPEED);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
}

void turnRight() {
  analogWrite(ENA, TURN_SPEED);
  analogWrite(ENB, TURN_SPEED);
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
}

void stopMotors() {
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}
