# Human Detection Code with Circuit Connection

**4-Wheel Robot Car** using **Arduino Uno**, **L298N Motor Driver**, and **HC-SR04 Ultrasonic Sensor**.

![4-Wheel Robot Car Circuit Diagram](4Wheel_Obstacle_Car_Circuit_Diagram.jpg)

---

## 1. Detailed Circuit Connections

### A. Ground (GND) & Power Supply
> **Mandatory Common Ground:** Connect **Battery (−)**, **L298N `GND`**, **Arduino `GND`**, and **HC-SR04 `GND`** together so all components share a common ground reference.

| L298N Terminal | Connect To | Notes |
| :--- | :--- | :--- |
| **12V (VMS)** | **Battery Positive (+)** via ON/OFF Switch | 7.4V – 12V Li-ion or AA battery pack |
| **GND** | **Battery (−) AND Arduino GND** | **Common Ground (mandatory)** |
| **5V** | **Arduino `Vin` pin** | Powers Arduino from L298N 5V output |
| **OUT1 & OUT2** | **Left Front + Left Rear Motors** (parallel) | Swap wires if left motors spin backward |
| **OUT3 & OUT4** | **Right Front + Right Rear Motors** (parallel) | Swap wires if right motors spin backward |

### B. L298N Motor Driver → Arduino Uno
> **Critical:** Remove both black jumper caps from **ENA** and **ENB** on the L298N module before connecting them to PWM pins **D6** and **D11**.

| L298N Pin | Arduino Uno Pin | Code Constant | Function |
| :--- | :--- | :--- | :--- |
| **ENA** | **D6 (~PWM)** | `ENA = 6` | Left Motors Speed Control (0–255) |
| **IN1** | **D2** | `IN1 = 2` | Left Motors Direction 1 |
| **IN2** | **D3** | `IN2 = 3` | Left Motors Direction 2 |
| **IN3** | **D4** | `IN3 = 4` | Right Motors Direction 1 |
| **IN4** | **D5** | `IN4 = 5` | Right Motors Direction 2 |
| **ENB** | **D11 (~PWM)** | `ENB = 11` | Right Motors Speed Control (0–255) |

### C. HC-SR04 Ultrasonic Sensor → Arduino Uno

| Sensor Pin | Arduino Uno Pin | Code Constant | Notes |
| :--- | :--- | :--- | :--- |
| **VCC** | **5V** | — | Regulated 5V DC supply |
| **TRIG** | **D9** | `TRIG_PIN = 9` | 10µs ultrasonic trigger pulse output |
| **ECHO** | **D10** | `ECHO_PIN = 10` | Echo return pulse timing input |
| **GND** | **GND** | — | Common Ground |

*(Note: `LED_BUILTIN` uses the onboard LED on Arduino pin `D13`—no external LED or resistor is needed.)*

---

## 2. Arduino Source Code

See [`4Wheel_Obstacle_Car.ino`](4Wheel_Obstacle_Car.ino):

```cpp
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
```

---

## 3. Repository Files

- [`4Wheel_Obstacle_Car.ino`](4Wheel_Obstacle_Car.ino) — Arduino Uno sketch
- [`4-Wheel Obstacle Avoiding Robot Car - Complete Guide pdf.pdf`](4-Wheel%20Obstacle%20Avoiding%20Robot%20Car%20-%20Complete%20Guide%20pdf.pdf) — Complete PDF guide
- [`4Wheel_Obstacle_Car_Circuit_Diagram.jpg`](4Wheel_Obstacle_Car_Circuit_Diagram.jpg) — All-components wiring diagram (`L298N 5V → Arduino Vin`, Common Ground)
- [`4Wheel_Obstacle_Car_Wiring_Schematic.svg`](4Wheel_Obstacle_Car_Wiring_Schematic.svg) — Vector pin-to-pin schematic
