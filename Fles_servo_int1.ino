// New sensor 200k resistor 

#include <ESP32Servo.h>

const int flexPin = 2;
const int servoPin = 18;

Servo myservo;

// Calibrated resistance values (update these!)
const float R_FLAT  = 7000.0;   // when flat
const float R_BENT  = 10000.0;   // when bent

// 🔧 Enhanced smoothing
const int numReadings = 25;  // ↑ from 15 → 25 for more stability
float readings[numReadings];
int readIndex = 0;
float total = 0;

// 🔧 Deadband: only react if angle changes by > threshold
const int deadband = 3;       // degrees
static int lastSentAngle = -100;

// Timing
const unsigned long servoUpdateInterval = 60; // ms
unsigned long lastServoUpdate = 0;

void setup() {
  Serial.begin(115200);
  myservo.setPeriodHertz(50);
  myservo.attach(servoPin);

  // Initialize smoothing buffer
  for (int i = 0; i < numReadings; i++) {
    readings[i] = analogRead(flexPin);
    total += readings[i];
    delay(2);
  }
}

void loop() {
  // Smooth ADC
  total -= readings[readIndex];
  readings[readIndex] = analogRead(flexPin);
  total += readings[readIndex];
  readIndex = (readIndex + 1) % numReadings;
  float avgADC = total / numReadings;
  if (avgADC <= 1) avgADC = 1;

  // Calculate resistance
  float R_flex = 200000.0 * ((4095.0 / avgADC) - 1.0);

  // Map angle (note: R decreases when bent → swap min/max)
  int angle = map(R_flex, R_BENT, R_FLAT, 0, 180);
  angle = constrain(angle, 0, 180);

  // 🔹 Only update servo if:
  //   (a) enough time passed AND
  //   (b) angle changed significantly
  unsigned long now = millis();
  if ((now - lastServoUpdate >= servoUpdateInterval) &&
      (abs(angle - lastSentAngle) >= deadband)) {
    
    myservo.write(angle);
    lastSentAngle = angle;
    lastServoUpdate = now;
  }

  // Print slowly
  static unsigned long lastPrint = 0;
  if (now - lastPrint > 300) {
    Serial.print("R: "); Serial.print(R_flex/1000, 1);
    Serial.print("kΩ | Angle: "); Serial.println(angle);
    lastPrint = now;
  }
}