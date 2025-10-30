//old sensor servo intgration

#include <ESP32Servo.h>

const int flexPin = 2;
const int servoPin = 18;

Servo myservo;

// 🔧 Calibrate these (in ohms)
const float R_FLAT  = 1220000.0;   // Resistance when flat
const float R_BENT  = 150000.0;  // Resistance when bent

// Smoothing settings
const int numReadings = 10;      // Increase for more smoothing (e.g., 10–30)
float readings[numReadings];
int readIndex = 0;
float total = 0;
float averageADC = 0;

void setup() {
  Serial.begin(115200);
  myservo.setPeriodHertz(50);
  myservo.attach(servoPin);

  // Initialize readings array
  for (int i = 0; i < numReadings; i++) {
    readings[i] = analogRead(flexPin);
    total += readings[i];
  }
  averageADC = total / numReadings;
}

void loop() {
  // Read and smooth ADC
  total -= readings[readIndex];
  readings[readIndex] = analogRead(flexPin);
  total += readings[readIndex];
  readIndex = (readIndex + 1) % numReadings;
  averageADC = total / numReadings;

  if (averageADC <= 0) averageADC = 1;

  // Calculate resistance
  float R_flex = 200000.0 * ((4095.0 / averageADC) - 1.0);

  // Map to angle (higher resistance = more bent = higher angle)
  int angle = map(R_flex, R_FLAT, R_BENT, 0, 180);
  angle = constrain(angle, 0, 180);

  myservo.write(angle);

  // Optional: print every 200ms to reduce spam
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint > 200) {
    Serial.print("R_flex: ");
    Serial.print(R_flex / 1000.0, 1);
    Serial.print(" kΩ → Angle: ");
    Serial.println(angle);
    lastPrint = millis();
  }

  delay(10); // Small delay helps stability
}