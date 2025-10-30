// Four sensors left hand control

#include <ESP32Servo.h>

// === Configuration ===
const int NUM_CHANNELS = 4;

const int flexPins[NUM_CHANNELS] = {2, 4, 5, 6};
const int servoPins[NUM_CHANNELS] = {18, 17, 16, 46};

// 🔧 Calibrate these for each flex sensor (in ohms)
const float R_FLAT[NUM_CHANNELS]  = {7000.0, 17000.0, 23000.0, 14000.0};   // when flat
const float R_BENT[NUM_CHANNELS]  = {10000.0, 20000.0, 26000.0, 19000.0}; // when bent

// Smoothing buffers
const int numReadings = 25;
float readings[NUM_CHANNELS][numReadings];
float totals[NUM_CHANNELS] = {0};
int readIndices[NUM_CHANNELS] = {0};

// Servo control
Servo servos[NUM_CHANNELS];
const unsigned long servoUpdateInterval = 60; // ms
unsigned long lastServoUpdates[NUM_CHANNELS] = {0};
const int deadband = 3;
int lastSentAngles[NUM_CHANNELS] = {-100, -100, -100, -100};

// Store current resistance & angle for printing
float currentResistance[NUM_CHANNELS];
int currentAngle[NUM_CHANNELS];

void setup() {
  Serial.begin(115200);

  for (int i = 0; i < NUM_CHANNELS; i++) {
    servos[i].setPeriodHertz(50);
    servos[i].attach(servoPins[i]);

    // Initialize smoothing buffer
    for (int j = 0; j < numReadings; j++) {
      int val = analogRead(flexPins[i]);
      readings[i][j] = val;
      totals[i] += val;
      delay(1);
    }
    currentResistance[i] = 0;
    currentAngle[i] = 90;
  }

  Serial.println("=== Flex Sensor → Servo Monitor (4 Channels) ===");
  Serial.println("Format: Ch | R (kΩ) | Angle (°)");
  Serial.println("--------------------------------");
}

void loop() {
  unsigned long now = millis();

  // Update all channels
  for (int ch = 0; ch < NUM_CHANNELS; ch++) {
    // --- Smoothing ---
    totals[ch] -= readings[ch][readIndices[ch]];
    readings[ch][readIndices[ch]] = analogRead(flexPins[ch]);
    totals[ch] += readings[ch][readIndices[ch]];
    readIndices[ch] = (readIndices[ch] + 1) % numReadings;
    float avgADC = totals[ch] / numReadings;
    if (avgADC <= 1) avgADC = 1;

    // --- Resistance ---
    float R_flex = 200000.0 * ((4095.0 / avgADC) - 1.0);
    currentResistance[ch] = R_flex;

    // --- Angle mapping (R increases when bent) ---
    int angle = map(R_flex, R_FLAT[ch], R_BENT[ch], 0, 180);
    angle = constrain(angle, 0, 180);
    currentAngle[ch] = angle;

    // --- Send to servo only if needed ---
    if ((now - lastServoUpdates[ch] >= servoUpdateInterval) &&
        (abs(angle - lastSentAngles[ch]) >= deadband)) {
      servos[ch].write(angle);
      lastSentAngles[ch] = angle;
      lastServoUpdates[ch] = now;
    }
  }

  // --- Print all channels every 500ms ---
  static unsigned long lastPrint = 0;
  if (now - lastPrint > 500) {
    for (int ch = 0; ch < NUM_CHANNELS; ch++) {
      Serial.print("Ch");
      Serial.print(ch);
      Serial.print(" | ");
      Serial.print(currentResistance[ch] / 1000.0, 1); // kΩ with 1 decimal
      Serial.print("kΩ | ");
      Serial.print(currentAngle[ch]);
      Serial.println("°");
    }
    Serial.println(); // blank line for readability
    lastPrint = now;
  }

  delay(2); // small yield
}