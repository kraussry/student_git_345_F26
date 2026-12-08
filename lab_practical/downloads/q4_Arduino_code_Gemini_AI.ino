#include <Arduino.h>

// --- PIN DEFINITIONS ---
// Encoder Pins
const int ENCODER_A = 2;   // External interrupt pin
const int ENCODER_B = 11;  // Regular digital pin

// H-Bridge Pins
const int PWM_PIN = 9;     // Speed control pin (PWM)
const int IN1_PIN = 6;     // Direction pin 1
const int IN2_PIN = 4;     // Direction pin 2

// --- TIME EXECUTION VARIABLES ---
unsigned long previousMicros = 0;
const unsigned long INTERVAL_MICROS = 2000; // 2 milliseconds in microseconds

// 5-Second Stop Conditions
unsigned long startTime = 0;
const unsigned long RUN_DURATION_MS = 5000; // 5000 milliseconds
bool isSystemActive = true;

// --- FEEDBACK & CONTROL VARIABLES ---
volatile long encoderCount = 0; 
long targetPosition = 500;      // Set your target encoder count here
long lastError = 0;

// PD Controller Gains (Tune these to match your specific motor setup)
const float Kp = 2.5;  
const float Kd = 0.15; 

void setup() {
  // Initialize Serial communication at a high baud rate
  Serial.begin(115200);

  // Configure H-Bridge pins
  pinMode(PWM_PIN, OUTPUT);
  pinMode(IN1_PIN, OUTPUT);
  pinMode(IN2_PIN, OUTPUT);

  // Configure Encoder pins
  pinMode(ENCODER_A, INPUT_PULLUP);
  pinMode(ENCODER_B, INPUT_PULLUP);

  // Attach interrupt to Pin A
  attachInterrupt(digitalPinToInterrupt(ENCODER_A), readEncoder, CHANGE);
  
  previousMicros = micros();
  startTime = millis(); // Track when the code officially begins execution
}

void loop() {
  // Check if 5 seconds have elapsed
  if (millis() - startTime >= RUN_DURATION_MS) {
    if (isSystemActive) {
      isSystemActive = false; // Flag system as disabled
      stopMotor();            // Instantly cut off power to physical motor
      Serial.println("--- 5 Seconds Elapsed: System Stopped Safely ---");
    }
    return; // Freeze loop execution here so no more PD loops or prints happen
  }

  unsigned long currentMicros = micros();

  // Execute precisely every 2 milliseconds while system is active
  if (currentMicros - previousMicros >= INTERVAL_MICROS) {
    previousMicros += INTERVAL_MICROS; 

    // 1. Read the encoder safely
    noInterrupts();
    long currentPosition = encoderCount;
    interrupts();

    // 2. Compute PD Control algorithm
    long error = targetPosition - currentPosition;
    long errorDerivative = error - lastError; 
    lastError = error;

    float controlOutput = (Kp * error) + (Kd * errorDerivative);

    // 3. Drive the Motor Driver based on the PD result
    driveMotor(controlOutput);

    // 4. Print telemetry data to Serial Monitor
    Serial.print("Target:");  Serial.print(targetPosition);  Serial.print(",");
    Serial.print("Current:"); Serial.print(currentPosition); Serial.print(",");
    Serial.print("Output:");  Serial.println(controlOutput);
  }
}

// --- HELPER FUNCTIONS ---

// Motor driver mapping function
void driveMotor(float output) {
  int pwmValue = constrain(abs(output), 0, 255);

  if (output > 0) {
    // Forward direction
    digitalWrite(IN1_PIN, HIGH);
    digitalWrite(IN2_PIN, LOW);
  } else if (output < 0) {
    // Reverse direction
    digitalWrite(IN1_PIN, LOW);
    digitalWrite(IN2_PIN, HIGH);
  } else {
    stopMotor();
    return;
  }

  analogWrite(PWM_PIN, pwmValue);
}

// Hard safety stop for the H-bridge
void stopMotor() {
  digitalWrite(IN1_PIN, LOW);
  digitalWrite(IN2_PIN, LOW);
  analogWrite(PWM_PIN, 0);
}

// Interrupt Service Routine (ISR) for encoder tracking
// FIXED: Swapped operators so the encoder counts up correctly in forward rotation
void readEncoder() {
  int aState = digitalRead(ENCODER_A);
  int bState = digitalRead(ENCODER_B);

  if (aState == bState) {
    encoderCount--; // Was encoderCount++
  } else {
    encoderCount++; // Was encoderCount--
  }
}

