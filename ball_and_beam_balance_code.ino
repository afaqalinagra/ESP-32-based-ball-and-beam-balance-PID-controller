// ===========================
// Ball and Beam Balance Project
// ===========================

// Libraries
#include <SharpIR.h>
#include <Servo.h>

// ===========================
// Pin Configuration
// ===========================
#define SERVO_PIN       3
#define SENSOR_PIN      A0
#define STATUS_LED      13

// Debugging
#define DEBUG_ENABLED   1
#define IR_SENSOR_MODEL 1080

// ===========================
// Sensor Running Average
// ===========================
const int   AVG_COUNT = 3;
int         sensorReadings[AVG_COUNT] = {0};
int         currentIndex = 0;
double      sensorTotal = 0;
int         smoothedDistance = 0;

// ===========================
// PID Controller Parameters
// ===========================
const double KP = 1.0;
const double KI = 0.1;
const double KD = 15.0;
const double SAMPLE_INTERVAL = 100; // ms
const double SETPOINT = 20;         // desired distance in cm
const int    MAX_SENSOR_DISTANCE = 57;

// ===========================
// PID Variables
// ===========================
double error = 0;
double lastError = 0;
double derivative = 0;
double integral = 0;
unsigned long lastUpdateTime = 0;
unsigned long standbyUntil = 0;
unsigned long lastSampleTime = 0;
double pidOutput = 0;
int servoAngle = 0;
double measuredDistance = 0;

// ===========================
// Objects
// ===========================
Servo beamServo;
SharpIR distanceSensor(SENSOR_PIN, IR_SENSOR_MODEL);

// ===========================
// Setup Function
// ===========================
void setup() {
    beamServo.attach(SERVO_PIN);
    pinMode(STATUS_LED, OUTPUT);

    initializeStartupSequence();

    // Initialize sensor readings array
    for (int i = 0; i < AVG_COUNT; i++) {
        sensorReadings[i] = 0;
    }

    lastUpdateTime = millis();

    if (DEBUG_ENABLED) {
        Serial.begin(9600);
    }
}

// ===========================
// Main Loop
// ===========================
void loop() {
    int rawSensor = analogRead(SENSOR_PIN);
    smoothedDistance = calculateRunningAverage(rawSensor);
    measuredDistance = distanceSensor.distance();

    unsigned long now = millis();
    double deltaTime = (double)(now - lastUpdateTime);
    lastUpdateTime = now;

    // Reset PID if ball is out of range
    if (measuredDistance >= MAX_SENSOR_DISTANCE) {
        error = 0;
        integral = 0;
        derivative = 0;
        standbyUntil = millis() + 2000;
    }
    // PID calculations
    else if (standbyUntil < now) {
        error = measuredDistance - SETPOINT;
        integral += error * (deltaTime / 1000.0);
        derivative = error - lastError;
        lastError = error;
    }

    // Apply PID at fixed intervals
    if (lastSampleTime + SAMPLE_INTERVAL < now) {
        if (!(abs(error) <= 1 && servoAngle == 26 && abs(derivative) <= 0.5)) {
            pidOutput = (KP * error) + (KI * integral) + (KD * derivative);
        }

        servoAngle = constrain(-pidOutput + 26, 0, 65);
        beamServo.write(servoAngle);
        lastSampleTime = millis();
    }

    if (DEBUG_ENABLED) {
        printDebugInfo();
    }
}

// ===========================
// Startup LED/Servo Sequence
// ===========================
void initializeStartupSequence() {
    for (int i = 75; i >= 15; i--) {
        beamServo.write(i);
        if ((i / 2) % 2 == 0) {
            digitalWrite(STATUS_LED, HIGH);
        } else {
            digitalWrite(STATUS_LED, LOW);
        }
        delay(50);
    }
}

// ===========================
// Running Average Calculation
// ===========================
int calculateRunningAverage(int newReading) {
    sensorTotal = sensorTotal - sensorReadings[currentIndex];
    sensorReadings[currentIndex] = newReading;
    sensorTotal = sensorTotal + sensorReadings[currentIndex];

    currentIndex = (currentIndex + 1) % AVG_COUNT;

    return (int)(sensorTotal / AVG_COUNT);
}

// ===========================
// Debug Function
// ===========================
void printDebugInfo() {
    Serial.print("Distance: "); Serial.print(measuredDistance); Serial.print("\t");
    Serial.print("Error: "); Serial.print(error); Serial.print("\t");
    Serial.print("Integral: "); Serial.print(integral); Serial.print("\t");
    Serial.print("Derivative: "); Serial.print(derivative); Serial.print("\t");
    Serial.print("PID Output: "); Serial.print(pidOutput); Serial.print("\t");
    Serial.print("Servo Angle: "); Serial.println(servoAngle);
}

