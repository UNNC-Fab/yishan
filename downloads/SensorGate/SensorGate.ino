#include <Arduino.h>
#include <DallasTemperature.h>
#include <OneWire.h>
#include <Servo.h>

// Arduino UNO R4 WiFi pins for the physical build.
const int TEMPERATURE_PIN = 4;
const int LED_PIN = 5;
const int SERVO_PIN = 11;
const int TRIG_PIN = A1;
const int ECHO_PIN = A2;

const float LED_ON_C = 27.5;
const float LED_OFF_C = 28.0;
const float OPEN_DISTANCE_CM = 15.0;
const float CLOSE_DISTANCE_CM = 18.0;
const int CLOSED_ANGLE = 20;
const int OPEN_ANGLE = 80;

const unsigned long PING_INTERVAL_MS = 70;
const unsigned long ECHO_TIMEOUT_US = 25000;
const unsigned long CLOSE_DELAY_MS = 400;
const unsigned long TEMPERATURE_CONVERSION_MS = 750;
const unsigned long REPORT_INTERVAL_MS = 500;

OneWire temperatureWire(TEMPERATURE_PIN);
DallasTemperature temperatureSensor(&temperatureWire);
Servo gateServo;

bool gateOpen = false;
bool ledOn = false;
bool temperatureAllowsLight = true;
bool distanceValid = false;
bool temperatureValid = false;
float distanceCm = 0.0;
float temperatureC = 0.0;
unsigned long lastPingAt = 0;
unsigned long lastNearAt = 0;
unsigned long conversionStartedAt = 0;
unsigned long lastReportAt = 0;

void readDistance(unsigned long now) {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  const unsigned long echoUs = pulseIn(ECHO_PIN, HIGH, ECHO_TIMEOUT_US);
  distanceCm = echoUs * 0.0343f / 2.0f;
  distanceValid = distanceCm >= 2.0f && distanceCm <= 400.0f;

  if (!gateOpen && distanceValid && distanceCm <= OPEN_DISTANCE_CM) {
    gateServo.write(OPEN_ANGLE);
    gateOpen = true;
    lastNearAt = now;
  } else if (gateOpen && distanceValid && distanceCm < CLOSE_DISTANCE_CM) {
    lastNearAt = now;
  } else if (gateOpen && now - lastNearAt >= CLOSE_DELAY_MS) {
    // Allow a short gap in echoes before closing the gate.
    gateServo.write(CLOSED_ANGLE);
    gateOpen = false;
  }
}

void readTemperature() {
  temperatureC = temperatureSensor.getTempCByIndex(0);
  temperatureValid = temperatureC >= -55.0f && temperatureC <= 125.0f;

  if (temperatureValid && temperatureC >= LED_OFF_C) {
    temperatureAllowsLight = false;
  } else if (temperatureValid && temperatureC <= LED_ON_C) {
    temperatureAllowsLight = true;
  }

  temperatureSensor.requestTemperatures();
  conversionStartedAt = millis();
}

void reportReadings() {
  Serial.print("tempC=");
  if (temperatureValid) {
    Serial.print(temperatureC, 1);
  } else {
    Serial.print("unavailable");
  }

  Serial.print("  distanceCm=");
  if (distanceValid) {
    Serial.print(distanceCm, 1);
  } else {
    Serial.print("no valid echo");
  }

  Serial.print(ledOn ? "  LED=ON" : "  LED=OFF");
  Serial.println(gateOpen ? "  gate=OPEN" : "  gate=CLOSED");
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  pinMode(TRIG_PIN, OUTPUT);
  digitalWrite(TRIG_PIN, LOW);
  pinMode(ECHO_PIN, INPUT);

  gateServo.attach(SERVO_PIN);
  gateServo.write(CLOSED_ANGLE);

  temperatureSensor.begin();
  // Let ultrasonic measurements continue while the DS18B20 converts.
  temperatureSensor.setWaitForConversion(false);
  temperatureSensor.requestTemperatures();
  conversionStartedAt = millis();
}

void loop() {
  const unsigned long now = millis();
  if (now - lastPingAt >= PING_INTERVAL_MS) {
    lastPingAt = now;
    readDistance(now);
  }
  if (now - conversionStartedAt >= TEMPERATURE_CONVERSION_MS) {
    readTemperature();
  }
  // With no valid temperature, the distance sensor can still demonstrate the LED.
  const bool nextLedOn = gateOpen && (!temperatureValid || temperatureAllowsLight);
  if (nextLedOn != ledOn) {
    ledOn = nextLedOn;
    digitalWrite(LED_PIN, ledOn ? HIGH : LOW);
  }
  if (now - lastReportAt >= REPORT_INTERVAL_MS) {
    lastReportAt = now;
    reportReadings();
  }
}
