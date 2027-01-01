#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <ArduinoJson.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <TinyGPSPlus.h>
#include <ESP32Servo.h>
#include <LittleFS.h>

// Analog Sensor Pins (ADC1 - safe when Wi-Fi is active)
const int leftCoilPin = 34;
const int centerCoilPin = 35;
const int rightCoilPin = 32;
const int moisturePin = 33;
const int mq2Pin = 36;
const int mq4Pin = 39;

// L298N Motor Driver Pins
const int ENA = 14;
const int IN1 = 27;
const int IN2 = 26;
const int IN3 = 25;
const int IN4 = 13;
const int ENB = 12;

// Digital Sensors & Outputs
const int trigPin = 5;
const int echoPin = 18;
const int micPin = 19;
const int buzzerPin = 4;
const int servoPin = 23;
const int greenLedPin = 2;
const int redLedPin = 15;

// Thresholds
const int coilThreshold = 160; // ESP32 12-bit ADC scale (0-4095)
const int faultThreshold = 600;
const int stopDistCm = 20;
const int minMotorPWM = 175;

String currentMode = "MANUAL";
TinyGPSPlus gps;
LiquidCrystal_I2C lcd(0x27, 16, 2);
Servo sensorServo;
WebServer server(80);
WebSocketsServer webSocket = WebSocketsServer(81);

unsigned long prevSendMillis = 0;
unsigned long prevLcdMillis = 0;
unsigned long prevBuzzerMillis = 0;
unsigned long lastCmdMillis = 0;
bool buzzerState = false;
String lastCoil = "SEARCHING";
int lastDist = 999;
bool lastFault = false;

void setMotors(int lDir, int lSpd, int rDir, int rSpd) {
  if (lDir > 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, lSpd);
  } else if (lDir < 0) {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    analogWrite(ENA, lSpd);
  } else {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, 0);
  }

  if (rDir > 0) {
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
    analogWrite(ENB, rSpd);
  } else if (rDir < 0) {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
    analogWrite(ENB, rSpd);
  } else {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, LOW);
    analogWrite(ENB, 0);
  }
}

void stopMotors() {
  setMotors(0, 0, 0, 0);
}

void driveJoystick(float x, float y) {
  float leftMix = constrain(y + x, -1.0, 1.0);
  float rightMix = constrain(y - x, -1.0, 1.0);
  int lDir = (abs(leftMix) < 0.1) ? 0 : (leftMix > 0 ? 1 : -1);
  int rDir = (abs(rightMix) < 0.1) ? 0 : (rightMix > 0 ? 1 : -1);
  int lSpd = (lDir == 0) ? 0 : constrain(round(abs(leftMix) * 255), minMotorPWM, 255);
  int rSpd = (rDir == 0) ? 0 : constrain(round(abs(rightMix) * 255), minMotorPWM, 255);
  setMotors(lDir, lSpd, rDir, rSpd);
}

int readCoilStrength(int pin) {
  int minVal = 4095, maxVal = 0;
  unsigned long start = millis();
  while (millis() - start < 15) {
    int val = analogRead(pin);
    if (val > maxVal) maxVal = val;
    if (val < minVal) minVal = val;
  }
  return maxVal - minVal;
}

int readDistanceCm() {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
  long duration = pulseIn(echoPin, HIGH, 15000);
  return (duration == 0) ? 999 : (duration * 0.034 / 2);
}

void updateBuzzer(int dist, bool fault) {
  if ((dist > 0 && dist <= stopDistCm) || fault) {
    unsigned long interval = fault ? 150 : (dist * 8);
    if (millis() - prevBuzzerMillis >= interval) {
      prevBuzzerMillis = millis();
      buzzerState = !buzzerState;
      digitalWrite(buzzerPin, buzzerState ? HIGH : LOW);
    }
  } else {
    digitalWrite(buzzerPin, LOW);
    buzzerState = false;
  }
}

void onWsEvent(uint8_t num, WStype_t type, uint8_t * payload, size_t len) {
  if (type == WStype_TEXT) {
    StaticJsonDocument<128> doc;
    if (!deserializeJson(doc, payload)) {
      String mode = doc["mode"] | "";
      if (mode == "MANUAL" && doc.containsKey("x")) {
        currentMode = "MANUAL";
        lastCmdMillis = millis();
        float x = doc["x"];
        float y = doc["y"];
        driveJoystick(x, y);
        sensorServo.write(constrain(round(90 + x * 45), 30, 150));
      } else if (mode.length() > 0) {
        currentMode = mode;
        if (mode != "AUTO_TRACK") stopMotors();
      }
    }
  }
}

void setup() {
  Serial.begin(115200);
  Serial2.begin(9600, SERIAL_8N1, 16, 17); // GPS on RX2=16, TX2=17
  LittleFS.begin(true);

  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  stopMotors();

  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);
  pinMode(micPin, INPUT);
  pinMode(buzzerPin, OUTPUT);
  pinMode(greenLedPin, OUTPUT);
  pinMode(redLedPin, OUTPUT);

  digitalWrite(greenLedPin, HIGH);
  digitalWrite(redLedPin, LOW);

  Wire.begin(21, 22);
  lcd.init();
  lcd.backlight();
  lcd.setCursor(0, 0);
  lcd.print("UG-PipeGuard ESP32");
  lcd.setCursor(0, 1);
  lcd.print("Starting WiFi...");

  sensorServo.attach(servoPin);
  sensorServo.write(90);

  WiFi.softAP("UG-PipeGuard-Rover", "12345678");
  server.serveStatic("/", LittleFS, "/index.html");
  server.serveStatic("/style.css", LittleFS, "/style.css");
  server.serveStatic("/app.js", LittleFS, "/app.js");
  server.begin();

  webSocket.begin();
  webSocket.onEvent(onWsEvent);
}

void loop() {
  server.handleClient();
  webSocket.loop();

  while (Serial2.available() > 0) {
    gps.encode(Serial2.read());
  }

  if (currentMode == "MANUAL" && (millis() - lastCmdMillis > 500)) {
    stopMotors();
  }

  if (millis() - prevSendMillis >= 150) {
    prevSendMillis = millis();
    lastDist = readDistanceCm();
    int L = readCoilStrength(leftCoilPin);
    int C = readCoilStrength(centerCoilPin);
    int R = readCoilStrength(rightCoilPin);

    lastCoil = "SEARCHING";
    if (L >= coilThreshold || C >= coilThreshold || R >= coilThreshold) {
      if (C >= L && C >= R) lastCoil = "LOCKED (CENTER)";
      else if (L > R) lastCoil = "DRIFT LEFT";
      else lastCoil = "DRIFT RIGHT";
    }

    if (currentMode == "AUTO_TRACK") {
      if (lastDist <= stopDistCm) stopMotors();
      else if (lastCoil == "LOCKED (CENTER)") driveJoystick(0, 0.8);
      else if (lastCoil == "DRIFT LEFT") driveJoystick(-0.7, 0.4);
      else if (lastCoil == "DRIFT RIGHT") driveJoystick(0.7, 0.4);
      else stopMotors();
    }

    // Scale 12-bit ESP32 ADC (0-4095) by 4 to match app.js (< 11000 = WET)
    int soilScaled = analogRead(moisturePin) * 4;
    int gasAvg = (analogRead(mq2Pin) + analogRead(mq4Pin)) / 8;
    int micVal = digitalRead(micPin);
    int peakWave = max(C, max(L, R)) / 4;

    lastFault = (peakWave >= 80 || micVal == HIGH || soilScaled < 11000);
    updateBuzzer(lastDist, lastFault);

    bool alertActive = (lastFault || lastDist <= stopDistCm);
    digitalWrite(redLedPin, alertActive ? HIGH : LOW);
    digitalWrite(greenLedPin, alertActive ? LOW : HIGH);

    StaticJsonDocument<300> outDoc;
    outDoc["wave"] = peakWave;
    outDoc["fault"] = lastFault;
    outDoc["gas"] = gasAvg;
    outDoc["soil"] = soilScaled;
    outDoc["dist"] = lastDist;
    outDoc["coil"] = lastCoil;
    if (gps.location.isValid()) {
      outDoc["lat"] = gps.location.lat();
      outDoc["lng"] = gps.location.lng();
    }

    String json;
    serializeJson(outDoc, json);
    webSocket.broadcastTXT(json);
  }

  if (millis() - prevLcdMillis >= 500) {
    prevLcdMillis = millis();
    lcd.setCursor(0, 0);
    lcd.print(lastFault ? "FAULT DETECTED! " : (lastCoil + " ").substring(0, 16));
    lcd.setCursor(0, 1);
    String line2 = "D:" + String(lastDist) + "cm " + (gps.location.isValid() ? "GPS:OK " : "GPS:WAIT");
    lcd.print((line2 + " ").substring(0, 16));
  }
}
