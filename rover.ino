
#include <Arduino.h>
#include <Wire.h>

// ========================================
// ESP32-CAM ROVER CONTROLLER
// Camera and WiFi disabled
// ========================================

// I2C CONNECTION
#define I2C_SDA 13
#define I2C_SCL 14
#define PCF_ADDR 0x20

// L298N MOTOR DRIVER
#define ENA 2
#define ENB 4

// SHARP IR SENSOR
#define SHARP_PIN 12

// PCF8575 PINS
#define IN1 0  // P00
#define IN2 1  // P01
#define IN3 2  // P02
#define IN4 3  // P03
#define MOSFET 4 // P04

// ========================================
// GLOBAL VARIABLES
// ========================================

uint16_t pcfState = 0xFFFF;

bool pumpState = false;

char currentCommand = 'X';

unsigned long lastSensorRead = 0;

const unsigned long SENSOR_INTERVAL = 250;

// ========================================
// PCF8575 CONTROL
// ========================================

void writePCF() {

  Wire.beginTransmission(PCF_ADDR);

  Wire.write(pcfState & 0xFF);
  Wire.write((pcfState >> 8) & 0xFF);

  byte error = Wire.endTransmission();

  if (error != 0) {
    Serial.print("PCF8575 ERROR: ");
    Serial.println(error);
  }
}

void setPin(uint8_t pin, bool value) {

  if (value) {
    pcfState |= (1 << pin);
  } else {
    pcfState &= ~(1 << pin);
  }

  writePCF();
}

// ========================================
// MOTOR DIRECTION CONTROL
// ========================================

void setMotorInputs(bool a, bool b, bool c, bool d) {

  pcfState &= 0xFFF0;

  if (a) pcfState |= (1 << IN1);
  if (b) pcfState |= (1 << IN2);
  if (c) pcfState |= (1 << IN3);
  if (d) pcfState |= (1 << IN4);

  writePCF();
}

// ========================================
// ROVER MOVEMENT
// LEFT MOTOR DIRECTION REVERSED
// ========================================

void stopRover() {

  setMotorInputs(0, 0, 0, 0);

  currentCommand = 'X';

  Serial.println("ROVER STOPPED");
}

void forward() {

  // Right motor forward
  // Left motor forward (reversed polarity)

  setMotorInputs(1, 0, 0, 1);

  currentCommand = 'W';

  Serial.println("MOVING FORWARD");
}

void backward() {

  setMotorInputs(0, 1, 1, 0);

  currentCommand = 'S';

  Serial.println("MOVING BACKWARD");
}

void left() {

  setMotorInputs(0, 1, 0, 1);

  currentCommand = 'A';

  Serial.println("TURNING LEFT");
}

void right() {

  setMotorInputs(1, 0, 1, 0);

  currentCommand = 'D';

  Serial.println("TURNING RIGHT");
}

// ========================================
// MOSFET CONTROL
// ========================================

void toggleMOSFET() {

  pumpState = !pumpState;

  setPin(MOSFET, pumpState);

  Serial.print("MOSFET: ");

  Serial.println(pumpState ? "ON" : "OFF");
}

// ========================================
// SHARP IR SENSOR
// ========================================

void readSharpSensor() {

  int raw = analogRead(SHARP_PIN);

  float voltage = raw * (3.3 / 4095.0);

  Serial.print("Sharp IR | RAW: ");
  Serial.print(raw);

  Serial.print(" | Voltage: ");
  Serial.print(voltage, 3);

  Serial.println(" V");
}

// ========================================
// SERIAL COMMANDS
// ========================================

void showHelp() {

  Serial.println();
  Serial.println("========= ROVER CONTROL =========");

  Serial.println("W - Forward");
  Serial.println("S - Backward");
  Serial.println("A - Left");
  Serial.println("D - Right");
  Serial.println("X - Stop");

  Serial.println("P - Toggle MOSFET");

  Serial.println("R - Read Sharp IR");
  Serial.println("H - Show Commands");

  Serial.println("=================================");
}

void processCommand(char command) {

  command = toupper(command);

  switch (command) {

    case 'W':
      forward();
      break;

    case 'S':
      backward();
      break;

    case 'A':
      left();
      break;

    case 'D':
      right();
      break;

    case 'X':
      stopRover();
      break;

    case 'P':
      toggleMOSFET();
      break;

    case 'R':
      readSharpSensor();
      break;

    case 'H':
      showHelp();
      break;

    default:
      break;
  }
}

// ========================================
// SETUP
// ========================================

void setup() {

  Serial.begin(115200);

  delay(1500);

  Serial.println();
  Serial.println("ESP32-CAM ROVER SYSTEM");
  Serial.println("Camera disabled");
  Serial.println("WiFi disabled");

  // Motor enable pins
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);

  // Keep motors disabled during startup
  digitalWrite(ENA, LOW);
  digitalWrite(ENB, LOW);

  // I2C initialization
  Wire.begin(I2C_SDA, I2C_SCL);

  Wire.setClock(100000);

  delay(100);

  // Initialize PCF8575
  // P00-P04 LOW, P05-P17 HIGH
  pcfState = 0xFFE0;

  writePCF();

  // ADC initialization
  analogReadResolution(12);
  analogSetPinAttenuation(SHARP_PIN, ADC_11db);

  // Enable motor driver
  digitalWrite(ENA, HIGH);
  digitalWrite(ENB, HIGH);

  stopRover();

  Serial.println("SYSTEM READY");

  showHelp();
}

// ========================================
// MAIN LOOP
// ========================================

void loop() {

  // Read serial commands
  while (Serial.available() > 0) {

    char command = Serial.read();

    if (command != '\n' && command != '\r') {

      processCommand(command);

    }
  }

  // Continuous Sharp IR monitoring
  if (millis() - lastSensorRead >= SENSOR_INTERVAL) {

    lastSensorRead = millis();

    readSharpSensor();
  }
}
