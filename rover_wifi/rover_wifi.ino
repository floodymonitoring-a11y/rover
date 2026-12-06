/*
  SEPARATE WIFI ROVER CONTROLLER (ESP32)

  This sketch runs on the SECOND ESP32 that drives the motors.
  The rover is its OWN WiFi access point (no external router needed). The
  laptop and the ESP32-CAM (esp32cam_camera.ino) connect directly to it.
  Python (weed_tracker.py) sends commands to this board over HTTP.

  Rover network:  SSID "SPUP-Rover" / password "rover2026"
  Rover IP:       192.168.4.1   (fixed)
  Camera IP:      192.168.4.50  (fixed, set in esp32cam_camera.ino)
  Laptop:         gets 192.168.4.x automatically (DHCP)

  Board: ESP32 Dev Module
  Upload Speed: 115200

  Endpoints:
    /                 web page with manual control buttons
    /cmd?c=W          W/A/S/D/X/P/L/R commands
    /cmd?c=A          pivot LEFT (inside wheel stopped, a little faster)
    /cmd?c=D          pivot RIGHT (inside wheel stopped, a little faster)
    /cmd?c=L          spin LEFT, wheels opposite directions
    /cmd?c=R          spin RIGHT, wheels opposite directions
    /cmd?c=W&s=200    command + drive motor speed 0-255
    /cmd?c=P&ms=3000  spray ON for 3 seconds, then auto OFF
    /spray?on=0       force MOSFET OFF (used when tracker quits)
    /cmd?c=S&ms=1500  drive backward for 1.5 seconds
    /speed?value=200  change drive motor speed only
    /turn?value=180   change turn speed for A/D/L/R only
    /invert?a=1&b=1   flip motor direction (a=left, b=right, 1=inverted)
    /ir?threshold=1800  Sharp IR stop distance (higher = closer on most sensors)
    /status           JSON status (command, speed, turn speed, Sharp IR, IR block, MOSFET)

  Pins:
    GPIO 14 -> L298N ENA  (Motor A PWM speed)
    GPIO 27 -> L298N IN1
    GPIO 26 -> L298N IN2   (IN2 HIGH = Motor A forward)
    GPIO 25 -> L298N IN3   (IN3 HIGH = Motor B forward / right wheel)
    GPIO 33 -> L298N IN4
    GPIO 32 -> L298N ENB  (Motor B PWM speed)
    GPIO 12 -> Sharp IR analog input
    GPIO 15 -> MOSFET (spray / pump)
*/

#include <WiFi.h>

// ---------------------- WiFi access point ---------------------
// The rover creates its own network. The laptop and the ESP32-CAM join it,
// so the rover works anywhere with no external WiFi/router.
const char* AP_SSID     = "SPUP-Rover";        // network name (2.4 GHz)
const char* AP_PASSWORD = "rover2026";         // must be at least 8 characters
const IPAddress AP_IP(192, 168, 4, 1);         // fixed rover address
const IPAddress AP_GATEWAY(192, 168, 4, 1);
const IPAddress AP_SUBNET(255, 255, 255, 0);
const uint16_t SERVER_PORT = 80;

// ---------------------- Pin map -------------------------------
#define ENA       14
#define IN1       27
#define IN2       26
#define IN3       25
#define IN4       33
#define ENB       32
#define SHARP_PIN 12
#define MOSFET    15

// Arduino-ESP32 3.x uses ledcAttach(pin, freq, resolution).
// Arduino-ESP32 2.x uses ledcSetup(channel, ...) + ledcAttachPin(pin, channel).
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  #define PWM_NEW_API 1
#else
  #define PWM_NEW_API 0
#endif

// ---------------------- Motor settings ------------------------
const uint32_t PWM_FREQUENCY = 2000;   // Hz
const uint8_t  PWM_RESOLUTION = 8;     // duty 0-255
int motorSpeed = 110;                  // forward/reverse speed (0-255)
int turnSpeed  = 180;                  // rotation speed: a bit faster than drive (0-255)
int leftDuty = 0;
int rightDuty = 0;

bool mosfetState = false;
unsigned long sprayUntil = 0;   // MOSFET auto-off time for timed spray
char currentCommand = 'X';
// Flip a motor if its wheels run the opposite way.
// Based on your latest test: left needs inverting, right does NOT.
bool invertA = true;
bool invertB = false;

// Small movement bursts so the rover cannot accelerate into a weed.
const unsigned long MOVE_PULSE_MS = 300;
const unsigned long TURN_PULSE_MS = 700;  // pivot turns need longer to be visible
const unsigned long BRAKE_MS = 120;       // active brake so a heavy rover stops
unsigned long currentPulseMs = MOVE_PULSE_MS;
unsigned long lastMovementMillis = 0;
const unsigned long WATCHDOG_MS = 5000;  // backup only; pulse stops movement

// Sharp IR proximity safety (GPIO 12).
int irThreshold = 1800;   // 12-bit raw value; increase = closer for most Sharp sensors
bool irInverted = false;  // set to true if your sensor reads LOW when close
bool irBlocked = false;
unsigned long lastIrRead = 0;
const unsigned long IR_INTERVAL = 50;

WiFiServer server(SERVER_PORT);

// ================================================================
// MOTORS
// ================================================================

void applySpeed() {
#if PWM_NEW_API
  ledcWrite(ENA, (uint32_t)leftDuty);
  ledcWrite(ENB, (uint32_t)rightDuty);
#else
  // Channels 0 and 1 are attached to ENA/ENB in setup().
  ledcWrite(0, (uint32_t)leftDuty);
  ledcWrite(1, (uint32_t)rightDuty);
#endif
}

void setSpeed(int value) {
  motorSpeed = constrain(value, 0, 255);
  leftDuty = rightDuty = motorSpeed;
  applySpeed();
}

// Inside wheel is STOPPED during a turn, so A/D produce a clear pivot
// instead of a barely visible curve that looks like forward motion.
// The outside wheel uses turnSpeed (a little faster than the drive speed).
int turnSlowSpeed() {
  return 0;
}

// Base polarity (before invert flags):
//   Motor A: IN2 HIGH = "positive"
//   Motor B: IN4 HIGH = "positive"
// invertA / invertB flip whichever motor is wired backwards.
void driveMotorA(int direction) {
  if (invertA) direction = -direction;
  if (direction > 0) {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
  } else if (direction < 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
  } else {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
  }
}

void driveMotorB(int direction) {
  if (invertB) direction = -direction;
  if (direction > 0) {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
  } else if (direction < 0) {
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
  } else {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, LOW);
  }
}

void stopRover() {
  bool wasMoving = (currentCommand != 'X') || leftDuty > 0 || rightDuty > 0;

  // Dynamic brake: with both inputs LOW and PWM at full, the L298N shorts
  // the motor terminals, so a heavy rover stops instead of coasting past
  // the weed. Then cut the outputs so it does not keep drawing current.
  driveMotorA(0);
  driveMotorB(0);
  if (wasMoving) {
    leftDuty = rightDuty = 255;
    applySpeed();
    delay(BRAKE_MS);
  }

  leftDuty = rightDuty = 0;
  applySpeed();
  currentCommand = 'X';
  Serial.println("ROVER STOPPED");
}

void forward() {
  driveMotorA(+1);
  driveMotorB(+1);
  leftDuty = rightDuty = motorSpeed;
  applySpeed();
  currentCommand = 'W';
  currentPulseMs = MOVE_PULSE_MS;
  lastMovementMillis = millis();
  Serial.println("MOVING FORWARD");
}

void backward() {
  driveMotorA(-1);
  driveMotorB(-1);
  leftDuty = rightDuty = motorSpeed;
  applySpeed();
  currentCommand = 'S';
  currentPulseMs = MOVE_PULSE_MS;
  lastMovementMillis = millis();
  Serial.println("MOVING BACKWARD");
}

// One-wheel pivot turns: both wheels still drive forward, but the inside
// wheel is stopped. Motor A = left, Motor B = right.
void left() {
  driveMotorA(+1);
  driveMotorB(+1);
  leftDuty = turnSlowSpeed();
  rightDuty = turnSpeed;
  applySpeed();
  currentCommand = 'A';
  currentPulseMs = TURN_PULSE_MS;
  lastMovementMillis = millis();
  Serial.println("TURNING LEFT");
}

void right() {
  driveMotorA(+1);
  driveMotorB(+1);
  leftDuty = turnSpeed;
  rightDuty = turnSlowSpeed();
  applySpeed();
  currentCommand = 'D';
  currentPulseMs = TURN_PULSE_MS;
  lastMovementMillis = millis();
  Serial.println("TURNING RIGHT");
}

// Spin in place: the two wheels run in OPPOSITE directions.
// Used by the GUI's 360-degree search scan.
void spinLeft() {
  driveMotorA(-1);
  driveMotorB(+1);
  leftDuty = rightDuty = turnSpeed;
  applySpeed();
  currentCommand = 'L';
  currentPulseMs = TURN_PULSE_MS;
  lastMovementMillis = millis();
  Serial.println("SPIN LEFT (opposite wheels)");
}

void spinRight() {
  driveMotorA(+1);
  driveMotorB(-1);
  leftDuty = rightDuty = turnSpeed;
  applySpeed();
  currentCommand = 'R';
  currentPulseMs = TURN_PULSE_MS;
  lastMovementMillis = millis();
  Serial.println("SPIN RIGHT (opposite wheels)");
}

void setMosfet(bool on) {
  mosfetState = on;
  digitalWrite(MOSFET, on ? HIGH : LOW);
  Serial.print("MOSFET: ");
  Serial.println(on ? "ON" : "OFF");
}

void toggleMosfet() {
  setMosfet(!mosfetState);
  sprayUntil = 0;  // manual toggle cancels any timed spray
}

void startTimedSpray(unsigned long ms) {
  setMosfet(true);
  sprayUntil = millis() + ms;
  Serial.printf("[spray] ON for %lu ms\n", ms);
}

int readSharpRaw() {
  return analogRead(SHARP_PIN);
}

// Sharp IR obstacle/proximity stop. Checked constantly in loop().
void updateIrSafety() {
  if (millis() - lastIrRead < IR_INTERVAL) return;
  lastIrRead = millis();
  int raw = readSharpRaw();
  // 4095 means "safety off" (documented), so never report a block at max.
  irBlocked = (irThreshold >= 4095) ? false
              : (irInverted ? (raw <= irThreshold) : (raw >= irThreshold));
  // Block driving toward the obstacle, but ALLOW reversing (S) and spins
  // (L/R) so the rover can back away instead of freezing in front of it.
  if (irBlocked && currentCommand != 'X' && currentCommand != 'S'
                 && currentCommand != 'L' && currentCommand != 'R') {
    stopRover();
    Serial.print("[ir] obstacle detected, raw=");
    Serial.println(raw);
  }
}

void processCommand(char command) {
  char cmd = toupper(command);
  // Never drive toward something the Sharp IR sees as too close.
  // S (reverse) and L/R (spin) are allowed while blocked, so Python can back
  // away from an obstacle instead of just stopping in front of it.
  if (irBlocked && (cmd == 'W' || cmd == 'A' || cmd == 'D')) {
    stopRover();
    return;
  }
  switch (cmd) {
    case 'W': forward();      break;
    case 'S': backward();     break;
    case 'A': left();         break;
    case 'D': right();        break;
    case 'L': spinLeft();     break;
    case 'R': spinRight();    break;
    case 'X': stopRover();    break;
    case 'P': toggleMosfet(); break;
    default: break;
  }
}

// ================================================================
// HTTP SERVER
// ================================================================

void sendHeaders(WiFiClient& client, const char* contentType, int length = -1) {
  client.print("HTTP/1.1 200 OK\r\n");
  client.printf("Content-Type: %s\r\n", contentType);
  if (length >= 0) client.printf("Content-Length: %d\r\n", length);
  client.print("Cache-Control: no-store\r\n");
  client.print("Connection: close\r\n\r\n");
}

String readRequest(WiFiClient& client) {
  client.setTimeout(300);
  String req = client.readStringUntil('\r');
  client.readStringUntil('\n');
  unsigned long t = millis();
  while (client.connected() && millis() - t < 400) {
    if (!client.available()) { delay(1); continue; }
    String line = client.readStringUntil('\n');
    if (line == "\r" || line.length() == 0) break;
  }
  return req;
}

String getParam(const String& req, const char* key) {
  // Require a '?' or '&' before the key. Without this, "s" would wrongly
  // match the "s" inside "ms=800" and set motor speed to 800.
  String tag = String(key) + "=";
  int found = req.indexOf(String("&") + tag);
  if (found >= 0) {
    found += 1;                       // skip the '&'
  } else {
    found = req.indexOf(String("?") + tag);
    if (found < 0) return "";
    found += 1;                       // skip the '?'
  }
  int start = found + tag.length();
  int end = start;
  while (end < (int)req.length() && req[end] != ' ' && req[end] != '&' && req[end] != '\r') end++;
  return req.substring(start, end);
}

void handleCommand(WiFiClient& client, const String& req) {
  String speedStr = getParam(req, "s");
  if (speedStr.length() > 0) setSpeed(speedStr.toInt());

  String msStr = getParam(req, "ms");
  unsigned long ms = msStr.length() > 0 ? (unsigned long)msStr.toInt() : 0;

  String cmdStr = getParam(req, "c");
  char cmd = cmdStr.length() > 0 ? toupper(cmdStr[0]) : 'X';

  if (cmd == 'P') {
    if (ms > 0) startTimedSpray(constrain(ms, 50UL, 10000UL));
    else toggleMosfet();
  } else {
    processCommand(cmd);
    // Optional duration override for this movement (back up, turn, etc.).
    if (ms > 0 && cmd != 'X') {
      currentPulseMs = constrain(ms, 50UL, 10000UL);
      lastMovementMillis = millis();
    }
  }

  String body = "cmd=";
  body += cmd;
  body += " speed=";
  body += String(motorSpeed);
  body += " mosfet=";
  body += String(mosfetState ? "1" : "0");
  sendHeaders(client, "text/plain", (int)body.length());
  client.print(body);
}

void handleSpeed(WiFiClient& client, const String& req) {
  String value = getParam(req, "value");
  if (value.length() > 0) setSpeed(value.toInt());
  String body = "speed=" + String(motorSpeed);
  sendHeaders(client, "text/plain", (int)body.length());
  client.print(body);
}

// Rotation (A/D/L/R) speed only. Kept separate from drive speed so a heavy
// rover can spin at full power without making forward motion too fast.
void handleTurn(WiFiClient& client, const String& req) {
  String value = getParam(req, "value");
  if (value.length() > 0) turnSpeed = constrain(value.toInt(), 0, 255);
  String body = "turn_speed=" + String(turnSpeed);
  sendHeaders(client, "text/plain", (int)body.length());
  client.print(body);
}

void handleInvert(WiFiClient& client, const String& req) {
  String a = getParam(req, "a");
  String b = getParam(req, "b");
  if (a.length() > 0) invertA = (a.toInt() != 0);
  if (b.length() > 0) invertB = (b.toInt() != 0);
  String body = "invertA=" + String(invertA ? "1" : "0");
  body += " invertB=" + String(invertB ? "1" : "0");
  sendHeaders(client, "text/plain", (int)body.length());
  client.print(body);
}

void handleIr(WiFiClient& client, const String& req) {
  String t = getParam(req, "threshold");
  String inv = getParam(req, "invert");
  if (t.length() > 0) irThreshold = constrain(t.toInt(), 0, 4095);
  if (inv.length() > 0) irInverted = (inv.toInt() != 0);
  int raw = readSharpRaw();
  String body = "ir_threshold=" + String(irThreshold);
  body += " ir_inverted=" + String(irInverted ? "1" : "0");
  body += " sharp_raw=" + String(raw);
  body += " blocked=" + String(irBlocked ? "1" : "0");
  sendHeaders(client, "text/plain", (int)body.length());
  client.print(body);
}

void handleSpray(WiFiClient& client, const String& req) {
  String on = getParam(req, "on");
  if (on.length() > 0) {
    sprayUntil = 0;
    setMosfet(on.toInt() != 0);
  }
  String body = "mosfet=" + String(mosfetState ? "1" : "0");
  sendHeaders(client, "text/plain", (int)body.length());
  client.print(body);
}

void handleStatus(WiFiClient& client) {
  int raw = readSharpRaw();
  float voltage = raw * (3.3 / 4095.0);
  String body = "{";
  body += "\"ip\":\"" + WiFi.softAPIP().toString() + "\",";
  body += "\"cmd\":\"" + String(currentCommand) + "\",";
  body += "\"speed\":" + String(motorSpeed) + ",";
  body += "\"turn_speed\":" + String(turnSpeed) + ",";
  body += "\"sharp_raw\":" + String(raw) + ",";
  body += "\"sharp_voltage\":" + String(voltage, 3) + ",";
  body += "\"mosfet\":" + String(mosfetState ? "true" : "false") + ",";
  body += "\"invertA\":" + String(invertA ? "true" : "false") + ",";
  body += "\"invertB\":" + String(invertB ? "true" : "false") + ",";
  body += "\"ir_blocked\":" + String(irBlocked ? "true" : "false") + ",";
  body += "\"ir_threshold\":" + String(irThreshold);
  body += "}";
  sendHeaders(client, "application/json", (int)body.length());
  client.print(body);
}

void handleIndex(WiFiClient& client) {
  static const char PAGE[] PROGMEM = R"rawliteral(
<!doctype html>
<html>
<head><meta charset="utf-8"><title>WiFi Rover</title></head>
<body style="font-family:sans-serif;background:#111;color:#eee;text-align:center">
  <h2>ESP32 WiFi Rover</h2>
  <p>
    <a href="/cmd?c=W" style="color:#6cf">Forward</a> |
    <a href="/cmd?c=A" style="color:#6cf">Left</a> |
    <a href="/cmd?c=D" style="color:#6cf">Right</a> |
    <a href="/cmd?c=S" style="color:#6cf">Back</a> |
    <a href="/cmd?c=X" style="color:#6cf">STOP</a> |
    <a href="/cmd?c=P" style="color:#6cf">Spray</a>
  </p>
  <p>
    <a href="/cmd?c=L" style="color:#fc6">Spin Left</a> |
    <a href="/cmd?c=R" style="color:#fc6">Spin Right</a>
  </p>
  <p>
    Drive speed:
    <a href="/speed?value=100">100</a> |
    <a href="/speed?value=180">180</a> |
    <a href="/speed?value=255">255</a>
  </p>
  <p>
    Turn speed (A/D/L/R):
    <a href="/turn?value=150">150</a> |
    <a href="/turn?value=180">180</a> |
    <a href="/turn?value=200">200</a>
  </p>
  <p>
    Motor direction (a=left, b=right):<br>
    <a href="/invert?a=0&b=0">normal/normal</a> |
    <a href="/invert?a=0&b=1">normal/invert</a> |
    <a href="/invert?a=1&b=0">invert/normal</a> |
    <a href="/invert?a=1&b=1">invert/invert</a>
  </p>
  <p>
    Sharp IR stop distance (raw 0-4095):<br>
    <a href="/ir?threshold=1200">far</a> |
    <a href="/ir?threshold=1800">medium</a> |
    <a href="/ir?threshold=2500">near</a> |
    <a href="/ir?threshold=4095">off</a><br>
    <a href="/ir?invert=1">invert sensor logic</a>
  </p>
  <p><a href="/status" style="color:#6cf">Status JSON</a></p>
</body>
</html>
)rawliteral";
  sendHeaders(client, "text/html", (int)strlen_P(PAGE));
  client.print(PAGE);
}

void handleClient(WiFiClient& client) {
  String req = readRequest(client);
  if (req.indexOf("GET /cmd") >= 0) {
    handleCommand(client, req);
  } else if (req.indexOf("GET /speed") >= 0) {
    handleSpeed(client, req);
  } else if (req.indexOf("GET /turn") >= 0) {
    handleTurn(client, req);
  } else if (req.indexOf("GET /status") >= 0) {
    handleStatus(client);
  } else if (req.indexOf("GET /invert") >= 0) {
    handleInvert(client, req);
  } else if (req.indexOf("GET /ir") >= 0) {
    handleIr(client, req);
  } else if (req.indexOf("GET /spray") >= 0) {
    handleSpray(client, req);
  } else if (req.indexOf("GET / ") >= 0 || req.indexOf("GET / HTTP") >= 0) {
    handleIndex(client);
  } else {
    String body = "Not found. Try /cmd?c=W";
    sendHeaders(client, "text/plain", (int)body.length());
    client.print(body);
  }
}

void pollSerial() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c != '\n' && c != '\r') processCommand(c);
  }
}

// ================================================================
// SETUP / LOOP
// ================================================================

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\nESP32 WIFI ROVER");

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(MOSFET, OUTPUT);
  digitalWrite(MOSFET, LOW);

#if PWM_NEW_API
  if (!ledcAttach(ENA, PWM_FREQUENCY, PWM_RESOLUTION)) {
    Serial.println("[pwm] ENA attach failed");
  }
  if (!ledcAttach(ENB, PWM_FREQUENCY, PWM_RESOLUTION)) {
    Serial.println("[pwm] ENB attach failed");
  }
#else
  ledcSetup(0, PWM_FREQUENCY, PWM_RESOLUTION);
  ledcSetup(1, PWM_FREQUENCY, PWM_RESOLUTION);
  ledcAttachPin(ENA, 0);
  ledcAttachPin(ENB, 1);
#endif

  setSpeed(motorSpeed);
  stopRover();

  analogReadResolution(12);
  analogSetPinAttenuation(SHARP_PIN, ADC_11db);

  // Start our own access point with a fixed IP (192.168.4.1).
  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);
  if (!WiFi.softAPConfig(AP_IP, AP_GATEWAY, AP_SUBNET)) {
    Serial.println("[wifi] softAPConfig failed");
  }
  if (!WiFi.softAP(AP_SSID, AP_PASSWORD)) {
    Serial.println("\n[wifi] softAP failed -> restarting");
    ESP.restart();
  }
  delay(200);

  Serial.println();
  Serial.print("[wifi] access point: ");
  Serial.println(AP_SSID);
  Serial.print("[wifi] rover IP: ");
  Serial.println(WiFi.softAPIP());
  Serial.printf("[http] http://%s/cmd?c=W\n", WiFi.softAPIP().toString().c_str());

  server.begin();
  server.setNoDelay(true);
  Serial.println("SYSTEM READY");
}

void loop() {
  WiFiClient client = server.available();
  if (client) {
    handleClient(client);
    client.stop();
  }

  pollSerial();

  // Timed spray auto-off (spray for exactly the requested milliseconds).
  if (sprayUntil > 0 && millis() >= sprayUntil) {
    sprayUntil = 0;
    setMosfet(false);
  }

  // Sharp IR: stop immediately if something is too close.
  updateIrSafety();

  // Drive only in short bursts, then coast to a stop.
  if (currentCommand != 'X' && millis() - lastMovementMillis >= currentPulseMs) {
    stopRover();
  }
  // Backup in case millis() rolls over or a command is stuck.
  if (currentCommand != 'X' && millis() - lastMovementMillis > WATCHDOG_MS) {
    stopRover();
  }
}
