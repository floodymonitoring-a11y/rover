/*
  COMBINED ESP32-CAM + ROVER CONTROLLER  (one board)

  Camera streaming + motor control on a single AI-Thinker ESP32-CAM.
  Upload this file instead of esp32cam_camera.ino and rover.ino.

  Board settings:
    Board: ESP32 Dev Module
    PSRAM: Enabled (disable only if your module has no PSRAM)
    Upload Speed: 921600 (drop to 115200 if upload fails)

  Endpoints:
    /                live camera page
    /stream          MJPEG video feed
    /capture         single JPEG
    /flip?h=1&v=1    mirror/flip image at runtime
    /cmd?c=W         rover command: W/A/S/D/X/P

  Python control:
    python weed_tracker.py --control http --base-url http://<ip>

  Pin use (AI-Thinker):
    Camera pins are untouched. Motor/IO pins:
      ENA=2  ENB=4  Sharp IR=12  I2C SDA=13  SCL=14  PCF8575=0x20
    NOTE: GPIO4 is the onboard flash LED pin on this board. It is used here
    as ENB (right motor enable), so the flash feature is not available.
    Do not use SD card features that also need GPIO4/12/13/14.
*/

#include <WiFi.h>
#include <driver/gpio.h>
#include "esp_camera.h"
// NOTE: Arduino Wire (legacy I2C driver) conflicts with the camera's SCCB
// (new I2C driver) on ESP32 core 3.x. PCF8575 is driven by software I2C instead.

// ---------------------- WiFi credentials ----------------------
const char* WIFI_SSID     = "icarutech_2.4g";
const char* WIFI_PASSWORD = "icarutech@2026";
const uint16_t SERVER_PORT = 80;

// ---------------------- Rover pins -----------------------------
#define I2C_SDA   13
#define I2C_SCL   14
#define PCF_ADDR  0x20

#define ENA       2
#define ENB       4
#define SHARP_PIN 12

#define IN1 0   // PCF P00
#define IN2 1   // PCF P01
#define IN3 2   // PCF P02
#define IN4 3   // PCF P03
#define MOSFET 4 // PCF P04

// ---------------- AI-Thinker camera pin map --------------------
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27
#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

WiFiServer server(SERVER_PORT);

// Forward declarations (used inside handleStream).
void pollHttpClients();
void pollSerial();
void sensorCheck();

uint16_t pcfState = 0xFFFF;
bool pumpState = false;
char currentCommand = 'X';
unsigned long lastSensorRead = 0;
const unsigned long SENSOR_INTERVAL = 1000;

// ================================================================
// PCF8575 / MOTOR LOW LEVEL
// ================================================================

// ---------------- Software I2C for PCF8575 ----------------
// Avoids the legacy/new I2C driver clash with the camera SCCB bus.
void i2cDelay() { delayMicroseconds(4); }

void i2cStart() {
  digitalWrite(I2C_SDA, HIGH);
  digitalWrite(I2C_SCL, HIGH);
  i2cDelay();
  digitalWrite(I2C_SDA, LOW);
  i2cDelay();
  digitalWrite(I2C_SCL, LOW);
}

void i2cStop() {
  digitalWrite(I2C_SDA, LOW);
  digitalWrite(I2C_SCL, HIGH);
  i2cDelay();
  digitalWrite(I2C_SDA, HIGH);
  i2cDelay();
}

void i2cWriteBit(bool bit) {
  digitalWrite(I2C_SDA, bit ? HIGH : LOW);
  digitalWrite(I2C_SCL, HIGH);
  i2cDelay();
  digitalWrite(I2C_SCL, LOW);
  i2cDelay();
}

void i2cWriteByte(uint8_t value) {
  for (int i = 7; i >= 0; i--) i2cWriteBit((value >> i) & 1);
  digitalWrite(I2C_SDA, HIGH);   // release for ACK
  digitalWrite(I2C_SCL, HIGH);
  i2cDelay();
  digitalWrite(I2C_SCL, LOW);    // ignore ACK value
}

void writePCF() {
  i2cStart();
  i2cWriteByte((uint8_t)(PCF_ADDR << 1));  // address + write bit
  i2cWriteByte((uint8_t)(pcfState & 0xFF));
  i2cWriteByte((uint8_t)((pcfState >> 8) & 0xFF));
  i2cStop();
}

void setPin(uint8_t pin, bool value) {
  if (value) pcfState |= (1 << pin);
  else       pcfState &= ~(1 << pin);
  writePCF();
}

void setMotorInputs(bool a, bool b, bool c, bool d) {
  pcfState &= 0xFFF0;
  if (a) pcfState |= (1 << IN1);
  if (b) pcfState |= (1 << IN2);
  if (c) pcfState |= (1 << IN3);
  if (d) pcfState |= (1 << IN4);
  writePCF();
}

// ================================================================
// ROVER MOVEMENT
// ================================================================

void stopRover() {
  setMotorInputs(0, 0, 0, 0);
  currentCommand = 'X';
  Serial.println("ROVER STOPPED");
}

void forward() {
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

void toggleMOSFET() {
  pumpState = !pumpState;
  setPin(MOSFET, pumpState);
  Serial.print("MOSFET: ");
  Serial.println(pumpState ? "ON" : "OFF");
}

void readSharpSensor() {
  int raw = analogRead(SHARP_PIN);
  float voltage = raw * (3.3 / 4095.0);
  Serial.print("Sharp IR | RAW: ");
  Serial.print(raw);
  Serial.print(" | Voltage: ");
  Serial.print(voltage, 3);
  Serial.println(" V");
}

void processCommand(char command) {
  switch (toupper(command)) {
    case 'W': forward();      break;
    case 'S': backward();     break;
    case 'A': left();         break;
    case 'D': right();        break;
    case 'X': stopRover();    break;
    case 'P': toggleMOSFET(); break;
    case 'R': readSharpSensor(); break;
    default: break;
  }
}

// ================================================================
// CAMERA
// ================================================================

bool initCamera() {
  camera_config_t config;
  config.ledc_channel  = LEDC_CHANNEL_0;
  config.ledc_timer    = LEDC_TIMER_0;
  config.pin_d0        = Y2_GPIO_NUM;
  config.pin_d1        = Y3_GPIO_NUM;
  config.pin_d2        = Y4_GPIO_NUM;
  config.pin_d3        = Y5_GPIO_NUM;
  config.pin_d4        = Y6_GPIO_NUM;
  config.pin_d5        = Y7_GPIO_NUM;
  config.pin_d6        = Y8_GPIO_NUM;
  config.pin_d7        = Y9_GPIO_NUM;
  config.pin_xclk      = XCLK_GPIO_NUM;
  config.pin_pclk      = PCLK_GPIO_NUM;
  config.pin_vsync     = VSYNC_GPIO_NUM;
  config.pin_href      = HREF_GPIO_NUM;
  config.pin_sccb_sda  = SIOD_GPIO_NUM;
  config.pin_sccb_scl  = SIOC_GPIO_NUM;
  config.pin_pwdn      = PWDN_GPIO_NUM;
  config.pin_reset     = RESET_GPIO_NUM;
  config.xclk_freq_hz  = 10000000;  // 10 MHz is more stable on AI-Thinker modules
  config.pixel_format  = PIXFORMAT_JPEG;
  config.frame_size    = FRAMESIZE_SVGA;  // 800x600
  config.jpeg_quality  = 12;
  config.fb_count      = 2;

  bool hasPsram = psramFound();
  if (!hasPsram) {
    Serial.println("[cam] WARNING: PSRAM not found -> QQVGA, 1 framebuffer.");
    Serial.println("[cam] A JPEG frame buffer may not fit in internal RAM. Enable PSRAM in Tools.");
    config.frame_size = FRAMESIZE_QQVGA;  // 160x120, smallest JPEG buffer
    config.fb_count   = 1;
  }
  // LATEST avoids FB-OVF, but with a single buffer WHEN_EMPTY is safer.
  config.grab_mode = hasPsram ? CAMERA_GRAB_LATEST : CAMERA_GRAB_WHEN_EMPTY;

  // One init attempt only: a failed SCCB transaction can leave the bus busy,
  // so retrying immediately makes things worse.
  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("[cam] init failed: 0x%x\n", err);
    return false;
  }

  sensor_t* sensor = esp_camera_sensor_get();
  if (sensor != nullptr) {
    sensor->set_brightness(sensor, 0);
    sensor->set_contrast(sensor, 0);
    sensor->set_saturation(sensor, 0);
    sensor->set_hmirror(sensor, 1);  // this module is mounted 180 degrees
    sensor->set_vflip(sensor, 1);
  }
  return true;
}

// ================================================================
// HTTP HELPERS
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
  while (client.connected() && millis() - t < 500) {
    if (!client.available()) { delay(1); continue; }
    String line = client.readStringUntil('\n');
    if (line == "\r" || line.length() == 0) break;
  }
  return req;
}

void handleCommand(WiFiClient& client, const String& req) {
  char cmd = 'X';
  int pos = req.indexOf("c=");
  if (pos >= 0 && (size_t)(pos + 2) < req.length()) cmd = toupper(req[pos + 2]);
  processCommand(cmd);
  String body = "cmd=";
  body += cmd;
  sendHeaders(client, "text/plain", (int)body.length());
  client.print(body);
}

void handleStream(WiFiClient& client) {
  client.setNoDelay(true);
  client.print("HTTP/1.1 200 OK\r\n");
  client.print("Content-Type: multipart/x-mixed-replace; boundary=frame\r\n");
  client.print("Cache-Control: no-store\r\n");
  client.print("Connection: close\r\n\r\n");

  while (client.connected()) {
    camera_fb_t* fb = esp_camera_fb_get();
    if (fb == nullptr) { delay(20); continue; }

    client.print("--frame\r\n");
    client.print("Content-Type: image/jpeg\r\n");
    client.print("Content-Length: ");
    client.print((unsigned int)fb->len);
    client.print("\r\n\r\n");
    client.write(fb->buf, fb->len);
    client.print("\r\n");
    esp_camera_fb_return(fb);

    // Keep serving commands and serial input while video is streaming.
    pollHttpClients();
    pollSerial();
    sensorCheck();
    delay(1);
  }
}

void handleCapture(WiFiClient& client) {
  camera_fb_t* fb = esp_camera_fb_get();
  if (fb == nullptr) {
    client.print("HTTP/1.1 500 Internal Server Error\r\nConnection: close\r\n\r\n");
    return;
  }
  sendHeaders(client, "image/jpeg", (int)fb->len);
  client.write(fb->buf, fb->len);
  esp_camera_fb_return(fb);
}

void handleFlip(WiFiClient& client, const String& req) {
  sensor_t* sensor = esp_camera_sensor_get();
  if (sensor == nullptr) {
    client.print("HTTP/1.1 500 Internal Server Error\r\nConnection: close\r\n\r\n");
    return;
  }
  int h = req.indexOf("h=1") >= 0 ? 1 : 0;
  int v = req.indexOf("v=1") >= 0 ? 1 : 0;
  sensor->set_hmirror(sensor, h);
  sensor->set_vflip(sensor, v);
  String body = "hmirror=" + String(h) + " vflip=" + String(v);
  sendHeaders(client, "text/plain", (int)body.length());
  client.print(body);
}

void handleIndex(WiFiClient& client) {
  static const char PAGE[] PROGMEM = R"rawliteral(
<!doctype html>
<html>
<head><meta charset="utf-8"><title>ESP32-CAM Rover</title></head>
<body style="font-family:sans-serif;background:#111;color:#eee;text-align:center">
  <h2>ESP32-CAM Rover</h2>
  <img src="/stream" style="max-width:90vw;border:1px solid #444"><br>
  <p>
    <a href="/capture" style="color:#6cf">Snapshot</a> |
    <a href="/cmd?c=W" style="color:#6cf">Forward</a> |
    <a href="/cmd?c=A" style="color:#6cf">Left</a> |
    <a href="/cmd?c=D" style="color:#6cf">Right</a> |
    <a href="/cmd?c=X" style="color:#6cf">Stop</a>
  </p>
</body>
</html>
)rawliteral";
  sendHeaders(client, "text/html", (int)strlen_P(PAGE));
  client.print(PAGE);
}

void handleRequest(WiFiClient& client, const String& req) {
  if (req.indexOf("GET /stream") >= 0) {
    handleStream(client);
  } else if (req.indexOf("GET /capture") >= 0) {
    handleCapture(client);
  } else if (req.indexOf("GET /cmd") >= 0) {
    handleCommand(client, req);
  } else if (req.indexOf("GET /flip") >= 0) {
    handleFlip(client, req);
  } else if (req.indexOf("GET / ") >= 0 || req.indexOf("GET / HTTP") >= 0) {
    handleIndex(client);
  } else {
    String body = "Not found. Try /stream or /cmd?c=W";
    sendHeaders(client, "text/plain", (int)body.length());
    client.print(body);
  }
}

// Accept and serve any extra HTTP clients (commands) while streaming.
void pollHttpClients() {
  WiFiClient extra = server.available();
  if (!extra) return;
  String req = readRequest(extra);
  if (req.indexOf("GET /stream") >= 0) {
    extra.print("HTTP/1.1 503 Service Unavailable\r\nConnection: close\r\n\r\nBusy");
  } else {
    handleRequest(extra, req);
  }
  extra.stop();
}

void pollSerial() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c != '\n' && c != '\r') processCommand(c);
  }
}

void sensorCheck() {
  if (millis() - lastSensorRead >= SENSOR_INTERVAL) {
    lastSensorRead = millis();
    readSharpSensor();
  }
}

// ================================================================
// SETUP / LOOP
// ================================================================

unsigned long lastCameraDrain = 0;

// Keep the camera's frame buffers moving when no client is streaming,
// otherwise the sensor reports "cam_hal: FB-OVF".
void drainCamera() {
  if (millis() - lastCameraDrain < 100) return;
  lastCameraDrain = millis();
  camera_fb_t* fb = esp_camera_fb_get();
  if (fb != nullptr) esp_camera_fb_return(fb);
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("\nESP32-CAM + ROVER COMBINED");

  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  digitalWrite(ENA, LOW);
  digitalWrite(ENB, LOW);

  pinMode(I2C_SDA, OUTPUT_OPEN_DRAIN);
  pinMode(I2C_SCL, OUTPUT_OPEN_DRAIN);
  gpio_set_pull_mode((gpio_num_t)I2C_SDA, GPIO_PULLUP_ONLY);
  gpio_set_pull_mode((gpio_num_t)I2C_SCL, GPIO_PULLUP_ONLY);
  digitalWrite(I2C_SDA, HIGH);
  digitalWrite(I2C_SCL, HIGH);
  delay(100);

  pcfState = 0xFFE0;
  writePCF();

  analogReadResolution(12);
  analogSetPinAttenuation(SHARP_PIN, ADC_11db);

  digitalWrite(ENA, HIGH);
  digitalWrite(ENB, HIGH);
  stopRover();

  if (!initCamera()) {
    Serial.println("[cam] Halting: camera init failed.");
    while (true) delay(1000);
  }

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("[wifi] connecting");
  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 20000) {
    drainCamera();
    delay(100);
    Serial.print(".");
  }
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("\n[wifi] failed -> restarting");
    ESP.restart();
  }

  Serial.println();
  Serial.print("[wifi] connected, IP: ");
  Serial.println(WiFi.localIP());
  Serial.printf("[http] stream: http://%s/stream\n", WiFi.localIP().toString().c_str());
  Serial.printf("[http] command: http://%s/cmd?c=W\n", WiFi.localIP().toString().c_str());

  server.begin();
  server.setNoDelay(true);

  Serial.println("SYSTEM READY");
}

void loop() {
  WiFiClient client = server.available();
  if (client) {
    String req = readRequest(client);
    handleRequest(client, req);
    client.stop();
  } else {
    drainCamera();
  }
  pollSerial();
  sensorCheck();
}
