/*
  ESP32-CAM (AI-Thinker) -> MJPEG stream over WiFi

  Upload with Arduino IDE:
    Board: "ESP32 Dev Module"
    Partition Scheme: "Default" (or "Huge APP" if you get a sketch-too-large error)
    PSRAM: "Enabled"  (disable if your module has no PSRAM)
    Upload Speed: 921600

  Endpoints once running:
    /                 -> tiny web page with the live stream
    /stream           -> multipart MJPEG feed (what Python reads)
    /capture          -> single JPEG
    /flash?on=1       -> turn the onboard flash LED on
    /flash?on=0       -> turn it off
    /flip?h=1&v=0     -> mirror horizontally (h) and/or flip vertically (v)

  The camera joins the ROVER'S OWN WiFi access point (created by
  rover_wifi.ino) and uses a fixed IP, so no external WiFi/router is needed.

  Rover network:  SSID "SPUP-Rover" / password "rover2026"
  Rover IP:       192.168.4.1
  Camera IP:      192.168.4.50  (fixed, on the rover AP)

  Upload this sketch to the ESP32-CAM, then open Serial Monitor at 115200.
*/

#include <WiFi.h>
#include "esp_camera.h"

// ---------------------- WiFi (rover access point) -------------
// Must match the AP created by rover_wifi.ino.
const char* WIFI_SSID     = "SPUP-Rover";
const char* WIFI_PASSWORD = "rover2026";

// Fixed camera address on the rover's network (safe: rover DHCP hands out
// 192.168.4.2 - 192.168.4.12 only).
const IPAddress CAMERA_IP(192, 168, 4, 50);
const IPAddress CAMERA_GATEWAY(192, 168, 4, 1);
const IPAddress CAMERA_SUBNET(255, 255, 255, 0);
const IPAddress CAMERA_DNS(192, 168, 4, 1);
const uint16_t SERVER_PORT = 80;

// ---------------- AI-Thinker ESP32-CAM pin map -----------------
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

#define FLASH_PIN 4

// Arduino-ESP32 3.x renamed set_hflip() to set_hmirror().
static void setCameraOrientation(sensor_t* sensor, int h, int v) {
  if (sensor == nullptr) return;
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  sensor->set_hmirror(sensor, h);
#else
  sensor->set_hflip(sensor, h);
#endif
  sensor->set_vflip(sensor, v);
}

WiFiServer server(SERVER_PORT);

// ----------------------------------------------------------------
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
  config.xclk_freq_hz  = 20000000;
  config.pixel_format  = PIXFORMAT_JPEG;
  config.frame_size    = FRAMESIZE_SVGA;  // 800x600
  config.jpeg_quality  = 12;              // lower number = higher quality
  config.fb_count      = 2;

  // No PSRAM? Drop to QVGA and a single framebuffer so init still succeeds.
  if (!psramFound()) {
    Serial.println("[cam] PSRAM not found -> using QVGA, 1 framebuffer");
    config.frame_size = FRAMESIZE_QVGA;   // 320x240
    config.fb_count   = 1;
  }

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
    // This AI-Thinker module is mounted 180° from the driver default.
    sensor->set_hmirror(sensor, 1);  // ESP32 core 3.x name (older cores: set_hflip)
    sensor->set_vflip(sensor, 1);
  }
  return true;
}

// ----------------------------------------------------------------
void sendHeaders(WiFiClient& client, const char* contentType, int length = -1) {
  client.print("HTTP/1.1 200 OK\r\n");
  client.printf("Content-Type: %s\r\n", contentType);
  if (length >= 0) client.printf("Content-Length: %d\r\n", length);
  client.print("Cache-Control: no-store\r\n");
  client.print("Connection: close\r\n\r\n");
}

// ----------------------------------------------------------------
void handleStream(WiFiClient& client) {
  client.setNoDelay(true);

  client.print("HTTP/1.1 200 OK\r\n");
  client.print("Content-Type: multipart/x-mixed-replace; boundary=frame\r\n");
  client.print("Cache-Control: no-store\r\n");
  client.print("Connection: close\r\n\r\n");

  while (client.connected()) {
    camera_fb_t* fb = esp_camera_fb_get();
    if (fb == nullptr) {
      delay(20);
      continue;
    }

    client.print("--frame\r\n");
    client.print("Content-Type: image/jpeg\r\n");
    client.print("Content-Length: ");
    client.print((unsigned int)fb->len);
    client.print("\r\n\r\n");
    client.write(fb->buf, fb->len);
    client.print("\r\n");

    esp_camera_fb_return(fb);
    delay(1);   // let the WiFi/camera tasks breathe
  }
}

// ----------------------------------------------------------------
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

// ----------------------------------------------------------------
void handleFlash(WiFiClient& client, const String& requestLine) {
  bool on = requestLine.indexOf("on=1") >= 0;
  digitalWrite(FLASH_PIN, on ? HIGH : LOW);
  String body = on ? "flash=on" : "flash=off";
  sendHeaders(client, "text/plain", (int)body.length());
  client.print(body);
}

// ----------------------------------------------------------------
// Flip / mirror the image at runtime: /flip?h=1&v=0
void handleFlip(WiFiClient& client, const String& requestLine) {
  sensor_t* sensor = esp_camera_sensor_get();
  if (sensor == nullptr) {
    client.print("HTTP/1.1 500 Internal Server Error\r\nConnection: close\r\n\r\n");
    return;
  }
  int h = requestLine.indexOf("h=1") >= 0 ? 1 : 0;
  int v = requestLine.indexOf("v=1") >= 0 ? 1 : 0;
  sensor->set_hmirror(sensor, h);  // ESP32 core 3.x name (older cores: set_hflip)
  sensor->set_vflip(sensor, v);

  String body = "hmirror=" + String(h) + " vflip=" + String(v);
  sendHeaders(client, "text/plain", (int)body.length());
  client.print(body);
}

// ----------------------------------------------------------------
void handleIndex(WiFiClient& client) {
  static const char PAGE[] PROGMEM = R"rawliteral(
<!doctype html>
<html>
<head><meta charset="utf-8"><title>ESP32-CAM</title></head>
<body style="font-family:sans-serif;background:#111;color:#eee;text-align:center">
  <h2>ESP32-CAM Live</h2>
  <img src="/stream" style="max-width:90vw;border:1px solid #444"><br>
  <p>
    <a href="/capture" style="color:#6cf">Single snapshot</a> |
    <a href="/flip?h=1&amp;v=0" style="color:#6cf">Mirror</a> |
    <a href="/flip?h=0&amp;v=1" style="color:#6cf">Flip vertically</a> |
    <a href="/flip?h=0&amp;v=0" style="color:#6cf">Normal</a>
  </p>
</body>
</html>
)rawliteral";

  sendHeaders(client, "text/html", (int)strlen_P(PAGE));
  client.print(PAGE);
}

// ----------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(200);

  pinMode(FLASH_PIN, OUTPUT);
  digitalWrite(FLASH_PIN, LOW);

  if (!initCamera()) {
    Serial.println("[cam] Halting: camera init failed. Check wiring/model.");
    while (true) delay(1000);
  }

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);          // smoother streaming
  // Join the rover's access point with a fixed IP.
  if (!WiFi.config(CAMERA_IP, CAMERA_GATEWAY, CAMERA_SUBNET, CAMERA_DNS)) {
    Serial.println("[wifi] static IP config failed");
  }
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("[wifi] connecting to rover AP");
  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 20000) {
    delay(500);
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

  server.begin();
  server.setNoDelay(true);
}

// ----------------------------------------------------------------
void loop() {
  WiFiClient client = server.available();
  if (!client) return;

  // Read the request line, then drain the remaining headers.
  String requestLine = client.readStringUntil('\r');
  client.readStringUntil('\n');
  unsigned long t = millis();
  while (client.connected() && millis() - t < 1500) {
    if (!client.available()) { delay(1); continue; }
    String line = client.readStringUntil('\n');
    if (line == "\r" || line.length() == 0) break;
  }

  if (requestLine.indexOf("GET /stream") >= 0) {
    handleStream(client);
  } else if (requestLine.indexOf("GET /capture") >= 0) {
    handleCapture(client);
  } else if (requestLine.indexOf("GET /flash") >= 0) {
    handleFlash(client, requestLine);
  } else if (requestLine.indexOf("GET /flip") >= 0) {
    handleFlip(client, requestLine);
  } else if (requestLine.indexOf("GET / ") >= 0 || requestLine.indexOf("GET / HTTP") >= 0) {
    handleIndex(client);
  } else {
    String body = "Not found. Try /stream or /capture.";
    sendHeaders(client, "text/plain", (int)body.length());
    client.print(body);
  }

  client.stop();
}
