// ===================================================================
//  4WD Land Rover — ESP32-CAM Firmware v3.1 (DHCP + Diagnostics)
//  Features: MJPEG stream, FPV dashboard, motor calibration with NVS,
//            headlamp, horn, telemetry, event-driven WiFi, DHCP,
//            optimized video pipeline
// ===================================================================

#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include "esp_camera.h"
#include "esp_http_server.h"
#include "esp_wifi.h"            // IDF-level WiFi power save control

// ===== WIFI CONFIG =====
const char* ssid     = "your_network";
const char* password = "your_network_passcode";
// Using DHCP — works with any hotspot subnet automatically

// ===== UART TO ARDUINO =====
HardwareSerial ArduinoSerial(2);  // UART2
#define UART_RX 12
#define UART_TX 13

// ===== HEADLAMP (on-board flash LED via PWM) =====
#define FLASH_LED       4          // GPIO4 = AI-Thinker on-board flash
#define LAMP_LEDC_FREQ  5000       // 5 kHz PWM
#define LAMP_LEDC_RES   8          // 8-bit resolution (0-255)

// ===== NON-VOLATILE STORAGE =====
Preferences prefs;

// ===== SERVERS =====
WebServer server(80);
httpd_handle_t streamServer = NULL;

// ===== STATE =====
volatile bool lampOn = false;
int  lampBrightness = 128;        // default 50% brightness (0-255)
int  driveTrim = 0;               // -50 to +50, loaded from NVS
unsigned long lastHeartbeat = 0;
#define HEARTBEAT_INTERVAL 200

// ===== WIFI RECONNECTION STATE =====
volatile bool wifiConnected = false;
unsigned long lastReconnectAttempt = 0;
int reconnectAttempts = 0;
// Progressive backoff: 0ms, 1s, 2s, 5s, 5s, 5s...
const unsigned long BACKOFF_TABLE[] = {0, 1000, 2000, 5000};
#define BACKOFF_TABLE_SIZE 4

// ===== CAMERA CONFIG (AI-Thinker ESP32-CAM) =====
#define PWDN_GPIO  32
#define RESET_GPIO -1
#define XCLK_GPIO   0
#define SIOD_GPIO  26
#define SIOC_GPIO  27
#define Y9_GPIO    35
#define Y8_GPIO    34
#define Y7_GPIO    39
#define Y6_GPIO    36
#define Y5_GPIO    21
#define Y4_GPIO    19
#define Y3_GPIO    18
#define Y2_GPIO     5
#define VSYNC_GPIO 25
#define HREF_GPIO  23
#define PCLK_GPIO  22

// ===== FUNCTION DECLARATIONS =====
void setupCamera();
void setupWiFi();
void setupMDNS();
void setupStreamServer();
void sendTrimToArduino();
void handleDashboard();
void handleCommand();
void handleSpeed();
void handleHorn();
void handleLamp();
void handleLampBrightness();
void handleCalibrate();
void handleGetCal();
void handleStatus();
static esp_err_t streamHandler(httpd_req_t *req);
void onWiFiEvent(WiFiEvent_t event);

// ===================================================================
//                           SETUP
// ===================================================================
void setup() {
  Serial.begin(115200);
  Serial.println("\n\n=== 4WD Land Rover — ESP32-CAM v3.1 Starting ===");
  Serial.printf("MAC Address: %s\n", WiFi.macAddress().c_str());

  ArduinoSerial.begin(9600, SERIAL_8N1, UART_RX, UART_TX);

  // Load calibration from NVS
  prefs.begin("rover", false);
  driveTrim = prefs.getInt("trim", 0);
  Serial.printf("NVS loaded: drive trim = %d\n", driveTrim);

  // Init camera FIRST (it may reconfigure GPIO4 internally)
  setupCamera();

  // Headlamp: LEDC PWM setup AFTER camera init to avoid GPIO4 conflict
  ledcAttach(FLASH_LED, LAMP_LEDC_FREQ, LAMP_LEDC_RES);
  ledcWrite(FLASH_LED, 0);

  setupWiFi();
  setupMDNS();

  // Dashboard routes (port 80)
  server.on("/",          HTTP_GET, handleDashboard);
  server.on("/cmd",       HTTP_GET, handleCommand);
  server.on("/speed",     HTTP_GET, handleSpeed);
  server.on("/horn",      HTTP_GET, handleHorn);
  server.on("/lamp",      HTTP_GET, handleLamp);
  server.on("/lampbrt",   HTTP_GET, handleLampBrightness);
  server.on("/calibrate", HTTP_GET, handleCalibrate);
  server.on("/getcal",    HTTP_GET, handleGetCal);
  server.on("/status",    HTTP_GET, handleStatus);
  server.begin();
  Serial.println("Dashboard server started on port 80");

  setupStreamServer();

  // Send saved trim to Arduino (short delay for Arduino boot)
  delay(500);
  sendTrimToArduino();

  lastHeartbeat = millis();

  Serial.println("\n=== ROVER READY ===");
}

// ===================================================================
//                           LOOP
// ===================================================================
void loop() {
  server.handleClient();

  // Heartbeat: send 'K' to Arduino every 200ms
  if (millis() - lastHeartbeat >= HEARTBEAT_INTERVAL) {
    ArduinoSerial.write('K');
    lastHeartbeat = millis();
  }

  // Event-driven WiFi reconnection with progressive backoff
  if (!wifiConnected) {
    unsigned long now = millis();
    int backoffIdx = (reconnectAttempts < BACKOFF_TABLE_SIZE)
                       ? reconnectAttempts
                       : BACKOFF_TABLE_SIZE - 1;
    unsigned long backoffMs = BACKOFF_TABLE[backoffIdx];

    if (now - lastReconnectAttempt >= backoffMs) {
      Serial.printf("WiFi reconnect attempt #%d (backoff %lums)...\n",
                     reconnectAttempts + 1, backoffMs);
      WiFi.reconnect();
      lastReconnectAttempt = now;
      reconnectAttempts++;
    }
  }
}

// ===================================================================
//                        CAMERA SETUP
// ===================================================================
void setupCamera() {
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer   = LEDC_TIMER_0;
  config.pin_d0       = Y2_GPIO;
  config.pin_d1       = Y3_GPIO;
  config.pin_d2       = Y4_GPIO;
  config.pin_d3       = Y5_GPIO;
  config.pin_d4       = Y6_GPIO;
  config.pin_d5       = Y7_GPIO;
  config.pin_d6       = Y8_GPIO;
  config.pin_d7       = Y9_GPIO;
  config.pin_xclk     = XCLK_GPIO;
  config.pin_pclk     = PCLK_GPIO;
  config.pin_vsync    = VSYNC_GPIO;
  config.pin_href     = HREF_GPIO;
  config.pin_sccb_sda = SIOD_GPIO;
  config.pin_sccb_scl = SIOC_GPIO;
  config.pin_pwdn     = PWDN_GPIO;
  config.pin_reset    = RESET_GPIO;
  config.xclk_freq_hz = 10000000;
  config.pixel_format = PIXFORMAT_JPEG;
  config.frame_size   = FRAMESIZE_QVGA;  // 320x240

  if (psramFound()) {
    config.jpeg_quality = 16;       // reasonable quality, smaller frames
    config.fb_count     = 2;
    config.grab_mode    = CAMERA_GRAB_LATEST;  // always get newest frame
    Serial.println("PSRAM detected: quality 16, double-buffered, grab-latest");
  } else {
    config.jpeg_quality = 18;
    config.fb_count     = 1;
    Serial.println("No PSRAM: quality 18, single buffer");
  }

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init FAILED with error 0x%x\n", err);
    Serial.println("Restarting in 3 seconds...");
    delay(3000);
    ESP.restart();
  }

  // Sensor orientation — correct horizontal mirror
  sensor_t *s = esp_camera_sensor_get();
  if (s) {
    s->set_vflip(s, 0);       // no vertical flip
    s->set_hmirror(s, 0);     // disable horizontal mirror (was causing mirrored feed)
  }

  Serial.println("Camera initialized OK (QVGA 320x240, XCLK 10MHz)");
}

// ===================================================================
//                  WIFI EVENT HANDLER (Event-Driven)
// ===================================================================
void onWiFiEvent(WiFiEvent_t event) {
  switch (event) {
    case ARDUINO_EVENT_WIFI_STA_GOT_IP:
      wifiConnected = true;
      reconnectAttempts = 0;
      Serial.printf("[WiFi EVENT] Connected — IP: %s\n",
                     WiFi.localIP().toString().c_str());
      break;

    case ARDUINO_EVENT_WIFI_STA_DISCONNECTED:
      wifiConnected = false;
      lastReconnectAttempt = millis();   // start backoff timer from now
      reconnectAttempts = 0;             // reset backoff sequence
      Serial.println("[WiFi EVENT] Disconnected — will reconnect...");
      break;

    default:
      break;
  }
}

// ===================================================================
//                         WIFI SETUP
// ===================================================================
void setupWiFi() {
  // Register event handler BEFORE connecting
  WiFi.onEvent(onWiFiEvent);

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);      // auto-reconnect on drop (backup)
  WiFi.persistent(true);            // remember credentials across reboots

  // Using DHCP — works with any hotspot subnet automatically
  // (static IP removed: Android hotspots frequently change subnets)

  WiFi.begin(ssid, password);
  Serial.printf("Connecting to WiFi: %s\n", ssid);
  Serial.printf("MAC: %s\n", WiFi.macAddress().c_str());
  Serial.print("Waiting");

  int attempts = 0;
  while (WiFi.status() != WL_CONNECTED && attempts < 60) {
    delay(500);
    Serial.print(".");
    attempts++;
    // Print status every 10 attempts for debugging
    if (attempts % 10 == 0) {
      Serial.printf(" (status: %d, attempt %d/60)\n", WiFi.status(), attempts);
      Serial.print("Waiting");
    }
  }

  if (WiFi.status() != WL_CONNECTED) {
    Serial.printf("\nWiFi connection FAILED after %d attempts! Status: %d\n", attempts, WiFi.status());
    Serial.println("Check: 1) SSID/password correct  2) Hotspot is ON  3) ESP32 is in range");
    Serial.println("Restarting in 5 seconds...");
    delay(5000);
    ESP.restart();
  }

  wifiConnected = true;

  // === Maximum connection stability ===
  WiFi.setSleep(false);                        // Arduino-level: disable modem sleep
  esp_wifi_set_ps(WIFI_PS_NONE);               // IDF-level: disable power save (belt & suspenders)
  WiFi.setTxPower(WIFI_POWER_19_5dBm);        // max transmit power (19.5 dBm)

  Serial.println();
  Serial.println("\n========================================");
  Serial.printf("  CONNECTED!  IP: %s\n", WiFi.localIP().toString().c_str());
  Serial.printf("  Dashboard:  http://%s\n", WiFi.localIP().toString().c_str());
  Serial.printf("  Stream:     http://%s:81/stream\n", WiFi.localIP().toString().c_str());
  Serial.printf("  mDNS:       http://rover.local\n");
  Serial.printf("  TX power: max | Sleep: off | PS: NONE\n");
  Serial.println("========================================");
}

// ===================================================================
//                         mDNS SETUP
// ===================================================================
void setupMDNS() {
  if (MDNS.begin("rover")) {
    Serial.println("mDNS started: http://rover.local");
    MDNS.addService("http", "tcp", 80);
  } else {
    Serial.println("mDNS failed (non-critical)");
  }
}

// ===================================================================
//     MJPEG STREAM SERVER (Port 81)
// ===================================================================
#define STREAM_CONTENT_TYPE  "multipart/x-mixed-replace;boundary=frame"
#define STREAM_BOUNDARY      "\r\n--frame\r\n"
#define STREAM_PART          "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n"

static esp_err_t streamHandler(httpd_req_t *req) {
  esp_err_t res = ESP_OK;
  char partBuf[64];

  res = httpd_resp_set_type(req, STREAM_CONTENT_TYPE);
  if (res != ESP_OK) return res;

  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Connection", "keep-alive");
  httpd_resp_set_hdr(req, "Cache-Control", "no-cache, no-store, must-revalidate");

  while (true) {
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
      Serial.println("Stream: failed to get frame");
      res = ESP_FAIL;
      break;
    }

    size_t headerLen = snprintf(partBuf, sizeof(partBuf), STREAM_PART, fb->len);

    res = httpd_resp_send_chunk(req, STREAM_BOUNDARY, strlen(STREAM_BOUNDARY));
    if (res == ESP_OK)
      res = httpd_resp_send_chunk(req, partBuf, headerLen);
    if (res == ESP_OK)
      res = httpd_resp_send_chunk(req, (const char *)fb->buf, fb->len);

    esp_camera_fb_return(fb);

    if (res != ESP_OK) break;

    delay(20);   // ~40-45 FPS target (optimized for smooth feed)
  }

  return res;
}

void setupStreamServer() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.server_port = 81;
  config.ctrl_port   = 32769;

  httpd_uri_t streamUri = {
    .uri       = "/stream",
    .method    = HTTP_GET,
    .handler   = streamHandler,
    .user_ctx  = NULL
  };

  if (httpd_start(&streamServer, &config) == ESP_OK) {
    httpd_register_uri_handler(streamServer, &streamUri);
    Serial.println("Stream server started on port 81");
  } else {
    Serial.println("Stream server FAILED to start");
  }
}

// ===================================================================
//                     COMMAND HANDLERS
// ===================================================================
void handleCommand() {
  if (server.hasArg("dir")) {
    String dir = server.arg("dir");
    char cmd = 'S';

    if      (dir == "forward")  cmd = 'F';
    else if (dir == "backward") cmd = 'B';
    else if (dir == "left")     cmd = 'L';
    else if (dir == "right")    cmd = 'R';
    else if (dir == "stop")     cmd = 'S';

    ArduinoSerial.write(cmd);
    Serial.printf("CMD: %s -> '%c'\n", dir.c_str(), cmd);
    server.send(200, "text/plain", "OK");
  } else {
    server.send(400, "text/plain", "Missing 'dir' parameter");
  }
}

void handleSpeed() {
  if (server.hasArg("level")) {
    String level = server.arg("level");
    char cmd = level.charAt(0);
    if (cmd >= '1' && cmd <= '9') {
      ArduinoSerial.write(cmd);
      Serial.printf("SPEED: %c\n", cmd);
      server.send(200, "text/plain", "OK");
    } else {
      server.send(400, "text/plain", "Speed must be 1-9");
    }
  } else {
    server.send(400, "text/plain", "Missing 'level' parameter");
  }
}

void handleHorn() {
  ArduinoSerial.write('H');
  Serial.println("HORN");
  server.send(200, "text/plain", "OK");
}

void handleLamp() {
  lampOn = !lampOn;
  ledcWrite(FLASH_LED, lampOn ? lampBrightness : 0);
  Serial.printf("LAMP: %s (brightness %d)\n", lampOn ? "ON" : "OFF", lampBrightness);
  server.send(200, "text/plain", lampOn ? "ON" : "OFF");
}

void handleLampBrightness() {
  if (server.hasArg("val")) {
    int val = server.arg("val").toInt();
    lampBrightness = constrain(val, 10, 255);  // min 10 to avoid "on but invisible"
    // If lamp is currently on, apply new brightness immediately
    if (lampOn) {
      ledcWrite(FLASH_LED, lampBrightness);
    }
    Serial.printf("LAMP brightness: %d\n", lampBrightness);
    server.send(200, "text/plain", String(lampBrightness));
  } else {
    server.send(400, "text/plain", "Missing 'val' parameter");
  }
}

void handleCalibrate() {
  if (server.hasArg("trim")) {
    driveTrim = constrain(server.arg("trim").toInt(), -50, 50);
    sendTrimToArduino();

    bool save = server.hasArg("save");
    if (save) {
      prefs.putInt("trim", driveTrim);
      Serial.printf("TRIM: %d (saved to NVS)\n", driveTrim);
    } else {
      Serial.printf("TRIM: %d (preview)\n", driveTrim);
    }

    String json = "{\"trim\":" + String(driveTrim) +
                  ",\"saved\":" + (save ? "true" : "false") + "}";
    server.send(200, "application/json", json);
  } else {
    server.send(400, "text/plain", "Missing 'trim' parameter");
  }
}

void handleGetCal() {
  String json = "{\"trim\":" + String(driveTrim) + "}";
  server.send(200, "application/json", json);
}

// ===== TELEMETRY: RSSI + Temperature + Trim =====
void handleStatus() {
  int rssi = WiFi.RSSI();
  float temp = temperatureRead();

  String json = "{\"rssi\":" + String(rssi) +
                ",\"temp\":" + String(temp, 1) +
                ",\"trim\":" + String(driveTrim) + "}";
  server.send(200, "application/json", json);
}

// ===== SEND TRIM TO ARDUINO =====
// Protocol: 'T' byte followed by (trim+50) as unsigned byte [0..100]
void sendTrimToArduino() {
  ArduinoSerial.write('T');
  ArduinoSerial.write((uint8_t)(driveTrim + 50));
  Serial.printf("Sent trim %d to Arduino\n", driveTrim);
}

// ===================================================================
//               WEB DASHBOARD (Premium FPV UI v3.0)
// ===================================================================
void handleDashboard() {
  String streamUrl = "http://" + WiFi.localIP().toString() + ":81/stream";

  String html = R"rawhtml(
<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0, maximum-scale=1.0, user-scalable=no">
  <title>4WD Rover &mdash; Mission Control</title>
  <style>
    @import url('https://fonts.googleapis.com/css2?family=Inter:wght@300;400;500;600;700;800&family=JetBrains+Mono:wght@400;500&display=swap');

    :root {
      --bg-primary: #080b12;
      --bg-card: rgba(13,17,28,0.85);
      --bg-card-solid: #0d111c;
      --border-subtle: rgba(99,179,237,0.08);
      --border-glow: rgba(99,179,237,0.25);
      --accent-cyan: #22d3ee;
      --accent-blue: #60a5fa;
      --accent-teal: #2dd4bf;
      --accent-amber: #fbbf24;
      --accent-red: #f87171;
      --accent-green: #4ade80;
      --accent-purple: #a78bfa;
      --text-primary: #f1f5f9;
      --text-secondary: #94a3b8;
      --text-muted: #475569;
      --glass: rgba(15,23,42,0.7);
      --glass-border: rgba(148,163,184,0.08);
    }

    * { margin:0; padding:0; box-sizing:border-box; }

    body {
      font-family: 'Inter', -apple-system, sans-serif;
      background: var(--bg-primary);
      color: var(--text-primary);
      min-height: 100vh;
      overflow-x: hidden;
      background-image:
        radial-gradient(ellipse at 20% 50%, rgba(34,211,238,0.03) 0%, transparent 50%),
        radial-gradient(ellipse at 80% 20%, rgba(96,165,250,0.03) 0%, transparent 50%);
    }

    /* ===== HEADER ===== */
    .header {
      display: flex; align-items: center; justify-content: space-between;
      padding: 14px 24px;
      background: linear-gradient(180deg, rgba(15,23,42,0.95) 0%, rgba(8,11,18,0.98) 100%);
      border-bottom: 1px solid var(--border-subtle);
      position: sticky; top: 0; z-index: 50;
      backdrop-filter: blur(20px);
    }
    .header::after {
      content: ''; position: absolute; bottom: -1px; left: 0; right: 0; height: 1px;
      background: linear-gradient(90deg, transparent, var(--accent-cyan), var(--accent-blue), var(--accent-teal), transparent);
      opacity: 0.4;
    }
    .brand { display: flex; align-items: center; gap: 12px; }
    .brand-icon {
      width: 32px; height: 32px; border-radius: 8px;
      background: linear-gradient(135deg, var(--accent-cyan), var(--accent-blue));
      display: flex; align-items: center; justify-content: center;
      font-size: 0.9rem; font-weight: 800; color: #fff;
      box-shadow: 0 2px 12px rgba(34,211,238,0.25);
    }
    .brand h1 {
      font-size: 0.95rem; font-weight: 700; letter-spacing: 1.5px;
      color: var(--text-primary); text-transform: uppercase;
    }
    .brand h1 span {
      background: linear-gradient(135deg, var(--accent-cyan), var(--accent-teal));
      -webkit-background-clip: text; -webkit-text-fill-color: transparent;
    }
    .conn-badge {
      display: flex; align-items: center; gap: 8px;
      font-size: 0.7rem; font-weight: 600; letter-spacing: 1px;
      text-transform: uppercase; color: var(--accent-green);
    }
    .conn-dot {
      width: 7px; height: 7px; background: var(--accent-green);
      border-radius: 50%; box-shadow: 0 0 8px rgba(74,222,128,0.5);
      animation: blink 2.5s ease-in-out infinite;
    }
    @keyframes blink {
      0%,100% { opacity:1; } 50% { opacity:0.4; }
    }

    /* ===== LAYOUT ===== */
    .main {
      display: flex; flex-direction: column; align-items: center;
      padding: 20px 16px 40px; gap: 16px; max-width: 800px; margin: 0 auto;
    }

    /* ===== CARD ===== */
    .card {
      width: 100%; border-radius: 16px;
      background: var(--bg-card);
      border: 1px solid var(--glass-border);
      backdrop-filter: blur(12px);
      box-shadow: 0 4px 24px rgba(0,0,0,0.3), inset 0 1px 0 rgba(255,255,255,0.02);
      overflow: hidden;
    }
    .card-header {
      padding: 14px 20px; display: flex; align-items: center; gap: 10px;
      border-bottom: 1px solid var(--border-subtle);
    }
    .card-header .dot {
      width: 6px; height: 6px; border-radius: 50%; background: var(--accent-cyan);
      box-shadow: 0 0 6px rgba(34,211,238,0.4);
    }
    .card-header h2 {
      font-size: 0.7rem; font-weight: 700; letter-spacing: 2px;
      text-transform: uppercase; color: var(--text-secondary);
    }
    .card-body { padding: 20px; }

    /* ===== VIDEO ===== */
    .video-wrap {
      position: relative; border-radius: 16px; overflow: hidden;
      border: 1px solid var(--glass-border);
      box-shadow: 0 8px 40px rgba(0,0,0,0.5);
    }
    .video-wrap img {
      width: 100%; display: block; background: #060810; min-height: 260px;
      object-fit: cover;
    }
    /* Reticle overlay */
    .reticle {
      position: absolute; inset: 0; pointer-events: none;
    }
    .reticle::before, .reticle::after {
      content: ''; position: absolute;
      background: rgba(34,211,238,0.12);
    }
    .reticle::before { top: 50%; left: 15%; right: 15%; height: 1px; }
    .reticle::after  { left: 50%; top: 15%; bottom: 15%; width: 1px; }
    .reticle-center {
      position: absolute; top: 50%; left: 50%; transform: translate(-50%,-50%);
      width: 24px; height: 24px; border: 1.5px solid rgba(34,211,238,0.25);
      border-radius: 50%;
    }
    .reticle-center::after {
      content: ''; position: absolute; top: 50%; left: 50%;
      transform: translate(-50%,-50%); width: 4px; height: 4px;
      background: var(--accent-cyan); border-radius: 50%; opacity: 0.5;
    }
    /* Corner brackets */
    .corner { position: absolute; width: 20px; height: 20px; opacity: 0.2; }
    .corner::before, .corner::after {
      content: ''; position: absolute; background: var(--accent-cyan);
    }
    .c-tl { top: 10px; left: 10px; }
    .c-tl::before { top:0;left:0;width:12px;height:1.5px; }
    .c-tl::after  { top:0;left:0;width:1.5px;height:12px; }
    .c-tr { top: 10px; right: 10px; }
    .c-tr::before { top:0;right:0;width:12px;height:1.5px; }
    .c-tr::after  { top:0;right:0;width:1.5px;height:12px; }
    .c-bl { bottom: 10px; left: 10px; }
    .c-bl::before { bottom:0;left:0;width:12px;height:1.5px; }
    .c-bl::after  { bottom:0;left:0;width:1.5px;height:12px; }
    .c-br { bottom: 10px; right: 10px; }
    .c-br::before { bottom:0;right:0;width:12px;height:1.5px; }
    .c-br::after  { bottom:0;right:0;width:1.5px;height:12px; }

    /* HUD badges */
    .hud-badge {
      position: absolute; padding: 4px 10px; border-radius: 6px;
      font-family: 'JetBrains Mono', monospace; font-size: 0.65rem; font-weight: 500;
      background: rgba(0,0,0,0.55); backdrop-filter: blur(8px);
      border: 1px solid rgba(255,255,255,0.05);
    }
    .hud-live { top:10px; left:10px; color: var(--accent-red); display:flex; align-items:center; gap:6px; }
    .live-dot { width:5px; height:5px; border-radius:50%; background: var(--accent-red); animation: blink 1.5s infinite; }
    .hud-res { bottom:10px; right:10px; color: var(--text-muted); }
    .hud-sig { bottom:10px; left:10px; color: var(--text-secondary); display:flex; align-items:center; gap:6px; }
    .signal-bars { display:flex; align-items:flex-end; gap:1.5px; height:12px; }
    .signal-bars .bar { width:2.5px; background:#334155; border-radius:1px; transition:background 0.3s; }
    .signal-bars .bar:nth-child(1){height:3px;} .signal-bars .bar:nth-child(2){height:6px;}
    .signal-bars .bar:nth-child(3){height:9px;} .signal-bars .bar:nth-child(4){height:12px;}
    .signal-bars .bar.active { background: var(--accent-green); }
    .signal-bars.warn .bar.active { background: var(--accent-amber); }
    .signal-bars.danger .bar.active { background: var(--accent-red); }
    .signal-dbm { font-weight:600; }
    .signal-dbm.strong{color:var(--accent-green);} .signal-dbm.ok{color:var(--accent-teal);}
    .signal-dbm.warn{color:var(--accent-amber);} .signal-dbm.danger{color:var(--accent-red);}

    /* ===== THERMAL WARNING ===== */
    .thermal-warning {
      position:fixed; top:70px; right:16px; z-index:100;
      padding:12px 18px; border-radius:12px;
      background:rgba(153,27,27,0.9); backdrop-filter:blur(12px);
      border:1px solid rgba(248,113,113,0.3);
      color:#fff; font-size:0.8rem; display:none; align-items:center; gap:10px;
      box-shadow: 0 4px 24px rgba(153,27,27,0.5);
    }
    .thermal-warning.active { display:flex; }
    .thermal-icon { font-size:1.2rem; }
    .thermal-temp { font-weight:700; }

    /* ===== TELEMETRY STRIP ===== */
    .tele-strip {
      display:flex; gap:0; border-radius:10px; overflow:hidden;
      background:rgba(0,0,0,0.25); border:1px solid var(--border-subtle);
      margin-bottom:16px;
    }
    .tele-cell {
      flex:1; padding:10px 12px; text-align:center;
      border-right:1px solid var(--border-subtle); font-size:0.7rem;
    }
    .tele-cell:last-child { border-right:none; }
    .tele-cell .lbl { color:var(--text-muted); font-weight:500; text-transform:uppercase; letter-spacing:0.5px; margin-bottom:4px; font-size:0.6rem; }
    .tele-cell .val { font-family:'JetBrains Mono',monospace; font-weight:600; font-size:0.85rem; color:var(--text-primary); }

    /* ===== DIRECTION DISPLAY ===== */
    .dir-display {
      text-align:center; margin-bottom:14px; font-size:0.7rem;
      color:var(--text-muted); letter-spacing:1px; text-transform:uppercase;
    }
    .dir-display span {
      font-weight:700; color:var(--accent-blue); font-size:0.8rem;
      padding:2px 10px; background:rgba(96,165,250,0.1); border-radius:4px;
    }

    /* ===== D-PAD ===== */
    .dpad {
      display:grid; grid-template-columns:repeat(3,68px); grid-template-rows:repeat(3,52px);
      gap:5px; justify-content:center; margin-bottom:18px;
    }
    .dpad-btn {
      display:flex; flex-direction:column; align-items:center; justify-content:center;
      border:none; border-radius:12px; cursor:pointer;
      font-size:1.1rem; transition:all 0.12s ease;
      user-select:none; -webkit-user-select:none;
      font-family:'Inter',sans-serif;
    }
    .dpad-btn.dir {
      background:var(--bg-card-solid); color:var(--accent-blue);
      border:1px solid rgba(96,165,250,0.12);
      box-shadow:0 2px 8px rgba(0,0,0,0.2);
    }
    .dpad-btn.dir:hover {
      border-color:rgba(96,165,250,0.35);
      box-shadow:0 2px 16px rgba(96,165,250,0.1);
      transform:translateY(-1px);
    }
    .dpad-btn.dir:active,.dpad-btn.dir.active {
      background:linear-gradient(145deg,#1e40af,#1d4ed8);
      color:#fff; border-color:rgba(96,165,250,0.5);
      box-shadow:0 0 20px rgba(96,165,250,0.25);
      transform:scale(0.96);
    }
    .dpad-btn.stop {
      background:rgba(127,29,29,0.3); color:var(--accent-red);
      border:1px solid rgba(248,113,113,0.15);
    }
    .dpad-btn.stop:active,.dpad-btn.stop.active {
      background:rgba(185,28,28,0.6); color:#fff;
      box-shadow:0 0 16px rgba(248,113,113,0.2);
    }
    .dpad-empty { visibility:hidden; }
    .key-hint {
      font-size:0.5rem; font-weight:600; display:block;
      opacity:0.3; margin-top:1px; letter-spacing:0.5px;
    }

    /* ===== CONTROLS ROW ===== */
    .ctrl-section { margin-bottom:16px; }
    .ctrl-section-label {
      font-size:0.6rem; font-weight:600; text-transform:uppercase;
      letter-spacing:1.5px; color:var(--text-muted); margin-bottom:10px;
    }
    .controls-row {
      display:flex; align-items:center; justify-content:center;
      gap:10px; flex-wrap:wrap;
    }
    /* Speed */
    .speed-group { display:flex; align-items:center; gap:8px; }
    .speed-group label { font-size:0.72rem; color:var(--text-secondary); font-weight:500; }
    .speed-slider {
      -webkit-appearance:none; width:140px; height:4px;
      border-radius:2px; background:#1e293b; outline:none;
    }
    .speed-slider::-webkit-slider-thumb {
      -webkit-appearance:none; width:16px; height:16px; border-radius:50%;
      background:var(--accent-cyan); cursor:pointer;
      box-shadow:0 0 8px rgba(34,211,238,0.3);
    }
    .speed-value {
      font-family:'JetBrains Mono',monospace; font-size:0.8rem;
      font-weight:700; color:var(--accent-cyan); min-width:16px; text-align:center;
    }

    /* Buttons */
    .btn {
      padding:8px 16px; border-radius:10px; border:1px solid;
      font-family:'Inter',sans-serif; font-size:0.75rem; font-weight:600;
      cursor:pointer; transition:all 0.2s ease; display:inline-flex;
      align-items:center; gap:6px;
    }
    .btn-horn {
      background:rgba(146,100,14,0.15); color:var(--accent-amber);
      border-color:rgba(251,191,36,0.2);
    }
    .btn-horn:hover { background:rgba(146,100,14,0.25); border-color:rgba(251,191,36,0.4); }
    .btn-horn:active { background:rgba(146,100,14,0.4); }
    .btn-lamp {
      background:rgba(51,65,85,0.3); color:var(--text-secondary);
      border-color:var(--glass-border);
    }
    .btn-lamp:hover { color:var(--accent-amber); border-color:rgba(251,191,36,0.3); }
    .btn-lamp.active {
      background:rgba(146,100,14,0.2); color:var(--accent-amber);
      border-color:rgba(251,191,36,0.4);
      box-shadow:0 0 12px rgba(251,191,36,0.1);
    }

    /* Lamp slider */
    .lamp-row {
      display:none; align-items:center; justify-content:center;
      gap:10px; margin-top:12px;
    }
    .lamp-row.visible { display:flex; }
    .lamp-row label { font-size:0.72rem; color:var(--accent-amber); font-weight:500; }
    .lamp-slider {
      -webkit-appearance:none; width:160px; height:4px;
      border-radius:2px; background:#1e293b; outline:none;
    }
    .lamp-slider::-webkit-slider-thumb {
      -webkit-appearance:none; width:16px; height:16px; border-radius:50%;
      background:var(--accent-amber); cursor:pointer;
      box-shadow:0 0 8px rgba(251,191,36,0.3);
    }
    .lamp-val {
      font-family:'JetBrains Mono',monospace; font-size:0.75rem;
      font-weight:600; color:var(--accent-amber); min-width:35px; text-align:center;
    }

    /* Keyboard hints */
    .kb-hints {
      text-align:center; font-size:0.6rem; color:var(--text-muted);
      margin-top:14px; line-height:1.8;
    }
    kbd {
      background:#1e293b; padding:2px 5px; border-radius:3px;
      font-family:'JetBrains Mono',monospace; font-size:0.58rem;
      border:1px solid #334155; color:var(--text-secondary);
    }

    /* ===== CALIBRATION ===== */
    .cal-toggle {
      padding:14px 20px; cursor:pointer; display:flex;
      align-items:center; justify-content:space-between;
      user-select:none; transition:background 0.2s;
    }
    .cal-toggle:hover { background:rgba(255,255,255,0.02); }
    .cal-toggle-text {
      font-size:0.7rem; font-weight:600; letter-spacing:1.5px;
      text-transform:uppercase; color:var(--text-secondary);
    }
    .cal-arrow {
      font-size:0.6rem; color:var(--text-muted);
      transition:transform 0.3s;
    }
    .cal-arrow.open { transform:rotate(90deg); }
    .cal-body { max-height:0; overflow:hidden; transition:max-height 0.4s ease; }
    .cal-body.open { max-height:300px; }
    .cal-inner { padding:0 20px 20px; }
    .cal-desc {
      font-size:0.68rem; color:var(--text-muted); line-height:1.6; margin-bottom:14px;
    }
    .trim-row {
      display:flex; align-items:center; justify-content:center;
      gap:12px; margin-bottom:14px;
    }
    .trim-row label { font-size:0.75rem; color:var(--text-secondary); white-space:nowrap; font-weight:500; }
    .trim-slider {
      -webkit-appearance:none; width:200px; height:4px; border-radius:2px;
      background:linear-gradient(90deg,var(--accent-red),#334155 50%,var(--accent-green));
      outline:none;
    }
    .trim-slider::-webkit-slider-thumb {
      -webkit-appearance:none; width:18px; height:18px; border-radius:50%;
      background:#fff; cursor:pointer; box-shadow:0 2px 8px rgba(0,0,0,0.4);
    }
    .trim-val {
      font-family:'JetBrains Mono',monospace; font-size:0.85rem;
      font-weight:700; min-width:40px; text-align:center;
    }
    .trim-val.neg{color:var(--accent-red);} .trim-val.zero{color:var(--text-muted);}
    .trim-val.pos{color:var(--accent-green);}
    .cal-btns { display:flex; justify-content:center; gap:10px; margin-bottom:10px; }
    .cal-btn {
      padding:7px 16px; border-radius:8px; font-family:'Inter',sans-serif;
      font-size:0.72rem; font-weight:600; cursor:pointer;
      transition:all 0.2s; border:1px solid;
    }
    .save-cal {
      background:rgba(22,101,52,0.2); color:var(--accent-green);
      border-color:rgba(74,222,128,0.2);
    }
    .save-cal:hover { background:rgba(22,101,52,0.35); border-color:rgba(74,222,128,0.4); box-shadow:0 0 12px rgba(74,222,128,0.1); }
    .reset-cal {
      background:rgba(51,65,85,0.2); color:var(--text-secondary);
      border-color:var(--glass-border);
    }
    .reset-cal:hover { border-color:rgba(148,163,184,0.3); }
    .cal-status {
      text-align:center; font-size:0.7rem; font-weight:500;
      color:var(--accent-green); min-height:18px; opacity:0; transition:opacity 0.4s;
      font-family:'JetBrains Mono',monospace;
    }

    /* ===== FOOTER ===== */
    .footer {
      text-align:center; padding:16px; font-size:0.58rem;
      color:var(--text-muted); letter-spacing:0.5px;
    }
    .footer a { color:var(--accent-blue); text-decoration:none; }
  </style>
</head>
<body>

<!-- Thermal Warning -->
<div class="thermal-warning" id="thermalWarn">
  <span class="thermal-icon">&#9888;&#65039;</span>
  <div>
    <div style="font-weight:700;font-size:0.75rem;">THERMAL WARNING</div>
    <div style="font-size:0.72rem;">ESP32 temp: <span class="thermal-temp" id="thermalTemp">--</span>&deg;C</div>
  </div>
</div>

<header class="header">
  <div class="brand">
    <div class="brand-icon">4W</div>
    <h1>Rover <span>Mission Control</span></h1>
  </div>
  <div class="conn-badge">
    <div class="conn-dot"></div>
    LINKED
  </div>
</header>

<main class="main">

  <!-- Video Feed -->
  <div class="card" style="padding:0;background:transparent;border:none;box-shadow:none;">
    <div class="video-wrap">
      <img id="stream" src=")rawhtml" + streamUrl + R"rawhtml(" alt="Camera" />
      <div class="reticle">
        <div class="reticle-center"></div>
      </div>
      <div class="corner c-tl"></div><div class="corner c-tr"></div>
      <div class="corner c-bl"></div><div class="corner c-br"></div>
      <div class="hud-badge hud-live"><div class="live-dot"></div>REC</div>
      <div class="hud-badge hud-sig">
        <div class="signal-bars" id="sigBars">
          <div class="bar"></div><div class="bar"></div><div class="bar"></div><div class="bar"></div>
        </div>
        <span class="signal-dbm" id="sigDbm">--</span>
      </div>
      <div class="hud-badge hud-res" id="hud">320&times;240 &bull; MJPEG</div>
    </div>
  </div>

  <!-- Drive Controls -->
  <div class="card" id="ctrlPanel">
    <div class="card-header">
      <div class="dot"></div>
      <h2>Drive Controls</h2>
    </div>
    <div class="card-body">

      <!-- Telemetry -->
      <div class="tele-strip">
        <div class="tele-cell">
          <div class="lbl">Signal</div>
          <div class="val" id="telRssi">--</div>
        </div>
        <div class="tele-cell">
          <div class="lbl">Temp</div>
          <div class="val" id="telTemp">--</div>
        </div>
        <div class="tele-cell">
          <div class="lbl">Trim</div>
          <div class="val" id="telTrim">0</div>
        </div>
        <div class="tele-cell">
          <div class="lbl">Speed</div>
          <div class="val" id="speedVal">5</div>
        </div>
      </div>

      <div class="dir-display">Status: <span id="dirLabel">STOPPED</span></div>

      <!-- D-Pad -->
      <div class="dpad">
        <div class="dpad-empty"></div>
        <button class="dpad-btn dir" id="btnF" data-dir="forward">&#9650;<span class="key-hint">W</span></button>
        <div class="dpad-empty"></div>
        <button class="dpad-btn dir" id="btnL" data-dir="left">&#9664;<span class="key-hint">A</span></button>
        <button class="dpad-btn stop" id="btnS" data-dir="stop">&#9724;<span class="key-hint">SPC</span></button>
        <button class="dpad-btn dir" id="btnR" data-dir="right">&#9654;<span class="key-hint">D</span></button>
        <div class="dpad-empty"></div>
        <button class="dpad-btn dir" id="btnB" data-dir="backward">&#9660;<span class="key-hint">S</span></button>
        <div class="dpad-empty"></div>
      </div>

      <!-- Speed -->
      <div class="ctrl-section">
        <div class="controls-row">
          <div class="speed-group">
            <label>Speed</label>
            <input type="range" class="speed-slider" id="speedSlider" min="1" max="9" value="5" />
          </div>
        </div>
      </div>

      <!-- Actions -->
      <div class="ctrl-section">
        <div class="controls-row">
          <button class="btn btn-horn" id="hornBtn">&#128227; Horn</button>
          <button class="btn btn-lamp" id="lampBtn">&#128294; Lamp</button>
        </div>
        <div class="lamp-row" id="lampIntensityRow">
          <label>Brightness:</label>
          <input type="range" class="lamp-slider" id="lampSlider" min="10" max="255" value="128" />
          <div class="lamp-val" id="lampVal">50%</div>
        </div>
      </div>

      <div class="kb-hints">
        <kbd>W</kbd><kbd>A</kbd><kbd>S</kbd><kbd>D</kbd> drive &bull;
        <kbd>&uarr;</kbd><kbd>&darr;</kbd><kbd>&larr;</kbd><kbd>&rarr;</kbd> drive &bull;
        <kbd>Space</kbd> stop<br/>
        <kbd>H</kbd> horn &bull;
        <kbd>L</kbd> lamp &bull;
        <kbd>C</kbd> calibrate
      </div>
    </div>
  </div>

  <!-- Calibration -->
  <div class="card" id="calPanel">
    <div class="cal-toggle" id="calToggle">
      <span class="cal-toggle-text">&#9881;&#65039; Motor Calibration</span>
      <span class="cal-arrow" id="calArrow">&#9654;</span>
    </div>
    <div class="cal-body" id="calContent">
      <div class="cal-inner">
        <div class="cal-desc">
          Front-to-back motor bias &mdash; corrects straight-line drift.<br/>
          <strong>+</strong> boosts right motors, <strong>&minus;</strong> boosts left. Saved to NVS (persists after reboot).
        </div>
        <div class="trim-row">
          <label>Trim</label>
          <input type="range" class="trim-slider" id="trimSlider" min="-50" max="50" value="0" step="1" />
          <div class="trim-val zero" id="trimVal">0</div>
        </div>
        <div class="cal-btns">
          <button class="cal-btn save-cal" id="calSaveBtn">&#128190; Save</button>
          <button class="cal-btn reset-cal" id="calResetBtn">&#8617; Reset</button>
        </div>
        <div class="cal-status" id="calStatus"></div>
      </div>
    </div>
  </div>

</main>
<div class="footer">4WD LAND ROVER &bull; ESP32-CAM &bull; FIRMWARE v3.0</div>

<script>
  function sendCmd(d){fetch('/cmd?dir='+d).catch(function(){});}
  function sendSpeed(l){fetch('/speed?level='+l).catch(function(){});}
  function sendHorn(){fetch('/horn').catch(function(){});}

  var lampIsOn=false;
  function sendLamp(){
    fetch('/lamp').then(function(r){return r.text();}).then(function(s){
      lampIsOn=(s==='ON');
      var b=document.getElementById('lampBtn'),row=document.getElementById('lampIntensityRow');
      b.classList.toggle('active',lampIsOn); row.classList.toggle('visible',lampIsOn);
    }).catch(function(){});
  }
  function sendLampBrightness(v){fetch('/lampbrt?val='+v).catch(function(){});}

  var currentTrim=0, calOpen=false;
  function toggleCalPanel(){
    calOpen=!calOpen;
    document.getElementById('calContent').classList.toggle('open',calOpen);
    document.getElementById('calArrow').classList.toggle('open',calOpen);
  }
  function updateTrimDisplay(v){
    var el=document.getElementById('trimVal');
    el.textContent=(v>0?'+':'')+v;
    el.className='trim-val '+(v<0?'neg':v>0?'pos':'zero');
  }
  function saveCalibration(){
    fetch('/calibrate?trim='+currentTrim+'&save=1').then(function(r){return r.json();}).then(function(d){
      var st=document.getElementById('calStatus');
      st.textContent='\u2713 Saved: '+d.trim; st.style.opacity='1';
      setTimeout(function(){st.style.opacity='0';},3000);
    }).catch(function(){});
  }
  function resetCalibration(){
    currentTrim=0; document.getElementById('trimSlider').value=0; updateTrimDisplay(0);
    fetch('/calibrate?trim=0&save=1').catch(function(){});
    var st=document.getElementById('calStatus');
    st.textContent='\u2713 Reset & saved'; st.style.opacity='1';
    setTimeout(function(){st.style.opacity='0';},3000);
  }
  document.getElementById('trimSlider').addEventListener('input',function(){
    currentTrim=parseInt(this.value); updateTrimDisplay(currentTrim);
    fetch('/calibrate?trim='+currentTrim).catch(function(){});
  });
  document.getElementById('calToggle').addEventListener('click',toggleCalPanel);
  document.getElementById('calSaveBtn').addEventListener('click',saveCalibration);
  document.getElementById('calResetBtn').addEventListener('click',resetCalibration);
  fetch('/getcal').then(function(r){return r.json();}).then(function(d){
    currentTrim=d.trim; document.getElementById('trimSlider').value=d.trim; updateTrimDisplay(d.trim);
  }).catch(function(){});

  function updateTelemetry(){
    fetch('/status').then(function(r){return r.json();}).then(function(data){
      var rssi=data.rssi, dbmEl=document.getElementById('sigDbm'),
          barsEl=document.getElementById('sigBars'), telRssi=document.getElementById('telRssi');
      dbmEl.textContent=rssi+'dBm'; telRssi.textContent=rssi;
      var ab=0, cc='strong';
      if(rssi>=-50){ab=4;cc='strong';}else if(rssi>=-60){ab=3;cc='ok';}
      else if(rssi>=-70){ab=2;cc='warn';}else{ab=1;cc='danger';}
      dbmEl.className='signal-dbm '+cc;
      barsEl.className='signal-bars'+(cc==='warn'?' warn':'')+(cc==='danger'?' danger':'');
      barsEl.querySelectorAll('.bar').forEach(function(b,i){b.classList.toggle('active',i<ab);});

      var temp=data.temp, telTemp=document.getElementById('telTemp'),
          tw=document.getElementById('thermalWarn'), tt=document.getElementById('thermalTemp');
      telTemp.textContent=temp.toFixed(1); tt.textContent=temp.toFixed(1);
      if(temp>=80){tw.classList.add('active');telTemp.style.color='var(--accent-red)';}
      else{tw.classList.remove('active');telTemp.style.color=temp>=70?'var(--accent-amber)':'';}

      document.getElementById('telTrim').textContent=data.trim;
    }).catch(function(){});
  }
  setInterval(updateTelemetry,2000); updateTelemetry();

  var dirLabels={forward:'FORWARD',backward:'BACKWARD',left:'LEFT',right:'RIGHT',stop:'STOPPED'};
  var activeDir='stop';
  function setDirection(dir){
    if(activeDir===dir)return; activeDir=dir; sendCmd(dir);
    document.getElementById('dirLabel').textContent=dirLabels[dir]||dir.toUpperCase();
    document.querySelectorAll('.dpad-btn').forEach(function(b){b.classList.remove('active');});
    var bm={forward:'btnF',backward:'btnB',left:'btnL',right:'btnR',stop:'btnS'};
    var b=document.getElementById(bm[dir]); if(b)b.classList.add('active');
  }

  document.querySelectorAll('.dpad-btn').forEach(function(btn){
    var dir=btn.getAttribute('data-dir');
    btn.addEventListener('mousedown',function(e){e.preventDefault();setDirection(dir);});
    btn.addEventListener('mouseup',function(e){e.preventDefault();if(dir!=='stop')setDirection('stop');});
    btn.addEventListener('mouseleave',function(e){e.preventDefault();if(dir!=='stop'&&activeDir===dir)setDirection('stop');});
    btn.addEventListener('touchstart',function(e){e.preventDefault();setDirection(dir);});
    btn.addEventListener('touchend',function(e){e.preventDefault();if(dir!=='stop')setDirection('stop');});
  });

  var keyMap={'ArrowUp':'forward','w':'forward','W':'forward','ArrowDown':'backward','s':'backward','S':'backward',
    'ArrowLeft':'left','a':'left','A':'left','ArrowRight':'right','d':'right','D':'right',' ':'stop'};
  var pressedKeys={};
  document.addEventListener('keydown',function(e){
    if(keyMap[e.key]!==undefined){e.preventDefault();pressedKeys[e.key]=true;setDirection(keyMap[e.key]);}
    if(e.key==='h'||e.key==='H'){e.preventDefault();sendHorn();}
    if(e.key==='l'||e.key==='L'){e.preventDefault();sendLamp();}
    if(e.key==='c'||e.key==='C'){e.preventDefault();toggleCalPanel();}
  });
  document.addEventListener('keyup',function(e){
    if(keyMap[e.key]!==undefined){e.preventDefault();delete pressedKeys[e.key];
      if(Object.keys(pressedKeys).length===0&&keyMap[e.key]!=='stop')setDirection('stop');
    }
  });

  var slider=document.getElementById('speedSlider'), spdVal=document.getElementById('speedVal');
  slider.addEventListener('input',function(){spdVal.textContent=slider.value;sendSpeed(slider.value);});

  var lSlider=document.getElementById('lampSlider'), lVal=document.getElementById('lampVal');
  lSlider.addEventListener('input',function(){
    lVal.textContent=Math.round(lSlider.value/255*100)+'%'; sendLampBrightness(lSlider.value);
  });

  document.getElementById('hornBtn').addEventListener('click',sendHorn);
  document.getElementById('lampBtn').addEventListener('click',sendLamp);
</script>
</body>
</html>
)rawhtml";

  server.send(200, "text/html", html);
}
