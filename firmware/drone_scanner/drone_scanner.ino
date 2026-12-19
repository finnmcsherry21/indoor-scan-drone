/*
 * IndoorScan-25 Companion Firmware
 * Board: Seeed Studio XIAO ESP32S3 Sense (Arduino IDE, esp32 core >= 2.0.14 / 3.x)
 *
 * Function:
 *  1. Polls Betaflight AIO FC over UART1 (MSP v1 @ 115200 baud) for:
 *     - MSP_RC (105): AUX2 channel (index 5, >1700 us enables keyframe capture)
 *     - MSP_ATTITUDE (108): roll, pitch (0.1 deg), yaw (1 deg)
 *  2. Reads nadir Adafruit VL53L1X Time-of-Flight sensor over I2C (0x29) for metric height (mm).
 *  3. Captures synchronized UXGA/SXGA JPEGs at 2 Hz + logs poses_tof.csv to microSD.
 *  4. Hosts Wi-Fi AP ("IndoorScan-25" / "scan1234", http://192.168.4.1) when idle for file download.
 *
 * Pinout (XIAO ESP32S3 Sense):
 *  - UART1 RX: GPIO44 (D7) <- FC TX1
 *  - UART1 TX: GPIO43 (D6) -> FC RX1
 *  - I2C SDA : GPIO5  (D4) <-> VL53L1X SDA
 *  - I2C SCL : GPIO6  (D5) <-> VL53L1X SCL
 *  - microSD : CS=GPIO21 (Sense expansion board)
 */

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <WiFi.h>
#include <WebServer.h>
#include "esp_camera.h"
#include <Adafruit_VL53L1X.h>

// ---- Pin Definitions (XIAO ESP32S3 Sense) ----
#define PIN_UART_RX     44  // D7 <- FC TX1
#define PIN_UART_TX     43  // D6 -> FC RX1
#define PIN_I2C_SDA      5  // D4
#define PIN_I2C_SCL      6  // D5
#define PIN_SD_CS       21  // Sense shield microSD CS
// Note: GPIO21 is shared with USER_LED and microSD CS on Sense shield — do NOT drive as LED!

// Camera pins for XIAO ESP32S3 Sense (OV2640)
#define PWDN_GPIO_NUM   -1
#define RESET_GPIO_NUM  -1
#define XCLK_GPIO_NUM   10
#define SIOD_GPIO_NUM   40
#define SIOC_GPIO_NUM   39
#define Y9_GPIO_NUM     48
#define Y8_GPIO_NUM     11
#define Y7_GPIO_NUM     12
#define Y6_GPIO_NUM     14
#define Y5_GPIO_NUM     16
#define Y4_GPIO_NUM     18
#define Y3_GPIO_NUM     17
#define Y2_GPIO_NUM     15
#define VSYNC_GPIO_NUM  38
#define HREF_GPIO_NUM   47
#define PCLK_GPIO_NUM   13

// ---- Capture & Wi-Fi Config ----
static const uint32_t CAPTURE_INTERVAL_MS = 500;  // 2 Hz keyframes
static const uint16_t AUX2_TRIGGER_US     = 1700; // AUX2 high threshold
static const char*    AP_SSID             = "IndoorScan-25";
static const char*    AP_PASS             = "scan1234";

// ---- MSP v1 Protocol Constants ----
#define MSP_RC       105
#define MSP_ATTITUDE 108

Adafruit_VL53L1X vl53;
WebServer server(80);

struct Telemetry {
  int16_t  roll_ddeg  = 0;     // 0.1 deg
  int16_t  pitch_ddeg = 0;     // 0.1 deg
  int16_t  yaw_deg    = 0;     // 1 deg
  uint16_t aux2_us    = 1000;  // RC channel 6 (0-indexed 5)
  bool     fc_online  = false;
  int16_t  tof_mm     = -1;
};

Telemetry g_telem;
bool      g_sd_ok        = false;
bool      g_cam_ok       = false;
bool      g_tof_ok       = false;
bool      g_recording    = false;
bool      g_manual_rec   = false;
String    g_scan_dir     = "";
uint32_t  g_frame_idx    = 0;
uint32_t  g_last_cap_ms  = 0;
uint32_t  g_last_msp_ms  = 0;

// ---- MSP v1 Helper ----
void sendMspRequest(uint8_t cmd) {
  uint8_t pkt[6] = {'$', 'M', '<', 0, cmd, cmd};
  Serial1.write(pkt, 6);
}

bool readMspResponse(uint8_t expectedCmd, uint8_t* payload, uint8_t maxLen, uint8_t& outLen, uint32_t timeoutMs = 20) {
  uint32_t t0 = millis();
  int state = 0;
  uint8_t len = 0, cmd = 0, crc = 0, idx = 0;

  while (millis() - t0 < timeoutMs) {
    if (!Serial1.available()) continue;
    uint8_t c = Serial1.read();
    switch (state) {
      case 0: if (c == '$') state = 1; break;
      case 1: state = (c == 'M') ? 2 : 0; break;
      case 2: state = (c == '>') ? 3 : 0; break;
      case 3: len = c; crc = c; idx = 0; state = 4; break;
      case 4: cmd = c; crc ^= c; state = (len > 0) ? 5 : 6; break;
      case 5:
        if (idx < maxLen) payload[idx] = c;
        crc ^= c;
        idx++;
        if (idx >= len) state = 6;
        break;
      case 6:
        if (crc == c && cmd == expectedCmd) {
          outLen = min(len, maxLen);
          return true;
        }
        return false;
    }
  }
  return false;
}

void pollFlightController() {
  uint8_t buf[36];
  uint8_t n = 0;

  while (Serial1.available()) Serial1.read();
  sendMspRequest(MSP_ATTITUDE);
  if (readMspResponse(MSP_ATTITUDE, buf, sizeof(buf), n) && n >= 6) {
    g_telem.roll_ddeg  = (int16_t)(buf[0] | (buf[1] << 8));
    g_telem.pitch_ddeg = (int16_t)(buf[2] | (buf[3] << 8));
    g_telem.yaw_deg    = (int16_t)(buf[4] | (buf[5] << 8));
    g_telem.fc_online  = true;
  }

  while (Serial1.available()) Serial1.read();
  sendMspRequest(MSP_RC);
  if (readMspResponse(MSP_RC, buf, sizeof(buf), n) && n >= 12) {
    // Channels 0..3 = R,P,Y,T; 4 = AUX1 (Arm); 5 = AUX2 (Scan trigger)
    g_telem.aux2_us   = (uint16_t)(buf[10] | (buf[11] << 8));
    g_telem.fc_online = true;
  }
}

void pollToF() {
  if (!g_tof_ok) return;
  if (vl53.dataReady()) {
    int16_t d = vl53.distance();
    vl53.clearInterrupt();
    if (d > 0) g_telem.tof_mm = d;
  }
}

// ---- Session Directory & Frame Capture ----
void startNewSession() {
  if (!g_sd_ok) return;
  for (int i = 1; i <= 9999; i++) {
    char dirName[24];
    snprintf(dirName, sizeof(dirName), "/scan_%04d", i);
    if (!SD.exists(dirName)) {
      SD.mkdir(dirName);
      g_scan_dir = String(dirName);
      g_frame_idx = 0;
      File csv = SD.open(g_scan_dir + "/poses_tof.csv", FILE_WRITE);
      if (csv) {
        csv.println("frame,timestamp_ms,tof_mm,roll_deg,pitch_deg,yaw_deg,fc_online");
        csv.close();
      }
      Serial.printf("[SCAN] Started session %s\n", dirName);
      return;
    }
  }
}

void captureKeyframe() {
  if (!g_sd_ok || !g_cam_ok || g_scan_dir.length() == 0) return;

  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) {
    Serial.println("[ERR] Camera capture failed");
    return;
  }

  g_frame_idx++;
  char fname[32];
  snprintf(fname, sizeof(fname), "frame_%05lu.jpg", (unsigned long)g_frame_idx);
  String fpath = g_scan_dir + "/" + fname;

  File f = SD.open(fpath, FILE_WRITE);
  if (f) {
    f.write(fb->buf, fb->len);
    f.close();
  }
  esp_camera_fb_return(fb);

  File csv = SD.open(g_scan_dir + "/poses_tof.csv", FILE_APPEND);
  if (csv) {
    csv.printf("%s,%lu,%d,%.1f,%.1f,%d,%d\n",
      fname,
      (unsigned long)millis(),
      g_telem.tof_mm,
      g_telem.roll_ddeg * 0.1f,
      g_telem.pitch_ddeg * 0.1f,
      g_telem.yaw_deg,
      g_telem.fc_online ? 1 : 0);
    csv.close();
  }
}

// ---- Minimal Wi-Fi Download Server ----
void handleRoot() {
  String html = "<!doctype html><html><head><title>IndoorScan-25</title></head><body style='font-family:monospace'>";
  html += "<h2>IndoorScan-25 Companion</h2>";
  html += "<p>Recording: <b>" + String(g_recording ? "YES" : "NO") + "</b> | ";
  html += "FC Online: " + String(g_telem.fc_online ? "YES" : "NO") + " | ";
  html += "ToF: " + String(g_telem.tof_mm) + " mm | ";
  html += "Attitude: R=" + String(g_telem.roll_ddeg * 0.1f, 1) + " P=" + String(g_telem.pitch_ddeg * 0.1f, 1) + " Y=" + String(g_telem.yaw_deg) + "</p>";
  html += "<p><a href='/toggle'>[Toggle Manual Bench Capture]</a></p><h3>SD Sessions</h3><ul>";
  if (g_sd_ok) {
    File root = SD.open("/");
    File entry = root.openNextFile();
    while (entry) {
      String n = String(entry.name());
      if (entry.isDirectory() && n.startsWith("scan_")) {
        html += "<li><a href='/list?dir=/" + n + "'>/" + n + "</a></li>";
      }
      entry = root.openNextFile();
    }
  }
  html += "</ul></body></html>";
  server.send(200, "text/html", html);
}

void handleToggle() {
  g_manual_rec = !g_manual_rec;
  server.sendHeader("Location", "/");
  server.send(302, "text/plain", "");
}

void handleList() {
  String dir = server.arg("dir");
  if (!dir.startsWith("/scan_")) { server.send(400, "text/plain", "Bad dir"); return; }
  String html = "<!doctype html><html><body style='font-family:monospace'><h3>" + dir + "</h3><a href='/'>Back</a><ul>";
  File d = SD.open(dir);
  File f = d.openNextFile();
  while (f) {
    String fn = String(f.name());
    html += "<li><a href='/dl?path=" + dir + "/" + fn + "'>" + fn + "</a> (" + String(f.size()) + " B)</li>";
    f = d.openNextFile();
  }
  html += "</ul></body></html>";
  server.send(200, "text/html", html);
}

void handleDownload() {
  String p = server.arg("path");
  if (!p.startsWith("/scan_") || !SD.exists(p)) { server.send(404, "text/plain", "Not found"); return; }
  File f = SD.open(p, FILE_READ);
  String mime = p.endsWith(".jpg") ? "image/jpeg" : "text/csv";
  server.streamFile(f, mime);
  f.close();
}

// ---- Hardware Init ----
bool initCamera() {
  camera_config_t cfg = {};
  cfg.ledc_channel = LEDC_CHANNEL_0;
  cfg.ledc_timer   = LEDC_TIMER_0;
  cfg.pin_d0       = Y2_GPIO_NUM;
  cfg.pin_d1       = Y3_GPIO_NUM;
  cfg.pin_d2       = Y4_GPIO_NUM;
  cfg.pin_d3       = Y5_GPIO_NUM;
  cfg.pin_d4       = Y6_GPIO_NUM;
  cfg.pin_d5       = Y7_GPIO_NUM;
  cfg.pin_d6       = Y8_GPIO_NUM;
  cfg.pin_d7       = Y9_GPIO_NUM;
  cfg.pin_xclk     = XCLK_GPIO_NUM;
  cfg.pin_pclk     = PCLK_GPIO_NUM;
  cfg.pin_vsync    = VSYNC_GPIO_NUM;
  cfg.pin_href     = HREF_GPIO_NUM;
  cfg.pin_sccb_sda = SIOD_GPIO_NUM;
  cfg.pin_sccb_scl = SIOC_GPIO_NUM;
  cfg.pin_pwdn     = PWDN_GPIO_NUM;
  cfg.pin_reset    = RESET_GPIO_NUM;
  cfg.xclk_freq_hz = 20000000;
  cfg.pixel_format = PIXFORMAT_JPEG;
  cfg.frame_size   = FRAMESIZE_UXGA; // 1600x1200 (8MB PSRAM required)
  cfg.jpeg_quality = 10;             // High quality for COLMAP feature matching
  cfg.fb_location  = CAMERA_FB_IN_PSRAM; // Official Seeed XIAO ESP32S3 Sense setting
  cfg.fb_count     = 2;
  cfg.grab_mode    = CAMERA_GRAB_LATEST;

  return esp_camera_init(&cfg) == ESP_OK;
}

void setup() {
  Serial.begin(115200);
  delay(400);
  Serial.println("\n=== IndoorScan-25 Companion Boot ===");

  // 1. UART1 MSP to Betaflight AIO FC
  Serial1.begin(115200, SERIAL_8N1, PIN_UART_RX, PIN_UART_TX);

  // 2. I2C + Adafruit VL53L1X ToF
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  if (vl53.begin(0x29, &Wire)) {
    vl53.startRanging();
    vl53.setTimingBudget(50); // 50 ms (~20 Hz)
    g_tof_ok = true;
    Serial.println("[OK] VL53L1X ToF initialized");
  } else {
    Serial.println("[WARN] VL53L1X not found at 0x29");
  }

  // 3. microSD
  g_sd_ok = SD.begin(PIN_SD_CS);
  Serial.println(g_sd_ok ? "[OK] microSD mounted" : "[ERR] microSD mount failed");

  // 4. OV2640 Camera
  g_cam_ok = initCamera();
  Serial.println(g_cam_ok ? "[OK] OV2640 camera ready (UXGA)" : "[ERR] Camera init failed");

  // 5. Wi-Fi SoftAP + HTTP Download Server
  WiFi.softAP(AP_SSID, AP_PASS);
  server.on("/", handleRoot);
  server.on("/toggle", handleToggle);
  server.on("/list", handleList);
  server.on("/dl", handleDownload);
  server.begin();
  Serial.printf("[OK] Wi-Fi AP '%s' @ http://%s\n", AP_SSID, WiFi.softAPIP().toString().c_str());
}

void loop() {
  server.handleClient();
  pollToF();

  uint32_t now = millis();
  if (now - g_last_msp_ms >= 50) { // 20 Hz MSP polling
    g_last_msp_ms = now;
    pollFlightController();
  }

  bool wantRec = g_manual_rec || (g_telem.fc_online && g_telem.aux2_us >= AUX2_TRIGGER_US);
  if (wantRec && !g_recording) {
    g_recording = true;
    startNewSession();
  } else if (!wantRec && g_recording) {
    g_recording = false;
    Serial.println("[SCAN] Stopped session");
  }

  if (g_recording && (now - g_last_cap_ms >= CAPTURE_INTERVAL_MS)) {
    g_last_cap_ms = now;
    captureKeyframe();
  }
}
