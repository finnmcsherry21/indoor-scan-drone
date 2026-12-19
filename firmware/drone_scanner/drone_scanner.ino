/*
 * IndoorScan-25 (Rev 3) — Hover-Assisted ArduPilot Companion Firmware
 * Board: Seeed Studio XIAO ESP32S3 Sense (Arduino IDE, esp32 core >= 2.0.14 / 3.x)
 *
 * Function:
 *  1. Receives MAVLink v2 telemetry from SpeedyBee F405 AIO (ArduPilot SERIAL5 @ 115200):
 *     - ATTITUDE (#30): roll, pitch, yaw (rad -> deg)
 *     - LOCAL_POSITION_NED (#32): x, y, z (m) from EKF3 Optical Flow + LiDAR
 *     - RC_CHANNELS (#65): CH6 (AUX2 > 1700 us triggers 2 Hz capture)
 *     - DISTANCE_SENSOR (#132): nadir MTF-01 LiDAR range (cm -> m)
 *  2. Captures synchronized UXGA (1600x1200) JPEGs at 2 Hz + logs poses_mavlink.csv to microSD.
 *  3. Hosts Wi-Fi SoftAP ("IndoorScan-25" / "scan1234", http://192.168.4.1) for download / bench test.
 *  4. Ready for future autonomous room-sweep via MAVLink SET_POSITION_TARGET_LOCAL_NED (#84).
 *
 * Pinout (Verified against Seeed Studio XIAO ESP32S3 Sense Official Wiki):
 *  - UART1 RX : GPIO44 (D7) <- SpeedyBee F405 AIO T5
 *  - UART1 TX : GPIO43 (D6) -> SpeedyBee F405 AIO R5
 *  - microSD  : CS=GPIO21, SCK=GPIO7, MISO=GPIO8, MOSI=GPIO9 (Sense shield — do NOT drive GPIO21 as LED!)
 *  - Camera   : Official XIAO ESP32S3 Sense OV2640 pinout (CAMERA_FB_IN_PSRAM)
 */

#include <Arduino.h>
#include <SPI.h>
#include <SD.h>
#include <WiFi.h>
#include <WebServer.h>
#include "esp_camera.h"

// ---- Pin Definitions (XIAO ESP32S3 Sense) ----
#define PIN_UART_RX     44  // D7 <- FC T5 (SERIAL5)
#define PIN_UART_TX     43  // D6 -> FC R5 (SERIAL5)
#define PIN_SD_CS       21  // Sense shield microSD CS (shared with USER_LED — do NOT toggle as LED)

// Official XIAO ESP32S3 Sense OV2640 camera pins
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
static const uint16_t AUX2_TRIGGER_US     = 1700; // RC CH6 > 1700 us enables capture
static const char*    AP_SSID             = "IndoorScan-25";
static const char*    AP_PASS             = "scan1234";

WebServer server(80);

struct MavState {
  float    x_m       = 0.0f;
  float    y_m       = 0.0f;
  float    z_ned_m   = 0.0f;
  float    roll_deg  = 0.0f;
  float    pitch_deg = 0.0f;
  float    yaw_deg   = 0.0f;
  float    range_m   = -1.0f;
  uint16_t ch6_us    = 1000;
  uint32_t last_rx_ms = 0;
};

MavState g_mav;
bool     g_sd_ok       = false;
bool     g_cam_ok      = false;
bool     g_recording   = false;
bool     g_manual_rec  = false;
String   g_scan_dir    = "";
uint32_t g_frame_idx   = 0;
uint32_t g_last_cap_ms = 0;

// ---- Lightweight Zero-Dependency MAVLink v2 Receiver ----
static uint8_t  mv_state = 0;
static uint8_t  mv_len = 0, mv_idx = 0;
static uint32_t mv_msgid = 0;
static uint8_t  mv_buf[260];

static inline float readF32(const uint8_t* p) {
  float v; memcpy(&v, p, 4); return v;
}
static inline uint16_t readU16(const uint8_t* p) {
  return (uint16_t)(p[0] | (p[1] << 8));
}

void handleMavlinkMessage(uint32_t msgid, const uint8_t* p, uint8_t len) {
  g_mav.last_rx_ms = millis();
  if (msgid == 30 && len >= 16) {
    // ATTITUDE: time_boot_ms(0), roll(4), pitch(8), yaw(12) [rad]
    g_mav.roll_deg  = readF32(p + 4)  * 57.29578f;
    g_mav.pitch_deg = readF32(p + 8)  * 57.29578f;
    g_mav.yaw_deg   = readF32(p + 12) * 57.29578f;
  } else if (msgid == 32 && len >= 16) {
    // LOCAL_POSITION_NED: time_boot_ms(0), x(4), y(8), z(12) [m]
    g_mav.x_m     = readF32(p + 4);
    g_mav.y_m     = readF32(p + 8);
    g_mav.z_ned_m = readF32(p + 12);
  } else if (msgid == 65 && len >= 16) {
    // RC_CHANNELS: time_boot_ms(0), chan1(4)..chan6(14) [us]
    g_mav.ch6_us = readU16(p + 14);
  } else if (msgid == 132 && len >= 10) {
    // DISTANCE_SENSOR: time_boot_ms(0), min(4), max(6), current_distance(8) [cm]
    uint16_t cm = readU16(p + 8);
    if (cm >= 2 && cm <= 800) g_mav.range_m = cm * 0.01f;
  }
}

void pollMavlinkUart() {
  while (Serial1.available()) {
    uint8_t c = Serial1.read();
    switch (mv_state) {
      case 0: if (c == 0xFD) { mv_state = 1; } break;          // MAVLink v2 STX
      case 1: mv_len = c; mv_state = 2; break;                 // payload length
      case 2: mv_state = 3; break;                             // incompat_flags
      case 3: mv_state = 4; break;                             // compat_flags
      case 4: mv_state = 5; break;                             // seq
      case 5: mv_state = 6; break;                             // sysid
      case 6: mv_state = 7; break;                             // compid
      case 7: mv_msgid = c; mv_state = 8; break;               // msgid[0]
      case 8: mv_msgid |= ((uint32_t)c << 8); mv_state = 9; break;
      case 9:
        mv_msgid |= ((uint32_t)c << 16);
        mv_idx = 0;
        mv_state = (mv_len > 0) ? 10 : 11;
        break;
      case 10:
        if (mv_idx < sizeof(mv_buf)) mv_buf[mv_idx] = c;
        mv_idx++;
        if (mv_idx >= mv_len) mv_state = 11;
        break;
      case 11: mv_state = 12; break;                           // CRC lo
      case 12:                                                 // CRC hi
        handleMavlinkMessage(mv_msgid, mv_buf, mv_len);
        mv_state = 0;
        break;
    }
  }
}

// ---- Session Directory & Keyframe Capture ----
void startNewSession() {
  if (!g_sd_ok) return;
  for (int i = 1; i <= 9999; i++) {
    char dirName[24];
    snprintf(dirName, sizeof(dirName), "/scan_%04d", i);
    if (!SD.exists(dirName)) {
      SD.mkdir(dirName);
      g_scan_dir = String(dirName);
      g_frame_idx = 0;
      File csv = SD.open(g_scan_dir + "/poses_mavlink.csv", FILE_WRITE);
      if (csv) {
        csv.println("frame,timestamp_ms,x_m,y_m,z_ned_m,range_m,roll_deg,pitch_deg,yaw_deg,fc_online");
        csv.close();
      }
      Serial.printf("[SCAN] Started %s\n", dirName);
      return;
    }
  }
}

void captureKeyframe() {
  if (!g_sd_ok || !g_cam_ok || g_scan_dir.length() == 0) return;

  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) return;

  g_frame_idx++;
  char fname[32];
  snprintf(fname, sizeof(fname), "frame_%05lu.jpg", (unsigned long)g_frame_idx);
  File f = SD.open(g_scan_dir + "/" + fname, FILE_WRITE);
  if (f) {
    f.write(fb->buf, fb->len);
    f.close();
  }
  esp_camera_fb_return(fb);

  bool fcOnline = (millis() - g_mav.last_rx_ms) < 2000;
  File csv = SD.open(g_scan_dir + "/poses_mavlink.csv", FILE_APPEND);
  if (csv) {
    csv.printf("%s,%lu,%.3f,%.3f,%.3f,%.3f,%.1f,%.1f,%.1f,%d\n",
      fname, (unsigned long)millis(),
      g_mav.x_m, g_mav.y_m, g_mav.z_ned_m, g_mav.range_m,
      g_mav.roll_deg, g_mav.pitch_deg, g_mav.yaw_deg,
      fcOnline ? 1 : 0);
    csv.close();
  }
}

// ---- Minimal Wi-Fi Download Server ----
void handleRoot() {
  bool fcOnline = (millis() - g_mav.last_rx_ms) < 2000;
  String html = "<!doctype html><html><head><title>IndoorScan-25</title></head><body style='font-family:monospace'>";
  html += "<h2>IndoorScan-25 Rev 3 (ArduPilot MAVLink)</h2>";
  html += "<p>Recording: <b>" + String(g_recording ? "YES" : "NO") + "</b> | ";
  html += "FC MAVLink: " + String(fcOnline ? "ONLINE" : "OFFLINE") + " | ";
  html += "LiDAR: " + String(g_mav.range_m, 2) + " m | ";
  html += "NED: (" + String(g_mav.x_m, 2) + ", " + String(g_mav.y_m, 2) + ", " + String(g_mav.z_ned_m, 2) + ")</p>";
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
  server.streamFile(f, p.endsWith(".jpg") ? "image/jpeg" : "text/csv");
  f.close();
}

bool initCamera() {
  camera_config_t cfg = {};
  cfg.ledc_channel = LEDC_CHANNEL_0;
  cfg.ledc_timer   = LEDC_TIMER_0;
  cfg.pin_d0 = Y2_GPIO_NUM; cfg.pin_d1 = Y3_GPIO_NUM; cfg.pin_d2 = Y4_GPIO_NUM; cfg.pin_d3 = Y5_GPIO_NUM;
  cfg.pin_d4 = Y6_GPIO_NUM; cfg.pin_d5 = Y7_GPIO_NUM; cfg.pin_d6 = Y8_GPIO_NUM; cfg.pin_d7 = Y9_GPIO_NUM;
  cfg.pin_xclk = XCLK_GPIO_NUM; cfg.pin_pclk = PCLK_GPIO_NUM;
  cfg.pin_vsync = VSYNC_GPIO_NUM; cfg.pin_href = HREF_GPIO_NUM;
  cfg.pin_sccb_sda = SIOD_GPIO_NUM; cfg.pin_sccb_scl = SIOC_GPIO_NUM;
  cfg.pin_pwdn = PWDN_GPIO_NUM; cfg.pin_reset = RESET_GPIO_NUM;
  cfg.xclk_freq_hz = 20000000;
  cfg.pixel_format = PIXFORMAT_JPEG;
  cfg.frame_size   = FRAMESIZE_UXGA;
  cfg.jpeg_quality = 10;
  cfg.fb_location  = CAMERA_FB_IN_PSRAM;
  cfg.fb_count     = 2;
  cfg.grab_mode    = CAMERA_GRAB_LATEST;
  return esp_camera_init(&cfg) == ESP_OK;
}

void setup() {
  Serial.begin(115200);
  delay(400);
  Serial.println("\n=== IndoorScan-25 Rev 3 Companion Boot ===");

  Serial1.begin(115200, SERIAL_8N1, PIN_UART_RX, PIN_UART_TX);
  g_sd_ok  = SD.begin(PIN_SD_CS);
  g_cam_ok = initCamera();
  Serial.println(g_sd_ok  ? "[OK] microSD mounted" : "[ERR] microSD mount failed");
  Serial.println(g_cam_ok ? "[OK] OV2640 camera ready (UXGA)" : "[ERR] Camera init failed");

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
  pollMavlinkUart();

  bool fcOnline = (millis() - g_mav.last_rx_ms) < 2000;
  bool wantRec  = g_manual_rec || (fcOnline && g_mav.ch6_us >= AUX2_TRIGGER_US);
  if (wantRec && !g_recording) {
    g_recording = true;
    startNewSession();
  } else if (!wantRec && g_recording) {
    g_recording = false;
    Serial.println("[SCAN] Stopped session");
  }

  if (g_recording && (millis() - g_last_cap_ms >= CAPTURE_INTERVAL_MS)) {
    g_last_cap_ms = millis();
    captureKeyframe();
  }
}
