/*
 * IndoorScan-25 (Rev 5) — Hover-Assisted ArduPilot Companion Firmware
 * Board: Seeed Studio XIAO ESP32S3 Sense (Arduino IDE, esp32 core >= 2.0.14 / 3.x)
 *
 * Function:
 *  1. Receives MAVLink v2 telemetry from SpeedyBee F405 AIO (ArduPilot SERIAL5 @ 115200):
 *     - ATTITUDE (#30): roll, pitch, yaw (rad -> deg)
 *     - LOCAL_POSITION_NED (#32): x, y, z (m) from EKF3 Optical Flow + LiDAR
 *     - RC_CHANNELS (#65): CH6 (AUX2 > 1700 us triggers 2 Hz capture)
 *     - DISTANCE_SENSOR (#132): nadir MTF-01 LiDAR range (cm -> m)
 *     The board asks for these messages itself (MAV_CMD_SET_MESSAGE_INTERVAL), checks every CRC, and reads the UART in its own
 *     task so a slow microSD write cannot drop telemetry.
 *  2. Poses are interpolated to the camera exposure time. A frame is taken only when the drone is slow enough to be sharp.
 *     Captures UXGA (1600x1200) JPEGs at up to 2 Hz + logs poses_mavlink.csv to microSD.
 *  3. Hosts Wi-Fi SoftAP ("IndoorScan-25" / "scan1234", http://192.168.4.1) for download / bench test.
 *     Wi-Fi is off while the drone is armed or recording: it shares 2.4 GHz with the ELRS receiver and adds heat.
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
#include "mavlink_min.h"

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
static const float    MAX_SPEED_MPS       = 0.30f; // wait for a slower moment above this (motion blur, see docs/ENGINEERING_ANALYSIS.md)
static const float    MAX_RATE_DPS        = 12.0f;
static const uint32_t FORCE_CAPTURE_MS    = 1500;  // take a frame anyway after this long, marked sharp = 0
static const float    MAX_CHIP_C          = 85.0f; // stop recording above this ESP32-S3 die temperature
static const uint16_t AUX2_TRIGGER_US     = 1700; // RC CH6 > 1700 us enables capture
static const char*    AP_SSID             = "IndoorScan-25";
static const char*    AP_PASS             = "scan1234";

WebServer server(80);

struct MavState {
  float    range_m    = -1.0f;
  uint32_t range_ms   = 0;
  uint16_t ch6_us     = 1000;
  bool     armed      = false;
  uint8_t  sysid      = 0;
  uint32_t last_rx_ms = 0;
  uint32_t att_ms = 0, pos_ms = 0;
};

struct Snapshot { mav::Pose pose; float range; bool online, valid; int32_t dt_ms; };

MavState     g_mav;
mav::Parser  g_parser;
mav::ClockSync g_clock;
mav::History<48> g_att;   // roll, pitch, yaw [rad], rates [rad/s]
mav::History<48> g_pos;   // x, y, z [m], vx, vy, vz [m/s], NED
SemaphoreHandle_t g_mutex;
bool     g_sd_ok       = false;
bool     g_cam_ok      = false;
bool     g_recording   = false;
bool     g_manual_rec  = false;
bool     g_wifi_on     = false;
String   g_scan_dir    = "";
uint32_t g_frame_idx   = 0;
uint32_t g_last_cap_ms = 0;
uint32_t g_write_err   = 0;

void handleFrame(const mav::Frame& f) {
  const uint32_t now = millis();
  const uint8_t* p = f.payload;
  if (f.compid != 1) return;                       // autopilot only
  xSemaphoreTake(g_mutex, portMAX_DELAY);
  g_mav.last_rx_ms = now;
  g_mav.sysid = f.sysid;
  if (f.id == 0) {
    g_mav.armed = p[6] & 0x80;                     // base_mode, MAV_MODE_FLAG_SAFETY_ARMED
  } else if (f.id == 30) {
    float v[6]; for (int i = 0; i < 6; i++) v[i] = mav::f32(p + 4 + 4 * i);
    g_att.push(g_clock.toLocal(mav::u32(p), now), v); g_mav.att_ms = now;
  } else if (f.id == 32) {
    float v[6]; for (int i = 0; i < 6; i++) v[i] = mav::f32(p + 4 + 4 * i);
    g_pos.push(g_clock.toLocal(mav::u32(p), now), v); g_mav.pos_ms = now;
  } else if (f.id == 65) {
    g_mav.ch6_us = mav::u16(p + 14);
  } else if (f.id == 132) {
    const uint16_t cm = mav::u16(p + 8);
    if (cm >= 2 && cm <= 800) { g_mav.range_m = cm * 0.01f; g_mav.range_ms = now; }
  }
  xSemaphoreGive(g_mutex);
}

// Core 0: drains the UART all the time and asks for any stream that is missing.
void mavTask(void*) {
  uint32_t lastReq = 0; uint8_t seq = 0;
  for (;;) {
    while (Serial1.available()) if (g_parser.feed((uint8_t)Serial1.read())) handleFrame(g_parser.frame);
    const uint32_t now = millis();
    if (g_mav.sysid && now - lastReq > 3000) {
      lastReq = now;
      const bool ok = now - g_mav.att_ms < 1000 && now - g_mav.pos_ms < 1000 && now - g_mav.range_ms < 1000;
      static const struct { uint32_t id; float hz; } want[] = {{30, 25}, {32, 25}, {132, 10}, {65, 5}};
      if (!ok) for (auto& w : want) { uint8_t b[64]; Serial1.write(b, mav::setMessageInterval(b, seq++, g_mav.sysid, w.id, w.hz)); }
    }
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

Snapshot poseAt(uint32_t ms) {
  Snapshot s = {}; float a[6] = {0}, q[6] = {0};
  xSemaphoreTake(g_mutex, portMAX_DELAY);
  const int32_t da = g_att.at(ms, a, 0, 3), dp = g_pos.at(ms, q, 6, 6);
  const uint32_t now = millis();
  s.online = now - g_mav.last_rx_ms < 2000 && g_mav.last_rx_ms;
  s.range = (now - g_mav.range_ms < 1000) ? g_mav.range_m : -1.0f;
  xSemaphoreGive(g_mutex);
  s.dt_ms = (da < 0 || dp < 0) ? -1 : (da > dp ? da : dp);
  s.valid = s.dt_ms >= 0 && s.dt_ms < 200;
  s.pose = {q[0], q[1], q[2], a[0], a[1], a[2], q[3], q[4], q[5], a[3], a[4], a[5]};
  return s;
}
float speedOf(const mav::Pose& p) { return sqrtf(p.vx * p.vx + p.vy * p.vy + p.vz * p.vz); }
float rateOf(const mav::Pose& p) { return sqrtf(p.wx * p.wx + p.wy * p.wy + p.wz * p.wz) * 57.29578f; }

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
        csv.println("frame,timestamp_ms,x_m,y_m,z_ned_m,range_m,roll_deg,pitch_deg,yaw_deg,fc_online,pose_dt_ms,speed_mps,rate_dps,sharp");
        csv.close();
      }
      Serial.printf("[SCAN] Started %s\n", dirName);
      return;
    }
  }
}

bool captureKeyframe() {
  if (!g_sd_ok || !g_cam_ok || g_scan_dir.length() == 0) return false;

  // Wait for a slow moment so the frame is sharp; after FORCE_CAPTURE_MS take one anyway.
  const Snapshot pre = poseAt(millis());
  const bool slow = !pre.valid || (speedOf(pre.pose) < MAX_SPEED_MPS && rateOf(pre.pose) < MAX_RATE_DPS);
  if (!slow && millis() - g_last_cap_ms < FORCE_CAPTURE_MS) return false;

  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) return false;
  const uint32_t shot_ms = (uint32_t)(fb->timestamp.tv_sec * 1000ULL + fb->timestamp.tv_usec / 1000ULL);   // same clock as millis()

  g_frame_idx++;
  char fname[32];
  snprintf(fname, sizeof(fname), "frame_%05lu.jpg", (unsigned long)g_frame_idx);
  File f = SD.open(g_scan_dir + "/" + fname, FILE_WRITE);
  size_t wrote = 0;
  if (f) { wrote = f.write(fb->buf, fb->len); f.close(); }
  const bool ok = f && wrote == fb->len;
  esp_camera_fb_return(fb);
  if (!ok) { g_write_err++; Serial.println("[ERR] microSD write failed (card full or loose)"); return true; }

  const Snapshot s = poseAt(shot_ms);              // the write took long enough for a later pose to arrive, so this interpolates
  File csv = SD.open(g_scan_dir + "/poses_mavlink.csv", FILE_APPEND);
  if (csv) {
    csv.printf("%s,%lu,%.3f,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%d,%ld,%.2f,%.1f,%d\n",
      fname, (unsigned long)shot_ms, s.pose.x, s.pose.y, s.pose.z, s.range,
      s.pose.roll * 57.29578f, s.pose.pitch * 57.29578f, s.pose.yaw * 57.29578f,
      (s.online && s.valid) ? 1 : 0, (long)s.dt_ms, speedOf(s.pose), rateOf(s.pose), slow ? 1 : 0);
    csv.close();
  }
  return true;
}

// ---- Minimal Wi-Fi Download Server ----
void handleRoot() {
  const Snapshot s = poseAt(millis());
  const bool fcOnline = s.online;
  String html = "<!doctype html><html><head><title>IndoorScan-25</title></head><body style='font-family:monospace'>";
  html += "<h2>IndoorScan-25 Rev 5 (ArduPilot MAVLink)</h2>";
  html += "<p>Recording: <b>" + String(g_recording ? "YES" : "NO") + "</b> | ";
  html += "FC MAVLink: " + String(fcOnline ? "ONLINE" : "OFFLINE") + " | ";
  html += "Pose stream: " + String(s.valid ? "OK" : "MISSING") + " | ";
  html += "LiDAR: " + String(s.range, 2) + " m | ";
  html += "NED: (" + String(s.pose.x, 2) + ", " + String(s.pose.y, 2) + ", " + String(s.pose.z, 2) + ")</p>";
  html += "<p>CRC good/bad: " + String(g_parser.good) + "/" + String(g_parser.bad) + " | chip " + String(temperatureRead(), 0) + " C | SD errors " + String(g_write_err) + "</p>";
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

void setWifi(bool on) {
  if (on == g_wifi_on) return;
  if (on) { WiFi.mode(WIFI_AP); WiFi.softAP(AP_SSID, AP_PASS); WiFi.setTxPower(WIFI_POWER_8_5dBm); server.begin(); }
  else    { server.stop(); WiFi.softAPdisconnect(true); WiFi.mode(WIFI_OFF); }
  g_wifi_on = on;
  Serial.printf("[WIFI] %s\n", on ? "on" : "off");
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
  Serial.println("\n=== IndoorScan-25 Rev 5 Companion Boot ===");

  g_mutex = xSemaphoreCreateMutex();
  Serial1.setRxBufferSize(8192);
  Serial1.begin(115200, SERIAL_8N1, PIN_UART_RX, PIN_UART_TX);
  g_sd_ok  = SD.begin(PIN_SD_CS);
  g_cam_ok = initCamera();
  Serial.println(g_sd_ok  ? "[OK] microSD mounted" : "[ERR] microSD mount failed");
  Serial.println(g_cam_ok ? "[OK] OV2640 camera ready (UXGA)" : "[ERR] Camera init failed");

  server.on("/", handleRoot);
  server.on("/toggle", handleToggle);
  server.on("/list", handleList);
  server.on("/dl", handleDownload);
  setWifi(true);
  xTaskCreatePinnedToCore(mavTask, "mav", 4096, nullptr, 3, nullptr, 0);
  Serial.printf("[OK] Wi-Fi AP '%s' @ http://%s\n", AP_SSID, WiFi.softAPIP().toString().c_str());
}

void loop() {
  static uint32_t lastBusy = 0;
  if (g_wifi_on) server.handleClient();

  const uint32_t now = millis();
  xSemaphoreTake(g_mutex, portMAX_DELAY);
  const bool fcOnline = g_mav.last_rx_ms && now - g_mav.last_rx_ms < 2000;
  const bool armed = fcOnline && g_mav.armed;
  const uint16_t ch6 = g_mav.ch6_us;
  xSemaphoreGive(g_mutex);

  const bool hot = temperatureRead() > MAX_CHIP_C;
  const bool wantRec = !hot && (g_manual_rec || (fcOnline && ch6 >= AUX2_TRIGGER_US));
  if (wantRec && !g_recording) {
    g_recording = true;
    startNewSession();
  } else if (!wantRec && g_recording) {
    g_recording = false;
    g_manual_rec = false;
    Serial.println(hot ? "[SCAN] Stopped: chip too hot" : "[SCAN] Stopped session");
  }

  // Wi-Fi off in flight; back 5 s after disarm. Manual bench capture keeps it on so the page still works.
  if (armed) lastBusy = now;
  setWifi(!armed && (lastBusy == 0 || now - lastBusy > 5000));

  if (g_recording && now - g_last_cap_ms >= CAPTURE_INTERVAL_MS && captureKeyframe()) g_last_cap_ms = now;
  delay(1);
}
