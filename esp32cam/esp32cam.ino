// Embody rover agent for the AI-Thinker ESP32-CAM (OV3660 / OV2640).
//
// Same desktop wire protocol as pi/agent.py and esp/ (TCP 8765): frames are
// <type:1><len:u32 BE><payload>. The desktop sends 'C' (control JSON), we send
// 'T' (telemetry JSON) and 'V' (one JPEG each). One client at a time.
//
// RVR UART (Serial2): ESP TX = GPIO14 -> RVR RX, ESP RX = GPIO13 <- RVR TX.
// Supported commands: {"keys":"wasd"} (raw motors). {"vel":..} and
// {"reset_pose":..} need the RVR locator and are not implemented here.
// Motors only move when the desktop sends keys; boot sends wake + battery only.

#include <WiFi.h>
#include "esp_camera.h"
#include "esp_system.h"
#include "secrets.h"  // WIFI_SSID / WIFI_PASSWORD (gitignored)

// ---- Configuration ---------------------------------------------------------
static const uint16_t TCP_PORT = 8765;
static const int RVR_TX_PIN = 14;
static const int RVR_RX_PIN = 13;
static const int SPEED = 255;               // full-speed duty, 1..255
static const int LEFT_FWD_PERCENT = 81;     // left-track trim (matches esp/)
static const int LEFT_REV_PERCENT = 85;
static const int PIVOT_FWD_PERCENT = 100;
static const uint32_t KEY_TIMEOUT_MS = 500;
static const uint32_t MOTOR_REFRESH_MS = 200;
static const uint32_t TELEMETRY_MS = 50;
static const uint32_t FRAME_GAP_MS = 0;
static const bool CAMERA_VFLIP = true;
static const bool CAMERA_HMIRROR = false;

// AI-Thinker pin map.
#define PWDN_GPIO_NUM 32
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM 0
#define SIOD_GPIO_NUM 26
#define SIOC_GPIO_NUM 27
#define Y9_GPIO_NUM 35
#define Y8_GPIO_NUM 34
#define Y7_GPIO_NUM 39
#define Y6_GPIO_NUM 36
#define Y5_GPIO_NUM 21
#define Y4_GPIO_NUM 19
#define Y3_GPIO_NUM 18
#define Y2_GPIO_NUM 5
#define VSYNC_GPIO_NUM 25
#define HREF_GPIO_NUM 23
#define PCLK_GPIO_NUM 22

// ---- State -----------------------------------------------------------------
static WiFiServer server(TCP_PORT);
static WiFiClient client;
static SemaphoreHandle_t txLock;  // guards `client` between the loop and the video task
static bool cameraOk = false;
static uint16_t sensorPid = 0;

static uint8_t keys = 0;  // W=1 A=2 S=4 D=8
static uint32_t keysAt = 0;
static int trackL = 0, trackR = 0;  // last commanded duty
static uint32_t lastMotorSend = 0;

static uint32_t rvrLastReply = 0;
static bool rvrEverReplied = false;
static int battery = -1;
static uint32_t uartErrors = 0;
static uint32_t wifiDrops = 0;
static uint8_t seqNo = 0;

// ---- Sphero RVR packets ----------------------------------------------------
static void rvrSend(uint8_t target, uint8_t did, uint8_t cid, uint8_t flagsExtra,
                    const uint8_t *payload, size_t n) {
  uint8_t body[5 + 8];
  body[0] = 0x08 | 0x10 | 0x02 | flagsExtra;  // activity | has target | wants reply
  body[1] = target;
  body[2] = did;
  body[3] = cid;
  body[4] = seqNo++;
  for (size_t i = 0; i < n; i++) body[5 + i] = payload[i];
  size_t len = 5 + n;
  uint8_t sum = 0;
  for (size_t i = 0; i < len; i++) sum += body[i];
  uint8_t out[2 + 2 * (5 + 8 + 1)];
  size_t o = 0;
  out[o++] = 0x8D;
  auto put = [&](uint8_t b) {
    if (b == 0x8D) { out[o++] = 0xAB; out[o++] = 0x05; }
    else if (b == 0xD8) { out[o++] = 0xAB; out[o++] = 0x50; }
    else if (b == 0xAB) { out[o++] = 0xAB; out[o++] = 0x23; }
    else out[o++] = b;
  };
  for (size_t i = 0; i < len; i++) put(body[i]);
  put((uint8_t)~sum);
  out[o++] = 0xD8;
  Serial2.write(out, o);
}

static void rvrWake() { rvrSend(1, 0x13, 0x0D, 0, nullptr, 0); }
static void rvrBattery() { rvrSend(1, 0x13, 0x10, 0, nullptr, 0); }
static void rvrControlTimeout(uint16_t ms) {
  uint8_t p[2] = {(uint8_t)(ms >> 8), (uint8_t)ms};
  rvrSend(2, 0x16, 0x22, 0, p, 2);
}
static void rvrRawMotors(int left, int right) {
  auto side = [](int d, uint8_t *p) {
    int m = abs(d) > 255 ? 255 : abs(d);
    p[0] = d == 0 ? 0 : (d > 0 ? 1 : 2);
    p[1] = d == 0 ? 0 : m;
  };
  uint8_t p[4];
  side(left, p);
  side(right, p + 2);
  rvrSend(2, 0x16, 0x01, 0x04, p, 4);  // reply only on error
}

// Parse bytes coming back from the RVR; a valid response proves the link.
static void rvrPoll() {
  static uint8_t buf[64];
  static size_t n = 0;
  static bool inPkt = false, esc = false;
  while (Serial2.available()) {
    uint8_t b = Serial2.read();
    if (b == 0x8D) { inPkt = true; n = 0; esc = false; continue; }
    if (!inPkt) continue;
    if (b == 0xD8) {
      inPkt = false;
      if (n >= 7) {
        uint8_t sum = 0;
        for (size_t i = 0; i + 1 < n; i++) sum += buf[i];
        if ((uint8_t)~sum != buf[n - 1]) { uartErrors++; continue; }
        uint8_t flags = buf[0];
        size_t at = 1;
        if (flags & 0x10) at++;
        if (flags & 0x20) at++;
        if (at + 4 > n) { uartErrors++; continue; }
        uint8_t did = buf[at], cid = buf[at + 1], err = buf[at + 3];
        if (flags & 0x01) {  // response
          rvrLastReply = millis();
          rvrEverReplied = true;
          if (did == 0x13 && cid == 0x10 && err == 0 && at + 4 < n - 1) battery = buf[at + 4];
        }
      } else uartErrors++;
      continue;
    }
    if (b == 0xAB) { esc = true; continue; }
    if (esc) {
      esc = false;
      b = b == 0x05 ? 0x8D : b == 0x50 ? 0xD8 : b == 0x23 ? 0xAB : b;
    }
    if (n < sizeof(buf)) buf[n++] = b; else inPkt = false;
  }
}

static bool rvrLinked() { return rvrEverReplied && millis() - rvrLastReply < 5000; }

// ---- Driving ---------------------------------------------------------------
static void tracksFor(uint8_t k, int &l, int &r) {
  int fwd = ((k & 1) ? 1 : 0) - ((k & 4) ? 1 : 0);
  int turn = ((k & 8) ? 1 : 0) - ((k & 2) ? 1 : 0);
  if (fwd == 0) {
    int inner = SPEED * PIVOT_FWD_PERCENT / 100;
    if (turn < 0) { l = -SPEED; r = inner; }
    else if (turn > 0) { l = inner; r = -SPEED; }
    else { l = 0; r = 0; }
    return;
  }
  l = r = fwd * SPEED;
  if ((fwd > 0 && turn < 0) || (fwd < 0 && turn > 0)) l = l * 45 / 100;
  else if (turn != 0) r = r * 45 / 100;
}

static void driveUpdate(bool force) {
  uint32_t now = millis();
  uint8_t k = (client && client.connected() && now - keysAt < KEY_TIMEOUT_MS) ? keys : 0;
  int l, r;
  tracksFor(k, l, r);
  l = l * (l >= 0 ? LEFT_FWD_PERCENT : LEFT_REV_PERCENT) / 100;
  bool changed = l != trackL || r != trackR;
  if (changed || force || (k && now - lastMotorSend >= MOTOR_REFRESH_MS)) {
    trackL = l; trackR = r;
    lastMotorSend = now;
    rvrRawMotors(l, r);
  }
}

// ---- Wire protocol ---------------------------------------------------------
static const char *resetName() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON: return "PowerOn";
    case ESP_RST_SW: return "Software";
    case ESP_RST_PANIC: return "Panic";
    case ESP_RST_INT_WDT: case ESP_RST_TASK_WDT: case ESP_RST_WDT: return "Watchdog";
    case ESP_RST_BROWNOUT: return "BrownOut";
    default: return "Other";
  }
}

static void sendTelemetry() {
  char json[400];
  char batt[32];
  if (battery >= 0) snprintf(batt, sizeof batt, "{\"percentage\":%d}", battery);
  else snprintf(batt, sizeof batt, "null");
  const char *err = !cameraOk ? "camera init failed" : (!rvrLinked() ? "no reply from RVR on UART" : nullptr);
  int n = snprintf(json, sizeof json,
      "{\"rvr_connected\":%s,\"tracks\":[%d,%d],\"speed_limit\":%d,\"pivot_forward_percent\":%d,"
      "\"battery\":%s,\"pose\":null,\"velocity\":null,\"vel\":null,"
      "\"sensors\":{\"uptime_ms\":%lu,\"reset\":\"%s\",\"wifi_drops\":%lu,\"uart_errors\":%lu},\"error\":%s%s%s}",
      rvrLinked() ? "true" : "false", trackL, trackR, SPEED, PIVOT_FWD_PERCENT, batt,
      (unsigned long)millis(), resetName(), (unsigned long)wifiDrops, (unsigned long)uartErrors,
      err ? "\"" : "", err ? err : "null", err ? "\"" : "");
  uint8_t hdr[5] = {'T', (uint8_t)(n >> 24), (uint8_t)(n >> 16), (uint8_t)(n >> 8), (uint8_t)n};
  xSemaphoreTake(txLock, portMAX_DELAY);
  if (client && client.connected()) {
    client.write(hdr, 5);
    client.write((const uint8_t *)json, n);
  }
  xSemaphoreGive(txLock);
}

// Video runs on its own task so a slow frame never delays key handling.
static void videoTask(void *) {
  for (;;) {
    if (!cameraOk || !client || !client.connected()) { vTaskDelay(pdMS_TO_TICKS(20)); continue; }
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) { vTaskDelay(pdMS_TO_TICKS(5)); continue; }
    size_t n = fb->len;
    uint8_t hdr[5] = {'V', (uint8_t)(n >> 24), (uint8_t)(n >> 16), (uint8_t)(n >> 8), (uint8_t)n};
    xSemaphoreTake(txLock, portMAX_DELAY);
    if (client && client.connected()) {
      client.write(hdr, 5);
      client.write(fb->buf, n);
    }
    xSemaphoreGive(txLock);
    esp_camera_fb_return(fb);
    vTaskDelay(1);
  }
}

static void handleControl(const char *p, size_t n) {
  String s;
  s.reserve(n);
  for (size_t i = 0; i < n; i++) s += p[i];
  int at = s.indexOf("\"keys\"");
  if (at >= 0) {
    int q1 = s.indexOf('"', s.indexOf(':', at) + 1);
    int q2 = q1 >= 0 ? s.indexOf('"', q1 + 1) : -1;
    if (q1 >= 0 && q2 > q1) {
      uint8_t m = 0;
      for (int i = q1 + 1; i < q2; i++) {
        switch (tolower(s[i])) {
          case 'w': m |= 1; break;
          case 'a': m |= 2; break;
          case 's': m |= 4; break;
          case 'd': m |= 8; break;
        }
      }
      keys = m;
      keysAt = millis();
    }
  }
}

static void readClient() {
  static uint8_t hdr[5];
  static size_t have = 0;
  static uint8_t payload[256];
  static size_t plen = 0, pgot = 0;
  static bool inPayload = false;
  while (client.available()) {
    if (!inPayload) {
      hdr[have++] = client.read();
      if (have == 5) {
        have = 0;
        plen = ((uint32_t)hdr[1] << 24) | ((uint32_t)hdr[2] << 16) | ((uint32_t)hdr[3] << 8) | hdr[4];
        if (plen > sizeof payload) { xSemaphoreTake(txLock, portMAX_DELAY); client.stop(); xSemaphoreGive(txLock); return; }
        pgot = 0;
        inPayload = true;
        if (plen == 0) inPayload = false;
      }
    } else {
      int got = client.read(payload + pgot, plen - pgot);
      if (got > 0) pgot += got;
      if (pgot == plen) {
        inPayload = false;
        if (hdr[0] == 'C' || true) handleControl((const char *)payload, plen);
      }
    }
  }
}

// ---- Setup / loop ----------------------------------------------------------
static bool initCamera() {
  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0;
  c.ledc_timer = LEDC_TIMER_0;
  c.pin_d0 = Y2_GPIO_NUM; c.pin_d1 = Y3_GPIO_NUM; c.pin_d2 = Y4_GPIO_NUM; c.pin_d3 = Y5_GPIO_NUM;
  c.pin_d4 = Y6_GPIO_NUM; c.pin_d5 = Y7_GPIO_NUM; c.pin_d6 = Y8_GPIO_NUM; c.pin_d7 = Y9_GPIO_NUM;
  c.pin_xclk = XCLK_GPIO_NUM; c.pin_pclk = PCLK_GPIO_NUM; c.pin_vsync = VSYNC_GPIO_NUM;
  c.pin_href = HREF_GPIO_NUM; c.pin_sccb_sda = SIOD_GPIO_NUM; c.pin_sccb_scl = SIOC_GPIO_NUM;
  c.pin_pwdn = PWDN_GPIO_NUM; c.pin_reset = RESET_GPIO_NUM;
  c.xclk_freq_hz = 20000000;
  c.pixel_format = PIXFORMAT_JPEG;
  c.frame_size = FRAMESIZE_VGA;
  c.jpeg_quality = 12;
  c.grab_mode = CAMERA_GRAB_LATEST;
  if (psramFound()) { c.fb_count = 2; c.fb_location = CAMERA_FB_IN_PSRAM; }
  else { c.fb_count = 1; c.fb_location = CAMERA_FB_IN_DRAM; c.frame_size = FRAMESIZE_QVGA; }
  if (esp_camera_init(&c) != ESP_OK) return false;
  sensor_t *s = esp_camera_sensor_get();
  sensorPid = s->id.PID;
  s->set_vflip(s, CAMERA_VFLIP);
  s->set_hmirror(s, CAMERA_HMIRROR);
  return true;
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.printf("\nEmbody ESP32-CAM, reset: %s\n", resetName());

  txLock = xSemaphoreCreateMutex();
  Serial2.begin(115200, SERIAL_8N1, RVR_RX_PIN, RVR_TX_PIN);

  cameraOk = initCamera();
  Serial.printf("Camera %s (sensor PID 0x%x, psram=%d)\n", cameraOk ? "OK" : "FAILED", sensorPid, (int)psramFound());

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setTxPower(WIFI_POWER_19_5dBm);
  WiFi.setAutoReconnect(true);
  WiFi.onEvent([](arduino_event_id_t, arduino_event_info_t) { wifiDrops++; }, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Connecting to Wi-Fi");
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 30000) { delay(250); Serial.print('.'); }
  if (WiFi.status() == WL_CONNECTED) Serial.printf("\nListening on %s:%u\n", WiFi.localIP().toString().c_str(), TCP_PORT);
  else Serial.println("\nWi-Fi not connected yet; will keep retrying");
  server.begin();
  server.setNoDelay(true);

  xTaskCreatePinnedToCore(videoTask, "video", 6144, nullptr, 2, nullptr, 0);
  rvrWake();
  rvrControlTimeout(750);
  rvrBattery();
}

void loop() {
  static uint32_t lastTele = 0, lastBatt = 0, lastLog = 0;
  uint32_t now = millis();

  rvrPoll();
  if (now - lastBatt > 2000) { lastBatt = now; if (!rvrLinked()) rvrWake(); rvrBattery(); }

  if (!client || !client.connected()) {
    xSemaphoreTake(txLock, portMAX_DELAY);
    if (client) { client.stop(); keys = 0; }
    WiFiClient c = server.available();
    if (c) {
      c.setNoDelay(true);
      client = c;
      keys = 0;
      Serial.println("Client connected");
    }
    xSemaphoreGive(txLock);
  }

  if (client && client.connected()) {
    readClient();
    if (now - lastTele >= TELEMETRY_MS) { lastTele = now; sendTelemetry(); }
  }
  driveUpdate(false);

  if (now - lastLog > 10000) {
    lastLog = now;
    Serial.printf("up %lus wifi=%d rvr=%d client=%d heap=%u\n", now / 1000, WiFi.status() == WL_CONNECTED,
                  (int)rvrLinked(), (int)(client && client.connected()), ESP.getFreeHeap());
  }
  yield();
}
