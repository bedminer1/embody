// Minimal AI-Thinker ESP32-CAM test: capture JPEGs, send over serial.
// Protocol: "\n#IMG <len>\n" + <len> JPEG bytes + "\n#END\n", sent on each 'c' received (and once at boot).
#include "esp_camera.h"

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

static bool ok = false;

void snap() {
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) { Serial.println("#ERR capture failed"); return; }
  Serial.printf("\n#IMG %u\n", (unsigned)fb->len);
  Serial.write(fb->buf, fb->len);
  Serial.print("\n#END\n");
  esp_camera_fb_return(fb);
}

void setup() {
  Serial.begin(115200);
  delay(500);
  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0; c.ledc_timer = LEDC_TIMER_0;
  c.pin_d0 = Y2_GPIO_NUM; c.pin_d1 = Y3_GPIO_NUM; c.pin_d2 = Y4_GPIO_NUM; c.pin_d3 = Y5_GPIO_NUM;
  c.pin_d4 = Y6_GPIO_NUM; c.pin_d5 = Y7_GPIO_NUM; c.pin_d6 = Y8_GPIO_NUM; c.pin_d7 = Y9_GPIO_NUM;
  c.pin_xclk = XCLK_GPIO_NUM; c.pin_pclk = PCLK_GPIO_NUM; c.pin_vsync = VSYNC_GPIO_NUM;
  c.pin_href = HREF_GPIO_NUM; c.pin_sccb_sda = SIOD_GPIO_NUM; c.pin_sccb_scl = SIOC_GPIO_NUM;
  c.pin_pwdn = PWDN_GPIO_NUM; c.pin_reset = RESET_GPIO_NUM;
  c.xclk_freq_hz = 20000000; c.pixel_format = PIXFORMAT_JPEG;
  c.frame_size = psramFound() ? FRAMESIZE_SVGA : FRAMESIZE_VGA;
  c.jpeg_quality = 12; c.fb_count = 1; c.fb_location = CAMERA_FB_IN_PSRAM; c.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
  if (!psramFound()) c.fb_location = CAMERA_FB_IN_DRAM;
  esp_err_t err = esp_camera_init(&c);
  if (err != ESP_OK) { Serial.printf("#ERR camera init 0x%x\n", err); return; }
  sensor_t *s = esp_camera_sensor_get();
  Serial.printf("#OK sensor PID 0x%x psram=%d\n", s->id.PID, (int)psramFound());
  ok = true;
  delay(1500);
  for (int i = 0; i < 3; i++) { esp_camera_fb_return(esp_camera_fb_get()); } // let exposure settle
  snap();
}

void loop() {
  if (ok && Serial.available() && Serial.read() == 'c') snap();
}
