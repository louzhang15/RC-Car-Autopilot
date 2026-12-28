// ESP32-CAM (AI Thinker): serves the latest 640x480 JPEG at http://<ip>/capture?k=<CAMERA_KEY>.
// The laptop polls it one frame at a time; this board never drives the car.
#include <WiFi.h>
#include <WebServer.h>
#include "esp_camera.h"

#if __has_include("secrets.h")
#include "secrets.h"
#else
#include "secrets.example.h"
#endif

WebServer server(80);

bool startCamera() {
  camera_config_t c = {};
  // AI Thinker ESP32-CAM pin map.
  c.pin_pwdn = 32; c.pin_reset = -1; c.pin_xclk = 0;
  c.pin_sccb_sda = 26; c.pin_sccb_scl = 27;
  c.pin_d7 = 35; c.pin_d6 = 34; c.pin_d5 = 39; c.pin_d4 = 36;
  c.pin_d3 = 21; c.pin_d2 = 19; c.pin_d1 = 18; c.pin_d0 = 5;
  c.pin_vsync = 25; c.pin_href = 23; c.pin_pclk = 22;
  c.xclk_freq_hz = 8000000;  // at 20 MHz the clock disturbs this board's own Wi-Fi (jomjol/AI-on-the-edge-device issue 3558)
  c.ledc_timer = LEDC_TIMER_0; c.ledc_channel = LEDC_CHANNEL_0;
  c.pixel_format = PIXFORMAT_JPEG;
  c.frame_size = FRAMESIZE_VGA;
  c.jpeg_quality = 12;
  c.fb_count = 2;
  c.fb_location = CAMERA_FB_IN_PSRAM;
  c.grab_mode = CAMERA_GRAB_LATEST;  // always hand out the newest frame, never a queued old one
  return esp_camera_init(&c) == ESP_OK;
}

// shortcut: key travels in plain HTTP on the LAN like the car's UDP key; fine on a home network only.
void capture() {
  if (server.arg("k") != CAMERA_KEY) {
    server.send(403, "text/plain", "bad key");
    return;
  }
  static int failed = 0;
  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) {
    server.send(503, "text/plain", "no frame");
    if (++failed >= 5) ESP.restart();  // a stuck camera does not recover by itself; the car stands still meanwhile
    return;
  }
  failed = 0;
  int64_t taken = fb->timestamp.tv_sec * 1000000LL + fb->timestamp.tv_usec;  // since boot, start of the picture
  server.sendHeader("X-Age-Ms", String(uint32_t((esp_timer_get_time() - taken) / 1000)));
  server.setContentLength(fb->len);
  server.send(200, "image/jpeg", "");
  server.client().write(fb->buf, fb->len);
  esp_camera_fb_return(fb);
}

void setup() {
  Serial.begin(115200);
  if (!startCamera()) {
    Serial.println("camera init failed, restarting");
    delay(2000);
    ESP.restart();
  }
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  while (WiFi.status() != WL_CONNECTED) delay(200);
  Serial.print("camera at http://");
  Serial.println(WiFi.localIP());
  server.on("/capture", capture);
  server.begin();
}

void loop() { server.handleClient(); }
