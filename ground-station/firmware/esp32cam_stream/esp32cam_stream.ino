// =============================================================================
//  Sentinel ESP32-CAM stream  --  UNTESTED ON HARDWARE (board not arrived yet)
// =============================================================================
//  Board:   AI Thinker ESP32-CAM (OV2640, 4 MB PSRAM)
//  Serves:  http://<ip>:81/stream   MJPEG, multipart/x-mixed-replace,
//                                   boundary 123456789000000000000987654321
//           http://<ip>/control?var=framesize&val=<n>   (port 80)
//           http://<ip>/control?var=quality&val=<q>
//           http://<ip>/status                          (JSON)
//  Same paths and stream format as the esp32-camera CameraWebServer example,
//  which is what Sentinel Command (Esp32CamSource) and the fake ESP32-CAM
//  (python -m sentinel_command.sim.fake_camera) speak.
//
//  Wi-Fi credentials: copy secrets.example.h to secrets.h and edit it.
//  Serial monitor: 115200 baud; the IP is printed on boot.
// =============================================================================

#include "esp_camera.h"
#include "esp_http_server.h"
#include <WiFi.h>
#include "secrets.h"            // WIFI_SSID, WIFI_PASSWORD (not committed)

// ---- network ------------------------------------------------------------------
// Static IP: set USE_STATIC_IP to 1 and fill in the addresses (Windows Mobile
// Hotspot normally uses 192.168.137.x with the laptop at 192.168.137.1).
#define USE_STATIC_IP 0
IPAddress STATIC_IP(192, 168, 137, 50);
IPAddress GATEWAY(192, 168, 137, 1);
IPAddress SUBNET(255, 255, 255, 0);
IPAddress DNS1(192, 168, 137, 1);

// ---- AI Thinker ESP32-CAM pin map --------------------------------------------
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
#define LED_GPIO_NUM       4   // flash LED, kept off

// ---- stream format (identical to CameraWebServer) ----------------------------
#define PART_BOUNDARY "123456789000000000000987654321"
static const char *STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char *STREAM_BOUNDARY = "\r\n--" PART_BOUNDARY "\r\n";
static const char *STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\nX-Timestamp: %d.%06d\r\n\r\n";

static httpd_handle_t control_httpd = NULL;   // port 80
static httpd_handle_t stream_httpd = NULL;    // port 81

// ---- camera ---------------------------------------------------------------------
static bool init_camera() {
  camera_config_t config = {};
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;
  config.frame_size = FRAMESIZE_VGA;          // 640x480, as the app expects
  config.jpeg_quality = 12;                   // 0..63, lower = better
  config.fb_count = 2;
  config.fb_location = CAMERA_FB_IN_PSRAM;
  config.grab_mode = CAMERA_GRAB_LATEST;      // always the newest frame, no backlog

  if (!psramFound()) {                        // should not happen on AI Thinker
    Serial.println("WARNING: no PSRAM, falling back to 1 frame buffer in DRAM");
    config.fb_location = CAMERA_FB_IN_DRAM;
    config.fb_count = 1;
    config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
  }
  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed: 0x%x\n", err);
    return false;
  }
  return true;
}

// ---- /stream (port 81) -----------------------------------------------------------
static esp_err_t stream_handler(httpd_req_t *req) {
  char part_buf[128];
  esp_err_t res = httpd_resp_set_type(req, STREAM_CONTENT_TYPE);
  if (res != ESP_OK) return res;
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "X-Framerate", "60");

  while (true) {
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
      Serial.println("Camera capture failed");
      res = ESP_FAIL;
      break;
    }
    struct timeval ts = fb->timestamp;
    res = httpd_resp_send_chunk(req, STREAM_BOUNDARY, strlen(STREAM_BOUNDARY));
    if (res == ESP_OK) {
      size_t hlen = snprintf(part_buf, sizeof(part_buf), STREAM_PART, fb->len,
                             (int)ts.tv_sec, (int)ts.tv_usec);
      res = httpd_resp_send_chunk(req, part_buf, hlen);
    }
    if (res == ESP_OK) {
      res = httpd_resp_send_chunk(req, (const char *)fb->buf, fb->len);
    }
    esp_camera_fb_return(fb);
    if (res != ESP_OK) break;                 // client went away
  }
  return res;
}

// ---- /control and /status (port 80) ------------------------------------------------
static esp_err_t control_handler(httpd_req_t *req) {
  char query[96], var[32], val[16];
  if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK ||
      httpd_query_key_value(query, "var", var, sizeof(var)) != ESP_OK ||
      httpd_query_key_value(query, "val", val, sizeof(val)) != ESP_OK) {
    httpd_resp_send_404(req);
    return ESP_FAIL;
  }
  int value = atoi(val);
  sensor_t *s = esp_camera_sensor_get();
  int res = -1;
  if (!strcmp(var, "framesize")) {
    if (s->pixformat == PIXFORMAT_JPEG) res = s->set_framesize(s, (framesize_t)value);
  } else if (!strcmp(var, "quality")) {
    res = s->set_quality(s, value);
  } else if (!strcmp(var, "vflip")) {
    res = s->set_vflip(s, value);
  } else if (!strcmp(var, "hmirror")) {
    res = s->set_hmirror(s, value);
  }
  Serial.printf("control %s=%d -> %d\n", var, value, res);
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  if (res < 0) return httpd_resp_send_500(req);
  return httpd_resp_send(req, "OK", 2);
}

static esp_err_t status_handler(httpd_req_t *req) {
  sensor_t *s = esp_camera_sensor_get();
  char json[96];
  snprintf(json, sizeof(json), "{\"framesize\":%u,\"quality\":%u,\"rssi\":%d}",
           s->status.framesize, s->status.quality, WiFi.RSSI());
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, json, strlen(json));
}

static void start_servers() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.server_port = 80;

  httpd_uri_t control_uri = {"/control", HTTP_GET, control_handler, NULL};
  httpd_uri_t status_uri = {"/status", HTTP_GET, status_handler, NULL};
  httpd_uri_t stream_uri = {"/stream", HTTP_GET, stream_handler, NULL};

  if (httpd_start(&control_httpd, &config) == ESP_OK) {
    httpd_register_uri_handler(control_httpd, &control_uri);
    httpd_register_uri_handler(control_httpd, &status_uri);
  }
  config.server_port = 81;                    // stream on its own server, like CameraWebServer
  config.ctrl_port += 1;
  if (httpd_start(&stream_httpd, &config) == ESP_OK) {
    httpd_register_uri_handler(stream_httpd, &stream_uri);
  }
}

// ---- setup / loop -----------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  Serial.println();
  Serial.println("Sentinel ESP32-CAM stream (untested on hardware)");
  pinMode(LED_GPIO_NUM, OUTPUT);
  digitalWrite(LED_GPIO_NUM, LOW);

  if (!init_camera()) {
    Serial.println("Restarting in 5 s...");
    delay(5000);
    ESP.restart();
  }

  WiFi.mode(WIFI_STA);
#if USE_STATIC_IP
  if (!WiFi.config(STATIC_IP, GATEWAY, SUBNET, DNS1)) {
    Serial.println("Static IP config failed, using DHCP");
  }
#endif
  WiFi.setSleep(false);                       // no modem sleep: steady frame timing
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.printf("Connecting to %s", WIFI_SSID);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println();

  start_servers();
  Serial.printf("Camera ready. IP: %s\n", WiFi.localIP().toString().c_str());
  Serial.printf("Stream:  http://%s:81/stream\n", WiFi.localIP().toString().c_str());
  Serial.printf("In Sentinel Command set the camera source to esp32cam:%s\n",
                WiFi.localIP().toString().c_str());
}

void loop() {
  // Reconnect Wi-Fi if the hotspot drops; the app reconnects the stream itself.
  static unsigned long last_check = 0;
  if (millis() - last_check > 5000) {
    last_check = millis();
    if (WiFi.status() != WL_CONNECTED) {
      Serial.println("Wi-Fi lost, reconnecting...");
      WiFi.reconnect();
    }
  }
  delay(100);
}
