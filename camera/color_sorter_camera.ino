/*
  ESP32-CAM color sorter — Wi-Fi version, no OpenCV
  Connects to the controller AP "Belt_ESP32" / "CHANGE_ME",
  TCP client to 192.168.4.1:5000.
  Controller sends 'C' -> camera votes on color -> replies 'R' / 'G' / 'B' / 'U'.
*/
#include <WiFi.h>
#include "esp_camera.h"
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

const char* AP_SSID = "Belt_ESP32";
const char* AP_PASS = "CHANGE_ME";
const char* SERVER_IP = "192.168.4.1";
const uint16_t SERVER_PORT = 5000;

#define CALIB_MODE 0   // 1 = print colors continuously, no Wi-Fi wait
#define SWAP_BYTES 1
#define MIN_AREA   150
#define ROI_X 40
#define ROI_Y 20
#define ROI_W 80
#define ROI_H 80
#define VOTE_FRAMES 3
#define VOTE_MIN    2

#define PWDN_GPIO_NUM  32
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM   0
#define SIOD_GPIO_NUM  26
#define SIOC_GPIO_NUM  27
#define Y9_GPIO_NUM    35
#define Y8_GPIO_NUM    34
#define Y7_GPIO_NUM    39
#define Y6_GPIO_NUM    36
#define Y5_GPIO_NUM    21
#define Y4_GPIO_NUM    19
#define Y3_GPIO_NUM    18
#define Y2_GPIO_NUM     5
#define VSYNC_GPIO_NUM 25
#define HREF_GPIO_NUM  23
#define PCLK_GPIO_NUM  22

enum ColorId { C_RED, C_GREEN, C_BLUE, C_UNKNOWN, C_NONE };
static const char *COLOR_NAMES[] = {"RED", "GREEN", "BLUE", "UNKNOWN", "NONE"};
static const char  COLOR_LETTERS[] = {'R', 'G', 'B', 'U'};
struct Result { ColorId color; int x, y; int area; };

WiFiClient client;

static void rgbToHsv(int r, int g, int b, int &h, int &s, int &v) {
  int mx = max(r, max(g, b));
  int mn = min(r, min(g, b));
  int d = mx - mn;
  v = mx;
  s = (mx == 0) ? 0 : (d * 255 / mx);
  if (d == 0) { h = 0; return; }
  int hue;
  if (mx == r)      hue = (60 * (g - b) / d + 360) % 360;
  else if (mx == g) hue = 60 * (b - r) / d + 120;
  else              hue = 60 * (r - g) / d + 240;
  h = hue / 2;
}

static Result detectColor(const camera_fb_t *fb, int *cH = nullptr,
                          int *cS = nullptr, int *cV = nullptr) {
  Result r = {C_NONE, 0, 0, 0};
  long count[3] = {0, 0, 0};
  long sumX[3] = {0, 0, 0}, sumY[3] = {0, 0, 0};
  long nonBlack = 0, nbX = 0, nbY = 0;
  for (int y = 0; y < ROI_H; y++) {
    for (int x = 0; x < ROI_W; x++) {
      int i = ((ROI_Y + y) * fb->width + (ROI_X + x)) * 2;
#if SWAP_BYTES
      uint16_t p = (fb->buf[i] << 8) | fb->buf[i + 1];
#else
      uint16_t p = (fb->buf[i + 1] << 8) | fb->buf[i];
#endif
      int R = ((p >> 11) & 0x1F) * 255 / 31;
      int G = ((p >> 5) & 0x3F) * 255 / 63;
      int B = (p & 0x1F) * 255 / 31;
      int h, s, v;
      rgbToHsv(R, G, B, h, s, v);
      if (cH && x == ROI_W / 2 && y == ROI_H / 2) { *cH = h; *cS = s; *cV = v; }
      int c = -1;
      if (s >= 120 && v >= 70 && (h <= 10 || h >= 170)) c = C_RED;
      else if (s >= 120 && v >= 70 && h >= 35 && h <= 85) c = C_GREEN;
      else if (s >= 120 && v >= 70 && h >= 90 && h <= 130) c = C_BLUE;
      if (c >= 0) { count[c]++; sumX[c] += x; sumY[c] += y; }
      if (v >= 80) { nonBlack++; nbX += x; nbY += y; }
    }
  }
  int best = -1, colorsSeen = 0;
  for (int i = 0; i < 3; i++) {
    if (count[i] >= MIN_AREA) colorsSeen |= (1 << i);
    if (count[i] >= MIN_AREA && (best < 0 || count[i] > count[best])) best = i;
  }
  if (best >= 0) {
    r.color = (ColorId)best;
    r.area = (int)count[best];
    r.x = (int)(sumX[best] / count[best]) + ROI_X;
    r.y = (int)(sumY[best] / count[best]) + ROI_Y;
    if (colorsSeen & (colorsSeen - 1)) r.color = C_UNKNOWN;
    return r;
  }
  return r;
}

static Result grabResult() {
  Result none = {C_NONE, 0, 0, 0};
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) return none;
  Result r = detectColor(fb);
  esp_camera_fb_return(fb);
  return r;
}

static Result voteResult() {
  int votes[4] = {0, 0, 0, 0};
  int sx[4] = {0, 0, 0, 0}, sy[4] = {0, 0, 0, 0}, sa[4] = {0, 0, 0, 0};
  int seen = 0, tx = 0, ty = 0, ta = 0;
  for (int i = 0; i < VOTE_FRAMES; i++) {
    Result r = grabResult();
    if (r.color != C_NONE) {
      votes[r.color]++;
      sx[r.color] += r.x; sy[r.color] += r.y; sa[r.color] += r.area;
      seen++; tx += r.x; ty += r.y; ta += r.area;
    }
    delay(40);
  }
  for (int c = 0; c < 4; c++) {
    if (votes[c] >= VOTE_MIN) {
      Result r = {(ColorId)c, sx[c] / votes[c], sy[c] / votes[c], sa[c] / votes[c]};
      return r;
    }
  }
  if (seen >= VOTE_MIN) {
    Result r = {C_UNKNOWN, tx / seen, ty / seen, ta / seen};
    return r;
  }
  Result none = {C_UNKNOWN, 0, 0, 0};  // no clear color: controller keeps polling
  return none;
}

static bool initCamera() {
  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0;
  c.ledc_timer   = LEDC_TIMER_0;
  c.pin_d0 = Y2_GPIO_NUM;  c.pin_d1 = Y3_GPIO_NUM;
  c.pin_d2 = Y4_GPIO_NUM;  c.pin_d3 = Y5_GPIO_NUM;
  c.pin_d4 = Y6_GPIO_NUM;  c.pin_d5 = Y7_GPIO_NUM;
  c.pin_d6 = Y8_GPIO_NUM;  c.pin_d7 = Y9_GPIO_NUM;
  c.pin_xclk  = XCLK_GPIO_NUM;   c.pin_pclk = PCLK_GPIO_NUM;
  c.pin_vsync = VSYNC_GPIO_NUM;  c.pin_href = HREF_GPIO_NUM;
  c.pin_sccb_sda = SIOD_GPIO_NUM;
  c.pin_sccb_scl = SIOC_GPIO_NUM;
  c.pin_pwdn  = PWDN_GPIO_NUM;
  c.pin_reset = RESET_GPIO_NUM;
  c.xclk_freq_hz = 20000000;
  c.pixel_format = PIXFORMAT_RGB565;
  c.frame_size   = FRAMESIZE_QQVGA;
  c.fb_count     = 2;
  c.fb_location  = CAMERA_FB_IN_PSRAM;
  c.grab_mode    = CAMERA_GRAB_LATEST;
  if (esp_camera_init(&c) != ESP_OK) return false;
  for (int i = 0; i < 5; i++) {
    camera_fb_t *fb = esp_camera_fb_get();
    if (fb) esp_camera_fb_return(fb);
    delay(30);
  }
  return true;
}

static void connectAll() {
  if (WiFi.status() != WL_CONNECTED) {
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    WiFi.begin(AP_SSID, AP_PASS);
    Serial.print("Connecting to Belt_ESP32");
    while (WiFi.status() != WL_CONNECTED) { delay(500); Serial.print("."); }
    Serial.print("\nWi-Fi OK, IP ");
    Serial.println(WiFi.localIP());
  }
  while (!client.connected()) {
    Serial.println("Connecting to controller 192.168.4.1:5000 ...");
    if (client.connect(SERVER_IP, SERVER_PORT)) {
      client.setNoDelay(true);
      Serial.println("Connected to controller. Waiting for 'C'.");
    } else {
      delay(1000);
    }
  }
}

void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);
  Serial.begin(115200);
  delay(300);
  Serial.println("\n=== Color sorter CAM (Wi-Fi) ===");
  if (!initCamera()) {
    Serial.println("Camera init FAILED, restarting...");
    delay(2000);
    ESP.restart();
  }
  Serial.println("Camera OK");
  pinMode(4, OUTPUT);        // flash LED
  digitalWrite(4, HIGH);     // flash ON
#if !CALIB_MODE
  connectAll();
#endif
}

void loop() {
#if CALIB_MODE
  camera_fb_t *fb = esp_camera_fb_get();
  if (fb) {
    int h, s, v;
    Result r = detectColor(fb, &h, &s, &v);
    esp_camera_fb_return(fb);
    Serial.printf("%-7s x=%3d y=%3d area=%5d | center HSV = %3d, %3d, %3d\n",
                  COLOR_NAMES[r.color], r.x, r.y, r.area, h, s, v);
  }
  delay(300);
#else
  if (!client.connected() || WiFi.status() != WL_CONNECTED) {
    client.stop();
    connectAll();
  }
  // keep draining frames so the camera never stalls while waiting
  camera_fb_t *drain = esp_camera_fb_get();
  if (drain) esp_camera_fb_return(drain);
  while (client.available() > 0) {
    char cmd = client.read();
    if (cmd == 'C' || cmd == 'c') {
      Result r = voteResult();
      char letter = COLOR_LETTERS[r.color];
      client.println(letter);
      Serial.printf("Sent %c (%s) x=%d y=%d area=%d\n",
                    letter, COLOR_NAMES[r.color], r.x, r.y, r.area);
    }
  }
  delay(10);
#endif
}
