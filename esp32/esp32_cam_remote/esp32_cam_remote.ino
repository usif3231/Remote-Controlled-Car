/*
 * CSEN 605 Controlled Remote Car - ESP32-CAM Live FPV + Wi-Fi Remote Controller
 * Board: AI Thinker ESP32-CAM (RHYX-M21-45 OV2640)
 *
 * Wiring (ESP32-CAM -> DE10-Lite FPGA, matches blueprint new.pdf):
 *   IO12 -> GPIO_14 (JP1 Pin 17 / PIN_W12)  : Command bit 0 (LSB)
 *   IO13 -> GPIO_15 (JP1 Pin 18 / PIN_AB13) : Command bit 1
 *   IO14 -> GPIO_16 (JP1 Pin 19 / PIN_AB12) : Command bit 2 (MSB)
 *   GND  -> Common GND rail (joined with FPGA Pin 12 & L298N GND)
 *   5V   -> DE10-Lite JP1 Pin 11 (5V from USB power bank) -- RECOMMENDED for live video!
 *           (Avoids motor-induced brownouts on L298N 5V)
 *
 * Architecture:
 *   - Runs a standalone Wi-Fi Access Point: SSID "DSD_Remote_Car", Pass "12345678"
 *   - HTTP Server 1 (Port 80): Touch/Keyboard D-pad + /cmd, /police, /flash (0 ms lag)
 *   - HTTP Server 2 (Port 81): Dedicated MJPEG /stream (QVGA live video, never blocks driving!)
 *
 * 3-Bit Command Table (matches FPGA command_decoder.vhd):
 *   000 (0) : STOP (safe boot default, IO12 = LOW)
 *   001 (1) : FORWARD
 *   010 (2) : BACKWARD
 *   011 (3) : LEFT
 *   100 (4) : RIGHT
 *   101 (5) : TOGGLE POLICE MODE (150 ms pulse, then returns to 000)
 *
 * How to Flash & Use:
 *   1. In Arduino IDE, select Board: "AI Thinker ESP32-CAM" (PSRAM Enabled).
 *   2. Flash over the included micro-USB board (ESP32-CAM-MB).
 *   3. Unplug from ESP32-CAM-MB, connect IO12/13/14 + 5V + GND to the car.
 *   4. On DE10-Lite: flip SW[9] UP (System ON) and SW[7] UP (ESP32 Remote Mode).
 *   5. Connect phone/laptop to Wi-Fi "DSD_Remote_Car" (pass: 12345678).
 *   6. Open http://192.168.4.1 in your browser.
 */

#include <Arduino.h>
#include <WiFi.h>
#include "esp_camera.h"
#include "esp_http_server.h"
#include "soc/gpio_struct.h"

// ---------------- FPGA Control Pins (matches blueprint new.pdf) ----------------
static const int PIN_CMD0      = 12; // -> FPGA GPIO_14 (JP1 Pin 17)
static const int PIN_CMD1      = 13; // -> FPGA GPIO_15 (JP1 Pin 18)
static const int PIN_CMD2      = 14; // -> FPGA GPIO_16 (JP1 Pin 19)
static const int PIN_FLASH_LED = 4;  // Onboard ESP32-CAM white LED (headlight)

// ---------------- AI Thinker ESP32-CAM OV2640 Camera Pins ----------------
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

// ---------------- Wi-Fi Access Point ----------------
static const char* AP_SSID = "DSD_Remote_Car";
static const char* AP_PASS = "12345678";

static httpd_handle_t cmd_httpd    = NULL;
static httpd_handle_t stream_httpd = NULL;
static bool           camera_ok    = false;
static bool           flash_on     = false;

// Atomic 3-bit output write to IO12/13/14 (zero multi-pin skew!)
static void sendCode(uint8_t code) {
    uint8_t c = code & 0x07;
    uint32_t setMask = 0;
    uint32_t clrMask = 0;
    if (c & 0x01) setMask |= (1UL << PIN_CMD0); else clrMask |= (1UL << PIN_CMD0);
    if (c & 0x02) setMask |= (1UL << PIN_CMD1); else clrMask |= (1UL << PIN_CMD1);
    if (c & 0x04) setMask |= (1UL << PIN_CMD2); else clrMask |= (1UL << PIN_CMD2);
    GPIO.out_w1tc = clrMask;
    GPIO.out_w1ts = setMask;
}

// ---------------- Mobile & Laptop FPV Controller Web UI ----------------
static const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1, maximum-scale=1, user-scalable=no">
  <title>CSEN 605 FPV Remote Car</title>
  <style>
    * { box-sizing: border-box; }
    html, body {
      height: 100%;
      margin: 0;
      padding: 0;
      overflow: hidden;
      font-family: Arial, sans-serif;
      background: #0f172a;
      color: #f8fafc;
      text-align: center;
      touch-action: manipulation;
    }
    body {
      display: flex;
      flex-direction: column;
      align-items: center;
      justify-content: space-between;
      padding: 8px 10px 10px;
    }
    h2 { margin: 0; font-size: 17px; }
    .cam-wrap {
      width: 100%;
      max-width: 380px;
      flex: 1 1 auto;
      min-height: 140px;
      max-height: 42vh;
      margin: 6px 0;
      background: #020617;
      border: 2px solid #334155;
      border-radius: 12px;
      overflow: hidden;
      display: flex;
      align-items: center;
      justify-content: center;
    }
    #stream { width: 100%; height: 100%; object-fit: cover; display: block; }
    #status { color: #38bdf8; font-weight: bold; margin: 2px 0 6px; font-size: 15px; }
    .grid {
      display: grid;
      grid-template-columns: repeat(3, 92px);
      gap: 8px;
      justify-content: center;
      margin: 0 auto 8px;
    }
    button {
      height: 58px;
      font-size: 17px;
      font-weight: bold;
      border: none;
      border-radius: 14px;
      background: #2563eb;
      color: #fff;
      user-select: none;
      -webkit-user-select: none;
      touch-action: none;
      cursor: pointer;
    }
    button:active { background: #1d4ed8; transform: scale(0.96); }
    .stop { background: #dc2626; }
    .stop:active { background: #991b1b; }
    .row {
      display: flex;
      gap: 8px;
      justify-content: center;
      width: 292px;
    }
    .police {
      flex: 2;
      height: 48px;
      font-size: 14px;
      background: linear-gradient(90deg, #dc2626, #2563eb);
    }
    .flash {
      flex: 1;
      height: 48px;
      font-size: 14px;
      background: #eab308;
      color: #0f172a;
    }
    .empty { visibility: hidden; }
    .hint { color: #94a3b8; font-size: 11px; margin-top: 4px; }
  </style>
</head>
<body>
  <h2>CSEN 605 FPGA FPV Car</h2>
  <div class="cam-wrap">
    <img id="stream" alt="Live Camera Feed">
  </div>
  <div id="status">Command: STOP (000)</div>

  <div class="grid">
    <div class="empty"></div>
    <button onpointerdown="cmd(1,'FORWARD (001)')" onpointerup="stopCar()" onpointerleave="stopCar()" onpointercancel="stopCar()">FWD</button>
    <div class="empty"></div>
    <button onpointerdown="cmd(3,'LEFT (011)')" onpointerup="stopCar()" onpointerleave="stopCar()" onpointercancel="stopCar()">LEFT</button>
    <button class="stop" onclick="stopCar()">STOP</button>
    <button onpointerdown="cmd(4,'RIGHT (100)')" onpointerup="stopCar()" onpointerleave="stopCar()" onpointercancel="stopCar()">RIGHT</button>
    <div class="empty"></div>
    <button onpointerdown="cmd(2,'BACK (010)')" onpointerup="stopCar()" onpointerleave="stopCar()" onpointercancel="stopCar()">BACK</button>
    <div class="empty"></div>
  </div>

  <div class="row">
    <button class="police" onclick="togglePolice()">POLICE MODE</button>
    <button class="flash" onclick="toggleFlash()">LIGHT</button>
  </div>
  <div class="hint">Keys: W/A/S/D or Arrows | P = Police | L = Light | Space = Stop</div>

  <script>
    // Connect live MJPEG stream on dedicated Port 81 so video never blocks driving commands
    document.getElementById('stream').src = 'http://' + window.location.hostname + ':81/stream';

    let lastCode = -1;
    function cmd(code, label) {
      if (code === lastCode) return;
      lastCode = code;
      document.getElementById('status').innerText = 'Command: ' + label;
      fetch('/cmd?c=' + code).catch(() => {});
    }
    function stopCar() {
      cmd(0, 'STOP (000)');
    }
    function togglePolice() {
      lastCode = -1;
      document.getElementById('status').innerText = 'Police Mode Toggled';
      fetch('/police').catch(() => {});
    }
    function toggleFlash() {
      fetch('/flash').catch(() => {});
    }

    // Laptop keyboard driving support
    const keyMap = {
      'ArrowUp': [1, 'FORWARD (001)'], 'w': [1, 'FORWARD (001)'], 'W': [1, 'FORWARD (001)'],
      'ArrowDown': [2, 'BACK (010)'],  's': [2, 'BACK (010)'],    'S': [2, 'BACK (010)'],
      'ArrowLeft': [3, 'LEFT (011)'],  'a': [3, 'LEFT (011)'],    'A': [3, 'LEFT (011)'],
      'ArrowRight': [4, 'RIGHT (100)'], 'd': [4, 'RIGHT (100)'],   'D': [4, 'RIGHT (100)']
    };
    window.addEventListener('keydown', (e) => {
      if (e.repeat) return;
      if (keyMap[e.key]) { e.preventDefault(); cmd(keyMap[e.key][0], keyMap[e.key][1]); }
      else if (e.key === ' ') { e.preventDefault(); stopCar(); }
      else if (e.key === 'p' || e.key === 'P') { togglePolice(); }
      else if (e.key === 'l' || e.key === 'L') { toggleFlash(); }
    });
    window.addEventListener('keyup', (e) => {
      if (keyMap[e.key]) stopCar();
    });
    window.addEventListener('blur', stopCar);
  </script>
</body>
</html>
)rawliteral";

// ---------------- Port 80 Handlers (Control UI & Commands) ----------------
static esp_err_t index_handler(httpd_req_t* req) {
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, INDEX_HTML, strlen(INDEX_HTML));
}

static esp_err_t cmd_handler(httpd_req_t* req) {
    char query[32];
    char val[8];
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK &&
        httpd_query_key_value(query, "c", val, sizeof(val)) == ESP_OK) {
        int c = atoi(val);
        if (c >= 0 && c <= 4) {
            sendCode((uint8_t)c);
        } else {
            sendCode(0);
        }
    }
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    return httpd_resp_send(req, "OK", 2);
}

static esp_err_t police_handler(httpd_req_t* req) {
    // 150 ms pulse of "101" passes FPGA's 1 ms glitch filter and toggles Police Mode cleanly
    sendCode(5);
    vTaskDelay(pdMS_TO_TICKS(150));
    sendCode(0);
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    return httpd_resp_send(req, "POLICE_TOGGLED", 14);
}

static esp_err_t flash_handler(httpd_req_t* req) {
    flash_on = !flash_on;
    digitalWrite(PIN_FLASH_LED, flash_on ? HIGH : LOW);
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    return httpd_resp_send(req, flash_on ? "ON" : "OFF", flash_on ? 2 : 3);
}

// ---------------- Port 81 Handler (Dedicated MJPEG Live Video Stream) ----------------
#define PART_BOUNDARY "123456789000000000000987654321"
static const char* STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char* STREAM_BOUNDARY     = "\r\n--" PART_BOUNDARY "\r\n";
static const char* STREAM_PART         = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

static esp_err_t stream_handler(httpd_req_t* req) {
    if (!camera_ok) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    esp_err_t res = httpd_resp_set_type(req, STREAM_CONTENT_TYPE);
    if (res != ESP_OK) return res;
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

    char part_buf[64];
    while (true) {
        camera_fb_t* fb = esp_camera_fb_get();
        if (!fb) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        size_t hlen = snprintf(part_buf, sizeof(part_buf), STREAM_PART, fb->len);
        res = httpd_resp_send_chunk(req, STREAM_BOUNDARY, strlen(STREAM_BOUNDARY));
        if (res == ESP_OK) res = httpd_resp_send_chunk(req, part_buf, hlen);
        if (res == ESP_OK) res = httpd_resp_send_chunk(req, (const char*)fb->buf, fb->len);

        esp_camera_fb_return(fb);
        if (res != ESP_OK) break;

        // Yield briefly so Wi-Fi & Port 80 command server stay ultra-responsive
        vTaskDelay(pdMS_TO_TICKS(15));
    }
    return res;
}

static bool initCamera() {
    camera_config_t config;
    config.ledc_channel = LEDC_CHANNEL_0;
    config.ledc_timer   = LEDC_TIMER_0;
    config.pin_d0       = Y2_GPIO_NUM;
    config.pin_d1       = Y3_GPIO_NUM;
    config.pin_d2       = Y4_GPIO_NUM;
    config.pin_d3       = Y5_GPIO_NUM;
    config.pin_d4       = Y6_GPIO_NUM;
    config.pin_d5       = Y7_GPIO_NUM;
    config.pin_d6       = Y8_GPIO_NUM;
    config.pin_d7       = Y9_GPIO_NUM;
    config.pin_xclk     = XCLK_GPIO_NUM;
    config.pin_pclk     = PCLK_GPIO_NUM;
    config.pin_vsync    = VSYNC_GPIO_NUM;
    config.pin_href     = HREF_GPIO_NUM;
    config.pin_sccb_sda = SIOD_GPIO_NUM;
    config.pin_sccb_scl = SIOC_GPIO_NUM;
    config.pin_pwdn     = PWDN_GPIO_NUM;
    config.pin_reset    = RESET_GPIO_NUM;
    config.xclk_freq_hz = 20000000;
    config.pixel_format = PIXFORMAT_JPEG;
    config.grab_mode    = CAMERA_GRAB_LATEST;

    if (psramFound()) {
        config.frame_size   = FRAMESIZE_QVGA; // 320x240: crisp & fast (~20 FPS over Wi-Fi)
        config.jpeg_quality = 12;
        config.fb_count     = 2;
        config.fb_location  = CAMERA_FB_IN_PSRAM;
    } else {
        config.frame_size   = FRAMESIZE_QQVGA; // 160x120 fallback without PSRAM
        config.jpeg_quality = 15;
        config.fb_count     = 1;
        config.fb_location  = CAMERA_FB_IN_DRAM;
    }

    return (esp_camera_init(&config) == ESP_OK);
}

static void startServers() {
    // Server 1: Port 80 for Web UI + Instant Drive Commands
    httpd_config_t cmd_cfg = HTTPD_DEFAULT_CONFIG();
    cmd_cfg.server_port    = 80;
    cmd_cfg.ctrl_port      = 32768;

    httpd_uri_t uri_index  = { .uri = "/",       .method = HTTP_GET, .handler = index_handler,  .user_ctx = NULL };
    httpd_uri_t uri_cmd    = { .uri = "/cmd",    .method = HTTP_GET, .handler = cmd_handler,    .user_ctx = NULL };
    httpd_uri_t uri_police = { .uri = "/police", .method = HTTP_GET, .handler = police_handler, .user_ctx = NULL };
    httpd_uri_t uri_flash  = { .uri = "/flash",  .method = HTTP_GET, .handler = flash_handler,  .user_ctx = NULL };

    if (httpd_start(&cmd_httpd, &cmd_cfg) == ESP_OK) {
        httpd_register_uri_handler(cmd_httpd, &uri_index);
        httpd_register_uri_handler(cmd_httpd, &uri_cmd);
        httpd_register_uri_handler(cmd_httpd, &uri_police);
        httpd_register_uri_handler(cmd_httpd, &uri_flash);
    }

    // Server 2: Port 81 for Dedicated Live MJPEG Video Stream
    httpd_config_t stream_cfg = HTTPD_DEFAULT_CONFIG();
    stream_cfg.server_port    = 81;
    stream_cfg.ctrl_port      = 32769;

    httpd_uri_t uri_stream = { .uri = "/stream", .method = HTTP_GET, .handler = stream_handler, .user_ctx = NULL };

    if (httpd_start(&stream_httpd, &stream_cfg) == ESP_OK) {
        httpd_register_uri_handler(stream_httpd, &uri_stream);
    }
}

void setup() {
    pinMode(PIN_CMD0, OUTPUT);
    pinMode(PIN_CMD1, OUTPUT);
    pinMode(PIN_CMD2, OUTPUT);
    pinMode(PIN_FLASH_LED, OUTPUT);
    digitalWrite(PIN_FLASH_LED, LOW);
    sendCode(0); // Safe STOP default

    camera_ok = initCamera();

    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS);
    WiFi.setSleep(false); // Low-latency Wi-Fi for responsive steering & smooth video

    startServers();
}

void loop() {
    // Both HTTP servers run asynchronously on FreeRTOS tasks
    vTaskDelay(pdMS_TO_TICKS(1000));
}
