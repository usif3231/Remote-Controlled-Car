/*
 * CSEN 605 Controlled Remote Car - True-Color Dual-Core MJPEG FPV Controller
 * Board: AI Thinker ESP32-CAM (RHYX-M21-45 / GC2145)
 *
 * Wiring (ESP32-CAM -> DE10-Lite FPGA, matches blueprint new.pdf):
 *   IO12 -> GPIO_14 (JP1 Pin 17 / PIN_W12)  : Command bit 0 (LSB)
 *   IO13 -> GPIO_15 (JP1 Pin 18 / PIN_AB13) : Command bit 1
 *   IO14 -> GPIO_16 (JP1 Pin 19 / PIN_AB12) : Command bit 2 (MSB)
 *   GND  -> Common GND rail (joined with FPGA Pin 12 & L298N GND)
 *   5V   -> DE10-Lite JP1 Pin 11 (5V from USB power bank) -- DO NOT use L298N 5V!
 *
 * Single Website URL: http://192.168.4.1 (Wi-Fi: "DSD_Remote_Car2" / "12345678")
 *   - Port 80 (Core 0): Responsive FPV Cockpit UI + /cmd, /police, /flash, /qual
 *   - Port 81 (Core 1): True-color MJPEG /stream (QVGA 320x240)
 */

#include <Arduino.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <lwip/sockets.h>
#include "esp_camera.h"
#include "img_converters.h"
#include "esp_http_server.h"
#include "esp_heap_caps.h"
#include "soc/gpio_struct.h"

// ---------------- FPGA Control Pins ----------------
static const int PIN_CMD0      = 12; // -> FPGA GPIO_14 (JP1 Pin 17)
static const int PIN_CMD1      = 13; // -> FPGA GPIO_15 (JP1 Pin 18)
static const int PIN_CMD2      = 14; // -> FPGA GPIO_16 (JP1 Pin 19)
static const int PIN_FLASH_LED = 4;  // Onboard ESP32-CAM white LED

// ---------------- AI Thinker ESP32-CAM Camera Pins ----------------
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
static const char* AP_SSID = "DSD_Remote_Car2";
static const char* AP_PASS = "12345678";

static httpd_handle_t cmd_httpd    = NULL;
static httpd_handle_t stream_httpd = NULL;
static volatile bool  camera_ok    = false;
static bool           flash_on     = false;
static volatile int   jpg_quality  = 24; // Software JPEG quality (24 = ~3 KB/frame, 42 = ~6 KB/frame)

// ---------------- Lock-Free 3-Slot Internal DRAM JPEG Pipeline ----------------
static const size_t          MAX_JPG_BYTES  = 24576; // 24 KB per slot
static uint8_t*              slotBuf[3]     = { NULL, NULL, NULL };
static size_t                slotLen[3]     = { 0, 0, 0 };
static int                   writeIdx       = 0;
static int                   readyIdx       = 1;
static int                   readIdx        = 2;
static bool                  hasNewFrame    = false;
static volatile TaskHandle_t streamTask     = NULL;
static volatile uint32_t     camFrames      = 0;
static volatile uint32_t     ctrlBoostUntil = 0;
static portMUX_TYPE          bufMux         = portMUX_INITIALIZER_UNLOCKED;

// Atomic 3-bit output write to IO12/13/14 (zero multi-pin skew)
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

// ---------------- Tactical FPV Cockpit Web UI ----------------
static const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1, viewport-fit=cover">
  <title>CSEN 605 FPV Remote Car</title>
  <style>
    :root {
      --bg: #080c14;
      --surface: #111827;
      --surface-2: #1e293b;
      --border: #2b384e;
      --text: #f8fafc;
      --text-muted: #94a3b8;
      --accent: #38bdf8;
      --primary: #2563eb;
      --danger: #dc2626;
      --danger-hover: #ef4444;
      --warning: #f59e0b;
      --success: #22c55e;
      --police-red: #ef4444;
      --police-blue: #3b82f6;
      --hud-bg: rgba(8, 12, 20, 0.72);
      --radius-lg: 16px;
      --radius-md: 14px;
      --space-sm: 10px;
      --space-md: 14px;
      --font-sans: system-ui, -apple-system, "Segoe UI", Roboto, sans-serif;
      --font-mono: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace;
    }

    * { box-sizing: border-box; }

    html, body {
      height: 100%;
      margin: 0;
      padding: 0;
      background: var(--bg);
      color: var(--text);
      font-family: var(--font-sans);
      font-size: 16px;
      line-height: 1.4;
      overflow: hidden;
      -webkit-tap-highlight-color: transparent;
    }

    .app {
      height: 100dvh;
      width: 100%;
      max-width: 1120px;
      margin: 0 auto;
      padding:
        max(10px, env(safe-area-inset-top))
        max(10px, env(safe-area-inset-right))
        max(12px, env(safe-area-inset-bottom))
        max(10px, env(safe-area-inset-left));
      display: flex;
      flex-direction: column;
      gap: var(--space-sm);
    }

    .viewport {
      position: relative;
      flex: 1 1 auto;
      min-height: 220px;
      width: 100%;
      background: #020617;
      border: 1.5px solid var(--border);
      border-radius: var(--radius-lg);
      overflow: hidden;
      display: flex;
      align-items: center;
      justify-content: center;
      box-shadow: 0 12px 32px rgba(0, 0, 0, 0.45);
      transition: border-color 180ms ease, box-shadow 180ms ease;
    }

    .viewport.police-on {
      animation: policeBorder 500ms steps(2, start) infinite;
    }

    @keyframes policeBorder {
      0%   { border-color: var(--police-red);  box-shadow: 0 0 22px rgba(239, 68, 68, 0.45); }
      50%  { border-color: var(--police-blue); box-shadow: 0 0 22px rgba(59, 130, 246, 0.45); }
      100% { border-color: var(--police-red);  box-shadow: 0 0 22px rgba(239, 68, 68, 0.45); }
    }

    #stream {
      width: 100%;
      height: 100%;
      object-fit: contain;
      display: block;
    }

    .cam-fallback {
      position: absolute;
      inset: 0;
      display: none;
      flex-direction: column;
      align-items: center;
      justify-content: center;
      gap: 10px;
      color: var(--text-muted);
      background: radial-gradient(circle at center, #111827 0%, #020617 100%);
      padding: 16px;
      text-align: center;
    }

    .cam-fallback.visible { display: flex; }

    .retry-btn {
      min-height: 44px;
      padding: 0 18px;
      border-radius: 999px;
      border: 1px solid var(--border);
      background: var(--surface-2);
      color: var(--text);
      font-size: 14px;
      font-weight: 600;
      cursor: pointer;
    }

    .hud-top {
      position: absolute;
      top: 10px;
      left: 10px;
      right: 10px;
      display: flex;
      align-items: center;
      justify-content: space-between;
      gap: 8px;
      pointer-events: none;
    }

    .hud-group {
      display: flex;
      align-items: center;
      gap: 8px;
      pointer-events: auto;
    }

    .pill {
      display: inline-flex;
      align-items: center;
      gap: 7px;
      min-height: 34px;
      padding: 4px 12px;
      border-radius: 999px;
      background: var(--hud-bg);
      backdrop-filter: blur(8px);
      -webkit-backdrop-filter: blur(8px);
      border: 1px solid rgba(255, 255, 255, 0.12);
      font-size: 13px;
      font-weight: 700;
      letter-spacing: 0.04em;
      color: var(--text);
      white-space: nowrap;
    }

    .pill-btn {
      cursor: pointer;
      font-family: var(--font-mono);
      color: var(--accent);
      transition: background 120ms ease, transform 90ms ease;
    }

    .pill-btn:active { transform: scale(0.95); }

    .dot {
      width: 9px;
      height: 9px;
      border-radius: 50%;
      background: var(--success);
      box-shadow: 0 0 8px var(--success);
      animation: livePulse 1.8s ease-in-out infinite;
    }

    .dot.offline {
      background: var(--danger);
      box-shadow: none;
      animation: none;
    }

    @keyframes livePulse {
      0%, 100% { opacity: 1; }
      50%      { opacity: 0.45; }
    }

    .cmd-pill {
      font-family: var(--font-mono);
      color: var(--accent);
    }

    .icon-btn {
      width: 40px;
      height: 40px;
      border-radius: 12px;
      border: 1px solid rgba(255, 255, 255, 0.14);
      background: var(--hud-bg);
      backdrop-filter: blur(8px);
      -webkit-backdrop-filter: blur(8px);
      color: var(--text);
      display: inline-flex;
      align-items: center;
      justify-content: center;
      cursor: pointer;
    }

    .icon-btn:active { transform: scale(0.94); }

    .deck {
      flex: 0 0 auto;
      background: var(--surface);
      border: 1px solid var(--border);
      border-radius: var(--radius-lg);
      padding: 12px;
      display: flex;
      flex-direction: column;
      align-items: center;
      gap: 10px;
    }

    .dpad {
      display: grid;
      grid-template-columns: repeat(3, minmax(76px, 102px));
      grid-template-rows: repeat(3, 56px);
      gap: 10px;
      justify-content: center;
      width: 100%;
    }

    .ctrl-btn {
      min-width: 56px;
      min-height: 56px;
      border-radius: var(--radius-md);
      border: 1px solid var(--border);
      background: var(--surface-2);
      color: var(--text);
      font-family: var(--font-sans);
      font-size: 14px;
      font-weight: 700;
      display: inline-flex;
      flex-direction: column;
      align-items: center;
      justify-content: center;
      gap: 2px;
      cursor: pointer;
      user-select: none;
      -webkit-user-select: none;
      touch-action: none;
      transition: background 100ms ease, border-color 100ms ease, transform 80ms ease;
    }

    .ctrl-btn svg {
      width: 22px;
      height: 22px;
      stroke: currentColor;
      fill: none;
      stroke-width: 2.4;
      stroke-linecap: round;
      stroke-linejoin: round;
      pointer-events: none;
    }

    .ctrl-btn .lbl {
      font-size: 11px;
      font-weight: 700;
      color: var(--text-muted);
      pointer-events: none;
    }

    .ctrl-btn:hover { background: #26354d; }

    .ctrl-btn:active,
    .ctrl-btn.is-pressed {
      background: var(--primary);
      border-color: var(--accent);
      transform: scale(0.95);
    }

    .ctrl-btn:active .lbl,
    .ctrl-btn.is-pressed .lbl { color: var(--text); }

    .btn-stop {
      background: var(--danger);
      border-color: #f87171;
      color: var(--text);
    }

    .btn-stop .lbl { color: #fee2e2; }
    .btn-stop:hover { background: var(--danger-hover); }
    .btn-stop:active,
    .btn-stop.is-pressed { background: #991b1b; border-color: #fca5a5; }

    .empty { visibility: hidden; pointer-events: none; }

    .actions {
      display: grid;
      grid-template-columns: 2fr 1fr;
      gap: 10px;
      width: 100%;
      max-width: 326px;
    }

    .action-btn {
      min-height: 48px;
      padding: 0 14px;
      border-radius: var(--radius-md);
      border: 1px solid var(--border);
      background: var(--surface-2);
      color: var(--text);
      font-family: var(--font-sans);
      font-size: 14px;
      font-weight: 700;
      display: inline-flex;
      align-items: center;
      justify-content: center;
      gap: 8px;
      cursor: pointer;
      user-select: none;
      -webkit-user-select: none;
      touch-action: manipulation;
    }

    .action-btn svg {
      width: 18px;
      height: 18px;
      stroke: currentColor;
      fill: none;
      stroke-width: 2.2;
      stroke-linecap: round;
      stroke-linejoin: round;
      flex-shrink: 0;
    }

    .action-btn:active { transform: scale(0.96); }

    .btn-police {
      background: linear-gradient(90deg, rgba(220, 38, 38, 0.25), rgba(37, 99, 235, 0.25));
      border-color: #475569;
    }

    .btn-police.is-active {
      background: linear-gradient(90deg, var(--danger), var(--primary));
      border-color: var(--text);
    }

    .btn-light.is-active {
      background: var(--warning);
      border-color: #fde68a;
      color: #080c14;
    }

    .hint {
      display: none;
      font-size: 12px;
      color: var(--text-muted);
      text-align: center;
    }

    @media (min-width: 720px), (orientation: landscape) and (max-height: 540px) {
      .app { flex-direction: row; align-items: stretch; gap: var(--space-md); }
      .viewport { flex: 1 1 65%; height: 100%; }
      .deck { flex: 0 0 320px; justify-content: center; padding: 16px; }
      .dpad { grid-template-columns: repeat(3, 86px); grid-template-rows: repeat(3, 64px); }
    }

    @media (min-width: 900px) { .hint { display: block; } }
  </style>
</head>
<body>
  <main class="app">
    <section class="viewport" id="viewport" aria-label="Live vehicle camera feed">
      <img id="stream" alt="Live camera feed from remote vehicle">

      <div class="cam-fallback" id="camFallback">
        <div>Camera stream disconnected</div>
        <button type="button" class="retry-btn" onclick="connectStream()">Reconnect Video</button>
      </div>

      <div class="hud-top">
        <div class="hud-group">
          <span class="pill" id="liveBadge">
            <span class="dot" id="liveDot" aria-hidden="true"></span>
            <span id="liveText">LIVE</span>
          </span>
          <span class="pill cmd-pill" id="status" role="status" aria-live="polite">STOP</span>
        </div>
        <div class="hud-group">
          <button type="button" class="pill pill-btn" id="btnQual" onclick="toggleQual()" title="Toggle image quality">320p FAST</button>
          <button type="button" class="icon-btn" id="btnFs" onclick="toggleFullscreen()" aria-label="Toggle fullscreen camera">
            <svg width="20" height="20" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true">
              <polyline points="15 3 21 3 21 9"/><polyline points="9 21 3 21 3 15"/>
              <line x1="21" y1="3" x2="14" y2="10"/><line x1="3" y1="21" x2="10" y2="14"/>
            </svg>
          </button>
        </div>
      </div>
    </section>

    <section class="deck" aria-label="Vehicle drive controls">
      <div class="dpad">
        <div class="empty"></div>
        <button type="button" class="ctrl-btn" id="btn1" aria-label="Move forward"
          onpointerdown="drive(1,'FORWARD')" onpointerup="stopCar()" onpointerleave="stopCar()" onpointercancel="stopCar()">
          <svg viewBox="0 0 24 24" aria-hidden="true"><polyline points="18 15 12 9 6 15"/></svg>
          <span class="lbl">FWD</span>
        </button>
        <div class="empty"></div>

        <button type="button" class="ctrl-btn" id="btn3" aria-label="Turn left"
          onpointerdown="drive(3,'LEFT')" onpointerup="stopCar()" onpointerleave="stopCar()" onpointercancel="stopCar()">
          <svg viewBox="0 0 24 24" aria-hidden="true"><polyline points="15 18 9 12 15 6"/></svg>
          <span class="lbl">LEFT</span>
        </button>

        <button type="button" class="ctrl-btn btn-stop" id="btn0" aria-label="Stop vehicle" onclick="stopCar()">
          <svg viewBox="0 0 24 24" aria-hidden="true"><rect x="6" y="6" width="12" height="12" rx="2"/></svg>
          <span class="lbl">STOP</span>
        </button>

        <button type="button" class="ctrl-btn" id="btn4" aria-label="Turn right"
          onpointerdown="drive(4,'RIGHT')" onpointerup="stopCar()" onpointerleave="stopCar()" onpointercancel="stopCar()">
          <svg viewBox="0 0 24 24" aria-hidden="true"><polyline points="9 18 15 12 9 6"/></svg>
          <span class="lbl">RIGHT</span>
        </button>

        <div class="empty"></div>
        <button type="button" class="ctrl-btn" id="btn2" aria-label="Move backward"
          onpointerdown="drive(2,'BACKWARD')" onpointerup="stopCar()" onpointerleave="stopCar()" onpointercancel="stopCar()">
          <svg viewBox="0 0 24 24" aria-hidden="true"><polyline points="6 9 12 15 18 9"/></svg>
          <span class="lbl">BACK</span>
        </button>
        <div class="empty"></div>
      </div>

      <div class="actions">
        <button type="button" class="action-btn btn-police" id="btnPolice" aria-pressed="false" onclick="togglePolice()">
          <svg viewBox="0 0 24 24" aria-hidden="true">
            <path d="M12 2v3"/><path d="M4.93 4.93l2.12 2.12"/><path d="M19.07 4.93l-2.12 2.12"/>
            <path d="M7 18a5 5 0 0 1 10 0v2H7v-2z"/><line x1="4" y1="20" x2="20" y2="20"/>
          </svg>
          <span>POLICE</span>
        </button>
        <button type="button" class="action-btn btn-light" id="btnLight" aria-pressed="false" onclick="toggleFlash()">
          <svg viewBox="0 0 24 24" aria-hidden="true">
            <circle cx="12" cy="12" r="4"/>
            <line x1="12" y1="2" x2="12" y2="4"/><line x1="12" y1="20" x2="12" y2="22"/>
            <line x1="4.93" y1="4.93" x2="6.34" y2="6.34"/><line x1="17.66" y1="17.66" x2="19.07" y2="19.07"/>
            <line x1="2" y1="12" x2="4" y2="12"/><line x1="20" y1="12" x2="22" y2="12"/>
          </svg>
          <span>LIGHT</span>
        </button>
      </div>

      <div class="hint">Keys: W/A/S/D or Arrows &middot; Space = Stop &middot; P = Police &middot; L = Light</div>
    </section>
  </main>

  <script>
    const streamImg   = document.getElementById('stream');
    const camFallback = document.getElementById('camFallback');
    const liveDot     = document.getElementById('liveDot');
    const liveText    = document.getElementById('liveText');
    const statusEl    = document.getElementById('status');
    const viewportEl  = document.getElementById('viewport');
    const btnQual     = document.getElementById('btnQual');
    const btnPolice   = document.getElementById('btnPolice');
    const btnLight    = document.getElementById('btnLight');

    let hqMode   = false;
    let lastCode = 0;
    let policeOn = false;
    let lightOn  = false;

    function connectStream() {
      camFallback.classList.remove('visible');
      liveDot.classList.remove('offline');
      liveText.textContent = 'LIVE';
      streamImg.src = 'http://' + window.location.hostname + ':81/stream?t=' + Date.now();
    }

    streamImg.addEventListener('error', () => {
      camFallback.classList.add('visible');
      liveDot.classList.add('offline');
      liveText.textContent = 'OFFLINE';
    });

    streamImg.addEventListener('load', () => {
      camFallback.classList.remove('visible');
      liveDot.classList.remove('offline');
      liveText.textContent = 'LIVE';
    });

    function sendCtrl(path) {
      fetch(path, { cache: 'no-store' }).catch(() => {});
    }

    function toggleQual() {
      hqMode = !hqMode;
      btnQual.textContent = hqMode ? '320p HQ' : '320p FAST';
      sendCtrl('/qual?h=' + (hqMode ? 1 : 0));
    }

    function setPressed(code) {
      for (let i = 0; i <= 4; i++) {
        const b = document.getElementById('btn' + i);
        if (b) b.classList.toggle('is-pressed', i === code && code !== 0);
      }
    }

    function drive(code, label) {
      if (code === lastCode) return;
      lastCode = code;
      statusEl.textContent = label;
      setPressed(code);
      sendCtrl('/cmd?c=' + code);
    }

    function stopCar() {
      lastCode = 0;
      statusEl.textContent = 'STOP';
      setPressed(0);
      sendCtrl('/cmd?c=0');
    }

    function togglePolice() {
      policeOn = !policeOn;
      btnPolice.classList.toggle('is-active', policeOn);
      btnPolice.setAttribute('aria-pressed', String(policeOn));
      viewportEl.classList.toggle('police-on', policeOn);
      lastCode = -1;
      statusEl.textContent = policeOn ? 'POLICE ON' : 'STOP';
      sendCtrl('/police');
    }

    function toggleFlash() {
      lightOn = !lightOn;
      btnLight.classList.toggle('is-active', lightOn);
      btnLight.setAttribute('aria-pressed', String(lightOn));
      sendCtrl('/flash');
    }

    function toggleFullscreen() {
      if (!document.fullscreenElement) {
        viewportEl.requestFullscreen && viewportEl.requestFullscreen().catch(() => {});
      } else {
        document.exitFullscreen && document.exitFullscreen().catch(() => {});
      }
    }

    const keyMap = {
      'ArrowUp': [1, 'FORWARD'], 'w': [1, 'FORWARD'], 'W': [1, 'FORWARD'],
      'ArrowDown': [2, 'BACKWARD'], 's': [2, 'BACKWARD'], 'S': [2, 'BACKWARD'],
      'ArrowLeft': [3, 'LEFT'], 'a': [3, 'LEFT'], 'A': [3, 'LEFT'],
      'ArrowRight': [4, 'RIGHT'], 'd': [4, 'RIGHT'], 'D': [4, 'RIGHT']
    };

    window.addEventListener('keydown', (e) => {
      if (e.repeat) return;
      if (keyMap[e.key]) { e.preventDefault(); drive(keyMap[e.key][0], keyMap[e.key][1]); }
      else if (e.key === ' ') { e.preventDefault(); stopCar(); }
      else if (e.key === 'p' || e.key === 'P') { togglePolice(); }
      else if (e.key === 'l' || e.key === 'L') { toggleFlash(); }
    });
    window.addEventListener('keyup', (e) => { if (keyMap[e.key]) stopCar(); });
    window.addEventListener('blur', stopCar);

    connectStream();
  </script>
</body>
</html>
)rawliteral";

static bool initCameraOnCore1() {
    camera_config_t config = {};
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
    config.xclk_freq_hz = 10000000; // 10 MHz eliminates EV-VSYNC-OVF DMA interrupts

    // Fixed 320x240 RGB565 DMA geometry (never resize dynamically to prevent cam_hal FB-SIZE lockups)
    config.pixel_format = PIXFORMAT_RGB565;
    config.frame_size   = FRAMESIZE_QVGA;
    config.jpeg_quality = 14;
    config.fb_count     = 2;
    config.grab_mode    = CAMERA_GRAB_LATEST;
    config.fb_location  = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;

    esp_err_t err = esp_camera_init(&config);
    if (err != ESP_OK) {
        Serial.printf("Camera init failed: 0x%x\n", err);
        return false;
    }

    sensor_t* s = esp_camera_sensor_get();
    if (s) {
        if (s->set_whitebal)      s->set_whitebal(s, 1);
        if (s->set_awb_gain)      s->set_awb_gain(s, 1);
        if (s->set_gain_ctrl)     s->set_gain_ctrl(s, 1);
        if (s->set_gainceiling)   s->set_gainceiling(s, GAINCEILING_8X);
        if (s->set_exposure_ctrl) s->set_exposure_ctrl(s, 1);
        if (s->set_aec2)          s->set_aec2(s, 0);
        Serial.printf("Camera OK on Core %d (PID: 0x%x, PSRAM: %s, Free SRAM: %u B)\n",
                      xPortGetCoreID(), s->id.PID, psramFound() ? "YES" : "NO",
                      (unsigned)ESP.getFreeHeap());
    }
    return true;
}

// ---------------- Core 1 Producer: Continuous Capture & True-Color JPEG Encode ----------------
static void cameraCaptureTask(void* arg) {
    camera_ok = initCameraOnCore1();

    while (true) {
        if (!camera_ok || !slotBuf[0] || streamTask == NULL) {
            vTaskDelay(pdMS_TO_TICKS(30));
            continue;
        }

        camera_fb_t* fb = esp_camera_fb_get();
        if (!fb) {
            vTaskDelay(1);
            continue;
        }

        uint8_t* jpg_buf = NULL;
        size_t   jpg_len = 0;

        if (frame2jpg(fb, jpg_quality, &jpg_buf, &jpg_len) &&
            jpg_buf && jpg_len > 0 && jpg_len <= MAX_JPG_BYTES) {
            memcpy(slotBuf[writeIdx], jpg_buf, jpg_len);
            slotLen[writeIdx] = jpg_len;

            free(jpg_buf);
            esp_camera_fb_return(fb);

            TaskHandle_t consumer = NULL;
            portENTER_CRITICAL(&bufMux);
            int tmp     = writeIdx;
            writeIdx    = readyIdx;
            readyIdx    = tmp;
            hasNewFrame = true;
            camFrames++;
            consumer    = (TaskHandle_t)streamTask;
            portEXIT_CRITICAL(&bufMux);

            if (consumer) xTaskNotifyGive(consumer);
        } else {
            if (jpg_buf) free(jpg_buf);
            esp_camera_fb_return(fb);
        }
    }
}

// ---------------- Port 80 Handlers (UI + High-Priority Controls) ----------------
static esp_err_t index_handler(httpd_req_t* req) {
    Serial.println("Client connected to /");
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, INDEX_HTML, strlen(INDEX_HTML));
}

static esp_err_t cmd_handler(httpd_req_t* req) {
    ctrlBoostUntil = millis() + 60;
    char query[32];
    char val[8];
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK &&
        httpd_query_key_value(query, "c", val, sizeof(val)) == ESP_OK) {
        int c = atoi(val);
        sendCode((c >= 0 && c <= 4) ? (uint8_t)c : 0);
    }
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    return httpd_resp_send(req, "OK", 2);
}

static esp_err_t police_handler(httpd_req_t* req) {
    ctrlBoostUntil = millis() + 180;
    sendCode(5);
    vTaskDelay(pdMS_TO_TICKS(150));
    sendCode(0);
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    return httpd_resp_send(req, "POLICE_TOGGLED", 14);
}

static esp_err_t flash_handler(httpd_req_t* req) {
    ctrlBoostUntil = millis() + 60;
    flash_on = !flash_on;
    digitalWrite(PIN_FLASH_LED, flash_on ? HIGH : LOW);
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    return httpd_resp_send(req, flash_on ? "ON" : "OFF", flash_on ? 2 : 3);
}

static esp_err_t qual_handler(httpd_req_t* req) {
    ctrlBoostUntil = millis() + 60;
    char query[32], val[8];
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK &&
        httpd_query_key_value(query, "h", val, sizeof(val)) == ESP_OK) {
        jpg_quality = (atoi(val) != 0) ? 42 : 24;
    }
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    return httpd_resp_send(req, "OK", 2);
}

// ---------------- Port 81 Handler (True-Color MJPEG Stream) ----------------
#define PART_BOUNDARY "123456789000000000000987654321"
static const char* STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char* STREAM_BOUNDARY     = "\r\n--" PART_BOUNDARY "\r\n";
static const char* STREAM_PART         = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

static esp_err_t stream_handler(httpd_req_t* req) {
    if (!camera_ok || !slotBuf[0]) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    int fd = httpd_req_to_sockfd(req);
    if (fd >= 0) {
        int one = 1;
        int sndbuf = 16384;
        setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
        setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &sndbuf, sizeof(sndbuf));
    }

    esp_err_t res = httpd_resp_set_type(req, STREAM_CONTENT_TYPE);
    if (res != ESP_OK) return res;
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");

    ulTaskNotifyTake(pdTRUE, 0);
    portENTER_CRITICAL(&bufMux);
    hasNewFrame = false;
    camFrames   = 0;
    streamTask  = xTaskGetCurrentTaskHandle();
    portEXIT_CRITICAL(&bufMux);

    char     part_buf[64];
    uint32_t txFrames  = 0;
    uint32_t sendMsSum = 0;
    size_t   bytesSum  = 0;
    uint32_t lastLog   = millis();

    while (true) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(150));

        if ((int32_t)(ctrlBoostUntil - millis()) > 0) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        uint8_t* framePtr = NULL;
        size_t   frameLen = 0;

        portENTER_CRITICAL(&bufMux);
        if (hasNewFrame) {
            int tmp     = readIdx;
            readIdx     = readyIdx;
            readyIdx    = tmp;
            hasNewFrame = false;
            framePtr    = slotBuf[readIdx];
            frameLen    = slotLen[readIdx];
        }
        portEXIT_CRITICAL(&bufMux);

        if (!framePtr || frameLen == 0) continue;

        uint32_t t0 = millis();
        size_t hlen = snprintf(part_buf, sizeof(part_buf), STREAM_PART, (unsigned)frameLen);
        res = httpd_resp_send_chunk(req, STREAM_BOUNDARY, strlen(STREAM_BOUNDARY));
        if (res == ESP_OK) res = httpd_resp_send_chunk(req, part_buf, hlen);
        if (res == ESP_OK) res = httpd_resp_send_chunk(req, (const char*)framePtr, frameLen);
        uint32_t dt = millis() - t0;

        if (res != ESP_OK) break;

        txFrames++;
        sendMsSum += dt;
        bytesSum  += frameLen;
        vTaskDelay(pdMS_TO_TICKS(2));

        uint32_t now = millis();
        if (now - lastLog >= 1000) {
            portENTER_CRITICAL(&bufMux);
            uint32_t cFps = camFrames;
            camFrames = 0;
            portEXIT_CRITICAL(&bufMux);

            uint32_t avgSend = txFrames ? (sendMsSum / txFrames) : 0;
            uint32_t avgKB   = txFrames ? (bytesSum / txFrames / 1024) : 0;
            Serial.printf("CAM: %u fps | TX: %u fps | avg_send: %u ms | jpg: ~%u KB (Q=%d)\n",
                          (unsigned)cFps, (unsigned)txFrames, (unsigned)avgSend,
                          (unsigned)avgKB, (int)jpg_quality);
            txFrames  = 0;
            sendMsSum = 0;
            bytesSum  = 0;
            lastLog   = now;
        }
    }

    portENTER_CRITICAL(&bufMux);
    streamTask = NULL;
    portEXIT_CRITICAL(&bufMux);

    return res;
}

static bool initBuffers() {
    for (int i = 0; i < 3; i++) {
        slotBuf[i] = (uint8_t*)heap_caps_malloc(MAX_JPG_BYTES, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        if (!slotBuf[i]) slotBuf[i] = (uint8_t*)malloc(MAX_JPG_BYTES);
        if (!slotBuf[i]) {
            Serial.println("Failed to allocate JPEG triple buffer!");
            return false;
        }
    }
    return true;
}

static void startServers() {
    // Port 80: Cockpit UI + High-Priority Drive Commands on Core 0
    httpd_config_t cmd_cfg   = HTTPD_DEFAULT_CONFIG();
    cmd_cfg.server_port      = 80;
    cmd_cfg.ctrl_port        = 32768;
    cmd_cfg.core_id          = 0;
    cmd_cfg.task_priority    = 6;
    cmd_cfg.lru_purge_enable = true;

    httpd_uri_t uri_index  = { .uri = "/",       .method = HTTP_GET, .handler = index_handler,  .user_ctx = NULL };
    httpd_uri_t uri_cmd    = { .uri = "/cmd",    .method = HTTP_GET, .handler = cmd_handler,    .user_ctx = NULL };
    httpd_uri_t uri_police = { .uri = "/police", .method = HTTP_GET, .handler = police_handler, .user_ctx = NULL };
    httpd_uri_t uri_flash  = { .uri = "/flash",  .method = HTTP_GET, .handler = flash_handler,  .user_ctx = NULL };
    httpd_uri_t uri_qual   = { .uri = "/qual",   .method = HTTP_GET, .handler = qual_handler,   .user_ctx = NULL };

    if (httpd_start(&cmd_httpd, &cmd_cfg) == ESP_OK) {
        httpd_register_uri_handler(cmd_httpd, &uri_index);
        httpd_register_uri_handler(cmd_httpd, &uri_cmd);
        httpd_register_uri_handler(cmd_httpd, &uri_police);
        httpd_register_uri_handler(cmd_httpd, &uri_flash);
        httpd_register_uri_handler(cmd_httpd, &uri_qual);
    }

    // Port 81: Dedicated MJPEG Video Stream on Core 1
    httpd_config_t stream_cfg    = HTTPD_DEFAULT_CONFIG();
    stream_cfg.server_port       = 81;
    stream_cfg.ctrl_port         = 32769;
    stream_cfg.core_id           = 1;
    stream_cfg.task_priority     = 5;
    stream_cfg.send_wait_timeout = 2;
    stream_cfg.lru_purge_enable  = true;

    httpd_uri_t uri_stream = { .uri = "/stream", .method = HTTP_GET, .handler = stream_handler, .user_ctx = NULL };

    if (httpd_start(&stream_httpd, &stream_cfg) == ESP_OK) {
        httpd_register_uri_handler(stream_httpd, &uri_stream);
    }
}

void setup() {
    Serial.begin(115200);
    delay(200);
    Serial.println("\nBooting CSEN 605 ESP32-CAM (True-Color Dual-Core MJPEG)...");

    pinMode(PIN_CMD0, OUTPUT);
    pinMode(PIN_CMD1, OUTPUT);
    pinMode(PIN_CMD2, OUTPUT);
    pinMode(PIN_FLASH_LED, OUTPUT);
    digitalWrite(PIN_FLASH_LED, LOW);
    sendCode(0);

    initBuffers();

    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS, 6, 0, 4);
    WiFi.setTxPower(WIFI_POWER_13dBm);
    esp_wifi_set_bandwidth(WIFI_IF_AP, WIFI_BW_HT20);
    WiFi.setSleep(false);
    esp_wifi_set_ps(WIFI_PS_NONE);

    Serial.printf("Wi-Fi AP ready: %s -> http://%s (Free SRAM: %u B)\n",
                  AP_SSID, WiFi.softAPIP().toString().c_str(), (unsigned)ESP.getFreeHeap());

    startServers();

    // Start camera init + capture/JPEG task on Core 1
    xTaskCreatePinnedToCore(cameraCaptureTask, "cam_cap", 6144, NULL, 4, NULL, 1);
}

void loop() {
    vTaskDelay(pdMS_TO_TICKS(1000));
}
