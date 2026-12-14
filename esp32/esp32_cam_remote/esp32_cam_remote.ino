/*
 * CSEN 605 Controlled Remote Car - ESP32-CAM Wi-Fi Remote Controller
 * Matches dsd.pdf wiring blueprint and FPGA command_decoder.vhd
 *
 * Wiring (ESP32-CAM -> DE10-Lite FPGA):
 *   IO12 -> GPIO_14 (PIN_W12)  : Command bit 0 (LSB)
 *   IO13 -> GPIO_15 (PIN_AB13) : Command bit 1
 *   IO14 -> GPIO_16 (PIN_AB12) : Command bit 2 (MSB)
 *   GND  -> Common GND rail
 *   5V   -> L298N 5V (or USB power bank 5V if brownouts occur)
 *
 * 3-Bit Command Table (matches command_decoder.vhd):
 *   000 (0) : STOP (safe boot default, IO12 = LOW)
 *   001 (1) : FORWARD
 *   010 (2) : BACKWARD
 *   011 (3) : LEFT
 *   100 (4) : RIGHT
 *   101 (5) : TOGGLE POLICE MODE (150 ms pulse, then returns to 000)
 *
 * How to use:
 *   1. Select Board: "AI Thinker ESP32-CAM" in Arduino IDE.
 *   2. Upload via the included micro-USB motherboard (ESP32-CAM-MB).
 *   3. Unplug from the USB programmer, wire IO12/13/14 + 5V + GND to the car.
 *   4. On DE10-Lite: set SW[9]=1 (ON) and SW[7]=1 (ESP32 Remote Mode).
 *   5. Connect your phone to Wi-Fi "DSD_Remote_Car" (password: 12345678).
 *   6. Open http://192.168.4.1 in your phone browser.
 */

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include "soc/gpio_struct.h"

// Pins matching dsd.pdf
static const int PIN_CMD0 = 12; // -> FPGA GPIO_14
static const int PIN_CMD1 = 13; // -> FPGA GPIO_15
static const int PIN_CMD2 = 14; // -> FPGA GPIO_16

// Wi-Fi Access Point credentials (works anywhere without an external router)
static const char* AP_SSID = "DSD_Remote_Car";
static const char* AP_PASS = "12345678";

WebServer server(80);
uint8_t currentCmd = 0;

void sendCode(uint8_t code) {
    currentCmd = code & 0x07;
    // Update IO12, IO13, IO14 atomically using ESP32 hardware set/clear registers
    // to eliminate multi-bit transition skew between commands (e.g., 001 <-> 100)
    uint32_t setMask = 0;
    uint32_t clrMask = 0;
    if (currentCmd & 0x01) setMask |= (1UL << PIN_CMD0); else clrMask |= (1UL << PIN_CMD0);
    if (currentCmd & 0x02) setMask |= (1UL << PIN_CMD1); else clrMask |= (1UL << PIN_CMD1);
    if (currentCmd & 0x04) setMask |= (1UL << PIN_CMD2); else clrMask |= (1UL << PIN_CMD2);
    GPIO.out_w1tc = clrMask;
    GPIO.out_w1ts = setMask;
}

const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
  <meta name="viewport" content="width=device-width, initial-scale=1, user-scalable=no">
  <title>CSEN 605 Remote Car</title>
  <style>
    body { font-family: Arial, sans-serif; background: #111827; color: #f9fafb; text-align: center; margin: 0; padding: 16px; }
    h2 { margin: 8px 0 4px; }
    #status { color: #38bdf8; font-weight: bold; margin-bottom: 18px; font-size: 18px; }
    .grid { display: grid; grid-template-columns: repeat(3, 96px); gap: 12px; justify-content: center; margin: 0 auto 20px; }
    button {
      height: 78px; font-size: 20px; font-weight: bold; border: none; border-radius: 14px;
      background: #2563eb; color: white; touch-action: manipulation; user-select: none;
    }
    button:active { background: #1d4ed8; transform: scale(0.96); }
    .stop { background: #dc2626; }
    .stop:active { background: #991b1b; }
    .police { width: 312px; height: 60px; background: linear-gradient(90deg, #dc2626, #2563eb); }
    .empty { visibility: hidden; }
  </style>
</head>
<body>
  <h2>CSEN 605 FPGA Remote Car</h2>
  <div id="status">Command: STOP (000)</div>
  <div class="grid">
    <div class="empty"></div>
    <button onpointerdown="cmd(1,'FORWARD (001)')" onpointerup="stopCar()" onpointerleave="stopCar()">FWD</button>
    <div class="empty"></div>
    <button onpointerdown="cmd(3,'LEFT (011)')" onpointerup="stopCar()" onpointerleave="stopCar()">LEFT</button>
    <button class="stop" onclick="stopCar()">STOP</button>
    <button onpointerdown="cmd(4,'RIGHT (100)')" onpointerup="stopCar()" onpointerleave="stopCar()">RIGHT</button>
    <div class="empty"></div>
    <button onpointerdown="cmd(2,'BACK (010)')" onpointerup="stopCar()" onpointerleave="stopCar()">BACK</button>
    <div class="empty"></div>
  </div>
  <button class="police" onclick="togglePolice()">TOGGLE POLICE MODE</button>

  <script>
    function cmd(code, label) {
      document.getElementById('status').innerText = 'Command: ' + label;
      fetch('/cmd?c=' + code).catch(() => {});
    }
    function stopCar() {
      cmd(0, 'STOP (000)');
    }
    function togglePolice() {
      document.getElementById('status').innerText = 'Police Mode Toggled';
      fetch('/police').catch(() => {});
    }
  </script>
</body>
</html>
)rawliteral";

void handleRoot() {
    server.send_P(200, "text/html", INDEX_HTML);
}

void handleCmd() {
    if (server.hasArg("c")) {
        int c = server.arg("c").toInt();
        if (c >= 0 && c <= 4) {
            sendCode((uint8_t)c);
        } else {
            sendCode(0);
        }
    }
    server.send(200, "text/plain", "OK");
}

void handlePolice() {
    // Pulse code 101 (5) so FPGA command_decoder toggles remote Police Mode on rising edge
    sendCode(5);
    delay(150);
    sendCode(0);
    server.send(200, "text/plain", "POLICE_TOGGLED");
}

void setup() {
    pinMode(PIN_CMD0, OUTPUT);
    pinMode(PIN_CMD1, OUTPUT);
    pinMode(PIN_CMD2, OUTPUT);
    sendCode(0); // Safe STOP default

    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS);

    server.on("/", handleRoot);
    server.on("/cmd", handleCmd);
    server.on("/police", handlePolice);
    server.begin();
}

void loop() {
    server.handleClient();
}
