/* ESP32 WiFi web control for the C8T6 midterm firmware
 * AP: MechaCar / 12345678   ->  http://192.168.4.1
 *
 * Wiring: ESP32 GPIO17 (TX2) -> C8T6 PA3 (USART2_RX)
 *         ESP32 GPIO16 (RX2) -> C8T6 PA2 (USART2_TX)
 *         GND common, ESP32 powered by 5V
 *
 * The page sends $C,vx,vy,w,servo# every 100 ms (C8T6 stops after 500 ms
 * without a frame) and $S,a2,a3,a6,a7# when a servo slider changes.
 */

#include <WiFi.h>
#include <WebServer.h>
#include <stdio.h>

static const char *AP_SSID = "MechaCar";
static const char *AP_PASS = "12345678";

WebServer server(80);
HardwareSerial CarSerial(2);

static float g_vx = 0.0f;
static float g_vy = 0.0f;
static float g_w  = 0.0f;
static int   g_servo[4] = {90, 90, 90, 90};
static uint32_t g_last_move_http = 0;

#define HTTP_MOVE_TIMEOUT_MS 500

static const char INDEX_HTML[] = R"rawliteral(
<!DOCTYPE html>
<html lang="zh">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>机甲杯 2027 拾取车</title>
<style>
  body{font-family:system-ui,-apple-system,sans-serif;background:#101418;color:#e8eef2;
       margin:0;padding:16px;text-align:center;-webkit-user-select:none;user-select:none}
  h1{font-size:20px;margin:4px 0 12px}
  .hint{color:#8aa;font-size:13px;margin-bottom:12px}
  .speed{display:flex;align-items:center;gap:8px;max-width:460px;margin:0 auto 12px}
  .speed label{font-size:14px;color:#bcd}
  .speed input{flex:1;accent-color:#0a7a5a}
  .grid{display:grid;grid-template-columns:repeat(3,84px);gap:8px;justify-content:center}
  .grid button{height:64px;font-size:20px;border-radius:12px;border:1px solid #3a4650;
       background:#1d262e;color:#fff;touch-action:none}
  .grid button:active{background:#0a7a5a}
  .grid .stop{background:#8c2323}
  .grid .stop:active{background:#c33}
  .rot{display:grid;grid-template-columns:repeat(2,128px);gap:8px;justify-content:center;margin-top:8px}
  .rot button{height:52px;font-size:16px;border-radius:12px;border:1px solid #3a4650;
       background:#1d262e;color:#fff;touch-action:none}
  .rot button:active{background:#0a7a5a}
  .servo{max-width:460px;margin:10px auto;display:flex;align-items:center;gap:8px}
  .servo label{width:88px;text-align:right;font-size:14px;color:#bcd}
  .servo input{flex:1;accent-color:#0a7a5a}
  .val{width:36px;font-variant-numeric:tabular-nums;color:#7fd}
  .stopline{margin:18px auto 0;max-width:460px}
  .stopline button{width:100%;height:56px;font-size:20px;border-radius:14px;border:0;
       background:#a11;color:#fff}
</style>
</head>
<body>
<h1>机甲杯 2027 拾取车</h1>
<div class="hint">按住方向键移动，松开即停；断 WiFi 500ms 后车自动停</div>

<div class="speed">
  <label>速度</label>
  <input id="spd" type="range" min="30" max="100" step="10" value="100" oninput="onSpeed()">
  <span class="val" id="spdv">100</span><span>%</span>
</div>

<div class="grid">
  <div></div><button data-vx="1" data-vy="0" data-w="0">W</button><div></div>
  <button data-vx="0" data-vy="-1" data-w="0">A</button>
  <button class="stop" id="stop">停</button>
  <button data-vx="0" data-vy="1" data-w="0">D</button>
  <div></div><button data-vx="-1" data-vy="0" data-w="0">S</button><div></div>
</div>

<div class="rot">
  <button data-vx="0" data-vy="0" data-w="-1">Q 左转</button>
  <button data-vx="0" data-vy="0" data-w="1">E 右转</button>
</div>

<div class="servo"><label>底座 CH2</label><input id="s0" type="range" min="0" max="180" value="90"><span class="val" id="v0">90</span></div>
<div class="servo"><label>大臂 CH3</label><input id="s1" type="range" min="0" max="180" value="90"><span class="val" id="v1">90</span></div>
<div class="servo"><label>小臂 CH6</label><input id="s2" type="range" min="0" max="180" value="90"><span class="val" id="v2">90</span></div>
<div class="servo"><label>爪子 CH7</label><input id="s3" type="range" min="0" max="180" value="90"><span class="val" id="v3">90</span></div>

<div class="stopline"><button id="bigstop">急停 / 全部归零</button></div>

<script>
var moveBtns = document.querySelectorAll('[data-vx]');
var holdTimer = null;
var curVx = 0, curVy = 0, curW = 0;
var speedScale = 1.0;

function onSpeed() {
  speedScale = document.getElementById('spd').value / 100;
  document.getElementById('spdv').textContent = document.getElementById('spd').value;
}

function sendMove(vx, vy, w) {
  fetch('/move?vx=' + (vx*speedScale) + '&vy=' + (vy*speedScale) + '&w=' + (w*speedScale));
}

function startMove(vx, vy, w) {
  curVx = vx; curVy = vy; curW = w;
  sendMove(curVx, curVy, curW);
  if (holdTimer) clearInterval(holdTimer);
  holdTimer = setInterval(function () { sendMove(curVx, curVy, curW); }, 100);
}

function stopMove() {
  if (holdTimer) { clearInterval(holdTimer); holdTimer = null; }
  curVx = 0; curVy = 0; curW = 0;
  sendMove(0, 0, 0);
}

moveBtns.forEach(function (b) {
  b.addEventListener('pointerdown', function (e) {
    e.preventDefault();
    startMove(b.dataset.vx, b.dataset.vy, b.dataset.w);
  });
  b.addEventListener('pointerup', function (e) { e.preventDefault(); stopMove(); });
  b.addEventListener('pointerleave', function (e) { e.preventDefault(); stopMove(); });
  b.addEventListener('pointercancel', function (e) { e.preventDefault(); stopMove(); });
});

document.getElementById('stop').addEventListener('pointerdown', function (e) {
  e.preventDefault();
  stopMove();
  fetch('/stop');
});

document.getElementById('bigstop').addEventListener('pointerdown', function (e) {
  e.preventDefault();
  stopMove();
  fetch('/stop');
  ['s0', 's1', 's2', 's3'].forEach(function (id, i) {
    document.getElementById(id).value = 90;
    document.getElementById('v' + i).textContent = '90';
  });
  fetch('/servo?a=90&b=90&c=90&d=90');
});

var servoIds = ['s0', 's1', 's2', 's3'];
var pending = null;

function sendServo() {
  var a = servoIds.map(function (id) { return document.getElementById(id).value; });
  fetch('/servo?a=' + a[0] + '&b=' + a[1] + '&c=' + a[2] + '&d=' + a[3]);
}

servoIds.forEach(function (id, i) {
  document.getElementById(id).addEventListener('input', function () {
    document.getElementById('v' + i).textContent = document.getElementById(id).value;
    if (pending) return;
    pending = setTimeout(function () { pending = null; sendServo(); }, 100);
  });
});
</script>
</body>
</html>
)rawliteral";

static float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static int clampi(int v, int lo, int hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static void sendMoveFrame(void)
{
    char buf[64];
    snprintf(buf, sizeof(buf), "$C,%.2f,%.2f,%.2f,%d#",
             g_vx, g_vy, g_w, g_servo[0]);
    CarSerial.print(buf);
}

static void sendServoFrame(void)
{
    char buf[48];
    snprintf(buf, sizeof(buf), "$S,%d,%d,%d,%d#",
             g_servo[0], g_servo[1], g_servo[2], g_servo[3]);
    CarSerial.print(buf);
}

void setup()
{
    Serial.begin(115200);
    CarSerial.begin(115200, SERIAL_8N1, 16, 17);   /* RX=16, TX=17 */

    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS);
    WiFi.setSleep(false);

    server.on("/", []() {
        server.send(200, "text/html", INDEX_HTML);
    });

    server.on("/move", []() {
        g_vx = clampf(server.arg("vx").toFloat(), -1.0f, 1.0f);
        g_vy = clampf(server.arg("vy").toFloat(), -1.0f, 1.0f);
        g_w  = clampf(server.arg("w").toFloat(), -1.0f, 1.0f);
        g_last_move_http = millis();
        server.send(200, "text/plain", "ok");
    });

    server.on("/stop", []() {
        g_vx = 0.0f;
        g_vy = 0.0f;
        g_w  = 0.0f;
        g_last_move_http = millis();
        sendMoveFrame();
        server.send(200, "text/plain", "ok");
    });

    server.on("/servo", []() {
        g_servo[0] = clampi(server.arg("a").toInt(), 0, 180);
        g_servo[1] = clampi(server.arg("b").toInt(), 0, 180);
        g_servo[2] = clampi(server.arg("c").toInt(), 0, 180);
        g_servo[3] = clampi(server.arg("d").toInt(), 0, 180);
        sendServoFrame();
        server.send(200, "text/plain", "ok");
    });

    server.begin();

    Serial.println();
    Serial.println("AP: MechaCar / 12345678");
    Serial.print("Open http://");
    Serial.println(WiFi.softAPIP());
}

void loop()
{
    static uint32_t last_send = 0;

    server.handleClient();

    uint32_t now = millis();

    if (now - g_last_move_http > HTTP_MOVE_TIMEOUT_MS)
    {
        g_vx = 0.0f;
        g_vy = 0.0f;
        g_w  = 0.0f;
    }

    if (now - last_send >= 100)
    {
        last_send = now;
        sendMoveFrame();
    }
}
