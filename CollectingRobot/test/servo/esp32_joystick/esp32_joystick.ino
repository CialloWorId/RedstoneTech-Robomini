/**
  ******************************************************************************
  * esp32_joystick.ino —— WiFi 虚拟摇杆 -> 串口 mcJ 帧
  *
  * 功能：
  *   1. ESP32 开热点 MechaCar / 12345678
  *   2. 手机浏览器打开 http://192.168.4.1，页面有两个虚拟摇杆
  *   3. 摇杆值每 40ms 通过 HTTP 传给 ESP32
  *   4. ESP32 每 20ms 通过 Serial2 发一帧：mcJ,x1,y1,x2,y2\n
  *
  * 接线（ESP32 -> 江协 C8T6）：
  *   GPIO17 (TX2) -> PA3 (USART2_RX)
  *   GPIO16 (RX2) -> PA2 (USART2_TX)
  *   5V -> 5V，GND -> GND（共地）
  *
  * Arduino IDE：开发板选 ESP32 Dev Module，无需额外库。
  ******************************************************************************
  */
#include <WiFi.h>
#include <WebServer.h>

static const char *AP_SSID = "MechaCar";
static const char *AP_PASS = "12345678";

WebServer server(80);

/* 四轴摇杆值：-100 ~ +100 */
static int axis[4] = {0, 0, 0, 0};

/* 四个舵机角度（滑条）：0 ~ 180 */
static int servoA[4] = {90, 90, 90, 90};

/* ------------------------- 网页（单文件） ------------------------- */
static const char PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>机械臂摇杆</title>
<style>
  body{margin:0;background:#101418;color:#e8eef4;font-family:system-ui,sans-serif;
       display:flex;flex-direction:column;align-items:center;gap:18px;padding:18px;
       min-height:100vh;box-sizing:border-box;user-select:none;-webkit-user-select:none}
  .sticks{display:flex;gap:24px;flex-wrap:wrap;justify-content:center;align-items:flex-start}
  .wrap{display:flex;flex-direction:column;align-items:center;gap:10px}
  .stick{position:relative;width:40vw;height:40vw;max-width:230px;max-height:230px;
         border-radius:50%;background:radial-gradient(circle at 50% 45%,#1b2430,#0d1218 70%);
         border:2px solid #2c3a4a;touch-action:none;overflow:hidden}
  .panel{width:min(92vw,560px);display:flex;flex-direction:column;gap:10px;
         background:#161d26;border:1px solid #24303c;border-radius:12px;padding:14px 16px}
  .row{display:flex;align-items:center;gap:12px}
  .row label{width:92px;font-size:13px;color:#9fb3c6;text-align:right}
  .row input[type=range]{flex:1;accent-color:#3fa9e0}
  .row .val{width:38px;text-align:right;font-size:13px;color:#6fd3ff}
  .knob{position:absolute;left:50%;top:50%;width:36%;height:36%;border-radius:50%;
        background:radial-gradient(circle at 35% 30%,#6fd3ff,#1f87c9);
        box-shadow:0 4px 18px rgba(60,170,255,.45);transform:translate(-50%,-50%);
        transition:transform .05s linear}
  .label{font-size:14px;color:#8fa4b8;letter-spacing:1px}
  .dot{position:absolute;left:50%;top:50%;width:6px;height:6px;border-radius:50%;
       background:#2c3a4a;transform:translate(-50%,-50%)}
</style>
</head>
<body>
  <div class="sticks">
    <div class="wrap">
      <div class="stick" id="s1"><div class="dot"></div><div class="knob"></div></div>
      <div class="label">摇杆1：底座 / 大臂</div>
    </div>
    <div class="wrap">
      <div class="stick" id="s2"><div class="dot"></div><div class="knob"></div></div>
      <div class="label">摇杆2：小臂 / 爪子</div>
    </div>
  </div>

  <div class="panel">
    <div class="row"><label>CH0 底座</label><input id="r0" type="range" min="0" max="180" value="90"><span class="val" id="v0">90</span></div>
    <div class="row"><label>CH1 大臂</label><input id="r1" type="range" min="0" max="180" value="90"><span class="val" id="v1">90</span></div>
    <div class="row"><label>CH2 小臂</label><input id="r2" type="range" min="0" max="180" value="90"><span class="val" id="v2">90</span></div>
    <div class="row"><label>CH3 爪子</label><input id="r3" type="range" min="0" max="180" value="90"><span class="val" id="v3">90</span></div>
  </div>

<script>
const st = [0, 0, 0, 0];

function makeStick(id, ix, iy) {
  const el = document.getElementById(id);
  const knob = el.querySelector('.knob');
  let pid = null;

  function move(e) {
    const r = el.getBoundingClientRect();
    const R = r.width / 2;
    let dx = e.clientX - (r.left + R);
    let dy = e.clientY - (r.top + R);
    const d = Math.hypot(dx, dy);
    if (d > R) { dx *= R / d; dy *= R / d; }
    knob.style.transform =
      'translate(calc(-50% + ' + dx + 'px),calc(-50% + ' + dy + 'px))';
    st[ix] = Math.round(dx / R * 100);
    st[iy] = Math.round(-dy / R * 100);   /* 向上推 = 正 */
  }

  el.addEventListener('pointerdown', e => {
    pid = e.pointerId;
    el.setPointerCapture(pid);
    move(e);
  });
  el.addEventListener('pointermove', e => {
    if (e.pointerId === pid) move(e);
  });
  el.addEventListener('pointerup', e => {
    if (e.pointerId !== pid) return;
    pid = null;
    st[ix] = 0; st[iy] = 0;
    knob.style.transform = 'translate(-50%,-50%)';
  });
  el.addEventListener('pointercancel', e => {
    if (e.pointerId !== pid) return;
    pid = null;
    st[ix] = 0; st[iy] = 0;
    knob.style.transform = 'translate(-50%,-50%)';
  });
}

makeStick('s1', 0, 1);
makeStick('s2', 2, 3);

/* 四个角度滑条：拖动直接发 mcS（50ms 节流） */
const sv = [90, 90, 90, 90];
let lastServo = 0;

function sendServo() {
  const now = Date.now();
  if (now - lastServo < 50) return;
  lastServo = now;
  fetch('/s?a0=' + sv[0] + '&a1=' + sv[1] + '&a2=' + sv[2] + '&a3=' + sv[3])
    .catch(() => {});
}

for (let i = 0; i < 4; i++) {
  const r = document.getElementById('r' + i);
  const v = document.getElementById('v' + i);
  r.addEventListener('input', () => {
    sv[i] = +r.value;
    v.textContent = r.value;
    sendServo();
  });
}

/* 25Hz 把摇杆值发给 ESP32 */
setInterval(() => {
  fetch('/j?x1=' + st[0] + '&y1=' + st[1] + '&x2=' + st[2] + '&y2=' + st[3])
    .catch(() => {});
}, 40);
</script>
</body>
</html>
)rawliteral";

/* ------------------------- HTTP 处理 ------------------------- */
static int clamp100(int v)
{
    if (v < -100) return -100;
    if (v > 100) return 100;
    return v;
}

static int clampAngle(int v)
{
    if (v < 0) return 0;
    if (v > 180) return 180;
    return v;
}

static void handleRoot(void)
{
    server.send_P(200, "text/html", PAGE);
}

/* 连通性测试：浏览器打开 http://192.168.4.1/ping 应显示 pong */
static void handlePing(void)
{
    server.send(200, "text/plain", "pong");
}

/* 角度滑条：/s?a0=90&a1=90&a2=90&a3=90 -> 串口发 mcS */
static void handleServo(void)
{
    if (server.hasArg("a0")) servoA[0] = clampAngle(server.arg("a0").toInt());
    if (server.hasArg("a1")) servoA[1] = clampAngle(server.arg("a1").toInt());
    if (server.hasArg("a2")) servoA[2] = clampAngle(server.arg("a2").toInt());
    if (server.hasArg("a3")) servoA[3] = clampAngle(server.arg("a3").toInt());

    Serial2.printf("mcS,%d,%d,%d,%d\n",
                   servoA[0], servoA[1], servoA[2], servoA[3]);
    server.send(200, "text/plain", "ok");
}

static void handleJoy(void)
{
    if (server.hasArg("x1")) axis[0] = clamp100(server.arg("x1").toInt());
    if (server.hasArg("y1")) axis[1] = clamp100(server.arg("y1").toInt());
    if (server.hasArg("x2")) axis[2] = clamp100(server.arg("x2").toInt());
    if (server.hasArg("y2")) axis[3] = clamp100(server.arg("y2").toInt());
    server.send(200, "text/plain", "ok");
}

/* ------------------------- 初始化 ------------------------- */
void setup(void)
{
    /* USB 串口监视器 115200：看启动日志和 AP IP */
    Serial.begin(115200);
    delay(200);

    /* UART2：TX=17 -> C8T6 PA3，RX=16 -> C8T6 PA2 */
    Serial2.begin(115200, SERIAL_8N1, 16, 17);

    WiFi.softAP(AP_SSID, AP_PASS);
    delay(100);

    Serial.print("AP SSID: ");
    Serial.println(AP_SSID);
    Serial.print("AP IP  : ");
    Serial.println(WiFi.softAPIP());

    server.on("/", handleRoot);
    server.on("/j", handleJoy);
    server.on("/s", handleServo);
    server.on("/ping", handlePing);
    server.begin();
    Serial.println("HTTP server started");
}

/* 20ms 一帧发往 C8T6：mcJ,x1,y1,x2,y2 */
void loop(void)
{
    static uint32_t t = 0;
    static uint32_t t_log = 0;

    server.handleClient();

    if (millis() - t >= 20)
    {
        t = millis();
        Serial2.printf("mcJ,%d,%d,%d,%d\n",
                       axis[0], axis[1], axis[2], axis[3]);
    }

    /* 每 2 秒打印一次：连了几个设备 + 当前摇杆值 */
    if (millis() - t_log >= 2000)
    {
        t_log = millis();
        Serial.printf("clients=%d  axis=%d,%d,%d,%d\n",
                      WiFi.softAPgetStationNum(),
                      axis[0], axis[1], axis[2], axis[3]);
    }
}
