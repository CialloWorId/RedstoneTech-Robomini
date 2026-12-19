/**
  ******************************************************************************
  * esp32_task45.ino —— ESP32 直连松甲四路编码器电机驱动模块
  * 任务四：底盘速度控制（四轮闭环）
  * 任务五：WiFi 网页远程控制
  *
  * 功能：
  *   1. ESP32 开热点 MechaCar / 12345678，电脑或手机连上后打开 http://192.168.4.1
  *   2. 网页摇杆 + 自转滑条 + 速度档 + 急停，25Hz 通过 HTTP 发给 ESP32
  *   3. ESP32 做麦轮逆运动学 + 指令斜坡，每 50ms 通过 Serial2 发 $Car:fl,fr,rl,rr!（闭环，m/s）
  *      （50ms 是 C8T6 实测的底线：20ms 连发会把模块回包挤丢）
  *   4. 每 100ms 发 $MOTOR_4CH_READ:encoder_20ms! 读四轮计数，换算成 mm/s 显示在网页上
  *   5. 网页 400ms 没发指令 -> 四轮自动归零；急停锁定后只有点“解除急停”才能再动
  *   6. 可选：I2C（GPIO21/22）直接挂 PCA9685 舵机板，网页 4 个滑条控舵机
  *
  * 接线（ESP32-CAM -> 松甲四路驱动模块；用左排 GPIO14/GPIO13）：
  *   GPIO14 (左排第3根, TX) -> 模块 UART 接口 RX
  *   GPIO13 (左排第5根, RX) <- 模块 UART 接口 TX
  *   5V (左排最下) <- 5V 电源；GND -> 模块 UART 接口 GND（模块 UART 的 5V 脚不接）
  *   模块 KF126-5.0-2P 接 12V（经拨动开关），电机口 A/B/C/D = 左前/右前/左后/右后
  * 可选（舵机板）：
  *   GPIO21 (SDA) -> 舵机板 SDA，GPIO22 (SCL) -> 舵机板 SCL，3V3/GND 对应接好
  *   舵机 6V 电源仍走 UBEC，和 ESP32 共地
  *
  * Arduino IDE：开发板选 ESP32 Dev Module，无需额外库。
  ******************************************************************************
  */
#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <stdio.h>
#include <string.h>
#include <math.h>

static const char *AP_SSID = "MechaCar";
static const char *AP_PASS = "12345678";

WebServer server(80);

/* ======================= 接线 ======================= */
#define PIN_MOTOR_RX   13     /* ESP32 RX <- 模块 TX（ESP32-CAM 左排 GPIO13） */
#define PIN_MOTOR_TX   14     /* ESP32 TX -> 模块 RX（ESP32-CAM 左排 GPIO14） */
#define PIN_I2C_SDA    21     /* 舵机板 SDA（可选） */
#define PIN_I2C_SCL    22     /* 舵机板 SCL（可选） */

/* ======================= 机械参数（按你的车改这里） ======================= */
static const float WHEEL_MM       = 65.0f;  /* 轮子直径 mm */
static const int   ENC_LINES      = 11;     /* 编码器线数 */
static const int   GEAR_RATIO     = 30;     /* 减速比 */
static const int   PARAM_WHEEL_CM = 7;      /* 发给模块的轮径参数，只能填整数 cm，65mm 填 7 */
static const float MAX_MPS        = 0.6f;   /* 100% 档摇杆推满时的车速 m/s（模块上限 1.0） */
static const float CMD_CAL        = PARAM_WHEEL_CM * 10.0f / WHEEL_MM;  /* 轮径取整补偿 */

/* 一圈计数 = 线数 × 减速比 × 4 倍频；20ms 计数 -> m/s */
static const float COUNTS_PER_REV = ENC_LINES * GEAR_RATIO * 4.0f;
static const float COUNT_TO_MPS   = 50.0f / COUNTS_PER_REV * (3.14159265f * WHEEL_MM / 1000.0f);

#define CMD_TIMEOUT_MS 400      /* 网页多久没发指令就自动停车 */
#define MOTOR_CAR_PERIOD_MS 50  /* $Car 下发周期：20ms 连发会把模块回包挤丢（C8T6 实测） */
#define CTRL_ACCEL_PER_S 1.2f   /* 指令斜坡：每秒最多变化 1.2（0→满速约 0.83s，起步/停车不冲） */
#define WIRING_FLIP_VY_W 0      /* 1 = 平移(vy)和自转(w)取反：电机插头没对调（平移/自转反了）时改 1 重烧，不用动线 */
#define PCA_ADDR       0x40     /* 舵机板 PCA9685 地址 */

/* ======================= 状态 ======================= */
static float g_vx = 0, g_vy = 0, g_w = 0;   /* 网页来的归一化指令 -1~1 */
static float g_gear = 0.5f;                 /* 速度档 20% / 50% / 100% */
static float g_vx_now = 0, g_vy_now = 0, g_w_now = 0;  /* 斜坡后的实际下发指令 */
static uint32_t g_ramp_tick = 0;
static bool  g_lock = false;                /* 急停锁定 */
static uint32_t g_last_cmd = 0;             /* 最近一次收到网页指令的时刻 */
static bool  g_pca = false;                 /* 舵机板在不在 */
static int   g_servo[4] = {90, 90, 90, 90};

static int16_t  g_enc[4] = {0, 0, 0, 0};    /* 20ms 脉冲计数 A~D */
static float    g_spd[4] = {0, 0, 0, 0};    /* 轮速 m/s */
static bool     g_motorOn = false;          /* 500ms 内收到过模块回包 */
static uint32_t g_last_rx = 0;
static bool     g_cfg_pending = false;      /* 模块刚上线/重连，下一拍补发配置 */

static char    rxBuf[96];
static uint8_t rxLen = 0;
static bool    rxIn = false;

/* ======================= 网页（单文件） ======================= */
static const char PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>机甲杯底盘遥控</title>
<style>
  *{box-sizing:border-box}
  body{margin:0;background:#0e1318;color:#e8eef4;font-family:system-ui,"Microsoft YaHei",sans-serif;
       min-height:100vh;display:flex;justify-content:center;padding:20px;user-select:none;-webkit-user-select:none}
  .page{width:100%;max-width:980px}
  .top{display:flex;flex-wrap:wrap;justify-content:space-between;align-items:baseline;gap:4px 14px;margin-bottom:14px}
  .top h1{font-size:19px;margin:0;letter-spacing:1px;font-weight:600}
  .top .hint{font-size:12px;color:#7d93a8}
  .grid{display:grid;grid-template-columns:290px 1fr;gap:14px;align-items:start}
  @media (max-width:720px){.grid{grid-template-columns:1fr}}
  .card{background:#151c25;border:1px solid #24303d;border-radius:14px;padding:14px 16px}
  .card h2{font-size:13px;margin:0 0 10px;color:#9fb3c6;font-weight:600;letter-spacing:1px}
  .col{display:flex;flex-direction:column;gap:14px}
  .stick{position:relative;width:230px;height:230px;margin:6px auto 10px;border-radius:50%;
         background:radial-gradient(circle at 50% 45%,#1c2632,#0c1117 72%);
         border:2px solid #2c3c4e;touch-action:none;overflow:hidden}
  .stick .cross{position:absolute;inset:0;opacity:.75;
         background:linear-gradient(#243240,#243240) center/1px 100% no-repeat,
                    linear-gradient(#243240,#243240) center/100% 1px no-repeat}
  .stick .knob{position:absolute;left:50%;top:50%;width:34%;height:34%;border-radius:50%;
         background:radial-gradient(circle at 35% 30%,#74d5ff,#1f87c9);
         box-shadow:0 4px 18px rgba(60,170,255,.45);transform:translate(-50%,-50%);pointer-events:none}
  .cap{text-align:center;font-size:12px;color:#7d93a8;line-height:1.6}
  .row{display:flex;align-items:center;gap:10px;margin:8px 0}
  .row label{width:56px;font-size:13px;color:#9fb3c6}
  .btn{flex:1;padding:8px 0;border-radius:9px;border:1px solid #2c3c4e;background:#1b2430;color:#cfe0ee;
       font-size:13px;cursor:pointer}
  .btn.on{background:#1f6fa8;border-color:#3fa9e0;color:#fff}
  .btn:active{transform:scale(.97)}
  input[type=range]{flex:1;accent-color:#3fa9e0;min-width:0}
  .val{width:40px;text-align:right;font-size:13px;color:#6fd3ff;font-variant-numeric:tabular-nums}
  .stop{width:100%;margin-top:10px;padding:14px 0;border-radius:11px;border:none;cursor:pointer;
        background:linear-gradient(180deg,#e5484d,#b3262b);color:#fff;font-size:17px;font-weight:700;letter-spacing:4px}
  .stop.locked{background:linear-gradient(180deg,#2f9e63,#1c7a49)}
  .spd{display:flex;align-items:center;gap:10px;margin:9px 0;font-size:13px}
  .spd .nm{width:56px;color:#9fb3c6}
  .spd .bar{flex:1;height:10px;border-radius:5px;background:#10161d;overflow:hidden;position:relative}
  .spd .fill{position:absolute;top:0;bottom:0;left:50%;width:0;background:#3fa9e0;transition:width .06s linear}
  .spd .fill.neg{background:#e8a33d}
  .spd .num{width:86px;text-align:right;font-variant-numeric:tabular-nums;color:#cfe0ee}
  .status{display:flex;flex-wrap:wrap;gap:14px;font-size:12px;color:#7d93a8;margin-top:8px}
  .dot{display:inline-block;width:8px;height:8px;border-radius:50%;background:#5b6b7c;margin-right:5px}
  .dot.ok{background:#4ade80}
  .dot.bad{background:#f87171}
</style>
</head>
<body>
<div class="page">
  <div class="top">
    <h1>机甲杯底盘遥控 · ESP32</h1>
    <div class="hint">热点 MechaCar · http://192.168.4.1</div>
  </div>

  <div class="grid">
    <div class="card">
      <h2>底盘摇杆</h2>
      <div class="stick" id="stick"><div class="cross"></div><div class="knob" id="knob"></div></div>
      <div class="cap">上推前进 · 下拉后退<br>左右 = 横向平移<br>电脑键盘：W/S 前后 · A/D 平移 · Q/E 转 · 空格停</div>
    </div>

    <div class="col">
      <div class="card">
        <h2>运动控制</h2>
        <div class="row">
          <label>速度档</label>
          <button class="btn gear" data-g="20">20%</button>
          <button class="btn gear on" data-g="50">50%</button>
          <button class="btn gear" data-g="100">100%</button>
        </div>
        <div class="row">
          <label>自转</label>
          <input id="w" type="range" min="-100" max="100" value="0">
          <span class="val" id="wv">0</span>
          <button class="btn" id="w0" style="flex:0 0 56px">归零</button>
        </div>
        <div class="cap" style="text-align:left">自转：负值顺时针，正值逆时针</div>
        <button class="stop" id="stop">急 停</button>
      </div>

      <div class="card">
        <h2>四轮实测速度</h2>
        <div class="spd"><span class="nm">A 左前</span><div class="bar"><div class="fill" id="f0"></div></div><span class="num" id="n0">0 mm/s</span></div>
        <div class="spd"><span class="nm">B 右前</span><div class="bar"><div class="fill" id="f1"></div></div><span class="num" id="n1">0 mm/s</span></div>
        <div class="spd"><span class="nm">C 左后</span><div class="bar"><div class="fill" id="f2"></div></div><span class="num" id="n2">0 mm/s</span></div>
        <div class="spd"><span class="nm">D 右后</span><div class="bar"><div class="fill" id="f3"></div></div><span class="num" id="n3">0 mm/s</span></div>
        <div class="status">
          <span><i class="dot" id="dotM"></i><span id="txtM">驱动模块 --</span></span>
          <span><i class="dot" id="dotP"></i><span id="txtP">舵机板 --</span></span>
          <span id="txtCmd">指令 0.00 / 0.00 / 0.00</span>
        </div>
      </div>

      <div class="card">
        <h2>舵机 CH0 ~ CH3（接了 PCA9685 舵机板才有用）</h2>
        <div class="row"><label>CH0</label><input id="r0" type="range" min="0" max="180" value="90"><span class="val" id="v0">90</span></div>
        <div class="row"><label>CH1</label><input id="r1" type="range" min="0" max="180" value="90"><span class="val" id="v1">90</span></div>
        <div class="row"><label>CH2</label><input id="r2" type="range" min="0" max="180" value="90"><span class="val" id="v2">90</span></div>
        <div class="row"><label>CH3</label><input id="r3" type="range" min="0" max="180" value="90"><span class="val" id="v3">90</span></div>
      </div>
    </div>
  </div>
</div>
<script>
const ctl = {vx: 0, vy: 0, w: 0, gear: 50, lock: false};

/* ---- 摇杆：上=前进(vx+)，右=右移(vy-) ---- */
const stick = document.getElementById('stick');
const knob = document.getElementById('knob');
let pid = null;

function stickMove(e) {
  if (ctl.lock) return;
  const r = stick.getBoundingClientRect();
  const R = r.width / 2;
  let dx = e.clientX - (r.left + R);
  let dy = e.clientY - (r.top + R);
  const d = Math.hypot(dx, dy);
  if (d > R) { dx *= R / d; dy *= R / d; }
  knob.style.transform = 'translate(calc(-50% + ' + dx + 'px),calc(-50% + ' + dy + 'px))';
  const nx = dx / R, ny = dy / R;
  ctl.vx = Math.abs(ny) < 0.06 ? 0 : -ny;
  ctl.vy = Math.abs(nx) < 0.06 ? 0 : -nx;
}
function stickReset() {
  pid = null;
  ctl.vx = 0; ctl.vy = 0;
  knob.style.transform = 'translate(-50%,-50%)';
}
stick.addEventListener('pointerdown', e => {
  if (ctl.lock) return;
  pid = e.pointerId;
  stick.setPointerCapture(pid);
  stickMove(e);
});
stick.addEventListener('pointermove', e => { if (e.pointerId === pid) stickMove(e); });
stick.addEventListener('pointerup', e => { if (e.pointerId === pid) stickReset(); });
stick.addEventListener('pointercancel', e => { if (e.pointerId === pid) stickReset(); });

/* ---- 自转滑条 ---- */
const wEl = document.getElementById('w');
const wv = document.getElementById('wv');
function onW() {
  ctl.w = ctl.lock ? 0 : (+wEl.value) / 100;
  wv.textContent = wEl.value;
}
wEl.addEventListener('input', onW);
document.getElementById('w0').addEventListener('click', () => { wEl.value = 0; onW(); });

/* ---- 速度档 ---- */
document.querySelectorAll('.gear').forEach(b => {
  b.addEventListener('click', () => {
    document.querySelectorAll('.gear').forEach(x => x.classList.remove('on'));
    b.classList.add('on');
    ctl.gear = +b.dataset.g;
    fetch('/g?g=' + ctl.gear).catch(() => {});
  });
});

/* ---- 急停 / 解除急停 ---- */
const stopBtn = document.getElementById('stop');
stopBtn.addEventListener('click', () => {
  if (!ctl.lock) {
    ctl.lock = true;
    stickReset();
    wEl.value = 0; wv.textContent = '0'; ctl.w = 0;
    stopBtn.textContent = '解除急停';
    stopBtn.classList.add('locked');
    fetch('/stop').catch(() => {});
  } else {
    ctl.lock = false;
    stopBtn.textContent = '急 停';
    stopBtn.classList.remove('locked');
    fetch('/go').catch(() => {});
  }
});

/* ---- 电脑键盘 WASD：W/S 前后、A/D 平移、Q/E 自转、空格 停 ---- */
const kbDown = new Set();
let kbUsed = false;            /* 当前是否由键盘接管 */
function kbApply() {
  if (ctl.lock) { kbDown.clear(); return; }
  const kx = (kbDown.has('KeyW') ? 1 : 0) - (kbDown.has('KeyS') ? 1 : 0);
  const ky = (kbDown.has('KeyA') ? 1 : 0) - (kbDown.has('KeyD') ? 1 : 0);
  const kw = (kbDown.has('KeyQ') ? 1 : 0) - (kbDown.has('KeyE') ? 1 : 0);
  if (kx || ky || kw) {
    kbUsed = true;
    let vx = kx, vy = ky;
    const len = Math.hypot(vx, vy);           /* 斜着走（如 W+D）合速度归一化到 1 */
    if (len > 1) { vx /= len; vy /= len; }
    ctl.vx = vx; ctl.vy = vy; ctl.w = kw;
    wEl.value = kw * 100; wv.textContent = kw * 100;
    const R = stick.clientWidth / 2;
    knob.style.transform = 'translate(calc(-50% + ' + (-vy * R) + 'px),calc(-50% + ' + (-vx * R) + 'px))';
  } else if (kbUsed) {
    kbUsed = false;
    ctl.vx = 0; ctl.vy = 0; ctl.w = 0;
    wEl.value = 0; wv.textContent = 0;
    if (pid === null) knob.style.transform = 'translate(-50%,-50%)';
  }
}
window.addEventListener('keydown', e => {
  if (e.code === 'Space') {                    /* 空格 = 立刻停车（清掉所有方向键状态） */
    e.preventDefault();
    kbDown.clear(); kbUsed = true; kbApply();
    return;
  }
  if (e.code === 'KeyW' || e.code === 'KeyS' || e.code === 'KeyA' || e.code === 'KeyD' ||
      e.code === 'KeyQ' || e.code === 'KeyE') {
    e.preventDefault();
    if (e.repeat) return;
    kbDown.add(e.code);
    kbApply();
  }
});
window.addEventListener('keyup', e => { if (kbDown.delete(e.code)) kbApply(); });
window.addEventListener('blur', () => { kbDown.clear(); kbApply(); });

/* ---- 舵机滑条 ---- */
const sv = [90, 90, 90, 90];
let lastSv = 0;
function sendServo() {
  const now = Date.now();
  if (now - lastSv < 50) return;
  lastSv = now;
  fetch('/s?a0=' + sv[0] + '&a1=' + sv[1] + '&a2=' + sv[2] + '&a3=' + sv[3]).catch(() => {});
}
for (let i = 0; i < 4; i++) {
  const r = document.getElementById('r' + i);
  const v = document.getElementById('v' + i);
  r.addEventListener('input', () => { sv[i] = +r.value; v.textContent = r.value; sendServo(); });
}

/* ---- 25Hz 发指令 + 收四轮速度 ---- */
const dotM = document.getElementById('dotM'), dotP = document.getElementById('dotP');
const txtM = document.getElementById('txtM'), txtP = document.getElementById('txtP');
let fails = 0;

function showSpeeds(s) {
  for (let i = 0; i < 4; i++) {
    const mm = s[i] | 0;
    document.getElementById('n' + i).textContent = mm + ' mm/s';
    const f = document.getElementById('f' + i);
    const pct = Math.min(50, Math.abs(mm) / 600 * 50);
    if (mm >= 0) { f.classList.remove('neg'); f.style.left = '50%'; f.style.width = pct + '%'; }
    else { f.classList.add('neg'); f.style.left = (50 - pct) + '%'; f.style.width = pct + '%'; }
  }
  document.getElementById('txtCmd').textContent =
    '指令 ' + ctl.vx.toFixed(2) + ' / ' + ctl.vy.toFixed(2) + ' / ' + (ctl.lock ? 0 : ctl.w).toFixed(2);
}

async function loop() {
  try {
    const r = await fetch('/d?vx=' + ctl.vx.toFixed(3) + '&vy=' + ctl.vy.toFixed(3) +
                          '&w=' + ctl.w.toFixed(3), {cache: 'no-store'});
    const j = await r.json();
    fails = 0;
    dotM.className = 'dot ' + (j.on ? 'ok' : 'bad');
    txtM.textContent = '驱动模块 ' + (j.on ? '在线' : '未连接');
    dotP.className = 'dot ' + (j.pca ? 'ok' : 'bad');
    txtP.textContent = '舵机板 ' + (j.pca ? '在线' : '未接');
    showSpeeds(j.s);
  } catch (e) {
    fails++;
    if (fails > 3) {
      dotM.className = 'dot bad'; txtM.textContent = '驱动模块 掉线';
      dotP.className = 'dot bad'; txtP.textContent = '舵机板 --';
      showSpeeds([0, 0, 0, 0]);
    }
  }
  setTimeout(loop, 40);
}
loop();
</script>
</body>
</html>
)rawliteral";

/* ======================= 松甲四路驱动模块 ======================= */
static float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

/* 下发配置：$MOTOR_4CH_SET:0!（520 电机）、编码器极性 0、轮径/线数/减速比 */
static void motorSendConfig(void)
{
    Serial2.print("$MOTOR_4CH_SET:0!");
    delay(15);                      /* 命令间隔必须≥10ms：5ms 会让模块来不及回 ACK、解析错位后不再回包 */
    Serial2.print("$MOTOR_4CH_SET_ENCPDER_POLARITY:0!");
    delay(15);
    Serial2.printf("$MOTOR_PARAM:%d,%d,%d!", PARAM_WHEEL_CM, ENC_LINES, GEAR_RATIO);
    delay(10);
}

/* 斜坡一步：cur 每次最多向 target 靠近 step */
static float rampStep(float cur, float target, float step)
{
    float d = target - cur;

    if (d >  step) d =  step;
    if (d < -step) d = -step;
    return cur + d;
}

/* 50ms 一帧：指令斜坡 -> 麦轮逆运动学 -> $Car:fl,fr,rl,rr!（闭环，单位 m/s） */
static void motorSendCar(void)
{
    uint32_t now = millis();
    float tvx = g_vx, tvy = g_vy, tw = g_w;

    /* 急停或网页断连：四轮归零 */
    if (g_lock || (now - g_last_cmd > CMD_TIMEOUT_MS))
    {
        tvx = 0; tvy = 0; tw = 0;
    }
    tvx *= g_gear; tvy *= g_gear; tw *= g_gear;

    /* 指令斜坡（同 C8T6 的 1.2/s）：连续平滑加减速 */
    uint32_t dt = now - g_ramp_tick;
    if (dt > 100) dt = 20;
    if (dt > 0)
    {
        g_ramp_tick = now;
        float step = CTRL_ACCEL_PER_S * ((float)dt / 1000.0f);
        g_vx_now = rampStep(g_vx_now, tvx, step);
        g_vy_now = rampStep(g_vy_now, tvy, step);
        g_w_now  = rampStep(g_w_now,  tw,  step);
    }
    float vx = g_vx_now, vy = g_vy_now, w = g_w_now;
#if WIRING_FLIP_VY_W
    vy = -vy;                   /* 插头镜像 A↔B、C↔D 未对调时：平移/自转取反 */
    w = -w;
#endif

    float fl = vx - vy - w;      /* A 左前 */
    float fr = vx + vy + w;      /* B 右前 */
    float rl = vx + vy - w;      /* C 左后 */
    float rr = vx - vy + w;      /* D 右后 */

    /* 超过 1 就四轮等比缩小，方向不变、不超速 */
    float m = fabsf(fl);
    if (fabsf(fr) > m) m = fabsf(fr);
    if (fabsf(rl) > m) m = fabsf(rl);
    if (fabsf(rr) > m) m = fabsf(rr);
    if (m > 1.0f) { fl /= m; fr /= m; rl /= m; rr /= m; }

    float k = MAX_MPS * CMD_CAL;
    fl = clampf(fl * k, -1.0f, 1.0f);
    fr = clampf(fr * k, -1.0f, 1.0f);
    rl = clampf(rl * k, -1.0f, 1.0f);
    rr = clampf(rr * k, -1.0f, 1.0f);

    Serial2.printf("$Car:%.3f,%.3f,%.3f,%.3f!", fl, fr, rl, rr);
}

/* 处理一行回包：$MOTOR_4CH_Encoder_20ms:a,b,c,d! */
static void motorHandleLine(const char *line)
{
    static const char kPrefix[] = "$MOTOR_4CH_Encoder_20ms:";
    int v0, v1, v2, v3;

    if (strncmp(line, kPrefix, sizeof(kPrefix) - 1) != 0) return;
    if (sscanf(line + sizeof(kPrefix) - 1, "%d,%d,%d,%d", &v0, &v1, &v2, &v3) != 4) return;

    /* 模块刚上电/掉线重连（超过 500ms 没回包）：补发一次配置 */
    if (g_last_rx == 0 || (millis() - g_last_rx) > 500)
    {
        g_cfg_pending = true;
    }
    g_enc[0] = (int16_t)v0;
    g_enc[1] = (int16_t)v1;
    g_enc[2] = (int16_t)v2;
    g_enc[3] = (int16_t)v3;
    for (uint8_t i = 0; i < 4; i++)
    {
        g_spd[i] = (float)g_enc[i] * COUNT_TO_MPS;
    }
    g_last_rx = millis();
    g_motorOn = true;
}

/* 读 Serial2 字节流，按 $ ... ! 攒成一行 */
static void motorPoll(void)
{
    while (Serial2.available())
    {
        char c = (char)Serial2.read();

        if (c == '$')
        {
            rxLen = 0;
            rxIn = true;
            rxBuf[rxLen++] = c;
        }
        else if (rxIn)
        {
            if (c == '!')
            {
                rxIn = false;
                rxBuf[rxLen] = '\0';
                motorHandleLine(rxBuf);
            }
            else if (c == '\r' || c == '\n')
            {
                /* 忽略换行 */
            }
            else if (rxLen < sizeof(rxBuf) - 2)
            {
                rxBuf[rxLen++] = c;
            }
            else
            {
                rxIn = false;    /* 太长，丢掉重找 '$' */
            }
        }
    }
}

/* ======================= PCA9685 舵机板（可选） ======================= */
static bool pcaWrite(uint8_t reg, uint8_t val)
{
    Wire.beginTransmission(PCA_ADDR);
    Wire.write(reg);
    Wire.write(val);
    return Wire.endTransmission() == 0;
}

static void pcaSetAngle(uint8_t ch, int deg)
{
    if (deg < 0) deg = 0;
    if (deg > 180) deg = 180;

    /* 0~180 度 -> 550~2450us -> 12 位计数（50Hz 周期 20000us） */
    float pulse = 550.0f + deg * (2450.0f - 550.0f) / 180.0f;
    uint16_t off = (uint16_t)(pulse * 4096.0f / 20000.0f + 0.5f);

    Wire.beginTransmission(PCA_ADDR);
    Wire.write((uint8_t)(0x06 + 4 * ch));
    Wire.write((uint8_t)0);
    Wire.write((uint8_t)0);
    Wire.write((uint8_t)(off & 0xFF));
    Wire.write((uint8_t)(off >> 8));
    Wire.endTransmission();
}

static bool pcaInit(void)
{
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);

    Wire.beginTransmission(PCA_ADDR);
    if (Wire.endTransmission() != 0)
    {
        return false;               /* 没接舵机板 */
    }

    pcaWrite(0x00, 0x00);           /* MODE1 正常模式 */
    pcaWrite(0x00, 0x10);           /* 睡眠，才能改 PRESCALE */
    pcaWrite(0xFE, 121);            /* 25MHz / (4096 × 50Hz) - 1 = 121 */
    pcaWrite(0x00, 0x00);           /* 唤醒 */
    delay(2);
    pcaWrite(0x00, 0xA1);           /* RESTART + 自动递增 + allcall */
    pcaWrite(0x01, 0x04);           /* MODE2：推挽输出 */

    for (uint8_t ch = 0; ch < 4; ch++)
    {
        pcaSetAngle(ch, 90);
    }
    return true;
}

/* ======================= HTTP 处理 ======================= */
static void handleRoot(void)
{
    server.send_P(200, "text/html", PAGE);
}

static void handlePing(void)
{
    server.send(200, "text/plain", "pong");
}

/* /d?vx=&vy=&w=   网页 25Hz 调；返回四轮速度和在线状态 */
static void handleDrive(void)
{
    if (!g_lock)
    {
        if (server.hasArg("vx")) g_vx = clampf(server.arg("vx").toFloat(), -1.0f, 1.0f);
        if (server.hasArg("vy")) g_vy = clampf(server.arg("vy").toFloat(), -1.0f, 1.0f);
        if (server.hasArg("w"))  g_w  = clampf(server.arg("w").toFloat(), -1.0f, 1.0f);
        g_last_cmd = millis();
    }

    bool on = g_motorOn && (millis() - g_last_rx < 500);
    char json[128];
    snprintf(json, sizeof(json),
             "{\"ok\":1,\"lock\":%d,\"gear\":%d,\"on\":%d,\"pca\":%d,\"s\":[%d,%d,%d,%d]}",
             g_lock ? 1 : 0, (int)(g_gear * 100 + 0.5f), on ? 1 : 0, g_pca ? 1 : 0,
             (int)(g_spd[0] * 1000.0f), (int)(g_spd[1] * 1000.0f),
             (int)(g_spd[2] * 1000.0f), (int)(g_spd[3] * 1000.0f));
    server.send(200, "application/json", json);
}

/* /g?g=60   速度档 10~100 */
static void handleGear(void)
{
    if (server.hasArg("g"))
    {
        int g = server.arg("g").toInt();
        if (g < 10) g = 10;
        if (g > 100) g = 100;
        g_gear = g / 100.0f;
    }
    server.send(200, "text/plain", "ok");
}

/* /stop 急停并锁定，/go 解除 */
static void handleStop(void)
{
    g_lock = true;
    g_vx = 0; g_vy = 0; g_w = 0;
    server.send(200, "text/plain", "stopped");
}

static void handleGo(void)
{
    g_lock = false;
    g_last_cmd = millis();
    server.send(200, "text/plain", "ok");
}

/* /s?a0=&a1=&a2=&a3=   舵机角度 0~180 */
static void handleServo(void)
{
    for (uint8_t i = 0; i < 4; i++)
    {
        char key[3];
        key[0] = 'a';
        key[1] = (char)('0' + i);
        key[2] = '\0';
        if (server.hasArg(key))
        {
            int v = server.arg(key).toInt();
            if (v < 0) v = 0;
            if (v > 180) v = 180;
            g_servo[i] = v;
            if (g_pca) pcaSetAngle(i, v);
        }
    }
    server.send(200, "text/plain", g_pca ? "ok" : "no pca");
}

/* ======================= 初始化 ======================= */
void setup(void)
{
    Serial.begin(115200);           /* USB 串口监视器 115200 */
    delay(200);

    /* UART2 接松甲模块：GPIO13=RX <- 模块 TX，GPIO14=TX -> 模块 RX */
    Serial2.begin(115200, SERIAL_8N1, PIN_MOTOR_RX, PIN_MOTOR_TX);
    delay(50);
    motorSendConfig();
    delay(100);                     /* 等模块把配置 ACK 回完，再进主循环发 $Car/READ */
    Serial.println("motor4ch config sent");

    g_pca = pcaInit();
    Serial.printf("PCA9685 %s\n", g_pca ? "OK" : "not found");

    WiFi.softAP(AP_SSID, AP_PASS);
    delay(100);
    Serial.print("AP SSID: ");
    Serial.println(AP_SSID);
    Serial.print("AP IP  : ");
    Serial.println(WiFi.softAPIP());

    server.on("/", handleRoot);
    server.on("/ping", handlePing);
    server.on("/d", handleDrive);
    server.on("/g", handleGear);
    server.on("/stop", handleStop);
    server.on("/go", handleGo);
    server.on("/s", handleServo);
    server.begin();
    Serial.println("HTTP server started");
}

/* ======================= 主循环 ======================= */
void loop(void)
{
    static uint32_t t_car = 0;
    static uint32_t t_enc = 0;
    static uint32_t t_log = 0;
    uint32_t now = millis();

    server.handleClient();
    motorPoll();

    /* 模块上线/重连：把电机类型、编码器极性、参数补发一遍（防上电顺序错过） */
    if (g_cfg_pending)
    {
        g_cfg_pending = false;
        motorSendConfig();
    }

    if (now - t_car >= MOTOR_CAR_PERIOD_MS)
    {
        t_car = now;
        motorSendCar();
    }

    if (now - t_enc >= 100)
    {
        t_enc = now;
        Serial2.print("$MOTOR_4CH_READ:encoder_20ms!");
        if (g_last_rx == 0 || now - g_last_rx > 500)
        {
            g_motorOn = false;
        }
    }

    if (now - t_log >= 1000)
    {
        t_log = now;
        Serial.printf("cmd=%.2f,%.2f,%.2f gear=%d lock=%d spd(mm/s)=%d,%d,%d,%d clients=%d\n",
                      g_vx, g_vy, g_w, (int)(g_gear * 100 + 0.5f), g_lock ? 1 : 0,
                      (int)(g_spd[0] * 1000.0f), (int)(g_spd[1] * 1000.0f),
                      (int)(g_spd[2] * 1000.0f), (int)(g_spd[3] * 1000.0f),
                      WiFi.softAPgetStationNum());
    }
}
