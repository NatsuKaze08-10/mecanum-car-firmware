// MIDTERM NO-ENCODER MODE: wheels use open-loop PWM. Encoder pins are reserved for later upgrade.  
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <math.h>

// ===================== Wi-Fi =====================
constexpr char AP_SSID[] = "MecanumCar";
constexpr char AP_PASS[] = "12345678";

// ===================== TB6612 wheel pins =====================
constexpr int FL_PWM = 4;
constexpr int FL_IN1 = 5;
constexpr int FL_IN2 = 6;

constexpr int RL_PWM = 17;
constexpr int RL_IN1 = 18;
constexpr int RL_IN2 = 21;

constexpr int FR_PWM = 7;
constexpr int FR_IN1 = 15;
constexpr int FR_IN2 = 16;

constexpr int RR_PWM = 38;
constexpr int RR_IN1 = 39;
constexpr int RR_IN2 = 40;

// Change only the wheel that turns the wrong way.
constexpr bool FL_INVERT = false;
constexpr bool FR_INVERT = false;
constexpr bool RL_INVERT = false;
constexpr bool RR_INVERT = false;

constexpr int MOTOR_PWM_FREQ = 20000;
constexpr int MOTOR_PWM_RES = 8;
constexpr int MAX_WHEEL_DUTY = 180;
constexpr uint32_t CMD_TIMEOUT_MS = 500;
constexpr uint32_t LOOP_DELAY_MS = 20;

// ===================== 35KG servo =====================
// Signal: orange/yellow wire -> GPIO14.
// Power: red -> independent 5V/6V high-current BEC, NOT ESP32 3.3V/5V.
// Ground: brown/black -> common GND.
constexpr int SERVO_PIN = 14;
constexpr int SERVO_PWM_FREQ = 50;
constexpr int SERVO_PWM_RES = 16;
constexpr int SERVO_MIN_US = 600;
constexpr int SERVO_MAX_US = 2400;
constexpr int SERVO_MIN_DEG = 10;
constexpr int SERVO_MAX_DEG = 170;
constexpr int SERVO_DEFAULT_DEG = 90;

struct Motor {
  int pwm;
  int in1;
  int in2;
  bool invert;
};

const Motor FL{FL_PWM, FL_IN1, FL_IN2, FL_INVERT};
const Motor FR{FR_PWM, FR_IN1, FR_IN2, FR_INVERT};
const Motor RL{RL_PWM, RL_IN1, RL_IN2, RL_INVERT};
const Motor RR{RR_PWM, RR_IN1, RR_IN2, RR_INVERT};

WebServer server(80);

float targetForward = 0.0f;
float targetRight = 0.0f;
float targetRotate = 0.0f;
float speedScale = 0.60f;
int servoAngle = SERVO_DEFAULT_DEG;
uint32_t lastCommandMs = 0;

const char PAGE[] PROGMEM = R"rawliteral(
<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no,viewport-fit=cover">
<meta name="theme-color" content="#070b10">
<title>麦轮机械臂遥控</title>
<style>
  :root { color-scheme: dark; --blue:#4c9cff; --blue2:#216fe0; --red:#e43b3b; --green:#73e6a0; }
  * { box-sizing: border-box; }
  html, body { margin:0; width:100%; height:100%; overflow:hidden; overscroll-behavior:none; }
  body {
    background:
      radial-gradient(circle at 18% 10%, rgba(55,117,200,.22), transparent 35%),
      radial-gradient(circle at 88% 88%, rgba(20,92,190,.16), transparent 34%),
      linear-gradient(135deg,#0c1420 0%,#070b10 55%,#0b1119 100%);
    color:#f4f7fb;
    font-family:system-ui,-apple-system,"Segoe UI","Microsoft YaHei",sans-serif;
    user-select:none; -webkit-user-select:none; touch-action:none;
  }
  button, input { font:inherit; }
  button { touch-action:none; -webkit-tap-highlight-color:transparent; }
  .app {
    height:100vh; height:100dvh;
    padding:max(8px,env(safe-area-inset-top)) max(10px,env(safe-area-inset-right)) max(8px,env(safe-area-inset-bottom)) max(10px,env(safe-area-inset-left));
    display:grid; grid-template-rows:auto minmax(0,1fr) auto; gap:8px;
  }
  .hud { display:flex; align-items:center; gap:10px; min-height:48px; }
  .brand { display:flex; align-items:center; gap:8px; font-weight:800; letter-spacing:.7px; font-size:clamp(14px,2.1vw,21px); white-space:nowrap; }
  .brand small { color:#8294aa; font-weight:600; letter-spacing:.2px; }
  .status { display:flex; align-items:center; gap:7px; padding:7px 11px; border-radius:999px; background:rgba(20,52,34,.7); color:var(--green); font-size:12px; white-space:nowrap; }
  .status::before { content:""; width:7px; height:7px; border-radius:50%; background:currentColor; box-shadow:0 0 10px currentColor; }
  .status.bad { background:rgba(60,18,18,.75); color:#ff9e9e; }
  .spacer { flex:1; }
  .angle-chip { padding:7px 11px; border-radius:12px; background:rgba(255,255,255,.055); color:#9fb2ca; font-size:12px; white-space:nowrap; }
  .angle-chip b { color:#fff; font-size:15px; }
  .hud-button { border:1px solid rgba(255,255,255,.12); background:rgba(255,255,255,.06); color:#dce7f5; border-radius:12px; padding:9px 12px; cursor:pointer; }
  #stop {
    border:0; border-radius:15px; padding:0 22px; height:46px; min-width:92px;
    background:linear-gradient(180deg,#ef5252,#a81c1c); color:#fff; font-weight:900;
    font-size:18px; letter-spacing:2px; box-shadow:0 8px 22px rgba(190,30,30,.3);
  }
  #stop:active { transform:scale(.96); filter:brightness(.9); }
  .stage { display:grid; grid-template-columns:minmax(0,1.55fr) minmax(260px,.85fr); gap:10px; min-width:0; min-height:0; }
  .drive-pad {
    min-width:0; min-height:0; position:relative; overflow:hidden;
    border:1px solid rgba(255,255,255,.08); border-radius:24px;
    background:rgba(255,255,255,.025);
    display:flex; align-items:center; justify-content:center;
    box-shadow:inset 0 0 50px rgba(0,0,0,.2);
  }
  .drive-hint { position:absolute; left:50%; bottom:9px; transform:translateX(-50%); color:#71839a; font-size:11px; white-space:nowrap; }
  #joy {
    width:min(42vw,72vh,410px); max-width:calc(100% - 26px); aspect-ratio:1;
    border-radius:50%; position:relative; touch-action:none;
    background:radial-gradient(circle,rgba(58,126,210,.18),rgba(255,255,255,.025) 60%,rgba(255,255,255,.01));
    border:2px solid rgba(92,158,246,.28);
    box-shadow:inset 0 0 45px rgba(0,0,0,.34),0 16px 44px rgba(0,0,0,.23);
  }
  #joy::before, #joy::after { content:""; position:absolute; background:rgba(255,255,255,.075); }
  #joy::before { width:1px; height:86%; left:50%; top:7%; }
  #joy::after { height:1px; width:86%; top:50%; left:7%; }
  #knob {
    width:31%; aspect-ratio:1; border-radius:50%; position:absolute; left:34.5%; top:34.5%;
    background:radial-gradient(circle at 35% 30%,#9dceff,#2475df 55%,#15447f);
    box-shadow:0 0 26px rgba(73,155,255,.7),inset 0 -8px 18px rgba(0,0,0,.25);
    pointer-events:none; will-change:transform;
  }
  .axis { position:absolute; color:#8194ad; font-size:11px; pointer-events:none; }
  .axis.up { left:50%; top:9px; transform:translateX(-50%); }
  .axis.down { left:50%; bottom:9px; transform:translateX(-50%); }
  .axis.left { left:11px; top:50%; transform:translateY(-50%); }
  .axis.right { right:11px; top:50%; transform:translateY(-50%); }
  .right-panel { display:grid; grid-template-rows:minmax(0,1.05fr) minmax(94px,.95fr); gap:10px; min-width:0; min-height:0; }
  .servo-card {
    border:1px solid rgba(255,255,255,.1); border-radius:22px; padding:12px 14px;
    background:linear-gradient(150deg,rgba(45,92,145,.2),rgba(255,255,255,.035));
    display:flex; flex-direction:column; justify-content:center; min-height:0;
  }
  .servo-title { display:flex; align-items:center; justify-content:space-between; gap:10px; margin-bottom:5px; }
  .servo-title span { color:#9fb2ca; font-size:12px; }
  .servo-title strong { font-size:clamp(25px,4.2vw,42px); color:#fff; font-variant-numeric:tabular-nums; }
  .servo-title strong small { color:#89a2bd; font-size:12px; font-weight:600; }
  input[type=range] {
    width:100%; appearance:none; -webkit-appearance:none; height:8px; border-radius:999px;
    background:linear-gradient(90deg,#2878e5,#72bbff); outline:none; margin:8px 0 6px;
  }
  input[type=range]::-webkit-slider-thumb {
    appearance:none; -webkit-appearance:none; width:28px; height:28px; border-radius:50%;
    background:#fff; border:5px solid #2f83ee; box-shadow:0 0 15px rgba(71,154,255,.75);
  }
  input[type=range]::-moz-range-thumb { width:20px; height:20px; border-radius:50%; background:#fff; border:5px solid #2f83ee; }
  .angle-actions { display:grid; grid-template-columns:1fr 1fr; gap:8px; }
  .angle-actions button {
    border:1px solid rgba(255,255,255,.11); border-radius:12px; background:rgba(255,255,255,.055);
    color:#d8e6f5; padding:8px 0; font-weight:700;
  }
  .turn-grid { display:grid; grid-template-columns:1fr 1fr; gap:10px; min-height:0; }
  .turn {
    border:1px solid rgba(255,255,255,.11); border-radius:22px;
    background:linear-gradient(180deg,rgba(255,255,255,.085),rgba(255,255,255,.035));
    color:#f0f5fb; display:flex; flex-direction:column; align-items:center; justify-content:center; gap:2px;
    font-size:clamp(30px,5vw,48px); line-height:1;
  }
  .turn small { font-size:13px; color:#a6b8cc; letter-spacing:2px; }
  .turn.active { background:linear-gradient(180deg,#2879da,#174a8f); border-color:#69b5ff; box-shadow:0 0 26px rgba(55,139,255,.35); }
  .speed-bar {
    display:grid; grid-template-columns:auto minmax(0,1fr) auto; gap:12px; align-items:center;
    padding:8px 14px; border:1px solid rgba(255,255,255,.08); border-radius:18px;
    background:rgba(255,255,255,.035); min-height:54px;
  }
  .speed-label { color:#93a6bc; font-size:12px; white-space:nowrap; }
  .speed-label strong { color:#fff; font-size:18px; margin-left:7px; font-variant-numeric:tabular-nums; }
  .speed-tip { color:#6e8096; font-size:11px; white-space:nowrap; }
  .portrait-hint { display:none; }
  @media (orientation:portrait) {
    .stage { grid-template-columns:1fr; grid-template-rows:minmax(0,1fr) auto; }
    .right-panel { grid-template-columns:1.15fr 1fr; grid-template-rows:auto; }
    .turn-grid { min-height:122px; }
    #joy { width:min(78vw,48vh,390px); }
    .speed-tip { display:none; }
    .portrait-hint {
      display:block; position:fixed; left:50%; top:6px; transform:translateX(-50%);
      padding:5px 12px; border-radius:999px; background:rgba(255,184,77,.15);
      border:1px solid rgba(255,184,77,.35); color:#ffd18a; font-size:11px; z-index:9; pointer-events:none;
    }
  }
  @media (max-height:520px) and (orientation:landscape) {
    .app { gap:6px; padding-top:6px; padding-bottom:6px; }
    .hud { min-height:40px; }
    #stop { height:40px; min-width:82px; font-size:16px; }
    .hud-button { padding:7px 10px; }
    .drive-pad, .servo-card, .turn { border-radius:18px; }
    .speed-bar { min-height:46px; padding:4px 12px; }
    .servo-title strong { font-size:28px; }
    .drive-hint { display:none; }
  }
</style>
</head>
<body>
<div class="app">
  <header class="hud">
    <div class="brand">MECANUM <small>4WD</small></div>
    <div id="status" class="status">连接中</div>
    <div class="angle-chip">转台 <b id="angleTop">90°</b></div>
    <div class="spacer"></div>
    <button id="fullscreen" class="hud-button" type="button">全屏</button>
    <button id="stop" type="button">急停</button>
  </header>

  <main class="stage">
    <section class="drive-pad">
      <div id="joy">
        <div class="axis up">前进</div>
        <div class="axis down">后退</div>
        <div class="axis left">左移</div>
        <div class="axis right">右移</div>
        <div id="knob"></div>
      </div>
      <div class="drive-hint">左摇杆：前进 / 后退 / 平移</div>
    </section>

    <aside class="right-panel">
      <section class="servo-card">
        <div class="servo-title">
          <span>顶部机械臂转台</span>
          <strong><span id="angleValue">90</span><small>°</small></strong>
        </div>
        <input id="angleRange" type="range" min="10" max="170" step="1" value="90" aria-label="舵机角度">
        <div class="angle-actions">
          <button id="angleMinus" type="button">−5°</button>
          <button id="anglePlus" type="button">+5°</button>
        </div>
      </section>

      <div class="turn-grid">
        <button id="turnLeft" class="turn" type="button">↺<small>左转</small></button>
        <button id="turnRight" class="turn" type="button">↻<small>右转</small></button>
      </div>
    </aside>
  </main>

  <footer class="speed-bar">
    <div class="speed-label">轮速<strong id="speedValue">60%</strong></div>
    <input id="speedRange" type="range" min="20" max="100" step="5" value="60" aria-label="轮速">
    <div class="speed-tip">松开自动停 · 断连 500ms 自动停车</div>
  </footer>
</div>
<div class="portrait-hint">建议横屏使用 · 点“全屏”</div>

<script>
(() => {
  const joy = document.getElementById('joy');
  const knob = document.getElementById('knob');
  const statusEl = document.getElementById('status');
  const turnLeft = document.getElementById('turnLeft');
  const turnRight = document.getElementById('turnRight');
  const stopBtn = document.getElementById('stop');
  const fullscreenBtn = document.getElementById('fullscreen');
  const angleRange = document.getElementById('angleRange');
  const angleValue = document.getElementById('angleValue');
  const angleTop = document.getElementById('angleTop');
  const speedRange = document.getElementById('speedRange');
  const speedValue = document.getElementById('speedValue');

  let x = 0, y = 0, r = 0;
  let speed = Number(localStorage.getItem('mecanumSpeed') || 60);
  let angle = 90;
  let joyPointer = null, turnPointer = null;
  let sending = false, servoBusy = false, servoTimer = null;
  let lastOk = 0;

  speed = Math.max(20, Math.min(100, speed));
  speedRange.value = speed;
  speedValue.textContent = speed + '%';

  const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
  const dead = v => Math.abs(v) < 0.07 ? 0 : v;

  function drawKnob(dx, dy) { knob.style.transform = `translate(${dx}px,${dy}px)`; }

  function updateJoy(e) {
    const box = joy.getBoundingClientRect();
    const cx = box.left + box.width / 2;
    const cy = box.top + box.height / 2;
    let dx = e.clientX - cx;
    let dy = e.clientY - cy;
    const max = box.width * 0.35;
    const len = Math.hypot(dx, dy);
    if (len > max) { dx = dx * max / len; dy = dy * max / len; }
    x = dead(clamp(dx / max, -1, 1));
    y = dead(clamp(-dy / max, -1, 1));
    drawKnob(dx, dy);
  }

  function releaseJoy() {
    joyPointer = null;
    x = 0; y = 0;
    drawKnob(0, 0);
    send();
  }

  joy.addEventListener('pointerdown', e => {
    e.preventDefault();
    joyPointer = e.pointerId;
    joy.setPointerCapture(e.pointerId);
    updateJoy(e); send();
  });
  joy.addEventListener('pointermove', e => {
    if (e.pointerId !== joyPointer) return;
    e.preventDefault();
    updateJoy(e); send();
  });
  joy.addEventListener('pointerup', e => { if (e.pointerId === joyPointer) releaseJoy(); });
  joy.addEventListener('pointercancel', releaseJoy);
  joy.addEventListener('lostpointercapture', releaseJoy);

  function bindTurn(btn, value) {
    const release = e => {
      if (turnPointer !== null && e && e.pointerId !== turnPointer) return;
      turnPointer = null; btn.classList.remove('active'); r = 0; send();
    };
    btn.addEventListener('pointerdown', e => {
      e.preventDefault(); turnPointer = e.pointerId;
      btn.setPointerCapture(e.pointerId); btn.classList.add('active');
      r = value; send();
    });
    btn.addEventListener('pointerup', release);
    btn.addEventListener('pointercancel', release);
    btn.addEventListener('lostpointercapture', release);
    btn.addEventListener('contextmenu', e => e.preventDefault());
  }
  bindTurn(turnLeft, 1);
  bindTurn(turnRight, -1);

  function setAngleDisplay(v) {
    angle = clamp(Math.round(v), 10, 170);
    angleRange.value = angle;
    angleValue.textContent = angle;
    angleTop.textContent = angle + '°';
  }

  function queueServo(v) {
    setAngleDisplay(v);
    clearTimeout(servoTimer);
    servoTimer = setTimeout(sendServo, 60);
  }

  async function sendServo() {
    if (servoBusy) return;
    servoBusy = true;
    try {
      const res = await fetch('/servo?angle=' + angle, { cache: 'no-store' });
      if (!res.ok) throw new Error('servo');
    } catch (_) {}
    finally { servoBusy = false; }
  }

  angleRange.addEventListener('input', e => queueServo(e.target.value));
  document.getElementById('angleMinus').addEventListener('click', () => queueServo(angle - 5));
  document.getElementById('anglePlus').addEventListener('click', () => queueServo(angle + 5));

  speedRange.addEventListener('input', e => {
    speed = Number(e.target.value);
    speedValue.textContent = speed + '%';
    localStorage.setItem('mecanumSpeed', String(speed));
    send();
  });

  async function send() {
    if (sending) return;
    sending = true;
    const started = performance.now();
    try {
      const q = new URLSearchParams({
        x: x.toFixed(3), y: y.toFixed(3), r: r.toFixed(3),
        s: (speed / 100).toFixed(2)
      });
      const res = await fetch('/cmd?' + q.toString(), { cache: 'no-store' });
      if (!res.ok) throw new Error('cmd');
      lastOk = Date.now();
      const ms = Math.max(1, Math.round(performance.now() - started));
      statusEl.textContent = '在线 ' + ms + 'ms';
      statusEl.classList.remove('bad');
    } catch (_) {
      if (Date.now() - lastOk > 1200) {
        statusEl.textContent = '连接断开';
        statusEl.classList.add('bad');
      }
    } finally { sending = false; }
  }

  async function stopNow() {
    x = 0; y = 0; r = 0;
    drawKnob(0, 0);
    turnLeft.classList.remove('active');
    turnRight.classList.remove('active');
    if (navigator.vibrate) navigator.vibrate(35);
    try { await fetch('/stop', { cache: 'no-store' }); } catch (_) {}
  }

  stopBtn.addEventListener('pointerdown', e => { e.preventDefault(); stopNow(); });

  fullscreenBtn.addEventListener('click', async () => {
    try {
      if (document.documentElement.requestFullscreen) await document.documentElement.requestFullscreen();
      if (screen.orientation && screen.orientation.lock) await screen.orientation.lock('landscape');
    } catch (_) {}
  });

  async function syncStatus() {
    try {
      const res = await fetch('/status', { cache: 'no-store' });
      const data = await res.json();
      if (typeof data.angle === 'number') setAngleDisplay(data.angle);
      if (typeof data.speed === 'number') {
        speed = Math.round(clamp(data.speed, .2, 1) * 100);
        speedRange.value = speed; speedValue.textContent = speed + '%';
      }
    } catch (_) {}
  }

  setInterval(send, 80);
  document.addEventListener('visibilitychange', () => { if (document.hidden) stopNow(); });
  window.addEventListener('pagehide', () => {
    x = 0; y = 0; r = 0;
    navigator.sendBeacon('/stop');
  });
  syncStatus();
})();
</script>
</body>
</html>
)rawliteral";

void initMotor(const Motor& motor) {
  pinMode(motor.in1, OUTPUT);
  pinMode(motor.in2, OUTPUT);
  pinMode(motor.pwm, OUTPUT);
  digitalWrite(motor.in1, LOW);
  digitalWrite(motor.in2, LOW);
  bool attached = ledcAttach(motor.pwm, MOTOR_PWM_FREQ, MOTOR_PWM_RES);
  if (!attached) {
    Serial.print("LEDC attach failed on GPIO");
    Serial.println(motor.pwm);
  }
  ledcWrite(motor.pwm, 0);
}

void writeDirection(const Motor& motor, bool forward) {
  // Always drive the low side first so IN1/IN2 can never stay both HIGH.
  if (forward) {
    digitalWrite(motor.in2, LOW);
    digitalWrite(motor.in1, HIGH);
  } else {
    digitalWrite(motor.in1, LOW);
    digitalWrite(motor.in2, HIGH);
  }
}

void setMotor(const Motor& motor, float value) {
  value = constrain(value, -1.0f, 1.0f);
  int duty = (int)(fabsf(value) * MAX_WHEEL_DUTY * speedScale + 0.5f);

  if (duty < 4) {
    ledcWrite(motor.pwm, 0);
    digitalWrite(motor.in1, LOW);
    digitalWrite(motor.in2, LOW);
    return;
  }

  bool forward = value > 0.0f;
  if (motor.invert) forward = !forward;
  writeDirection(motor, forward);
  ledcWrite(motor.pwm, duty);
}

void stopAll() {
  setMotor(FL, 0.0f);
  setMotor(FR, 0.0f);
  setMotor(RL, 0.0f);
  setMotor(RR, 0.0f);
}

void applyMix() {
  // Positive forward: forward, positive right: strafe right,
  // positive rotate: counter-clockwise (turn left).
  float fl = targetForward - targetRight - targetRotate;
  float fr = targetForward + targetRight + targetRotate;
  float rl = targetForward + targetRight - targetRotate;
  float rr = targetForward - targetRight + targetRotate;

  float maxAbs = fmaxf(fmaxf(fabsf(fl), fabsf(fr)), fmaxf(fabsf(rl), fabsf(rr)));
  if (maxAbs > 1.0f) {
    fl /= maxAbs; fr /= maxAbs; rl /= maxAbs; rr /= maxAbs;
  }

  setMotor(FL, fl);
  setMotor(FR, fr);
  setMotor(RL, rl);
  setMotor(RR, rr);
}

void setServoAngle(int angle) {
  servoAngle = constrain(angle, SERVO_MIN_DEG, SERVO_MAX_DEG);
  uint32_t pulseUs = map(servoAngle, 0, 180, SERVO_MIN_US, SERVO_MAX_US);
  uint32_t duty = (pulseUs * 65535UL) / 20000UL;
  ledcWrite(SERVO_PIN, duty);
}

void initServo() {
  ledcAttach(SERVO_PIN, SERVO_PWM_FREQ, SERVO_PWM_RES);
  setServoAngle(SERVO_DEFAULT_DEG);
}

void handleRoot() {
  server.sendHeader("Cache-Control", "no-store");
  server.send_P(200, "text/html; charset=utf-8", PAGE);
}

void handleCommand() {
  targetRight = constrain(server.arg("x").toFloat(), -1.0f, 1.0f);
  targetForward = constrain(server.arg("y").toFloat(), -1.0f, 1.0f);
  targetRotate = constrain(server.arg("r").toFloat(), -1.0f, 1.0f);
  if (server.hasArg("s")) {
    speedScale = constrain(server.arg("s").toFloat(), 0.20f, 1.0f);
  }

  if (fabsf(targetRight) < 0.07f) targetRight = 0.0f;
  if (fabsf(targetForward) < 0.07f) targetForward = 0.0f;
  if (fabsf(targetRotate) < 0.07f) targetRotate = 0.0f;

  lastCommandMs = millis();
  applyMix();
  server.send(200, "text/plain", "ok");
}

void handleServo() {
  if (!server.hasArg("angle")) {
    server.send(400, "text/plain", "missing angle");
    return;
  }
  setServoAngle(server.arg("angle").toInt());
  server.send(200, "application/json", String("{\"angle\":") + servoAngle + "}");
}

void handleStatus() {
  String json = String("{\"angle\":") + servoAngle +
                ",\"speed\":" + String(speedScale, 2) + "}";
  server.send(200, "application/json", json);
}


void handleStop() {
  targetForward = 0.0f;
  targetRight = 0.0f;
  targetRotate = 0.0f;
  lastCommandMs = 0;
  stopAll();
  server.send(200, "text/plain", "stopped");
}

void setup() {
  Serial.begin(115200);
  delay(200);

  initMotor(FL);
  initMotor(FR);
  initMotor(RL);
  initMotor(RR);
  stopAll();
  initServo();

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  WiFi.setSleep(false);

  Serial.println();
  Serial.println("4WD mecanum + 35KG servo web controller");
  Serial.print("Wi-Fi SSID: "); Serial.println(AP_SSID);
  Serial.print("Wi-Fi password: "); Serial.println(AP_PASS);
  Serial.print("Open: http://"); Serial.println(WiFi.softAPIP());
  Serial.print("Servo signal GPIO: "); Serial.println(SERVO_PIN);

  server.on("/", HTTP_GET, handleRoot);
  server.on("/cmd", HTTP_GET, handleCommand);
  server.on("/servo", HTTP_GET, handleServo);
  server.on("/status", HTTP_GET, handleStatus);
  server.on("/stop", HTTP_GET, handleStop);
  server.on("/stop", HTTP_POST, handleStop);
  server.onNotFound([]() { server.send(404, "text/plain", "not found"); });
  server.begin();

  lastCommandMs = millis() - CMD_TIMEOUT_MS;
  stopAll();
}

void loop() {
  server.handleClient();
  if (millis() - lastCommandMs > CMD_TIMEOUT_MS) stopAll();
  delay(LOOP_DELAY_MS);
}
