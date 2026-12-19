// 4WD mecanum controller for ESP32-S3 + 2x TB6612FNG + 35KG servo.
// Wiring must match the wheel wiring table:
//   FL: PWM=GPIO4,  IN1=GPIO5,  IN2=GPIO6   (TB6612 #1 A)
//   RL: PWM=GPIO17, IN1=GPIO18, IN2=GPIO21  (TB6612 #1 B)
//   FR: PWM=GPIO7,  IN1=GPIO15, IN2=GPIO16  (TB6612 #2 A)
//   RR: PWM=GPIO38, IN1=GPIO39, IN2=GPIO40  (TB6612 #2 B)
//   Servo signal: GPIO14
//   FS-iA6B iBUS RX: GPIO47 (Serial1, 115200 8N1)
//
// Control sources:
//   1. Wi-Fi AP + browser joystick (HTTP)
//   2. FS-iA6B iBUS receiver on GPIO47
//   3. USB-CDC serial console (HELP / STATUS / CMD / SERVO / STOP / IBUS)
// When the browser is open and sending commands, it has priority. After the
// browser stops polling, a live iBUS receiver takes over automatically.
//
// Motor mode: locked-antiphase (AO complementary) drive.
//   PWMA/PWMB are held HIGH. IN1/IN2 carry 20 kHz complementary PWM while driving.
//   Stop mode is selectable below (active short brake by default).
// Encoder pins are reserved for a later upgrade and are not used here.
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <math.h>
#include <stdlib.h>
#include <limits.h>
#include <errno.h>
#include <esp_err.h>
#include "driver/mcpwm_prelude.h"

// ===================== Wi-Fi =====================
constexpr char AP_SSID[] = "MecanumCar";
constexpr char AP_PASS[] = "12345678";

// ===================== FS-iA6B iBUS receiver =====================
constexpr int IBUS_RX_PIN = 47;
constexpr uint32_t IBUS_BAUD = 115200;
constexpr uint32_t IBUS_TIMEOUT_MS = 300;
constexpr uint32_t WEB_PRIORITY_MS = 300;
constexpr uint8_t IBUS_FRAME_SIZE = 32;
constexpr uint8_t IBUS_CHANNEL_COUNT = 14;
constexpr int IBUS_CH_STRAFE = 0;   // CH1, right positive
constexpr int IBUS_CH_FORWARD = 1;  // CH2, forward positive
constexpr int IBUS_CH_ROTATE = 3;   // CH4, left positive
constexpr int IBUS_CH_SPEED = 4;    // CH5, 1000..2000 maps to 20%..100%
constexpr int IBUS_CH_SERVO = 5;    // CH6, 1000..2000 maps to 10..170 deg
constexpr float IBUS_MIN_US = 1000.0f;
constexpr float IBUS_MAX_US = 2000.0f;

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

// Set true only for the wheel that turns the wrong way.
constexpr bool FL_INVERT = false;
constexpr bool FR_INVERT = false;
constexpr bool RL_INVERT = false;
constexpr bool RR_INVERT = false;

// One LEDC channel per direction pin, assigned explicitly so allocation is fixed.
constexpr uint8_t FL_CH1 = 0;
constexpr uint8_t FL_CH2 = 1;
constexpr uint8_t FR_CH1 = 2;
constexpr uint8_t FR_CH2 = 3;
constexpr uint8_t RL_CH1 = 4;
constexpr uint8_t RL_CH2 = 5;
constexpr uint8_t RR_CH1 = 6;
constexpr uint8_t RR_CH2 = 7;

constexpr uint32_t MOTOR_PWM_FREQ = 20000;
constexpr uint8_t MOTOR_PWM_RES = 8;
constexpr float MOTOR_STOP_THRESHOLD = 0.03f;
constexpr float INPUT_DEADBAND = 0.07f;
constexpr float MIN_SPEED_SCALE = 0.20f;

// true : TB6612 short brake at stop (IN1=IN2=HIGH, AO1/AO2 and BO1/BO2 driven LOW).
//        Firm stops and stronger automatic 500 ms safety stops.
// false: TB6612 stop/coast (IN1=IN2=LOW, outputs high-impedance, not driven low).
constexpr bool STOP_USE_ACTIVE_BRAKE = true;

// Anti-phase PWM uses the full 8-bit range. speedScale controls the duty difference.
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
  const char* name;
  int pwmPin;
  int in1Pin;
  int in2Pin;
  uint8_t ch1;
  uint8_t ch2;
  bool invert;
  bool attached;
};

Motor FL{"FL", FL_PWM, FL_IN1, FL_IN2, FL_CH1, FL_CH2, FL_INVERT, false};
Motor FR{"FR", FR_PWM, FR_IN1, FR_IN2, FR_CH1, FR_CH2, FR_INVERT, false};
Motor RL{"RL", RL_PWM, RL_IN1, RL_IN2, RL_CH1, RL_CH2, RL_INVERT, false};
Motor RR{"RR", RR_PWM, RR_IN1, RR_IN2, RR_CH1, RR_CH2, RR_INVERT, false};

WebServer server(80);

// Servo uses MCPWM because all 8 LEDC channels are used by the four motors.
mcpwm_timer_handle_t servo_timer = nullptr;
mcpwm_oper_handle_t servo_oper = nullptr;
mcpwm_cmpr_handle_t servo_cmp = nullptr;
mcpwm_gen_handle_t servo_gen = nullptr;

float targetForward = 0.0f;
float targetRight = 0.0f;
float targetRotate = 0.0f;
float speedScale = 1.00f;
int servoAngle = SERVO_DEFAULT_DEG;
uint32_t lastCommandMs = 0;
bool commandActive = false;
uint32_t lastWebCmdMs = 0;

uint8_t ibusBuffer[IBUS_FRAME_SIZE];
uint8_t ibusBufferLen = 0;
uint16_t ibusChannels[IBUS_CHANNEL_COUNT];
uint32_t ibusFrameCount = 0;
uint32_t lastIbusFrameMs = 0;
bool ibusSignalActive = false;
bool ibusDriving = false;

constexpr size_t SERIAL_LINE_MAX = 96;
char serialLine[SERIAL_LINE_MAX];
size_t serialLineLen = 0;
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
    <div class="speed-label">轮速<strong id="speedValue">100%</strong></div>
    <input id="speedRange" type="range" min="20" max="100" step="5" value="100" aria-label="轮速">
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
  let speed = Number(localStorage.getItem('mecanumSpeedAo') || 100);
  let angle = 90;
  let joyPointer = null, turnPointer = null;
  let sending = false;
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

  // Throttle servo updates instead of debouncing them, so the servo follows the
  // slider continuously while dragging. Only one request is in flight and the
  // latest angle is sent again as soon as that request finishes.
  const SERVO_MIN_INTERVAL_MS = 40;
  let servoBusy = false, servoTimer = null;
  let servoDirty = false, lastServoMs = 0;

  function queueServo(v) {
    setAngleDisplay(v);
    requestServoUpdate();
  }

  function requestServoUpdate() {
    if (servoBusy) {
      servoDirty = true;
      return;
    }
    const wait = Math.max(0, SERVO_MIN_INTERVAL_MS - (performance.now() - lastServoMs));
    clearTimeout(servoTimer);
    servoTimer = setTimeout(sendServo, wait);
  }

  async function sendServo() {
    clearTimeout(servoTimer);
    servoTimer = null;
    if (servoBusy) {
      servoDirty = true;
      return;
    }
    servoBusy = true;
    servoDirty = false;
    lastServoMs = performance.now();
    try {
      const res = await fetch('/servo?angle=' + angle, { cache: 'no-store' });
      if (!res.ok) throw new Error('servo');
    } catch (_) {
    } finally {
      servoBusy = false;
      if (servoDirty) requestServoUpdate();
    }
  }

  angleRange.addEventListener('input', e => queueServo(e.target.value));
  angleRange.addEventListener('change', e => queueServo(e.target.value));
  document.getElementById('angleMinus').addEventListener('click', () => queueServo(angle - 5));
  document.getElementById('anglePlus').addEventListener('click', () => queueServo(angle + 5));

  speedRange.addEventListener('input', e => {
    speed = Number(e.target.value);
    speedValue.textContent = speed + '%';
    localStorage.setItem('mecanumSpeedAo', String(speed));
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

bool isValidEsp32S3OutputPin(int pin) {
  // GPIO22-25 do not exist on ESP32-S3. GPIO26-37 are reserved by SPI flash
  // and the octal PSRAM used by this project's build configuration.
  // GPIO0/3/45/46 are strapping pins and GPIO19/20 are the native USB pins
  // used by CDCOnBoot=cdc.
  if (pin < 0 || pin > 48) return false;
  if (pin >= 22 && pin <= 37) return false;
  if (pin == 0 || pin == 3 || pin == 19 || pin == 20 || pin == 45 || pin == 46) return false;
  return true;
}

bool validatePinMap() {
  const int pins[] = {
      FL_PWM, FL_IN1, FL_IN2,
      FR_PWM, FR_IN1, FR_IN2,
      RL_PWM, RL_IN1, RL_IN2,
      RR_PWM, RR_IN1, RR_IN2,
      SERVO_PIN};
  const size_t count = sizeof(pins) / sizeof(pins[0]);

  bool ok = true;
  for (size_t i = 0; i < count; ++i) {
    if (!isValidEsp32S3OutputPin(pins[i])) {
      Serial.printf("ERROR: GPIO%d is not a safe ESP32-S3 output pin\n", pins[i]);
      ok = false;
    }
    for (size_t j = i + 1; j < count; ++j) {
      if (pins[i] == pins[j]) {
        Serial.printf("ERROR: GPIO%d is assigned more than once\n", pins[i]);
        ok = false;
      }
    }
  }
  return ok;
}

bool motorsAreReady() {
  return FL.attached && FR.attached && RL.attached && RR.attached;
}

bool initMotor(Motor& motor) {
  // PWMA/PWMB is held HIGH. IN1/IN2 carry complementary PWM.
  pinMode(motor.pwmPin, OUTPUT);
  digitalWrite(motor.pwmPin, HIGH);
  pinMode(motor.in1Pin, OUTPUT);
  pinMode(motor.in2Pin, OUTPUT);
  digitalWrite(motor.in1Pin, LOW);
  digitalWrite(motor.in2Pin, LOW);

  const bool ok1 = ledcAttachChannel(motor.in1Pin, MOTOR_PWM_FREQ, MOTOR_PWM_RES, motor.ch1);
  const bool ok2 = ledcAttachChannel(motor.in2Pin, MOTOR_PWM_FREQ, MOTOR_PWM_RES, motor.ch2);
  if (!ok1 || !ok2) {
    Serial.printf(
        "ERROR: %s LEDC attach failed (IN1=GPIO%d ch%d ok=%d, IN2=GPIO%d ch%d ok=%d)\n",
        motor.name, motor.in1Pin, motor.ch1, ok1, motor.in2Pin, motor.ch2, ok2);
    if (ok1) ledcDetach(motor.in1Pin);
    if (ok2) ledcDetach(motor.in2Pin);
    motor.attached = false;
    return false;
  }

  motor.attached = true;
  ledcWriteChannel(motor.ch1, 0);
  ledcWriteChannel(motor.ch2, 0);
  return true;
}

void writeMotorStop(const Motor& motor) {
  if (!motor.attached) return;

  if (STOP_USE_ACTIVE_BRAKE) {
    // TB6612 truth table, PWM=HIGH:
    //   IN1=H, IN2=H -> short brake (OUT1=OUT2=LOW)
    ledcWriteChannel(motor.ch1, 255);
    ledcWriteChannel(motor.ch2, 255);
  } else {
    // TB6612 truth table, PWM=HIGH:
    //   IN1=L, IN2=L -> stop/coast (OUT1/OUT2 high-impedance, not driven low)
    ledcWriteChannel(motor.ch1, 0);
    ledcWriteChannel(motor.ch2, 0);
  }
}

void setMotor(const Motor& motor, float value) {
  if (!motor.attached) return;
  if (motor.invert) value = -value;
  value = constrain(value * speedScale, -1.0f, 1.0f);

  if (fabsf(value) < MOTOR_STOP_THRESHOLD) {
    writeMotorStop(motor);
    return;
  }

  // Locked-antiphase PWM while driving:
  //   +1.0 -> (255, 0); -1.0 -> (0, 255); 0.0 -> (128, 127)
  // The two IN pins are complementary whenever the motor is being driven.
  int dutyA = (int)lroundf((value + 1.0f) * 127.5f);
  dutyA = constrain(dutyA, 0, 255);
  const int dutyB = 255 - dutyA;
  ledcWriteChannel(motor.ch1, dutyA);
  ledcWriteChannel(motor.ch2, dutyB);
}

void stopAll() {
  setMotor(FL, 0.0f);
  setMotor(FR, 0.0f);
  setMotor(RL, 0.0f);
  setMotor(RR, 0.0f);
}

void enterSafeStop() {
  targetForward = 0.0f;
  targetRight = 0.0f;
  targetRotate = 0.0f;
  commandActive = false;
  stopAll();
}

void applyMix() {
  // Positive forward: forward.
  // Positive right: strafe right (standard X mecanum layout).
  // Positive rotate: counter-clockwise (turn left).
  //
  // Standard X layout:
  //   strafe right -> FL/RR forward, FR/RL backward
  //   turn left    -> left wheels backward, right wheels forward
  float fl = targetForward + targetRight - targetRotate;
  float fr = targetForward - targetRight + targetRotate;
  float rl = targetForward - targetRight - targetRotate;
  float rr = targetForward + targetRight + targetRotate;

  const float maxAbs = fmaxf(fmaxf(fabsf(fl), fabsf(fr)), fmaxf(fabsf(rl), fabsf(rr)));
  if (maxAbs > 1.0f) {
    fl /= maxAbs;
    fr /= maxAbs;
    rl /= maxAbs;
    rr /= maxAbs;
  }

  setMotor(FL, fl);
  setMotor(FR, fr);
  setMotor(RL, rl);
  setMotor(RR, rr);
}

void setServoAngle(int angle) {
  servoAngle = constrain(angle, SERVO_MIN_DEG, SERVO_MAX_DEG);
  const uint32_t pulseUs = map(servoAngle, 0, 180, SERVO_MIN_US, SERVO_MAX_US);
  if (servo_cmp != nullptr) {
    mcpwm_comparator_set_compare_value(servo_cmp, pulseUs);
  }
}

void initServo() {
  mcpwm_timer_config_t timer_config = {};
  timer_config.group_id = 0;
  timer_config.clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT;
  timer_config.resolution_hz = 1000000;
  timer_config.period_ticks = 20000;
  timer_config.count_mode = MCPWM_TIMER_COUNT_MODE_UP;
  ESP_ERROR_CHECK(mcpwm_new_timer(&timer_config, &servo_timer));

  mcpwm_operator_config_t oper_config = {};
  oper_config.group_id = 0;
  ESP_ERROR_CHECK(mcpwm_new_operator(&oper_config, &servo_oper));
  ESP_ERROR_CHECK(mcpwm_operator_connect_timer(servo_oper, servo_timer));

  mcpwm_comparator_config_t cmp_config = {};
  cmp_config.flags.update_cmp_on_tez = true;
  ESP_ERROR_CHECK(mcpwm_new_comparator(servo_oper, &cmp_config, &servo_cmp));

  mcpwm_generator_config_t gen_config = {};
  gen_config.gen_gpio_num = SERVO_PIN;
  ESP_ERROR_CHECK(mcpwm_new_generator(servo_oper, &gen_config, &servo_gen));

  ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(servo_cmp, 1500));
  ESP_ERROR_CHECK(mcpwm_generator_set_action_on_timer_event(
      servo_gen,
      MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_HIGH)));
  ESP_ERROR_CHECK(mcpwm_generator_set_action_on_compare_event(
      servo_gen,
      MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, servo_cmp, MCPWM_GEN_ACTION_LOW)));

  ESP_ERROR_CHECK(mcpwm_timer_enable(servo_timer));
  ESP_ERROR_CHECK(mcpwm_timer_start_stop(servo_timer, MCPWM_TIMER_START_NO_STOP));
  setServoAngle(SERVO_DEFAULT_DEG);
}

void handleRoot() {
  server.sendHeader("Cache-Control", "no-store");
  server.send_P(200, "text/html; charset=utf-8", PAGE);
}

bool parseFloatArg(String text, float& out) {
  text.trim();
  if (text.length() == 0) return false;
  char* endPtr = nullptr;
  const float value = strtof(text.c_str(), &endPtr);
  if (endPtr == text.c_str() || *endPtr != '\0' || !isfinite(value)) return false;
  out = value;
  return true;
}

bool parseIntArg(String text, int& out) {
  text.trim();
  if (text.length() == 0) return false;
  errno = 0;
  char* endPtr = nullptr;
  const long value = strtol(text.c_str(), &endPtr, 10);
  if (endPtr == text.c_str() || *endPtr != '\0') return false;
  if (errno == ERANGE || value < INT_MIN || value > INT_MAX) return false;
  out = (int)value;
  return true;
}

void handleCommand() {
  float x = 0.0f;
  float y = 0.0f;
  float r = 0.0f;
  if (!parseFloatArg(server.arg("x"), x) ||
      !parseFloatArg(server.arg("y"), y) ||
      !parseFloatArg(server.arg("r"), r)) {
    enterSafeStop();
    server.send(400, "text/plain", "invalid x/y/r");
    return;
  }

  float newSpeedScale = speedScale;
  if (server.hasArg("s") && !parseFloatArg(server.arg("s"), newSpeedScale)) {
    enterSafeStop();
    server.send(400, "text/plain", "invalid s");
    return;
  }

  targetRight = constrain(x, -1.0f, 1.0f);
  targetForward = constrain(y, -1.0f, 1.0f);
  targetRotate = constrain(r, -1.0f, 1.0f);
  speedScale = constrain(newSpeedScale, MIN_SPEED_SCALE, 1.0f);

  if (fabsf(targetRight) < INPUT_DEADBAND) targetRight = 0.0f;
  if (fabsf(targetForward) < INPUT_DEADBAND) targetForward = 0.0f;
  if (fabsf(targetRotate) < INPUT_DEADBAND) targetRotate = 0.0f;

  lastCommandMs = millis();
  lastWebCmdMs = lastCommandMs;
  commandActive = true;
  applyMix();
  server.send(200, "text/plain", "ok");
}

void handleServo() {
  int angle = servoAngle;
  if (!server.hasArg("angle") || !parseIntArg(server.arg("angle"), angle)) {
    server.send(400, "text/plain", "invalid angle");
    return;
  }
  setServoAngle(angle);
  server.send(200, "application/json", String("{\"angle\":") + servoAngle + "}");
}

void handleStatus() {
  const bool webFresh = lastWebCmdMs != 0 && (uint32_t)(millis() - lastWebCmdMs) < WEB_PRIORITY_MS;
  const bool ibusNow = ibusSignalActive && !webFresh;
  const String json = String("{\"angle\":") + servoAngle +
                      ",\"speed\":" + String(speedScale, 2) +
                      ",\"motor_ready\":" + (motorsAreReady() ? "true" : "false") +
                      ",\"ibus_active\":" + (ibusSignalActive ? "true" : "false") +
                      ",\"source\":\"" + (ibusNow ? "ibus" : "web") + "\"}";
  server.send(200, "application/json", json);
}

void handleStop() {
  lastWebCmdMs = millis();
  enterSafeStop();
  server.send(200, "text/plain", "stopped");
}

// ===================== iBUS receiver =====================
void feedIbusByte(uint8_t b) {
  if (ibusBufferLen == 0) {
    if (b == 0x20) ibusBuffer[ibusBufferLen++] = b;
    return;
  }
  if (ibusBufferLen == 1) {
    if (b == 0x40) {
      ibusBuffer[ibusBufferLen++] = b;
    } else if (b != 0x20) {
      ibusBufferLen = 0;
    }
    return;
  }

  ibusBuffer[ibusBufferLen++] = b;
  if (ibusBufferLen < IBUS_FRAME_SIZE) return;

  uint16_t sum = 0;
  for (uint8_t i = 0; i < 30; ++i) sum = (uint16_t)(sum + ibusBuffer[i]);
  const uint16_t checksum = (uint16_t)ibusBuffer[30] | ((uint16_t)ibusBuffer[31] << 8);

  if (sum == checksum) {
    for (uint8_t ch = 0; ch < IBUS_CHANNEL_COUNT; ++ch) {
      const uint16_t raw = (uint16_t)ibusBuffer[2 + ch * 2] |
                           ((uint16_t)ibusBuffer[3 + ch * 2] << 8);
      ibusChannels[ch] = raw & 0x0FFF;
    }
    ++ibusFrameCount;
    lastIbusFrameMs = millis();
    ibusSignalActive = true;
    ibusBufferLen = 0;
  } else {
    ibusBufferLen = 0;
    if (b == 0x20) ibusBuffer[ibusBufferLen++] = b;
  }
}

void pollIbus() {
  while (Serial1.available() > 0) {
    feedIbusByte((uint8_t)Serial1.read());
  }

  if (ibusSignalActive && (uint32_t)(millis() - lastIbusFrameMs) > IBUS_TIMEOUT_MS) {
    ibusSignalActive = false;
    if (ibusDriving) {
      Serial.println("iBUS signal lost, stopping motors");
      enterSafeStop();
    } else {
      Serial.println("iBUS signal lost");
    }
    ibusDriving = false;
  }
}

float ibusChannelToUnit(uint16_t raw) {
  float value = ((float)raw - IBUS_MIN_US) / (IBUS_MAX_US - IBUS_MIN_US);
  value = constrain(value, -1.0f, 1.0f);
  if (fabsf(value) < INPUT_DEADBAND) return 0.0f;
  return value;
}

void applyIbusControl() {
  targetRight = ibusChannelToUnit(ibusChannels[IBUS_CH_STRAFE]);
  targetForward = ibusChannelToUnit(ibusChannels[IBUS_CH_FORWARD]);
  targetRotate = ibusChannelToUnit(ibusChannels[IBUS_CH_ROTATE]);

  const uint16_t speedRaw = ibusChannels[IBUS_CH_SPEED];
  if (speedRaw >= 900 && speedRaw <= 2100) {
    const float rawSpeed = ((float)speedRaw - IBUS_MIN_US) / (IBUS_MAX_US - IBUS_MIN_US);
    speedScale = constrain(rawSpeed, MIN_SPEED_SCALE, 1.0f);
  } else {
    speedScale = 0.40f;
  }

  const uint16_t servoRaw = ibusChannels[IBUS_CH_SERVO];
  if (servoRaw >= 900 && servoRaw <= 2100) {
    const float servoRatio = constrain(
        ((float)servoRaw - IBUS_MIN_US) / (IBUS_MAX_US - IBUS_MIN_US), 0.0f, 1.0f);
    const int newAngle =
        (int)lroundf(SERVO_MIN_DEG + servoRatio * (SERVO_MAX_DEG - SERVO_MIN_DEG));
    if (newAngle != servoAngle) setServoAngle(newAngle);
  }

  lastCommandMs = millis();
  commandActive = true;
  ibusDriving = true;
  applyMix();
}

// ===================== USB-CDC serial console =====================
void printSerialHelp() {
  Serial.println("Commands:");
  Serial.println("  HELP                 list commands");
  Serial.println("  STATUS               report angle, speed, motor state and iBUS state");
  Serial.println("  CMD <x> <y> <r> [s]  drive, x/y/r in -1..1, s in 0.20..1.00");
  Serial.println("  SERVO <deg>          set servo angle 10..170");
  Serial.println("  STOP                 stop all motors immediately");
  Serial.println("  IBUS                 show receiver state and 14 channel values");
  Serial.println("  PING / VER           connectivity check and firmware version");
}

void processSerialLine(String line) {
  line.trim();
  if (line.length() == 0) return;
  line.toUpperCase();

  int space = line.indexOf(' ');
  const String cmd = space < 0 ? line : line.substring(0, space);
  String rest = space < 0 ? String("") : line.substring(space + 1);
  rest.trim();

  if (cmd == "HELP") {
    printSerialHelp();
    return;
  }
  if (cmd == "PING") {
    Serial.println("PONG");
    return;
  }
  if (cmd == "VER") {
    Serial.println("wheel_v3 (web + iBUS + serial)");
    return;
  }
  if (cmd == "STOP") {
    enterSafeStop();
    Serial.println("STOPPED");
    return;
  }
  if (cmd == "STATUS") {
    Serial.printf(
        "{\"angle\":%d,\"speed\":%.2f,\"motor_ready\":%s,\"ibus_active\":%s,"
        "\"ibus_frames\":%lu,\"ibus_age_ms\":%lu}\n",
        servoAngle, speedScale, motorsAreReady() ? "true" : "false",
        ibusSignalActive ? "true" : "false", (unsigned long)ibusFrameCount,
        (unsigned long)(ibusFrameCount ? (millis() - lastIbusFrameMs) : 0));
    return;
  }
  if (cmd == "IBUS") {
    Serial.printf("iBUS active=%s frames=%lu age_ms=%lu\n",
                  ibusSignalActive ? "yes" : "no", (unsigned long)ibusFrameCount,
                  (unsigned long)(ibusFrameCount ? (millis() - lastIbusFrameMs) : 0));
    Serial.print("CH:");
    for (uint8_t i = 0; i < IBUS_CHANNEL_COUNT; ++i) {
      Serial.printf(" %u", (unsigned int)ibusChannels[i]);
    }
    Serial.println();
    return;
  }
  if (cmd == "SERVO") {
    int angle = 0;
    if (!parseIntArg(rest, angle)) {
      Serial.println("ERR usage: SERVO <10..170>");
      return;
    }
    setServoAngle(angle);
    Serial.printf("OK servo=%d\n", servoAngle);
    return;
  }
  if (cmd == "CMD") {
    float values[4] = {0.0f, 0.0f, 0.0f, speedScale};
    int count = 0;
    int start = 0;
    while (start < (int)rest.length() && count < 4) {
      int next = rest.indexOf(' ', start);
      String token = next < 0 ? rest.substring(start) : rest.substring(start, next);
      token.trim();
      if (token.length() > 0) {
        if (!parseFloatArg(token, values[count])) {
          Serial.println("ERR invalid number");
          return;
        }
        ++count;
      }
      if (next < 0) break;
      start = next + 1;
    }
    if (count < 3) {
      Serial.println("ERR usage: CMD <x> <y> <r> [s]");
      return;
    }

    targetRight = constrain(values[0], -1.0f, 1.0f);
    targetForward = constrain(values[1], -1.0f, 1.0f);
    targetRotate = constrain(values[2], -1.0f, 1.0f);
    speedScale = constrain(values[3], MIN_SPEED_SCALE, 1.0f);
    if (fabsf(targetRight) < INPUT_DEADBAND) targetRight = 0.0f;
    if (fabsf(targetForward) < INPUT_DEADBAND) targetForward = 0.0f;
    if (fabsf(targetRotate) < INPUT_DEADBAND) targetRotate = 0.0f;
    lastCommandMs = millis();
    commandActive = true;
    applyMix();
    Serial.printf("OK cmd x=%.2f y=%.2f r=%.2f speed=%.2f\n",
                  targetRight, targetForward, targetRotate, speedScale);
    return;
  }
  Serial.println("ERR unknown command, type HELP");
}

void pollSerial() {
  while (Serial.available() > 0) {
    const char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      serialLine[serialLineLen] = '\0';
      processSerialLine(String(serialLine));
      serialLineLen = 0;
      continue;
    }
    if (c == '\b' || c == 0x7F) {
      if (serialLineLen > 0) --serialLineLen;
      continue;
    }
    if (serialLineLen < SERIAL_LINE_MAX - 1) {
      serialLine[serialLineLen++] = c;
    } else {
      serialLineLen = 0;
      Serial.println("ERR line too long");
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println();
  Serial.println("4WD mecanum + 35KG servo controller v3 (web + iBUS + serial)");

  const bool pinMapOk = validatePinMap();
  if (pinMapOk) {
    const bool okFl = initMotor(FL);
    const bool okFr = initMotor(FR);
    const bool okRl = initMotor(RL);
    const bool okRr = initMotor(RR);
    Serial.printf("Motor init: FL=%s FR=%s RL=%s RR=%s\n",
                  okFl ? "OK" : "FAIL", okFr ? "OK" : "FAIL",
                  okRl ? "OK" : "FAIL", okRr ? "OK" : "FAIL");
  } else {
    Serial.println("ERROR: pin map validation failed, motors disabled");
  }
  stopAll();
  initServo();

  Serial1.begin(IBUS_BAUD, SERIAL_8N1, IBUS_RX_PIN, -1);
  Serial.print("iBUS RX: GPIO");
  Serial.print(IBUS_RX_PIN);
  Serial.print(" @");
  Serial.println(IBUS_BAUD);

  WiFi.mode(WIFI_AP);
  const bool apStarted = WiFi.softAP(AP_SSID, AP_PASS);
  WiFi.setSleep(false);

  if (apStarted) {
    Serial.print("Wi-Fi SSID: "); Serial.println(AP_SSID);
    Serial.print("Wi-Fi password: "); Serial.println(AP_PASS);
    Serial.print("Open: http://"); Serial.println(WiFi.softAPIP());
  } else {
    Serial.println("ERROR: Wi-Fi softAP failed");
  }
  Serial.print("Servo signal GPIO: "); Serial.println(SERVO_PIN);
  Serial.print("Stop mode: "); Serial.println(STOP_USE_ACTIVE_BRAKE ? "active brake" : "coast");
  Serial.print("Motor ready: "); Serial.println(motorsAreReady() ? "yes" : "no");

  server.on("/", HTTP_GET, handleRoot);
  server.on("/cmd", HTTP_GET, handleCommand);
  server.on("/servo", HTTP_GET, handleServo);
  server.on("/status", HTTP_GET, handleStatus);
  server.on("/stop", HTTP_GET, handleStop);
  server.on("/stop", HTTP_POST, handleStop);
  server.onNotFound([]() { server.send(404, "text/plain", "not found"); });
  server.begin();
  Serial.println("Serial console ready. Type HELP for commands.");

  enterSafeStop();
}

void loop() {
  server.handleClient();
  pollIbus();
  pollSerial();

  const bool webFresh = lastWebCmdMs != 0 && (uint32_t)(millis() - lastWebCmdMs) < WEB_PRIORITY_MS;
  if (ibusSignalActive && !webFresh) {
    applyIbusControl();
  } else if (webFresh) {
    ibusDriving = false;
  }

  if (commandActive && (uint32_t)(millis() - lastCommandMs) > CMD_TIMEOUT_MS) {
    Serial.println("Command timeout, stopping motors");
    enterSafeStop();
  }
  delay(LOOP_DELAY_MS);
}
