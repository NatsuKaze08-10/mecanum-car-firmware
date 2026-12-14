#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <math.h>

// ===================== Wi-Fi =====================
constexpr char AP_SSID[] = "MecanumCar";
constexpr char AP_PASS[] = "12345678";

// ===================== TB6612 pins =====================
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

// If one wheel turns the wrong way, change only that wheel to true.
constexpr bool FL_INVERT = false;
constexpr bool FR_INVERT = false;
constexpr bool RL_INVERT = false;
constexpr bool RR_INVERT = false;

constexpr int PWM_FREQ = 20000;
constexpr int PWM_RES = 8;
constexpr int MAX_DUTY = 150;       // 0..255, start low for safety
constexpr uint32_t CMD_TIMEOUT_MS = 500;
constexpr uint32_t SEND_PERIOD_MS = 20;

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
uint32_t lastCommandMs = 0;
float outFL = 0.0f, outFR = 0.0f, outRL = 0.0f, outRR = 0.0f;
bool timeoutPrinted = false;

const char PAGE[] PROGMEM = R"rawliteral(
<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>麦轮遥控</title>
<style>
  :root { color-scheme: dark; }
  * { box-sizing: border-box; }
  html, body { margin: 0; height: 100%; overflow: hidden; }
  body {
    background: radial-gradient(circle at top, #223047 0%, #101722 55%, #070b10 100%);
    color: #f4f7fb;
    font-family: system-ui, -apple-system, "Segoe UI", sans-serif;
    user-select: none;
    -webkit-user-select: none;
    touch-action: none;
  }
  .app { height: 100%; display: flex; flex-direction: column; padding: 14px; gap: 12px; }
  header { display: flex; justify-content: space-between; align-items: center; padding: 4px 6px; }
  h1 { margin: 0; font-size: 20px; letter-spacing: .5px; }
  #status { font-size: 13px; color: #8fe3b0; background: #0c2117; padding: 7px 10px; border-radius: 999px; }
  #status.bad { color: #ffb0b0; background: #2a1010; }
  .main { flex: 1; display: grid; grid-template-columns: minmax(0, 1fr) 92px; gap: 14px; min-height: 0; min-width: 0; }
  .pad {
    border-radius: 28px; background: rgba(255,255,255,.035);
    border: 1px solid rgba(255,255,255,.08);
    display: flex; align-items: center; justify-content: center;
    min-height: 280px; min-width: 0; position: relative; overflow: hidden;
  }
  #joy {
    width: min(66vw, 50vh, 380px); max-width: calc(100% - 16px); aspect-ratio: 1;
    border-radius: 50%;
    background: radial-gradient(circle, rgba(70,130,200,.18), rgba(255,255,255,.03) 62%, rgba(255,255,255,.01));
    border: 2px solid rgba(112,170,255,.28);
    position: relative; touch-action: none;
    box-shadow: inset 0 0 40px rgba(0,0,0,.35), 0 15px 40px rgba(0,0,0,.25);
  }
  #joy::before, #joy::after {
    content: ""; position: absolute; background: rgba(255,255,255,.08);
  }
  #joy::before { width: 1px; height: 86%; left: 50%; top: 7%; }
  #joy::after { height: 1px; width: 86%; top: 50%; left: 7%; }
  #knob {
    width: 30%; aspect-ratio: 1; border-radius: 50%;
    position: absolute; left: 35%; top: 35%;
    background: radial-gradient(circle at 35% 30%, #8bc4ff, #2770d0 55%, #16437d);
    box-shadow: 0 0 24px rgba(73,155,255,.65), inset 0 -8px 18px rgba(0,0,0,.25);
    pointer-events: none;
  }
  .axis-label { position: absolute; font-size: 12px; color: #7f91a8; }
  .up { top: 9px; left: 50%; transform: translateX(-50%); }
  .down { bottom: 9px; left: 50%; transform: translateX(-50%); }
  .left { left: 12px; top: 50%; transform: translateY(-50%); }
  .right { right: 12px; top: 50%; transform: translateY(-50%); }
  .side { display: flex; flex-direction: column; gap: 12px; min-width: 0; }
  .turn {
    flex: 1; border: 1px solid rgba(255,255,255,.12); border-radius: 22px;
    background: rgba(255,255,255,.055); color: #e9f1ff;
    font-size: 30px; font-weight: 700; touch-action: none;
  }
  .turn.active { background: #1f5fae; border-color: #5fa7ff; }
  .bottom { display: flex; gap: 12px; align-items: center; }
  #stop {
    flex: 0 0 34%; height: 76px; border: 0; border-radius: 22px;
    background: linear-gradient(180deg, #e84b4b, #a51d1d);
    color: white; font-size: 22px; font-weight: 800; letter-spacing: 2px;
    box-shadow: 0 10px 24px rgba(190,30,30,.35);
  }
  .hint { flex: 1; color: #8696aa; font-size: 13px; line-height: 1.55; }
  @media (max-width: 560px) {
    .app { padding: 10px; gap: 9px; }
    .main { grid-template-columns: minmax(0, 1fr) 74px; gap: 9px; }
    h1 { font-size: 17px; }
    #status { font-size: 11px; padding: 6px 8px; }
    #stop { height: 64px; font-size: 19px; flex-basis: 38%; }
    .hint { font-size: 11px; }
  }
</style>
</head>
<body>
<div class="app">
  <header>
    <h1>4WD 麦轮网页遥控</h1>
    <div id="status">正在连接</div>
  </header>
  <div class="main">
    <div class="pad">
      <div id="joy">
        <div class="axis-label up">前进</div>
        <div class="axis-label down">后退</div>
        <div class="axis-label left">左移</div>
        <div class="axis-label right">右移</div>
        <div id="knob"></div>
      </div>
    </div>
    <div class="side">
      <button class="turn" id="turnLeft">↺</button>
      <button class="turn" id="turnRight">↻</button>
    </div>
  </div>
  <div class="bottom">
    <button id="stop">停止</button>
    <div class="hint">拖动圆盘控制前后与平移<br>按住 ↺ / ↻ 原地旋转</div>
  </div>
</div>
<script>
(() => {
  const joy = document.getElementById('joy');
  const knob = document.getElementById('knob');
  const statusEl = document.getElementById('status');
  const turnLeft = document.getElementById('turnLeft');
  const turnRight = document.getElementById('turnRight');
  const stopBtn = document.getElementById('stop');
  let x = 0, y = 0, r = 0;
  let joyPointer = null, turnPointer = null;
  let sending = false;
  let lastOk = 0;

  function clamp(v, lo, hi) { return Math.max(lo, Math.min(hi, v)); }
  function dead(v) { return Math.abs(v) < 0.08 ? 0 : v; }

  function drawKnob(dx, dy) {
    knob.style.transform = `translate(${dx}px, ${dy}px)`;
  }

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
    updateJoy(e);
    send();
  });
  joy.addEventListener('pointermove', e => {
    if (e.pointerId !== joyPointer) return;
    e.preventDefault();
    updateJoy(e);
    send();
  });
  joy.addEventListener('pointerup', e => {
    if (e.pointerId === joyPointer) releaseJoy();
  });
  joy.addEventListener('pointercancel', releaseJoy);
  joy.addEventListener('lostpointercapture', releaseJoy);

  function bindTurn(btn, value) {
    btn.addEventListener('pointerdown', e => {
      e.preventDefault();
      turnPointer = e.pointerId;
      btn.setPointerCapture(e.pointerId);
      btn.classList.add('active');
      r = value;
      send();
    });
    const release = e => {
      if (turnPointer !== null && e.pointerId !== turnPointer) return;
      turnPointer = null;
      btn.classList.remove('active');
      r = 0;
      send();
    };
    btn.addEventListener('pointerup', release);
    btn.addEventListener('pointercancel', release);
    btn.addEventListener('lostpointercapture', release);
  }
  bindTurn(turnLeft, 1);
  bindTurn(turnRight, -1);

  async function send() {
    if (sending) return;
    sending = true;
    try {
      const q = new URLSearchParams({
        x: x.toFixed(3),
        y: y.toFixed(3),
        r: r.toFixed(3)
      });
      const res = await fetch('/cmd?' + q.toString(), { cache: 'no-store' });
      if (!res.ok) throw new Error('bad response');
      lastOk = Date.now();
      statusEl.textContent = '已连接';
      statusEl.classList.remove('bad');
    } catch (err) {
      if (Date.now() - lastOk > 1200) {
        statusEl.textContent = '连接断开';
        statusEl.classList.add('bad');
      }
    } finally {
      sending = false;
    }
  }

  async function stopNow() {
    x = 0; y = 0; r = 0;
    drawKnob(0, 0);
    turnLeft.classList.remove('active');
    turnRight.classList.remove('active');
    try { await fetch('/stop', { cache: 'no-store' }); } catch (_) {}
  }

  stopBtn.addEventListener('pointerdown', e => { e.preventDefault(); stopNow(); });
  setInterval(send, 80);
  document.addEventListener('visibilitychange', () => {
    if (document.hidden) stopNow();
  });
  window.addEventListener('pagehide', () => {
    x = 0; y = 0; r = 0;
    navigator.sendBeacon('/stop');
  });
  turnLeft.addEventListener('contextmenu', e => e.preventDefault());
  turnRight.addEventListener('contextmenu', e => e.preventDefault());
})();
</script>
</body>
</html>
)rawliteral";

void initMotor(const Motor& motor) {
  pinMode(motor.in1, OUTPUT);
  pinMode(motor.in2, OUTPUT);
  digitalWrite(motor.in1, LOW);
  digitalWrite(motor.in2, LOW);
  ledcAttach(motor.pwm, PWM_FREQ, PWM_RES);
  ledcWrite(motor.pwm, 0);
}

void setMotor(const Motor& motor, float value) {
  value = constrain(value, -1.0f, 1.0f);
  int duty = (int)(fabsf(value) * MAX_DUTY + 0.5f);
  if (duty < 4) {
    digitalWrite(motor.in1, LOW);
    digitalWrite(motor.in2, LOW);
    ledcWrite(motor.pwm, 0);
    return;
  }

  bool forward = value > 0.0f;
  if (motor.invert) forward = !forward;
  digitalWrite(motor.in1, forward ? HIGH : LOW);
  digitalWrite(motor.in2, forward ? LOW : HIGH);
  ledcWrite(motor.pwm, duty);
}

void stopAll() {
  setMotor(FL, 0.0f);
  setMotor(FR, 0.0f);
  setMotor(RL, 0.0f);
  setMotor(RR, 0.0f);
}

void applyMix() {
  // Positive forward: forward motion.
  // Positive right: strafe right.
  // Positive rotate: counter-clockwise (turn left).
  float fl = targetForward - targetRight - targetRotate;
  float fr = targetForward + targetRight + targetRotate;
  float rl = targetForward + targetRight - targetRotate;
  float rr = targetForward - targetRight + targetRotate;

  float maxAbs = fmaxf(fmaxf(fabsf(fl), fabsf(fr)), fmaxf(fabsf(rl), fabsf(rr)));
  if (maxAbs > 1.0f) {
    fl /= maxAbs;
    fr /= maxAbs;
    rl /= maxAbs;
    rr /= maxAbs;
  }

  outFL = fl;
  outFR = fr;
  outRL = rl;
  outRR = rr;

  setMotor(FL, fl);
  setMotor(FR, fr);
  setMotor(RL, rl);
  setMotor(RR, rr);

  static uint32_t lastMixPrintMs = 0;
  if (millis() - lastMixPrintMs >= 200) {
    lastMixPrintMs = millis();
    Serial.printf(
        "MIX x=%.2f y=%.2f r=%.2f | FL=%.2f FR=%.2f RL=%.2f RR=%.2f | "
        "PWM=%d,%d,%d,%d\n",
        targetRight, targetForward, targetRotate,
        outFL, outFR, outRL, outRR,
        (int)(fabsf(outFL) * MAX_DUTY + 0.5f),
        (int)(fabsf(outFR) * MAX_DUTY + 0.5f),
        (int)(fabsf(outRL) * MAX_DUTY + 0.5f),
        (int)(fabsf(outRR) * MAX_DUTY + 0.5f));
    Serial0.printf(
        "MIX x=%.2f y=%.2f r=%.2f | FL=%.2f FR=%.2f RL=%.2f RR=%.2f | "
        "PWM=%d,%d,%d,%d\n",
        targetRight, targetForward, targetRotate,
        outFL, outFR, outRL, outRR,
        (int)(fabsf(outFL) * MAX_DUTY + 0.5f),
        (int)(fabsf(outFR) * MAX_DUTY + 0.5f),
        (int)(fabsf(outRL) * MAX_DUTY + 0.5f),
        (int)(fabsf(outRR) * MAX_DUTY + 0.5f));
  }
}

void handleRoot() {
  server.sendHeader("Cache-Control", "no-store");
  server.send_P(200, "text/html; charset=utf-8", PAGE);
}

void handleCommand() {
  float x = server.arg("x").toFloat();
  float y = server.arg("y").toFloat();
  float r = server.arg("r").toFloat();

  targetRight = constrain(x, -1.0f, 1.0f);
  targetForward = constrain(y, -1.0f, 1.0f);
  targetRotate = constrain(r, -1.0f, 1.0f);

  if (fabsf(targetRight) < 0.08f) targetRight = 0.0f;
  if (fabsf(targetForward) < 0.08f) targetForward = 0.0f;
  if (fabsf(targetRotate) < 0.08f) targetRotate = 0.0f;

  lastCommandMs = millis();
  timeoutPrinted = false;
  applyMix();

  static uint32_t lastCmdPrintMs = 0;
  if (millis() - lastCmdPrintMs >= 200) {
    lastCmdPrintMs = millis();
    Serial.printf("CMD x=%.2f y=%.2f r=%.2f | age=0ms\n", x, y, r);
    Serial0.printf("CMD x=%.2f y=%.2f r=%.2f | age=0ms\n", x, y, r);
  }

  server.send(200, "text/plain", "ok");
}

void handleStop() {
  targetForward = 0.0f;
  targetRight = 0.0f;
  targetRotate = 0.0f;
  lastCommandMs = 0;
  timeoutPrinted = true;
  Serial.println("STOP command received");
  Serial0.println("STOP command received");
  stopAll();
  server.send(200, "text/plain", "stopped");
}

void setup() {
  Serial.begin(115200);
  Serial0.begin(115200);
  delay(500);

  initMotor(FL);
  initMotor(FR);
  initMotor(RL);
  initMotor(RR);
  stopAll();

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  WiFi.setSleep(false);

  Serial.println();
  Serial.println("4WD mecanum Wi-Fi web remote");
  Serial.print("Wi-Fi SSID: ");
  Serial.println(AP_SSID);
  Serial.print("Wi-Fi password: ");
  Serial.println(AP_PASS);
  Serial.print("Open: http://");
  Serial.println(WiFi.softAPIP());
  Serial.println("SERIAL DEBUG READY");
  Serial0.println("SERIAL DEBUG READY ON UART0 / CH343");
  Serial.println("Pins: FL PWM=4 IN1=5 IN2=6");
  Serial.println("Move the web joystick while this Serial Monitor is open.");

  server.on("/", HTTP_GET, handleRoot);
  server.on("/cmd", HTTP_GET, handleCommand);
  server.on("/stop", HTTP_GET, handleStop);
  server.on("/stop", HTTP_POST, handleStop);
  server.onNotFound([]() {
    server.send(404, "text/plain", "not found");
  });
  server.begin();

  lastCommandMs = millis() - CMD_TIMEOUT_MS;
  stopAll();
}

void loop() {
  server.handleClient();

  if (millis() - lastCommandMs > CMD_TIMEOUT_MS) {
    stopAll();
    if (!timeoutPrinted) {
      timeoutPrinted = true;
      Serial.println("FAILSAFE STOP: no command for 500ms");
      Serial0.println("FAILSAFE STOP: no command for 500ms");
    }
  }

  delay(SEND_PERIOD_MS);
}








