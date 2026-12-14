#pragma once

// 手机端控制页面。页面由 arm_web_remote.ino 内的 HTTP 服务直接发送。
const char APP_PAGE[] PROGMEM = R"rawliteral(
<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no,viewport-fit=cover">
<meta name="theme-color" content="#071018">
<title>双机械臂控制台</title>
<style>
:root{
  color-scheme:dark;
  --bg:#071018;--panel:#101b26;--panel2:#162534;--line:#294052;
  --text:#edf6ff;--muted:#8ea5ba;--left:#ffb45b;--right:#5ed3ff;
  --green:#68e6a2;--red:#ff6262;--amber:#ffd166;--shadow:0 18px 48px rgba(0,0,0,.28);
}
*{box-sizing:border-box}
html,body{margin:0;min-height:100%;background:var(--bg)}
body{
  color:var(--text);overflow-x:hidden;font-family:system-ui,-apple-system,"Segoe UI","Microsoft YaHei",sans-serif;
  background:
    radial-gradient(circle at 12% 0%,rgba(255,180,91,.13),transparent 32%),
    radial-gradient(circle at 92% 10%,rgba(94,211,255,.12),transparent 34%),
    linear-gradient(180deg,#0b1722 0%,#071018 58%,#060c12 100%);
  min-height:100vh;min-height:100dvh;overscroll-behavior:none;
}
button,input{font:inherit}
button{border:0;cursor:pointer;touch-action:manipulation;-webkit-tap-highlight-color:transparent}
.app{width:100%;max-width:1260px;margin:0 auto;padding:max(10px,env(safe-area-inset-top)) max(10px,env(safe-area-inset-right)) max(16px,env(safe-area-inset-bottom)) max(10px,env(safe-area-inset-left))}
.top{display:flex;min-width:0;align-items:center;gap:10px;flex-wrap:wrap;margin-bottom:10px}
.brand{min-width:0;font-size:clamp(20px,3vw,31px);font-weight:900;letter-spacing:.4px;line-height:1.05;margin-right:auto}
.brand small{display:block;margin-top:5px;color:var(--muted);font-size:12px;font-weight:650;letter-spacing:.7px}
.status{padding:8px 12px;border-radius:999px;background:rgba(80,100,120,.18);color:var(--muted);font-size:12px;font-weight:700;white-space:nowrap;border:1px solid rgba(255,255,255,.07)}
.status.ok{color:var(--green);background:rgba(55,130,88,.16);border-color:rgba(104,230,162,.22)}
.status.bad{color:#ff9a9a;background:rgba(140,45,45,.18);border-color:rgba(255,98,98,.28)}
.status::before{content:"";display:inline-block;width:7px;height:7px;border-radius:50%;background:currentColor;margin-right:6px;box-shadow:0 0 10px currentColor}
.ghost{background:rgba(255,255,255,.06);color:#dbe9f7;border:1px solid rgba(255,255,255,.12);border-radius:12px;padding:10px 13px;font-weight:750}
.toolbar{display:grid;min-width:0;grid-template-columns:auto auto auto auto minmax(180px,1fr);gap:8px;align-items:center;padding:10px;border:1px solid var(--line);border-radius:18px;background:rgba(16,27,38,.78);box-shadow:var(--shadow);margin-bottom:12px}
.toolbar button{height:43px;border-radius:12px;padding:0 15px;font-weight:850;white-space:nowrap}
.primary{background:linear-gradient(180deg,#2e8fe9,#1764b2);color:#fff;box-shadow:0 7px 20px rgba(23,100,178,.28)}
.warn{background:linear-gradient(180deg,#f1b64b,#b47816);color:#1b1305}
.danger{background:linear-gradient(180deg,#f15b5b,#ad2222);color:#fff;letter-spacing:1px}
.enable{background:linear-gradient(180deg,#42bb78,#227f4d);color:#fff}
.speed{display:flex;align-items:center;gap:9px;min-width:0;padding:0 5px;color:var(--muted);font-size:12px;font-weight:750;white-space:nowrap}
.speed input{width:100%;min-width:90px;accent-color:var(--right)}
.speed b{color:var(--text);min-width:39px;text-align:right}
.arm-grid{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:12px}
.arm-card{position:relative;border:1px solid var(--line);border-radius:20px;background:linear-gradient(180deg,rgba(22,37,52,.92),rgba(13,23,33,.94));box-shadow:var(--shadow);padding:12px;overflow:hidden}
.arm-card::before{content:"";position:absolute;inset:0 0 auto 0;height:3px;background:var(--accent)}
.arm-card.left{--accent:var(--left)}
.arm-card.right{--accent:var(--right)}
.arm-head{display:flex;align-items:center;gap:10px;margin:2px 0 10px}
.arm-head h2{font-size:20px;margin:0;letter-spacing:.5px}
.arm-head small{color:var(--muted);font-size:11px}
.arm-head button{margin-left:auto;background:rgba(255,255,255,.06);color:#d9e8f5;border:1px solid var(--line);border-radius:10px;padding:8px 10px;font-size:12px;font-weight:750}
.servo{padding:10px 10px 9px;margin-top:8px;border-radius:14px;background:rgba(255,255,255,.035);border:1px solid rgba(255,255,255,.055)}
.servo.gripper{background:linear-gradient(180deg,rgba(104,230,162,.09),rgba(104,230,162,.025));border-color:rgba(104,230,162,.18)}
.servo-head{display:flex;align-items:center;gap:8px;margin-bottom:7px}
.servo-head b{font-size:14px}
.servo-head span{font-size:10px;color:var(--muted);letter-spacing:.5px;margin-left:5px}
.servo-head output{margin-left:auto;font-size:22px;font-weight:900;font-variant-numeric:tabular-nums;color:var(--accent)}
.control{display:grid;grid-template-columns:42px minmax(0,1fr) 42px;gap:7px;align-items:center}
.step{height:38px;border-radius:10px;background:#203345;color:#e9f5ff;border:1px solid #30495e;font-size:20px;font-weight:800}
.step:active{background:#2a4963;transform:scale(.96)}
input[type=range]{width:100%;height:34px;margin:0;accent-color:var(--accent);background:transparent}
.servo-foot{display:flex;align-items:center;gap:8px;margin-top:5px;color:#70889d;font-size:10px}
.mini{margin-left:auto;padding:6px 9px;border-radius:9px;background:rgba(255,255,255,.055);color:#cfe0ee;border:1px solid rgba(255,255,255,.08);font-size:11px;font-weight:750}
.presets{margin-top:12px;border:1px solid var(--line);border-radius:18px;background:rgba(16,27,38,.78);padding:12px;box-shadow:var(--shadow)}
.presets-head{display:flex;align-items:center;gap:10px;margin-bottom:9px}
.presets-head h3{margin:0;font-size:16px}
.presets-head span{color:var(--muted);font-size:11px}
.preset-grid{display:grid;grid-template-columns:repeat(4,minmax(0,1fr));gap:8px}
.preset{padding:9px;border-radius:12px;background:rgba(255,255,255,.035);border:1px solid rgba(255,255,255,.07)}
.preset-title{display:flex;justify-content:space-between;align-items:center;margin-bottom:7px;color:#d7e5f2;font-size:12px;font-weight:850}
.preset-title span{color:var(--muted);font-size:10px}
.preset-actions{display:grid;grid-template-columns:1fr 1fr;gap:5px}
.preset-actions button{padding:7px 4px;border-radius:8px;background:#203345;color:#dceafa;border:1px solid #30495e;font-size:11px;font-weight:700}
.notice{margin-top:10px;padding:10px 12px;border-radius:12px;background:rgba(255,209,102,.06);border:1px solid rgba(255,209,102,.16);color:#cab88e;font-size:11px;line-height:1.55}
.footer{color:#61788e;text-align:center;font-size:10px;margin:13px 0 0;line-height:1.6}
@media(max-width:800px){
  .top > *{min-width:0}
  .brand{flex:1 1 100%;margin-right:0}
  .arm-head{flex-wrap:wrap}
  .arm-head button{margin-left:auto}
  .toolbar{grid-template-columns:repeat(2,minmax(0,1fr))}
  .speed{grid-column:1/-1}
  .arm-grid{grid-template-columns:1fr}
  .preset-grid{grid-template-columns:repeat(2,minmax(0,1fr))}
}
@media(max-width:420px){
  .app{padding-left:8px;padding-right:8px}
  .toolbar button{padding:0 8px;font-size:13px}
  .arm-card{padding:9px}
  .servo{padding:9px}
  .brand{font-size:19px}
}
</style>
</head>
<body>
<div class="app">
  <header class="top">
    <div class="brand">双机械臂控制台<small>ESP32-S3 · 10 路独立 PWM · 左右臂分别校准</small></div>
    <div class="status" id="status">连接中</div>
    <button class="ghost" id="fullscreen">全屏</button>
  </header>

  <section class="toolbar">
    <button class="primary" id="homeAll">全部归位</button>
    <button class="warn" id="stopAll">停止保持</button>
    <button class="danger" id="estop">急停</button>
    <button class="enable" id="enableAll">恢复使能</button>
    <label class="speed">速度 <input id="speed" type="range" min="10" max="100" step="5" value="45"><b id="speedValue">45%</b></label>
  </section>

  <main class="arm-grid">
    <section class="arm-card left">
      <div class="arm-head">
        <div><h2>左臂</h2><small>4 × MG996R + 1 × SG90</small></div>
        <button data-arm-home="left">本臂归位</button>
      </div>
      <div id="leftAxes"></div>
    </section>
    <section class="arm-card right">
      <div class="arm-head">
        <div><h2>右臂</h2><small>4 × MG996R + 1 × SG90</small></div>
        <button data-arm-home="right">本臂归位</button>
      </div>
      <div id="rightAxes"></div>
    </section>
  </main>

  <section class="presets">
    <div class="presets-head"><h3>姿态记忆</h3><span>保存/调用 10 个关节的当前位置，数据保存在手机浏览器</span></div>
    <div class="preset-grid" id="presetGrid"></div>
  </section>

  <div class="notice">安全提示：本页面只发送目标角度。第一次调试请架空机械臂、逐个舵机确认方向和限位；MG996R 必须使用独立 5–6 V 大电流电源，并与 ESP32-S3 共地。</div>
  <div class="footer">建议横屏使用。页面关闭、切换后台或超过 3 秒无心跳时，固件会停止继续运动。</div>
</div>

<script>
(() => {
  const AXES = [
    {cn:'底座旋转',short:'底座',type:'MG996R',min:10,max:170,home:90},
    {cn:'肩关节',short:'肩',type:'MG996R',min:10,max:170,home:90},
    {cn:'肘关节',short:'肘',type:'MG996R',min:10,max:170,home:90},
    {cn:'腕关节',short:'腕',type:'MG996R',min:10,max:170,home:90},
    {cn:'左夹爪',short:'爪',type:'SG90',min:0,max:90,home:0},
    {cn:'底座旋转',short:'底座',type:'MG996R',min:10,max:170,home:90},
    {cn:'肩关节',short:'肩',type:'MG996R',min:10,max:170,home:90},
    {cn:'肘关节',short:'肘',type:'MG996R',min:10,max:170,home:90},
    {cn:'腕关节',short:'腕',type:'MG996R',min:10,max:170,home:90},
    {cn:'右夹爪',short:'爪',type:'SG90',min:0,max:90,home:0}
  ];
  const state = AXES.map(a => a.home);
  const statusEl = document.getElementById('status');
  const speedEl = document.getElementById('speed');
  const speedValue = document.getElementById('speedValue');
  const pending = new Map();
  let dirty = false;
  let sending = false;
  let lastInputAt = 0;
  let firstSync = true;

  const clamp = (v,a,b) => Math.max(a,Math.min(b,v));

  function setStatus(text, ok) {
    statusEl.textContent = text;
    statusEl.classList.toggle('ok', ok === true);
    statusEl.classList.toggle('bad', ok === false);
  }

  function syncAxisView(id) {
    const axis = AXES[id];
    const slider = document.getElementById('rng' + id);
    const value = document.getElementById('val' + id);
    if (slider) slider.value = state[id];
    if (value) value.textContent = Math.round(state[id]) + '°';
  }

  function setAxis(id, value, fromInput=false) {
    state[id] = clamp(Math.round(Number(value) || AXES[id].home), AXES[id].min, AXES[id].max);
    syncAxisView(id);
    dirty = true;
    if (fromInput) lastInputAt = Date.now();
  }

  function makeAxis(id, container) {
    const a = AXES[id];
    const row = document.createElement('div');
    row.className = 'servo' + ((id === 4 || id === 9) ? ' gripper' : '');
    row.innerHTML = `
      <div class="servo-head"><b>${a.cn}</b><span>${a.type}</span><output id="val${id}">${a.home}°</output></div>
      <div class="control">
        <button class="step" aria-label="减小角度">−</button>
        <input id="rng${id}" type="range" min="${a.min}" max="${a.max}" step="1" value="${a.home}">
        <button class="step" aria-label="增大角度">+</button>
      </div>
      <div class="servo-foot"><span>${a.min}°–${a.max}°</span><button class="mini home">归位 ${a.home}°</button></div>`;
    container.appendChild(row);
    const slider = row.querySelector('input');
    const steps = row.querySelectorAll('.step');
    const home = row.querySelector('.home');
    slider.addEventListener('input', e => setAxis(id, e.target.value, true));
    slider.addEventListener('change', () => sendPose());
    steps[0].addEventListener('click', () => setAxis(id, state[id] - 5, true));
    steps[1].addEventListener('click', () => setAxis(id, state[id] + 5, true));
    home.addEventListener('click', () => { setAxis(id, a.home, true); sendPose(); });
  }

  const left = document.getElementById('leftAxes');
  const right = document.getElementById('rightAxes');
  for (let i = 0; i < 5; i++) makeAxis(i, left);
  for (let i = 5; i < 10; i++) makeAxis(i, right);

  async function sendPose() {
    if (!dirty || sending) return;
    dirty = false;
    sending = true;
    const q = new URLSearchParams();
    state.forEach((v,i) => q.set('a' + i, String(Math.round(v))));
    try {
      const res = await fetch('/api/pose?' + q.toString(), {cache:'no-store'});
      if (!res.ok) throw new Error('pose');
      setStatus('在线 · 10 路独立', true);
    } catch (_) {
      dirty = true;
      setStatus('连接断开', false);
    } finally {
      sending = false;
    }
  }

  function applyHome(ids) {
    ids.forEach(id => state[id] = AXES[id].home);
    ids.forEach(syncAxisView);
    dirty = true;
    sendPose();
  }

  async function homeAll() {
    applyHome([0,1,2,3,4,5,6,7,8,9]);
    try { await fetch('/api/home', {method:'POST'}); } catch (_) {}
  }

  async function stopAll() {
    try {
      const res = await fetch('/api/stop', {method:'POST'});
      const data = await res.json();
      if (Array.isArray(data.angles)) state.splice(0, state.length, ...data.angles.map(v => Math.round(v)));
      state.forEach((_,i) => syncAxisView(i));
      dirty = false;
      setStatus('已停止 · 保持位置', true);
    } catch (_) { setStatus('停止命令失败', false); }
  }

  async function estop() {
    if (!confirm('确认急停？如果接了舵机电源开关，舵机电源会断开。')) return;
    try { await fetch('/api/estop', {method:'POST'}); setStatus('急停已触发', true); } catch (_) { setStatus('急停发送失败', false); }
  }

  async function enableAll() {
    try { await fetch('/api/enable', {method:'POST'}); setStatus('已恢复使能', true); } catch (_) { setStatus('恢复失败', false); }
  }

  document.getElementById('homeAll').addEventListener('click', homeAll);
  document.getElementById('stopAll').addEventListener('click', stopAll);
  document.getElementById('estop').addEventListener('click', estop);
  document.getElementById('enableAll').addEventListener('click', enableAll);
  document.querySelectorAll('[data-arm-home]').forEach(btn => {
    btn.addEventListener('click', () => {
      const isLeft = btn.dataset.armHome === 'left';
      applyHome(isLeft ? [0,1,2,3,4] : [5,6,7,8,9]);
    });
  });

  speedEl.addEventListener('input', async () => {
    speedValue.textContent = speedEl.value + '%';
    localStorage.setItem('armSpeed', speedEl.value);
    try { await fetch('/api/speed?value=' + speedEl.value, {cache:'no-store'}); } catch (_) {}
  });

  const presetGrid = document.getElementById('presetGrid');
  ['A','B','C','D'].forEach(slot => {
    const box = document.createElement('div');
    box.className = 'preset';
    box.innerHTML = `<div class="preset-title">姿态 ${slot}<span id="slotInfo${slot}">空</span></div>
      <div class="preset-actions"><button data-save="${slot}">保存</button><button data-load="${slot}">调用</button></div>`;
    presetGrid.appendChild(box);
    const updateInfo = () => {
      const raw = localStorage.getItem('armPose' + slot);
      document.getElementById('slotInfo' + slot).textContent = raw ? '已保存' : '空';
    };
    box.querySelector('[data-save]').addEventListener('click', () => {
      localStorage.setItem('armPose' + slot, JSON.stringify(state));
      updateInfo();
      setStatus('姿态 ' + slot + ' 已保存', true);
    });
    box.querySelector('[data-load]').addEventListener('click', () => {
      try {
        const pose = JSON.parse(localStorage.getItem('armPose' + slot));
        if (!Array.isArray(pose) || pose.length !== 10) throw new Error();
        pose.forEach((v,i) => setAxis(i, v, true));
        sendPose();
      } catch (_) { setStatus('姿态 ' + slot + ' 为空', false); }
    });
    updateInfo();
  });

  const savedSpeed = localStorage.getItem('armSpeed');
  if (savedSpeed) {
    speedEl.value = savedSpeed;
    speedValue.textContent = savedSpeed + '%';
    fetch('/api/speed?value=' + savedSpeed, {cache:'no-store'}).catch(() => {});
  }

  document.getElementById('fullscreen').addEventListener('click', async () => {
    try {
      if (document.documentElement.requestFullscreen) await document.documentElement.requestFullscreen();
      if (screen.orientation && screen.orientation.lock) await screen.orientation.lock('landscape');
    } catch (_) {}
  });

  async function pollStatus() {
    try {
      const res = await fetch('/api/status', {cache:'no-store'});
      if (!res.ok) throw new Error('status');
      const data = await res.json();
      setStatus('在线 · ' + data.connected + ' 路输出', true);
      if (firstSync && Array.isArray(data.targets)) {
        data.targets.forEach((v,i) => { if (i < state.length) state[i] = Math.round(v); });
        state.forEach((_,i) => syncAxisView(i));
        firstSync = false;
      }
    } catch (_) { setStatus('连接断开', false); }
  }

  setInterval(sendPose, 80);
  setInterval(pollStatus, 1000);
  window.addEventListener('pagehide', () => navigator.sendBeacon('/api/stop'));
  document.addEventListener('visibilitychange', () => { if (document.hidden) navigator.sendBeacon('/api/stop'); });
  pollStatus();
})();
</script>
</body>
</html>
)rawliteral";