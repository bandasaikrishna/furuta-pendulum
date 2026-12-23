// Phone / browser control page served by the board at http://smc-furuta.local
// (source: web/index.html - edit there and regenerate this file)
#pragma once
static const char WEB_PAGE[] = R"HTML(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, maximum-scale=1, user-scalable=no">
<meta name="theme-color" content="#0f1115">
<title>Furuta pendulum</title>
<style>
:root{--bg:#0f1115;--panel:#181b22;--line:#2a2f3a;--txt:#e7e9ee;--dim:#8b92a1;--arm:#4ea1ff;--pend:#ff9f43;--ok:#3ecf8e;--warn:#ffcc4d;--bad:#ff5d5d}
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
html,body{margin:0;background:var(--bg);color:var(--txt);font:15px/1.35 system-ui,-apple-system,Segoe UI,Roboto,sans-serif}
body{max-width:560px;margin:0 auto;padding:10px 12px 24px;user-select:none;-webkit-user-select:none}
header{display:flex;align-items:center;gap:10px;margin-bottom:8px}
header h1{font-size:17px;font-weight:600;margin:0;flex:1}
.dot{width:10px;height:10px;border-radius:50%;background:var(--bad);flex:none}
.dot.on{background:var(--ok)}
.badge{padding:3px 10px;border-radius:99px;background:var(--panel);border:1px solid var(--line);font-weight:600;font-size:13px;letter-spacing:.3px}
.badge.BALANCE{border-color:var(--ok);color:var(--ok)}
.badge.SWINGUP,.badge.ARMED{border-color:var(--warn);color:var(--warn)}
.panel{background:var(--panel);border:1px solid var(--line);border-radius:14px;padding:10px}
.dialwrap{position:relative}
svg{display:block;width:100%;height:auto;touch-action:none}
.readout{display:flex;justify-content:space-between;margin-top:6px;font-variant-numeric:tabular-nums}
.readout b{font-size:22px;font-weight:600}
.readout .a b{color:var(--arm)} .readout .p b{color:var(--pend)} .readout .t b{color:var(--txt)}
.readout small{display:block;color:var(--dim);font-size:12px}
.pendpanel svg{max-height:62vh;margin:0 auto}
.big{display:flex;align-items:baseline;justify-content:space-between;margin-top:4px;font-variant-numeric:tabular-nums}
.big .ang{font-size:40px;font-weight:700;color:var(--pend);line-height:1}
.big .side{text-align:right;color:var(--dim);font-size:12.5px}
.big .side b{display:block;color:var(--txt);font-size:17px}
.viewrow{display:flex;gap:16px;justify-content:flex-start;margin:14px 0 6px;align-items:center;color:var(--dim);font-size:13px}
.viewrow label{display:flex;align-items:center;gap:6px}
.viewrow input{width:18px;height:18px;accent-color:var(--pend)}
.armrow{display:flex;gap:10px;margin-top:10px;align-items:center}
.armrow .panel{flex:0 0 52%;padding:6px}
.armside{flex:1;display:flex;flex-direction:column;gap:8px}
.armside .vals{display:flex;justify-content:space-between;font-variant-numeric:tabular-nums}
.armside .vals b{font-size:19px} .armside .vals .a b{color:var(--arm)}
.armside .vals small{display:block;color:var(--dim);font-size:11.5px}
.armside .jog{display:flex;gap:6px} .armside .jog button{padding:11px 2px;font-size:14px}
.hint{color:var(--dim);font-size:12.5px;text-align:center;margin:4px 0 0}
.row{display:flex;gap:8px;margin-top:10px}
button{flex:1;border:1px solid var(--line);background:#222733;color:var(--txt);border-radius:12px;padding:14px 6px;font:600 15px system-ui,sans-serif}
button:active{transform:scale(.97);background:#2b3240}
button.stop{background:var(--bad);border-color:var(--bad);color:#fff;font-size:17px}
button.go{border-color:var(--ok)}
button.small{padding:10px 4px;font-size:14px}
.slider{margin-top:12px}
.slider label{display:flex;justify-content:space-between;color:var(--dim);font-size:13px}
input[type=range]{width:100%;accent-color:var(--arm);height:28px}
details{margin-top:12px}
summary{color:var(--dim);font-size:13.5px;cursor:pointer;padding:4px 0}
#log{height:170px;overflow:auto;font:12px/1.4 ui-monospace,Menlo,Consolas,monospace;color:#c9cdd6;white-space:pre-wrap;background:#0b0d11;border-radius:10px;padding:8px;margin-top:6px;user-select:text;-webkit-user-select:text}
.cmd{display:flex;gap:8px;margin-top:8px}
.cmd input{flex:1;background:#0b0d11;border:1px solid var(--line);color:var(--txt);border-radius:10px;padding:10px;font:14px ui-monospace,monospace}
.cmd button{flex:none;padding:10px 14px}
.toast{position:fixed;left:50%;bottom:18px;transform:translateX(-50%);background:#2b3240;border:1px solid var(--line);padding:8px 14px;border-radius:10px;font-size:13.5px;opacity:0;transition:opacity .2s;pointer-events:none;max-width:90%}
.toast.show{opacity:1}
.demo{color:var(--warn);font-size:12px}
</style>
</head>
<body>
<header>
  <span class="dot" id="dot"></span>
  <h1>Furuta pendulum <span class="demo" id="demo"></span></h1>
  <span class="badge" id="mode">—</span>
</header>

<div class="panel pendpanel">
  <svg id="pv" viewBox="-160 -160 320 320" aria-label="Pendulum seen from the side">
    <circle r="140" fill="none" stroke="#2a2f3a" stroke-dasharray="3 6"/>
    <path id="zone" fill="#3ecf8e" opacity=".10"/>
    <line x1="0" y1="-152" x2="0" y2="152" stroke="#2a2f3a" stroke-dasharray="2 5"/>
    <text x="-152" y="-146" text-anchor="start" fill="#8b92a1" font-size="11">0° = upright</text>
    <text x="0" y="157" text-anchor="middle" fill="#5d6473" font-size="10">hanging ±180°</text>
    <rect x="-70" y="-7" width="140" height="14" rx="7" fill="#2c4f78" stroke="#4ea1ff" stroke-width="2"/>
    <g id="trail"></g>
    <line id="rod" x1="0" y1="0" x2="0" y2="-130" stroke="#ff9f43" stroke-width="9" stroke-linecap="round"/>
    <circle id="bob" cx="0" cy="-130" r="15" fill="#ff9f43" stroke="#0f1115" stroke-width="3"/>
    <circle r="9" fill="#0f1115" stroke="#c9cdd6" stroke-width="3"/>
  </svg>
  <div class="big">
    <div><span class="ang" id="pendv">—</span></div>
    <div class="side">swing, last 2 s<b id="swingv">—</b></div>
  </div>
</div>

<div class="armrow">
  <div class="panel dialwrap">
    <svg id="dial" viewBox="-160 -160 320 320" aria-label="Arm dial: drag the orange knob to move the arm">
      <circle r="150" fill="#14171e" stroke="#2a2f3a"/>
      <path id="reach" fill="none" stroke="#24303f" stroke-width="16"/>
      <path id="limL" fill="none" stroke="#ff5d5d" stroke-width="6" stroke-linecap="round"/>
      <path id="limR" fill="none" stroke="#ff5d5d" stroke-width="6" stroke-linecap="round"/>
      <g id="ticks" stroke="#3a4150" stroke-width="3"></g>
      <line id="tgtLine" x1="0" y1="0" x2="0" y2="-120" stroke="#ff9f43" stroke-width="3" stroke-dasharray="6 7" opacity=".7"/>
      <g id="arm"><rect x="-11" y="-128" width="22" height="128" rx="11" fill="#4ea1ff"/></g>
      <circle r="22" fill="#0f1115" stroke="#4a5262" stroke-width="4"/>
      <circle id="knob" cy="-138" r="20" fill="#ff9f43" stroke="#0f1115" stroke-width="4"/>
    </svg>
  </div>
  <div class="armside">
    <div class="vals">
      <div class="a"><small>arm</small><b id="armv">—</b></div>
      <div style="text-align:right"><small>target</small><b id="tgtv">0°</b></div>
    </div>
    <div class="jog">
      <button onclick="jog(-15)">−15°</button><button onclick="centre()">0°</button><button onclick="jog(15)">+15°</button>
    </div>
    <p class="hint" id="hint" style="text-align:left;margin:0">Drag the orange knob to move the arm</p>
  </div>
</div>

<div class="row">
  <button class="go" onclick="cmd('u')">Swing up</button>
  <button class="go" onclick="cmd('b')">Catch</button>
</div>
<div class="row"><button class="stop" onclick="cmd('x')">STOP</button></div>

<div class="slider">
  <label><span>Arm speed</span><span id="spdv">45°/s</span></label>
  <input type="range" id="spd" min="10" max="90" step="5" value="45">
</div>

<details>
  <summary>Console &amp; settings</summary>
  <div id="log"></div>
  <div class="cmd">
    <input id="cin" placeholder="command, e.g.  p   params   set notch_hz 10" autocapitalize="off" autocomplete="off" spellcheck="false">
    <button onclick="sendTyped()">Send</button>
  </div>
  <p class="hint">Everything the USB / WiFi console accepts works here (Enter on an empty box = "Enter" for the setup wizard <code>w</code>).</p>
</details>
<div class="viewrow">
  <span>View:</span>
  <label><input type="checkbox" id="mirP"> Mirror pendulum</label>
  <label><input type="checkbox" id="mirA"> Mirror arm</label>
</div>

<div class="toast" id="toast"></div>

<script>
'use strict';
const $ = id => document.getElementById(id);
const S = {m:'—', th:180, al:0, lim:150, mlim:120, conn:false, seq:0, demo:false, si:0};
const buf = [];                 // {t: board ms, th, al} at 50 Hz, played back 350 ms behind
let clockOff = null;            // board ms - performance.now()
const trail = [];
// Mirror switches change only the drawing (and the numbers shown with it), never the control
let mP = 1, mA = 1;
function loadMirror() {
  try { mP = localStorage.getItem('furuta.mirP') === '1' ? -1 : 1; mA = localStorage.getItem('furuta.mirA') === '1' ? -1 : 1; } catch (e) {}
  $('mirP').checked = mP < 0; $('mirA').checked = mA < 0;
}
function saveMirror() { try { localStorage.setItem('furuta.mirP', mP < 0 ? '1' : '0'); localStorage.setItem('furuta.mirA', mA < 0 ? '1' : '0'); } catch (e) {} }
let target = 0, dragging = false, lastSent = 0, pendingTarget = null;

// ---------- geometry: 0 deg at the top, positive = counter-clockwise (as the PC plotter) ----------
const R = 138;
const pt = (deg, r) => { const a = (90 + deg) * Math.PI / 180; return [r * Math.cos(a), -r * Math.sin(a)]; };
function arc(d0, d1, r) {
  const [x0, y0] = pt(d0, r), [x1, y1] = pt(d1, r);
  const large = Math.abs(d1 - d0) > 180 ? 1 : 0, sweep = d1 > d0 ? 0 : 1;
  return `M${x0.toFixed(1)} ${y0.toFixed(1)} A${r} ${r} 0 ${large} ${sweep} ${x1.toFixed(1)} ${y1.toFixed(1)}`;
}
function drawStatic() {
  { const a = 20 * Math.PI / 180, R2 = 140; $('zone').setAttribute('d', `M0 0 L${(-R2*Math.sin(a)).toFixed(1)} ${(-R2*Math.cos(a)).toFixed(1)} A${R2} ${R2} 0 0 1 ${(R2*Math.sin(a)).toFixed(1)} ${(-R2*Math.cos(a)).toFixed(1)} Z`); }
  $('reach').setAttribute('d', arc(-S.mlim, S.mlim, 140));
  $('limL').setAttribute('d', arc(S.lim, 180, 146));
  $('limR').setAttribute('d', arc(-180, -S.lim, 146));
  let t = '';
  for (let d = -150; d <= 180; d += 30) { const [x0, y0] = pt(d, 150), [x1, y1] = pt(d, 158 - 18); t += `<line x1="${x0}" y1="${y0}" x2="${x1}" y2="${y1}"/>`; }
  $('ticks').innerHTML = t;
}
const wrap = d => ((d + 540) % 360) - 180;
function pushSample(t, th, al) {
  if (buf.length && t <= buf[buf.length - 1].t) return;
  buf.push({t, th, al}); if (buf.length > 300) buf.shift();
  const now = performance.now();
  if (clockOff === null || Math.abs((t - now) - clockOff) > 250) clockOff = t - now;
}
function sampleAt(t) {
  if (!buf.length) return null;
  if (t <= buf[0].t) return buf[0];
  for (let k = buf.length - 1; k > 0; k--) if (buf[k - 1].t <= t) {
    const a = buf[k - 1], b = buf[k]; if (t >= b.t) return b;
    const f = (t - a.t) / (b.t - a.t);
    return {th: wrap(a.th + wrap(b.th - a.th) * f), al: a.al + (b.al - a.al) * f};
  }
  return buf[buf.length - 1];
}
function drawPend(th) {
  const r = th * Math.PI / 180, L = 130, x = L * Math.sin(r), y = -L * Math.cos(r);
  $('rod').setAttribute('x2', x.toFixed(1)); $('rod').setAttribute('y2', y.toFixed(1));
  $('bob').setAttribute('cx', x.toFixed(1)); $('bob').setAttribute('cy', y.toFixed(1));
  trail.push([x, y]); if (trail.length > 28) trail.shift();
  let g = '';
  for (let k = 0; k < trail.length - 1; k++) {
    const o = (k / trail.length * 0.55).toFixed(2), w = (3 + 9 * k / trail.length).toFixed(1);
    g += `<line x1="${trail[k][0].toFixed(1)}" y1="${trail[k][1].toFixed(1)}" x2="${trail[k+1][0].toFixed(1)}" y2="${trail[k+1][1].toFixed(1)}" stroke="#ff9f43" stroke-opacity="${o}" stroke-width="${w}" stroke-linecap="round"/>`;
  }
  $('trail').innerHTML = g;
  const tdp = th * mP;
  $('pendv').textContent = `${tdp >= 0 ? '+' : ''}${tdp.toFixed(1)}°`;
}
function frame() {
  let th = S.th, al = S.al;
  if (clockOff !== null && buf.length) { const s = sampleAt(performance.now() + clockOff - 350); if (s) { th = s.th; al = s.al; } }
  drawPend(th * mP);
  const ad = al * mA;
  $('arm').setAttribute('transform', `rotate(${-ad})`);
  $('armv').textContent = `${ad >= 0 ? '+' : ''}${ad.toFixed(1)}°`;
  if (buf.length > 10) {                                         // swing over the last 2 s, around upright or hanging
    const t0 = buf[buf.length - 1].t - 2000; let lo = 999, hi = -999;
    const ref = Math.abs(buf[buf.length - 1].th) > 90 ? 180 : 0;
    for (const s of buf) if (s.t >= t0) { const v = wrap(s.th - ref); lo = Math.min(lo, v); hi = Math.max(hi, v); }
    $('swingv').textContent = ref ? `${Math.max(-lo, hi).toFixed(0)}° from hanging` : `±${((hi - lo) / 2).toFixed(1)}° at the top`;
  }
  requestAnimationFrame(frame);
}
function drawLive() {
  const td = target * mA;
  const [kx, ky] = pt(td, R);
  $('knob').setAttribute('cx', kx); $('knob').setAttribute('cy', ky);
  const [lx, ly] = pt(td, 120);
  $('tgtLine').setAttribute('x2', lx); $('tgtLine').setAttribute('y2', ly);
  $('tgtv').textContent = `${td >= 0 ? '+' : ''}${td.toFixed(0)}°`;
  const m = $('mode'); m.textContent = S.m; m.className = 'badge ' + S.m;
  $('dot').className = 'dot' + (S.conn ? ' on' : '');
  $('hint').textContent = S.m === 'BALANCE' ? 'Drag the knob: the arm follows while balancing'
                        : S.m === 'IDLE' || S.m === 'MOTORDIAG' ? 'Stopped: the knob positions the arm (holds until STOP)'
                        : 'Drag the knob once it balances';
}

// ---------- talking to the board ----------
function toast(t) { const e = $('toast'); e.textContent = t; e.classList.add('show'); clearTimeout(e._t); e._t = setTimeout(() => e.classList.remove('show'), 1800); }
function addLog(line, mine) {
  const L = $('log'); const atEnd = L.scrollTop + L.clientHeight >= L.scrollHeight - 4;
  L.textContent += (mine ? '> ' : '') + line + '\n';
  if (L.textContent.length > 20000) L.textContent = L.textContent.slice(-15000);
  if (atEnd) L.scrollTop = L.scrollHeight;
  if (!mine && /^# (STOP|caught|swing-up done|balanced|arm target|the arm is at|NOT CALIBRATED|stop first|a \/ j work|catch missed)/.test(line)) toast(line.replace(/^# /, ''));
}
async function cmd(c) {
  addLog(c || '(Enter)', true);
  if (S.demo) { demoCmd(c); return; }
  try { await fetch('/c?q=' + encodeURIComponent(c), {cache: 'no-store'}); }
  catch (e) { toast('not connected'); }
}
function spd() { return +$('spd').value; }
function moveTo(deg) {
  deg = Math.max(-S.mlim, Math.min(S.mlim, Math.round(deg)));
  target = deg; drawLive();
  if (S.m === 'BALANCE') cmd(`a ${deg} ${spd()}`);
  else if (S.m === 'IDLE' || S.m === 'MOTORDIAG') cmd(`pos ${deg} ${spd()}`);
  else toast('wait until it balances');
}
function jog(d) { moveTo(target + d * mA); }
function centre() { moveTo(0); }
function sendTyped() { const v = $('cin').value; $('cin').value = ''; cmd(v.trim()); }
$('cin').addEventListener('keydown', e => { if (e.key === 'Enter') sendTyped(); });
$('spd').addEventListener('input', () => $('spdv').textContent = spd() + '°/s');

async function poll() {
  if (!S.demo) {
    try {
      const r = await fetch('/s?since=' + S.seq + '&i=' + S.si, {cache: 'no-store'});
      const j = await r.json();
      Object.assign(S, {m: j.m, th: j.th, al: j.al, lim: j.lim, mlim: j.mlim, conn: true});
      if (j.log) for (const [s, l] of j.log) { addLog(l); S.seq = s; }
      if (j.h) { for (const [t, th, al] of j.h) pushSample(t, th, al); S.si = j.i; }
      if (S._first !== false) { S._first = false; target = Math.round(j.al); drawStatic(); }
      if (!dragging && S.m !== 'BALANCE' && S.m !== 'IDLE' && S.m !== 'MOTORDIAG') target = Math.round(S.al);
    } catch (e) {
      S.conn = false;
      if (S._first !== false && location.protocol === 'file:') startDemo();
    }
  }
  drawLive();
  setTimeout(poll, S.conn ? 200 : 800);
}

// ---------- touch: drag the knob around the dial ----------
const svg = $('dial');
function angleAt(ev) {
  const r = svg.getBoundingClientRect();
  const x = (ev.clientX - r.left) / r.width * 320 - 160, y = (ev.clientY - r.top) / r.height * 320 - 160;
  let a = Math.atan2(-y, x) * 180 / Math.PI - 90;          // 0 at top, CCW positive
  if (a < -180) a += 360;
  return a;
}
svg.addEventListener('pointerdown', ev => {
  const a = angleAt(ev), d = Math.abs(((a - target * mA + 540) % 360) - 180);
  const r = svg.getBoundingClientRect(), x = (ev.clientX - r.left) / r.width * 320 - 160, y = (ev.clientY - r.top) / r.height * 320 - 160;
  if (d > 25 || Math.hypot(x, y) < 60) return;               // grab near the knob, on the rim
  dragging = true; svg.setPointerCapture(ev.pointerId); ev.preventDefault();
});
svg.addEventListener('pointermove', ev => {
  if (!dragging) return;
  let a = angleAt(ev);
  // no jumping across the back of the dial (the cable side)
  if (Math.abs(a - target * mA) > 180) return;
  target = Math.max(-S.mlim, Math.min(S.mlim, Math.round(a * mA)));
  drawLive();
  const now = performance.now();
  if (now - lastSent > 180) { lastSent = now; moveTo(target); pendingTarget = null; } else pendingTarget = target;
});
const endDrag = () => { if (!dragging) return; dragging = false; moveTo(pendingTarget ?? target); pendingTarget = null; };
svg.addEventListener('pointerup', endDrag); svg.addEventListener('pointercancel', endDrag);

// ---------- demo mode (page opened from a file, no board) ----------
let simW = 0, simTarget = 0, simT = 0;
function startDemo() {
  S.demo = true; S.conn = true; S.m = 'BALANCE'; S.th = 0; $('demo').textContent = 'demo';
  addLog('# demo mode: page opened without the board - nothing is sent');
  drawStatic();
  setInterval(() => {
    simT += 0.05;
    const e = simTarget - S.al; simW += Math.max(-8, Math.min(8, e * 0.6 - simW * 0.5)); S.al += simW * 0.05 * 6;
    S.th = S.m === 'IDLE' ? wrap(180 + 25 * Math.sin(simT * 7.2)) : 0.8 * Math.sin(simT * 3.1) + 0.3 * Math.sin(simT * 7.3);
    pushSample(simT * 1000, S.th, S.al);
  }, 50);
}
function demoCmd(c) {
  const p = c.split(/\s+/);
  if (p[0] === 'a' || p[0] === 'pos') simTarget = +p[1];
  else if (p[0] === 'j') simTarget += +p[1];
  else if (p[0] === 'x') S.m = 'IDLE';
  else if (p[0] === 'b' || p[0] === 'u') { S.m = 'BALANCE'; addLog('# caught -> BALANCE (send x to stop)'); }
}

loadMirror();
$('mirP').addEventListener('change', e => { mP = e.target.checked ? -1 : 1; trail.length = 0; saveMirror(); });
$('mirA').addEventListener('change', e => { mA = e.target.checked ? -1 : 1; saveMirror(); drawLive(); });
drawStatic(); drawLive(); poll(); requestAnimationFrame(frame);
</script>
</body>
</html>
)HTML";
