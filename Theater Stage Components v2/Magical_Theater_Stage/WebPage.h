#pragma once

// Include only from WebController.cpp. The browser computes the patterns.

// หน้าเว็บทั้งหมด (HTML + CSS + JavaScript)
const char PAGE_HTML[] = R"rawliteral(
<!DOCTYPE html>
<html lang="th">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Magical Theater - Stage</title>
<style>
  :root {
    --bg: #141826; --panel: #1e2336; --line: #2e3550;
    --text: #e8eaf3; --muted: #9aa3c0;
    --accent: #f5b84a; --accent2: #7c8cff;
  }
  * { box-sizing: border-box; }
  body {
    margin: 0; padding: 16px;
    font-family: system-ui, -apple-system, "Segoe UI", "Noto Sans Thai", sans-serif;
    background: var(--bg); color: var(--text);
    display: flex; justify-content: center;
  }
  .app { width: 100%; max-width: 520px; }
  header { display: flex; align-items: center; justify-content: space-between; margin-bottom: 12px; gap: 8px; }
  h1 { font-size: 20px; margin: 0; }
  .status { font-size: 12px; padding: 4px 10px; border-radius: 999px; background: #3a2230; color: #ff9aa8; white-space: nowrap; }
  .status.on { background: #1f3a2c; color: #8de0a9; }
  .status.demo { background: #2c2f45; color: var(--muted); }

  .grid {
    display: grid; grid-template-columns: repeat(4, 1fr); gap: 8px;
    background: var(--panel); padding: 10px; border-radius: 14px;
    touch-action: none; user-select: none; -webkit-user-select: none;
  }
  .cell {
    position: relative; aspect-ratio: 1; border-radius: 10px; overflow: hidden;
    background: #11152a; border: 1px solid var(--line); cursor: ns-resize;
  }
  .fill { position: absolute; left: 0; right: 0; bottom: 0; height: 0%;
          background: linear-gradient(to top, var(--accent2), var(--accent)); }
  .val { position: absolute; inset: 0; display: flex; align-items: center; justify-content: center;
         font-weight: 600; font-size: 15px; text-shadow: 0 1px 3px #000a; pointer-events: none; }
  .idx { position: absolute; top: 4px; left: 6px; font-size: 10px; color: #ffffff80; pointer-events: none; }

  .modes { display: grid; grid-template-columns: repeat(3, 1fr); gap: 8px; margin-top: 14px; }
  button {
    font: inherit; font-size: 14px; padding: 10px 6px; border-radius: 10px;
    border: 1px solid var(--line); background: var(--panel); color: var(--text); cursor: pointer;
  }
  button:hover { border-color: var(--accent2); }
  button.active { background: var(--accent); color: #1a1a1a; border-color: var(--accent); font-weight: 600; }
  .row { display: flex; gap: 8px; margin-top: 10px; }
  .row button { flex: 1; }

  .setup { margin-top: 14px; background: var(--panel); padding: 10px 12px; border-radius: 12px;
           border: 1px dashed var(--line); }
  .setup.on { border-color: #ff9aa8; }
  .setup-title { font-size: 14px; font-weight: 600; display: flex; align-items: center; gap: 8px; }
  .setup-note { margin-top: 8px; font-size: 12px; color: var(--muted); }
  .badge { font-size: 11px; font-weight: 500; padding: 2px 8px; border-radius: 999px; background: #2c2f45; color: var(--muted); }
  .badge.on { background: #3a2230; color: #ff9aa8; }
  .ctrl { margin-top: 14px; background: var(--panel); padding: 10px 12px; border-radius: 12px;
          font-size: 13px; color: var(--muted); display: grid; gap: 8px; }
  .ctrl label { display: flex; align-items: center; gap: 10px; }
  .ctrl input { flex: 1; }
  .ctrl b { color: var(--text); min-width: 42px; text-align: right; }
  .hint { margin-top: 10px; font-size: 12px; color: var(--muted); line-height: 1.6; }
</style>
</head>
<body>
<div class="app">
  <header>
    <h1>Magical Theater · Stage</h1>
    <span id="status" class="status">กำลังเชื่อมต่อ…</span>
  </header>

  <div id="grid" class="grid"></div>

  <div class="modes">
    <button data-mode="manual">✋ ลากเอง</button>
    <button data-mode="wave">🌊 คลื่น</button>
    <button data-mode="plus">➕ บวก ↔ กากบาท</button>
    <button data-mode="ripple">💧 หยดน้ำกระเพื่อม</button>
    <button data-mode="spiral">🐍 งูเลื้อยวน</button>
    <button id="btnHome">⬇️ ลงทุกช่อง</button>
  </div>

  <div class="row">
    <button id="btnRelease">ปล่อยเซอร์โว</button>
    <button id="btnResume">กลับมาทำงาน</button>
  </div>

  <div class="setup">
    <div class="setup-title">🔧 ตั้งค่า / ประกอบโครง <span id="setupBadge" class="badge">ปิดอยู่</span></div>
    <div class="row">
      <button id="btnSetupUp">⬆️ ขึ้นสุด</button>
      <button id="btnSetupDown">⬇️ ลงสุด</button>
      <button id="btnRun">▶️ กลับโหมดทำงาน</button>
    </div>
    <div class="setup-note">ขึ้นสุด = 70° (เลยมุมทำงานสูงสุด 80° ไป 10°) / ลงสุด = ตำแหน่ง 0% สำหรับประกอบโครง</div>
  </div>

  <div class="ctrl">
    <label>ความเร็ว <input id="speed" type="range" min="0.3" max="2" step="0.1" value="1"><b id="speedVal">1.0x</b></label>
    <label>ความสูงสูงสุด <input id="maxh" type="range" min="20" max="100" step="5" value="100"><b id="maxhVal">100%</b></label>
  </div>

  <p class="hint">
    กดปุ่มแพทเทิร์น 1 ครั้ง = เล่น 1 รอบ แล้วทุกช่องกลับลงมาเอง (กดซ้ำเพื่อเล่นใหม่)<br>
    โหมด <b>ลากเอง</b>: กดค้างบนช่องแล้วลากขึ้น-ลงเพื่อตั้งความสูง (กดช่องไหนระหว่างเล่นแพทเทิร์น ระบบจะหยุดแพทเทิร์นแล้วเปลี่ยนเป็นโหมดลากเองให้)<br>
    หน้านี้ส่งค่าความสูงทั้ง 16 ช่องไปที่ Stage ทุก 50 ms ถ้าปิดหน้าหรือสลับไปแอปอื่น Stage จะค้างตำแหน่งไว้
  </p>
</div>

<script>
  var N = 16;
  var heights = [];            // ความสูงแต่ละช่อง 0-100
  for (var i = 0; i < N; i++) heights.push(0);

  var mode = "manual";
  var t = 0;                   // เวลาของแอนิเมชัน (วินาที)
  var speed = 1;
  var maxH = 100;
  var ws = null;
  var dragging = -1;

  // ---------------- สร้างตาราง 4x4 ----------------
  var grid = document.getElementById("grid");
  var cells = [], fills = [], vals = [];
  for (var i = 0; i < N; i++) {
    var c = document.createElement("div");
    c.className = "cell";
    c.dataset.i = i;
    c.innerHTML = '<div class="fill"></div><div class="val">0</div><span class="idx">' + i + '</span>';
    grid.appendChild(c);
    cells.push(c);
    fills.push(c.querySelector(".fill"));
    vals.push(c.querySelector(".val"));
    c.addEventListener("pointerdown", onDown);
    c.addEventListener("pointermove", onMove);
    c.addEventListener("pointerup", onUp);
    c.addEventListener("pointercancel", onUp);
  }

  // ---------------- โหมดลากเอง ----------------
  function valueFromPointer(e, cell) {
    var r = cell.getBoundingClientRect();
    var v = (1 - (e.clientY - r.top) / r.height) * 100;
    if (v < 0) v = 0;
    if (v > 100) v = 100;
    return Math.round(v);
  }
  function onDown(e) {
    if (setupActive) exitSetup();       // ลากช่อง = กลับโหมดทำงานอัตโนมัติ
    if (mode !== "manual") setMode("manual");
    var cell = e.currentTarget;
    dragging = Number(cell.dataset.i);
    cell.setPointerCapture(e.pointerId);
    heights[dragging] = valueFromPointer(e, cell);
    draw();
  }
  function onMove(e) {
    if (dragging < 0) return;
    heights[dragging] = valueFromPointer(e, cells[dragging]);
    draw();
  }
  function onUp() { dragging = -1; }

  // ---------------- แพทเทิร์น (คืนค่า 0..1 ของแต่ละช่อง) ----------------
  var PLUS_SHAPE  = [0,1,1,0, 1,1,1,1, 1,1,1,1, 0,1,1,0];
  var CROSS_SHAPE = [1,0,0,1, 0,1,1,0, 0,1,1,0, 1,0,0,1];
  var SPIRAL_PATH = [0,1,2,3, 7,11,15,14, 13,12,8,4, 5,6,10,9];   // เส้นทางวนจากขอบเข้าหาตรงกลาง

  // ระยะเวลาของแพทเทิร์น 1 รอบ (วินาที ที่ความเร็ว 1.0x) เล่นจบแล้วทุกช่องกลับมาที่ 0
  var DURATION = { wave: 2.6, plus: 4.0, ripple: 2.1, spiral: 7.4 };

  // ยกช่องขึ้นแล้วลงหนึ่งครั้งแบบนุ่มนวล: เริ่มที่เวลา start ใช้เวลา length วินาที
  function bump(start, length) {
    var x = (t - start) / length;
    if (x <= 0 || x >= 1) return 0;
    return Math.sin(Math.PI * x);
  }

  function patternValue(i) {
    var r = Math.floor(i / 4);
    var c = i % 4;

    if (mode === "wave") {
      // คลื่น 1 ลูก วิ่งเฉียงจากมุมบนซ้ายไปมุมล่างขวา
      return bump((r + c) * 0.25, 1.0);
    }

    if (mode === "plus") {
      // 0-2 วินาที: รูปบวกยกขึ้นแล้วลง / 2-4 วินาที: รูปกากบาทยกขึ้นแล้วลง
      if (t < 2) return PLUS_SHAPE[i] * bump(0, 2);
      return CROSS_SHAPE[i] * bump(2, 2);
    }

    if (mode === "ripple") {
      // วงคลื่น 1 วง กระจายออกจากกลาง Stage เหมือนหยดน้ำตกลงสระ
      var d = Math.sqrt((r - 1.5) * (r - 1.5) + (c - 1.5) * (c - 1.5));
      return bump(d * 0.5, 0.9);
    }

    if (mode === "spiral") {
      // หัวงูเลื้อยวนเข้าจนถึงกลาง แล้ววนกลับออกจนพ้นขอบ หางค่อยๆ ลดความสูง
      var p = t * 5;
      var pos;
      if (p <= 18.5) pos = p - 3.5;          // ขาเข้า: เริ่มนอก Stage แล้ววนเข้า
      else pos = 15 - (p - 18.5);            // ขาออก: วนกลับออกไป
      var k = SPIRAL_PATH.indexOf(i);
      var h = 1 - Math.abs(pos - k) / 3.5;
      return h > 0 ? h : 0;
    }
    return 0;
  }

  // ---------------- วาดหน้าจอ ----------------
  function draw() {
    for (var i = 0; i < N; i++) {
      fills[i].style.height = heights[i] + "%";
      vals[i].textContent = heights[i];
    }
  }

  // ---------------- ส่งข้อมูลไป Stage ----------------
  function sendFrame() {
    if (ws && ws.readyState === 1 && ws.bufferedAmount < 512) {
      ws.send(heights.join(","));
    }
  }
  function sendCmd(text) {
    if (ws && ws.readyState === 1) ws.send(text);
  }

  // ---------------- ลูปหลัก ทุก 50 ms ----------------
  setInterval(function () {
    if (mode !== "manual") {
      t += 0.05 * speed;
      if (t >= DURATION[mode]) {
        // เล่นครบ 1 รอบ → ทุกช่องกลับ 0 แล้วหยุด
        for (var i = 0; i < N; i++) heights[i] = 0;
        setMode("manual");
      } else {
        for (var i = 0; i < N; i++) heights[i] = Math.round(patternValue(i) * maxH);
      }
    }
    draw();
    sendFrame();
  }, 50);

  // ---------------- ปุ่มและแถบเลื่อน ----------------
  function setMode(m) {
    mode = m;
    t = 0;
    var buttons = document.querySelectorAll("[data-mode]");
    for (var i = 0; i < buttons.length; i++) {
      buttons[i].classList.toggle("active", buttons[i].dataset.mode === m);
    }
  }
  var modeButtons = document.querySelectorAll("[data-mode]");
  for (var i = 0; i < modeButtons.length; i++) {
    modeButtons[i].addEventListener("click", function (e) {
      if (setupActive) exitSetup();     // กดแพทเทิร์น = กลับโหมดทำงานอัตโนมัติ
      setMode(e.currentTarget.dataset.mode);
    });
  }
  document.getElementById("btnHome").addEventListener("click", function () {
    if (setupActive) exitSetup();
    setMode("manual");
    for (var i = 0; i < N; i++) heights[i] = 0;
    draw();
  });
  document.getElementById("btnRelease").addEventListener("click", function () { sendCmd("CMD:R"); });
  document.getElementById("btnResume").addEventListener("click", function () { sendCmd("CMD:G"); });

  // ---------------- โหมดตั้งค่า / ประกอบโครง ----------------
  var setupActive = false;
  var setupBox = document.querySelector(".setup");
  var setupBadge = document.getElementById("setupBadge");

  function showSetup(text) {
    setupBadge.textContent = text;
    setupBadge.classList.toggle("on", setupActive);
    setupBox.classList.toggle("on", setupActive);
  }
  function enterSetup(cmd, text) {
    setupActive = true;
    setMode("manual");                  // หยุดแพทเทิร์นที่เล่นอยู่
    sendCmd(cmd);
    showSetup(text);
  }
  function exitSetup() {
    setupActive = false;
    sendCmd("CMD:RUN");
    showSetup("ปิดอยู่");
  }

  document.getElementById("btnSetupUp").addEventListener("click", function () {
    enterSetup("CMD:UP", "ขึ้นสุด (70°)");
  });
  document.getElementById("btnSetupDown").addEventListener("click", function () {
    enterSetup("CMD:DOWN", "ลงสุด (0%)");
  });
  document.getElementById("btnRun").addEventListener("click", function () {
    if (setupActive) exitSetup();
  });

  var speedInput = document.getElementById("speed");
  speedInput.addEventListener("input", function () {
    speed = Number(speedInput.value);
    document.getElementById("speedVal").textContent = speed.toFixed(1) + "x";
  });
  var maxhInput = document.getElementById("maxh");
  maxhInput.addEventListener("input", function () {
    maxH = Number(maxhInput.value);
    document.getElementById("maxhVal").textContent = maxH + "%";
  });

  // ---------------- เชื่อมต่อ WebSocket ----------------
  var statusEl = document.getElementById("status");
  function setStatus(text, cls) {
    statusEl.textContent = text;
    statusEl.className = "status " + cls;
  }
  function connect() {
    if (!location.hostname) {               // เปิดไฟล์ในคอมโดยตรง ไม่ได้ต่อบอร์ด
      setStatus("โหมดดูตัวอย่าง", "demo");
      return;
    }
    setStatus("กำลังเชื่อมต่อ…", "");
    ws = new WebSocket("ws://" + location.hostname + ":81/");
    ws.onopen = function () { setStatus("เชื่อมต่อแล้ว", "on"); };
    ws.onclose = function () {
      setStatus("หลุดการเชื่อมต่อ", "");
      setTimeout(connect, 1500);           // ลองต่อใหม่อัตโนมัติ
    };
    ws.onerror = function () { ws.close(); };
  }

  setMode("manual");
  draw();
  connect();
</script>
</body>
</html>
)rawliteral";
