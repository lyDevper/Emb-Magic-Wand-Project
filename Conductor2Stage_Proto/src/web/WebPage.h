#pragma once

// Include only from WebController.cpp. The browser and board have separate pattern controls.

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
  [hidden] { display:none!important; }
  button:disabled { opacity:.45; }
  select { padding:8px; font:inherit; border-radius:8px; }
  #state { margin:12px 0; font-size:14px; }
</style>
</head>
<body>
<div class="app">
  <header>
    <h1>Magical Theater · Stage</h1>
    <span id="status" class="status">กำลังเชื่อมต่อ…</span>
  </header>

  <div class="row">
    <button id="web">ควบคุมผ่านเว็บ</button>
    <button id="pattern">TestPatternConductor</button>
  </div>
  <div id="state">รอสถานะจากบอร์ด…</div>
  <div id="grid" class="grid"></div>

  <div id="manual" class="modes">
    <button data-mode="manual">✋ ลากเอง</button>
    <button data-mode="wave">🌊 คลื่น</button>
    <button data-mode="plus">➕ บวก ↔ กากบาท</button>
    <button data-mode="ripple">💧 หยดน้ำกระเพื่อม</button>
    <button data-mode="spiral">🐍 งูเลื้อยวน</button>
  </div>

  <div class="row">
    <button id="btnHome">ลงทุกช่อง</button>
    <button id="btnRelease">ปล่อยเซอร์โว</button>
    <button id="btnResume">กลับมาทำงาน</button>
  </div>

  <div id="board" hidden>
    <select id="effect">
      <option>Flat</option><option>Sequential</option><option>Wave</option>
      <option>Diagonal wave</option><option>Ripple</option><option>Breathing</option>
    </select>
    <div class="ctrl">
      <label>ความสูง <input id="amp" type="range" min="0" max="100"><b id="ampVal"></b></label>
      <label>คาบ <input id="period" type="range" min="500" max="32000" step="100"><b id="periodVal"></b></label>
    </div>
    <div class="row">
      <button id="start">Start</button><button id="pause">Pause</button><button id="reset">Reset</button>
    </div>
    <p class="hint">บอร์ดสร้างแพทเทิร์นเองแม้ปิดเว็บ • Reset กลับเฟรมแรก • Sequential คาบ 16 s = ช่องละ 1 s</p>
  </div>

  <div id="webSettings" class="ctrl">
    <label>ความเร็ว <input id="speed" type="range" min="0.3" max="2" step="0.1" value="1"><b id="speedVal">1.0x</b></label>
    <label>ความสูงสูงสุด <input id="maxh" type="range" min="20" max="100" step="5" value="100"><b id="maxhVal">100%</b></label>
  </div>

  <p id="webHint" class="hint">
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
  var active = false, boardMode = false, released = false, synced = false;
  const byId = id => document.getElementById(id);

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
    if (!synced || boardMode || released) return;
    active = true;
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
      ws.send("GRID," + heights.join(","));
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
    if (synced && active && !boardMode && !released) sendFrame();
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
      if (!synced || boardMode || released) return;
    active = true;
      setMode(e.currentTarget.dataset.mode);
    });
  }
  // A page load is read-only until the operator explicitly touches a control.
  function stopManual() {
    active = false;
    dragging = -1;
    setMode("manual");
  }
  const actions = {web:"WEB", pattern:"PATTERN", btnHome:"HOME",
    btnRelease:"RELEASE", btnResume:"RESUME", start:"START", pause:"PAUSE", reset:"RESET"};
  Object.entries(actions).forEach(([id, command]) => {
    byId(id).onclick = () => {
      if (!synced) return;
      stopManual();
      sendCmd(command);
    };
  });

  function labels() {
    byId("ampVal").textContent = byId("amp").value + "%";
    byId("periodVal").textContent = (byId("period").value / 1000).toFixed(1) + " s";
  }
  ["amp","period","effect"].forEach(id => {
    byId(id).oninput = labels;
    byId(id).onchange = () => sendCmd(["SET", byId("effect").selectedIndex,
                                      byId("amp").value, byId("period").value].join(","));
  });

  function receiveState(event) {
    const parts = event.data.split(",");
    if (parts.length !== 23 || parts[0] !== "STATE") return;
    const [board, running, off, effect, amp, period, ...gridValues] = parts.slice(1).map(Number);
    boardMode = Boolean(board);
    released = Boolean(off);
    synced = true;
    if (boardMode || released) stopManual();
    if (!active) heights = gridValues;
    byId("grid").style.pointerEvents = boardMode || released ? "none" : "auto";
    byId("manual").hidden = byId("webHint").hidden = byId("webSettings").hidden = boardMode;
    byId("board").hidden = !boardMode;
    byId("web").classList.toggle("active", !boardMode);
    byId("pattern").classList.toggle("active", boardMode);
    byId("state").textContent = released ? "ปล่อยเซอร์โวแล้ว" :
      boardMode ? (running ? "Conductor · Running" : "Conductor · Stopped") : "Web · Manual / Patterns";
    byId("btnResume").disabled = !released;
    byId("btnRelease").disabled = byId("btnHome").disabled = released;
    byId("start").disabled = released || Boolean(running);
    byId("pause").disabled = released || !running;
    byId("reset").disabled = released;
    byId("effect").selectedIndex = effect;
    if (document.activeElement !== byId("amp")) byId("amp").value = amp;
    if (document.activeElement !== byId("period")) byId("period").value = period;
    labels();
    draw();
  }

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
    ws.onmessage = receiveState;
    ws.onopen = function () { setStatus("เชื่อมต่อแล้ว", "on"); };
    ws.onclose = function () {
      synced = false;
      stopManual();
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
