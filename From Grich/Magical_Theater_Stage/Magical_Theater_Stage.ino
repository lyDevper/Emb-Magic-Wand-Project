// =====================================================================
//  Magical Theater - Stage (Part 3 + Web interface)
//  บอร์ด: WEMOS LOLIN32 Lite  |  PCA9685: SDA = 19, SCL = 23
//
//  ไลบรารีที่ต้องติดตั้ง (Library Manager):
//    1) Adafruit PWM Servo Driver Library
//    2) WebSockets  (by Markus Sattler)
//
//  วิธีใช้:
//    1) อัปโหลดโค้ด แล้วเปิด Serial Monitor ที่ 115200
//    2) ใช้มือถือ/คอม เชื่อม WiFi ชื่อ "MagicalStage" รหัส "12345678"
//    3) เปิดเบราว์เซอร์ไปที่ http://192.168.4.1
// =====================================================================

#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

// ---------------- WiFi ----------------
const char *AP_SSID = "MagicalStage";
const char *AP_PASS = "12345678";      // อย่างน้อย 8 ตัวอักษร
const int   AP_CHANNEL = 1;            // ตอนเพิ่ม ESP-NOW คฑาต้องใช้ช่องเดียวกัน

WebServer        server(80);           // หน้าเว็บ
WebSocketsServer webSocket(81);        // ช่องรับข้อมูลความสูงแบบเรียลไทม์

// =====================================================================
//  ส่วนที่ใช้ร่วมกันระหว่าง Part 2 และ Part 3
// =====================================================================
#define NUM_CELLS 16

struct ServoFrame {
  uint32_t seq;               // ลำดับ frame
  uint32_t t_ms;              // เวลาที่สร้าง
  uint8_t  pct[NUM_CELLS];    // ความสูงแต่ละช่อง 0-100 %  (ช่อง = แถว*4 + คอลัมน์)
};

enum ServoCmdType : uint8_t {
  CMD_HOME,                   // ทุกช่องกลับ 0 %
  CMD_RELEASE,                // หยุดพัลส์ทุกช่อง (ปล่อยแกน)
  CMD_RESUME,                 // กลับมาส่งพัลส์ต่อ
  CMD_SETUP_UP,               // โหมดตั้งค่า: ทุกช่องไปมุม "ขึ้นสุด" ของเซอร์โว
  CMD_SETUP_DOWN,             // โหมดตั้งค่า: ทุกช่องไปมุม "ลงสุด" ของเซอร์โว
  CMD_RUN                     // ออกจากโหมดตั้งค่า กลับไปทำงานตาม frame
};
struct ServoCmd { ServoCmdType type; };

QueueHandle_t qFrame;         // Part 2 -> Part 3: ค่าล่าสุดเท่านั้น
QueueHandle_t qCmd;           // Part 2 -> Part 3: คำสั่งพิเศษ ห้ามหาย

void sendServoFrame(const uint8_t pct[NUM_CELLS]) {
  static uint32_t seq = 0;
  ServoFrame f;
  seq = seq + 1;
  f.seq  = seq;
  f.t_ms = millis();
  memcpy(f.pct, pct, NUM_CELLS);
  xQueueOverwrite(qFrame, &f);
}

void sendServoCmd(ServoCmdType t) {
  ServoCmd c;
  c.type = t;
  xQueueSend(qCmd, &c, pdMS_TO_TICKS(10));
}

// =====================================================================
//  LED บอกสถานะ
//  ต่อ: ขา 25 ──[ตัวต้านทาน 220-330 โอห์ม]──► LED ขายาว (+), LED ขาสั้น (-) ──► GND
// =====================================================================
const int LED_PIN        = 25;
const int LED_BRIGHTNESS = 150;        // ความสว่าง 0-255

// รหัสสถานะ (เรียงจากปกติ ไปจนถึงร้ายแรงที่สุด)
const int STATUS_OK        = 0;        // ติดค้าง       : ทำงานปกติ ได้รับข้อมูลจากตัวควบคุม
const int STATUS_NO_DATA   = 1;        // กะพริบช้า     : ไม่ได้รับข้อมูลจากตัวควบคุม (เว็บ/คฑา)
const int STATUS_RELEASED  = 2;        // กะพริบ 2 ครั้ง : ปล่อยเซอร์โวอยู่
const int STATUS_PCA_ERROR = 3;        // กะพริบเร็ว    : ติดต่อ PCA9685 ไม่ได้

volatile int stageStatus = STATUS_OK;  // servoTask เป็นคนเขียน, ledTask เป็นคนอ่าน

void ledTask(void *arg) {
  while (true) {
    unsigned long t = millis();
    int s = stageStatus;
    bool ledOn = false;

    if (s == STATUS_OK) {
      ledOn = true;                                   // ติดค้าง
    } else if (s == STATUS_NO_DATA) {
      if ((t / 500) % 2 == 0) ledOn = true;           // ติด 0.5 วิ ดับ 0.5 วิ
    } else if (s == STATUS_RELEASED) {
      int p = t % 1500;                               // รอบละ 1.5 วินาที
      if (p < 150) ledOn = true;                      // กะพริบครั้งที่ 1
      if (p >= 300 && p < 450) ledOn = true;          // กะพริบครั้งที่ 2
    } else if (s == STATUS_PCA_ERROR) {
      if ((t / 100) % 2 == 0) ledOn = true;           // ติด 0.1 วิ ดับ 0.1 วิ
    }

    if (ledOn) {
      ledcWrite(LED_PIN, LED_BRIGHTNESS);
    } else {
      ledcWrite(LED_PIN, 0);
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// =====================================================================
//  PART 3: Servo control (core 1)
// =====================================================================
Adafruit_PWMServoDriver pwm(0x40);

// --- คาลิเบรตเซอร์โว: องศา -> พัลส์ ---
int minUs[NUM_CELLS] = {450,450,450,450, 450,450,450,450, 450,450,450,450, 450,450,450,450};
int maxUs[NUM_CELLS] = {2550,2550,2550,2550, 2550,2550,2550,2550, 2550,2550,2550,2550, 2550,2550,2550,2550};

// --- คาลิเบรตกลไก: % -> องศา (ช่วงที่ใช้ตอนทำงานจริง) ---
// เซอร์โวติดกลับด้าน: มุมยิ่งน้อย ช่องยิ่งสูง
float angleAt0[NUM_CELLS]   = {157,157,157,157, 157,157,157,157,
                               157,157,157,157, 157,157,157,157};    // 0%   = ต่ำสุด = 157° (= 15% ของช่วงเดิม 170°-80°)
float angleAt100[NUM_CELLS] = {80,80,80,80, 80,80,80,80,
                               80,80,80,80, 80,80,80,80};            // 100% = สูงสุด = 80°

// --- มุมที่ใช้ในโหมดตั้งค่า / ประกอบโครง (ใช้ช่วงเต็มของเซอร์โว) ---
const float SETUP_UP_ANGLE   = 0;     // ขึ้นสุด (เผื่อเลยมุมทำงานสูงสุด 80° ไปอีก 10°)
// ลงสุด: ใช้ตำแหน่ง 0% ของแต่ละช่อง (angleAt0) ไม่ลงต่ำกว่านั้น เพราะเซอร์โวจะเด้ง

const uint32_t PERIOD_MS        = 20;     // อัปเดตทุก 20 ms (50 Hz)
const float    MAX_DEG_PER_SEC  = 300;    // ความเร็วสูงสุดของช่องที่เดินทางไกลที่สุด
const uint32_t FRAME_TIMEOUT_MS = 500;    // ไม่ได้ frame ใหม่นานเกินนี้ -> ค้างตำแหน่ง
const float    MIN_STEP         = 0.05f;

float pctToAngle(int ch, float pct) {
  if (pct < 0)   pct = 0;
  if (pct > 100) pct = 100;
  return angleAt0[ch] + (angleAt100[ch] - angleAt0[ch]) * pct / 100.0f;
}

void writeAngle(int ch, float angle) {
  if (angle < 0)   angle = 0;
  if (angle > 180) angle = 180;
  int us = minUs[ch] + (int)((maxUs[ch] - minUs[ch]) * angle / 180.0f);
  pwm.writeMicroseconds(ch, us);
}

// synchronized motion: ทุกช่องเริ่มและถึงเป้าพร้อมกัน
void computeSyncSteps(float current[], float target[], float stepSize[], float maxStep) {
  float maxDiff = 0;
  for (int ch = 0; ch < NUM_CELLS; ch++) {
    float d = fabsf(target[ch] - current[ch]);
    if (d > maxDiff) maxDiff = d;
  }
  for (int ch = 0; ch < NUM_CELLS; ch++) {
    float d = fabsf(target[ch] - current[ch]);
    if (maxDiff > 0.01f) stepSize[ch] = maxStep * d / maxDiff;
    else                 stepSize[ch] = maxStep;
    if (stepSize[ch] < MIN_STEP) stepSize[ch] = MIN_STEP;
  }
}

void servoTask(void *arg) {
  float current[NUM_CELLS];
  float target[NUM_CELLS];
  float stepSize[NUM_CELLS];
  const float maxStep = MAX_DEG_PER_SEC * PERIOD_MS / 1000.0f;   // องศาต่อรอบ (= 6)
  bool released = false;
  bool timedOut = false;
  uint32_t lastFrameMs = millis();
  bool pcaOk = true;                     // ติดต่อ PCA9685 ได้อยู่ไหม
  uint32_t lastPcaCheckMs = 0;
  bool setupMode = false;                // อยู่ในโหมดตั้งค่าไหม (ไม่สนใจ frame)

  // ตอนเริ่ม: ทยอยปล่อยทีละช่องไปที่ 0 % ลดกระแสกระชาก
  for (int ch = 0; ch < NUM_CELLS; ch++) {
    current[ch]  = pctToAngle(ch, 0);
    target[ch]   = current[ch];
    stepSize[ch] = maxStep;
    writeAngle(ch, current[ch]);
    vTaskDelay(pdMS_TO_TICKS(150));
  }
  Serial.printf("[P3] servo พร้อม (core %d)\n", xPortGetCoreID());

  TickType_t lastWake = xTaskGetTickCount();
  while (true) {
    // 1) คำสั่งพิเศษ
    ServoCmd cmd;
    while (xQueueReceive(qCmd, &cmd, 0) == pdTRUE) {
      if (cmd.type == CMD_HOME) {
        for (int ch = 0; ch < NUM_CELLS; ch++) target[ch] = pctToAngle(ch, 0);
        computeSyncSteps(current, target, stepSize, maxStep);
        released = false;
        Serial.println("[P3] HOME");
      } else if (cmd.type == CMD_RELEASE) {
        for (int ch = 0; ch < NUM_CELLS; ch++) pwm.setPWM(ch, 0, 4096);
        released = true;
        Serial.println("[P3] RELEASE: ปล่อยเซอร์โวทุกตัว");
      } else if (cmd.type == CMD_RESUME) {
        for (int ch = 0; ch < NUM_CELLS; ch++) writeAngle(ch, current[ch]);
        released = false;
        Serial.println("[P3] RESUME");
      } else if (cmd.type == CMD_SETUP_UP || cmd.type == CMD_SETUP_DOWN) {
        for (int ch = 0; ch < NUM_CELLS; ch++) {
          if (cmd.type == CMD_SETUP_UP) {
            target[ch] = SETUP_UP_ANGLE;          // ขึ้นสุด: มุมเดียวกันทุกช่อง
          } else {
            target[ch] = pctToAngle(ch, 0);       // ลงสุด: ตำแหน่ง 0% ของช่องนั้น
          }
        }
        computeSyncSteps(current, target, stepSize, maxStep);
        if (released) {                       // ถ้าปล่อยเซอร์โวไว้ ให้กลับมาส่งพัลส์
          for (int ch = 0; ch < NUM_CELLS; ch++) writeAngle(ch, current[ch]);
          released = false;
        }
        setupMode = true;
        if (cmd.type == CMD_SETUP_UP) Serial.println("[P3] SETUP: ขึ้นสุด");
        else                          Serial.println("[P3] SETUP: ลงสุด (0%)");
      } else if (cmd.type == CMD_RUN) {
        setupMode = false;                    // frame ถัดไปจะกำหนดเป้าหมายเอง
        Serial.println("[P3] RUN: กลับสู่โหมดทำงาน");
      }
    }

    // 2) frame ใหม่ -> ตั้งเป้า + คำนวณความเร็วแบบ synchronized
    ServoFrame f;
    if (xQueueReceive(qFrame, &f, 0) == pdTRUE) {
      if (!setupMode) {                       // โหมดตั้งค่า: รับ frame แต่ไม่เปลี่ยนเป้าหมาย
        for (int ch = 0; ch < NUM_CELLS; ch++) target[ch] = pctToAngle(ch, f.pct[ch]);
        computeSyncSteps(current, target, stepSize, maxStep);
      }
      lastFrameMs = millis();
      if (timedOut) {
        timedOut = false;
        Serial.println("[P3] ได้ frame ใหม่ ทำงานต่อ");
      }
    }

    // 3) timeout: ไม่มี frame ใหม่ -> ค้างตำแหน่งปัจจุบัน
    if (!setupMode && !timedOut && millis() - lastFrameMs > FRAME_TIMEOUT_MS) {
      bool moving = false;
      for (int ch = 0; ch < NUM_CELLS; ch++) {
        if (fabsf(target[ch] - current[ch]) > 0.01f) moving = true;
      }
      if (moving) {
        for (int ch = 0; ch < NUM_CELLS; ch++) target[ch] = current[ch];
        timedOut = true;
        Serial.println("[P3] TIMEOUT: ไม่ได้ frame ใหม่ -> ค้างตำแหน่ง");
      }
    }

    // 4) ตรวจ PCA9685 ทุก 1 วินาที (สายหลุด / บอร์ดไม่มีไฟ)
    if (millis() - lastPcaCheckMs >= 1000) {
      lastPcaCheckMs = millis();
      Wire.beginTransmission(0x40);
      bool found = (Wire.endTransmission() == 0);

      if (!found && pcaOk) {
        pcaOk = false;
        Serial.println("[P3] ติดต่อ PCA9685 ไม่ได้! เช็คสาย SDA/SCL/VCC/GND");
      }
      if (found && !pcaOk) {
        // กลับมาแล้ว: ชิปอาจถูกรีเซ็ตไป ต้องตั้งค่าใหม่ แล้วส่งตำแหน่งเดิมกลับไป
        pwm.begin();
        pwm.setOscillatorFrequency(27000000);
        pwm.setPWMFreq(50);
        if (!released) {
          for (int ch = 0; ch < NUM_CELLS; ch++) writeAngle(ch, current[ch]);
        }
        pcaOk = true;
        Serial.println("[P3] PCA9685 กลับมาแล้ว");
      }
    }

    // 5) trajectory (ทำเมื่อไม่ได้ปล่อยเซอร์โว และ PCA9685 ปกติ)
    if (!released && pcaOk) {
      for (int ch = 0; ch < NUM_CELLS; ch++) {
        float diff = target[ch] - current[ch];
        if (fabsf(diff) < 0.01f) continue;
        if (diff >  stepSize[ch]) diff =  stepSize[ch];
        if (diff < -stepSize[ch]) diff = -stepSize[ch];
        current[ch] = current[ch] + diff;
        writeAngle(ch, current[ch]);
      }
    }

    // 6) อัปเดตสถานะให้ LED (ปัญหาที่ร้ายแรงกว่าแสดงก่อน)
    if (!pcaOk) {
      stageStatus = STATUS_PCA_ERROR;
    } else if (released) {
      stageStatus = STATUS_RELEASED;
    } else if (millis() - lastFrameMs > FRAME_TIMEOUT_MS) {
      stageStatus = STATUS_NO_DATA;
    } else {
      stageStatus = STATUS_OK;
    }

    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(PERIOD_MS));
  }
}

// =====================================================================
//  PART 2 (ชั่วคราว): รับข้อมูลจากหน้าเว็บ (core 0)
//  ตอนรวมระบบ คฑาจะส่งข้อมูลผ่าน sendServoFrame() แบบเดียวกัน
// =====================================================================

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

void handleRoot() {
  server.send(200, "text/html", PAGE_HTML);
}

// ข้อความจากเว็บ:
//   "CMD:R"                 -> ปล่อยเซอร์โว
//   "CMD:G"                 -> กลับมาทำงาน
//   "CMD:UP" / "CMD:DOWN"   -> โหมดตั้งค่า: ขึ้นสุด / ลงสุด
//   "CMD:RUN"               -> ออกจากโหมดตั้งค่า
//   "v0,v1,...,v15"         -> ความสูง 16 ช่อง (0-100)
void handleWebMessage(uint8_t *payload, size_t length) {
  char buf[128];
  if (length >= sizeof(buf)) return;       // ยาวเกิน ทิ้ง
  memcpy(buf, payload, length);
  buf[length] = '\0';

  if (strcmp(buf, "CMD:R") == 0) { sendServoCmd(CMD_RELEASE); return; }
  if (strcmp(buf, "CMD:G") == 0) { sendServoCmd(CMD_RESUME);  return; }
  if (strcmp(buf, "CMD:UP") == 0)   { sendServoCmd(CMD_SETUP_UP);   return; }
  if (strcmp(buf, "CMD:DOWN") == 0) { sendServoCmd(CMD_SETUP_DOWN); return; }
  if (strcmp(buf, "CMD:RUN") == 0)  { sendServoCmd(CMD_RUN);        return; }

  uint8_t pct[NUM_CELLS];
  int count = 0;
  char *tok = strtok(buf, ",");
  while (tok != NULL && count < NUM_CELLS) {
    int v = atoi(tok);
    if (v < 0)   v = 0;
    if (v > 100) v = 100;
    pct[count] = v;
    count = count + 1;
    tok = strtok(NULL, ",");
  }
  if (count == NUM_CELLS) sendServoFrame(pct);   // ส่งให้ Part 3 เฉพาะเมื่อครบ 16 ค่า
}

void webSocketEvent(uint8_t num, WStype_t type, uint8_t *payload, size_t length) {
  if (type == WStype_CONNECTED) {
    Serial.printf("[WEB] อุปกรณ์ #%u เชื่อมต่อแล้ว\n", num);
  } else if (type == WStype_DISCONNECTED) {
    Serial.printf("[WEB] อุปกรณ์ #%u หลุดการเชื่อมต่อ\n", num);
  } else if (type == WStype_TEXT) {
    handleWebMessage(payload, length);
  }
}

void webTask(void *arg) {
  while (true) {
    server.handleClient();
    webSocket.loop();
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

// =====================================================================
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("Magical Theater - Stage + Web");

  // LED: ติดทันทีเมื่อเปิดเครื่อง
  ledcAttach(LED_PIN, 5000, 8);          // PWM 5000 Hz, ความละเอียด 8 บิต (0-255)
  ledcWrite(LED_PIN, LED_BRIGHTNESS);

  // PCA9685
  Wire.begin(19, 23);
  Wire.beginTransmission(0x40);
  if (Wire.endTransmission() != 0) {
    Serial.println("ไม่พบ PCA9685! เช็คสาย SDA/SCL/VCC/GND");
    while (true) {                       // กะพริบเร็วไปเรื่อยๆ จนกว่าจะแก้แล้วกด RESET
      ledcWrite(LED_PIN, 255);
      delay(100);
      ledcWrite(LED_PIN, 0);
      delay(100);
    }
  }
  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(50);

  // queue ระหว่าง core
  qFrame = xQueueCreate(1, sizeof(ServoFrame));
  qCmd   = xQueueCreate(4, sizeof(ServoCmd));

  // WiFi แบบปล่อยสัญญาณเอง (Access Point)
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS, AP_CHANNEL);
  Serial.print("[WEB] WiFi: ");
  Serial.print(AP_SSID);
  Serial.print("  รหัส: ");
  Serial.println(AP_PASS);
  Serial.print("[WEB] เปิดเบราว์เซอร์ที่ http://");
  Serial.println(WiFi.softAPIP());

  server.on("/", handleRoot);
  server.begin();
  webSocket.begin();
  webSocket.onEvent(webSocketEvent);

  xTaskCreatePinnedToCore(servoTask, "servo", 4096, NULL, 3, NULL, 1);  // Part 3 -> core 1
  xTaskCreatePinnedToCore(webTask,   "web",   6144, NULL, 1, NULL, 0);  // เว็บ  -> core 0
  xTaskCreatePinnedToCore(ledTask,   "led",   2048, NULL, 1, NULL, 0);  // LED  -> core 0
}

void loop() {
  vTaskDelete(NULL);    // งานทั้งหมดอยู่ใน task
}