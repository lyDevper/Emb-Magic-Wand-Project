#pragma once
#include "StageQueue.h"
#include "PatternGenerator.h"

class StageEngine {
  StageQueue& motors;
  Request play{};
  uint32_t last = 0;
  float elapsed = 0;
public:
  explicit StageEngine(StageQueue& q): motors(q) {}

  const char* apply(const Request& r, StageState& s, uint32_t now) {
    if (s.output==FAULT || s.output==STARTING) return "NOT_READY";
    if (s.output==RELEASED && r.action!=RESUME && r.action!=RELEASE) return "RELEASED";
    if (r.action==RESUME && s.output!=RELEASED) return "NOT_RELEASED";
    if (s.mode==SETUP && (r.action==PLAY || r.action==FRAME)) return "IN_SETUP";
    if (r.action==FRAME) {
      if (now-r.received>=500) return "STALE";
      if (!motors.sendMotorFrame(r.h)) return "BUSY";
      last=r.received;
      s.mode=MANUAL;
    } else if (r.action==PLAY) {
      play=r;
      last=now;
      elapsed=0;
      s.pattern=r.pattern;
      s.mode=PATTERN;
    } else {
      static const MotorCommandType map[]={CMD_HOME,CMD_HOLD,CMD_RELEASE,CMD_RESUME,CMD_SETUP_DOWN,CMD_RUN};
      if (!motors.sendMotorCommand(map[r.action])) return "BUSY";
      s.mode=r.action==DOWN ? SETUP : IDLE;
    }
    s.progress=0;
    return nullptr;
  }

  void update(StageState& s, uint32_t now) {
    if (s.mode==MANUAL && now-last>=500) {
      motors.sendMotorCommand(CMD_HOLD);
      s.mode=IDLE;
    }
    if (s.mode!=PATTERN) return;
    elapsed+=(now-last)*.001f*play.speed;
    last=now;
    float end=durations[s.pattern];
    if (elapsed>=end && !play.repeat) {
      motors.sendMotorCommand(CMD_HOME);
      s.mode=IDLE;
      s.progress=1;
      return;
    }
    elapsed=fmodf(elapsed,end);
    s.progress=elapsed/end;
    uint8_t h[NUM_CELLS];
    for (int i=0;i<NUM_CELLS;++i)
      h[i]=lroundf(play.height*PatternGenerator::value(s.pattern,i,elapsed));
    motors.sendMotorFrame(h);
  }
};
