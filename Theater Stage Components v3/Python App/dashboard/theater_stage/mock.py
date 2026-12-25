"""Offline preview only. The real device computes its own targets."""
import math
import time


class Mock:
    def __init__(self):
        self.start = self.last = time.monotonic()
        self.current = [0]*16
        self.h = [0]*16
        self.mode = "idle"
        self.released = False
        self.pattern = ""
        self.progress = 0

    def apply(self, p):
        cmd = p.get("cmd", "frame")
        if self.released and cmd not in ("release", "resume"):
            return dict(type="error", code="RELEASED")
        if self.mode == "setup" and cmd in ("frame", "play"):
            return dict(type="error", code="IN_SETUP")
        self.mode, self.pattern, self.progress = "idle", "", 0
        self.last = time.monotonic()
        if cmd == "frame":
            self.mode, self.h = "manual", p["h"][:]
        elif cmd == "play":
            self.mode, self.pattern, self.config = "pattern", p["pattern"], p
        elif cmd in ("home", "setup_down"):
            self.mode = "idle" if cmd == "home" else "setup"
            self.h = [0]*16
        else:
            self.h = self.current[:]
            self.released = cmd == "release"
        return dict(type="ack", id=p.get("id"))

    def sample(self):
        now = time.monotonic()
        if self.mode == "manual" and now-self.last >= .5:
            self.mode, self.h = "idle", self.current[:]
        if self.pattern:
            length = dict(wave=2.6, plus=4, ripple=2.1, spiral=7.4)[self.pattern]
            t = (now-self.last)*self.config["speed"]
            if t >= length and not self.config["repeat"]:
                self.apply(dict(cmd="home"))
            else:
                self.progress = t % length / length
                self.h = [round(self.config["max_h"]*shape(self.pattern,i,t%length)) for i in range(16)]
        delta = [a-b for a,b in zip(self.h,self.current)]
        scale = min(1, 39/max(1,*map(abs,delta)))
        self.current = [round(a+b*scale) for a,b in zip(self.current,delta)]
        output = "released" if self.released else "moving" if any(delta) else "holding"
        return dict(v=1,type="telemetry",ms=int((now-self.start)*1000),mode=self.mode,
                    servo=output,pattern=self.pattern,progress=self.progress,
                    target=self.h[:],current=self.current[:],driver_ok=True)


def shape(pattern,i,t):
    r,c = divmod(i,4)
    def bump(x):
        return math.sin(math.pi*x) if 0 < x < 1 else 0
    if pattern == "wave":
        return bump(t-(r+c)*.25)
    if pattern == "plus":
        return (bump(t/2) if r in (1,2) or c in (1,2) else 0) if t<2 else (
            bump(t/2-1) if r==c or r+c==3 else 0)
    if pattern == "ripple":
        return bump((t-math.hypot(r-1.5,c-1.5)*.5)/.9)
    k = [0,1,2,3,11,12,13,4,10,15,14,5,9,8,7,6][i]
    return max(0,1-abs((5*t-3.5 if 5*t<=18.5 else 33.5-5*t)-k)/3.5)
