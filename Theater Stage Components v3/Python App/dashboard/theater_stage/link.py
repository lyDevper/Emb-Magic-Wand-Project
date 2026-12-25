import json
import queue
import time

import serial
from PySide6.QtCore import QThread, Signal


def encode(packet):
    return (json.dumps(dict(packet, v=1), separators=(",", ":"), allow_nan=False) + "\n").encode()


def decode(data):
    try:
        p = json.loads(data)
    except (ValueError, UnicodeError):
        return None  # ESP boot output
    if not isinstance(p, dict) or p.get("v") != 1:
        return None
    if not isinstance(p.get("type"), str):
        return None
    if p.get("type") == "telemetry":
        for key in ("current", "target"):
            h = p.get(key)
            if not isinstance(h, list) or len(h) != 16 or any(type(x) != int or not 0 <= x <= 100 for x in h):
                return None
        if not all(isinstance(p.get(k), str) for k in ("servo", "mode", "pattern")):
            return None
        if type(p.get("ms")) != int or not isinstance(p.get("progress"), (int,float)) or not 0 <= p["progress"] <= 1:
            return None
    return p


class Link(QThread):
    packet = Signal(dict)
    message = Signal(str)

    def __init__(self, port):
        super().__init__()
        self.port = port
        self.outbox = queue.Queue(16)

    def run(self):
        try:
            with serial.Serial(port=None, baudrate=115200, timeout=.02, write_timeout=.25) as device:
                device.port = self.port
                device.dtr = device.rts = False
                device.open()
                self.exchange(device)
        except (OSError, ValueError) as e:
            self.message.emit(str(e))

    def exchange(self, device):
        next_ping = 0
        deadline = time.monotonic() + 6
        identified = False
        buf = bytearray()
        while not self.isInterruptionRequested():
            now = time.monotonic()
            if now > deadline:
                self.message.emit("No stage response. Check port and firmware.")
                return
            if now >= next_ping:
                device.write(encode(dict(type="ping" if identified else "hello", id=0)))
                next_ping = now + 1
            if identified and not self.outbox.empty():
                device.write(encode(self.outbox.get_nowait()))
            buf.extend(device.read_until(b"\n", 514))
            if len(buf) > 514:
                buf.clear()
            if not buf.endswith(b"\n"):
                continue
            p = decode(buf)
            buf.clear()
            if not p:
                continue
            if p.get("type") == "info" and p.get("device") == "MagicalTheaterStage":
                identified = True
            if identified:
                if p.get("type") in ("info", "telemetry"):
                    deadline = now + 3
                self.packet.emit(p)


