import os
import sys
from pathlib import Path
import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "dashboard"))
from theater_stage.app import QApplication, Window
from theater_stage.link import decode, encode, Link
from theater_stage.mock import Mock, shape


def test_wire():
    packet = dict(type="frame",seq=1,h=[50]*16)
    raw = encode(packet)
    assert raw.endswith(b"\n") and len(raw)<512
    assert decode(raw)==dict(packet,v=1)
    for bad in [b"boot",b"\xff",b"{}",b'{"v":2}',b'{"v":1,"type":"telemetry"}']:
        assert decode(bad) is None
    sample=Mock().sample()
    assert decode(encode(sample))==sample
    sample["current"][5]=101
    assert decode(encode(sample)) is None


def test_handshake():
    link=Link("fake")
    link.outbox.put(dict(type="cmd",cmd="home",id=1))
    packets=[]
    link.packet.connect(packets.append)
    class Device:
        lines=[b"boot\n",b'{"v":1,"type":"info",',b'"device":"MagicalTheaterStage"}\n']
        sent=[]
        def write(self,data):
            self.sent.append(decode(data))
        def read_until(self,*args):
            if not self.lines:
                raise EOFError
            assert len(self.sent)==1
            return self.lines.pop(0)
    device=Device()
    with pytest.raises(EOFError):
        link.exchange(device)
    assert [p["type"] for p in device.sent]==["hello","cmd"]
    assert packets[0]["device"]=="MagicalTheaterStage"


@pytest.mark.parametrize("pattern,length",[("wave",2.6),("plus",4),("ripple",2.1),("spiral",7.4)])
def test_patterns(pattern,length):
    vals=[shape(pattern,i,length*k/100) for k in range(101) for i in range(16)]
    assert min(vals)==0 and .95<max(vals)<=1
    m=Mock()
    m.apply(dict(cmd="play",pattern=pattern,speed=1,max_h=70,repeat=False))
    m.last-=length+.01
    assert m.sample()["mode"]=="idle" and m.h==[0]*16


def test_window():
    app=QApplication.instance() or QApplication([])
    w=Window()
    w.port.setCurrentText("Simulation")
    w.toggle()
    assert w.number==0 and w.bar.isEnabled()
    w.manual.click()
    w.edit(5,50)
    w.tick()
    assert w.mock.h[5]==50 and sum(w.mock.h)==50
    w.command("release")
    w.play()
    assert w.notice.text()=="RELEASED"
    w.command("resume")
    w.command("setup_down")
    w.play()
    assert w.notice.text()=="IN_SETUP"
    w.command("run")
    w.play()
    assert w.mock.mode=="pattern"
    w.command("stop")
    assert w.mock.mode=="idle"
    w.toggle()
    assert not w.bar.isEnabled()
    w.close()

