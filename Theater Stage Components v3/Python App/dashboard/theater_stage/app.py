import csv
import json
import queue
import sys
from datetime import datetime

from PySide6.QtCore import Qt, QTimer
from PySide6.QtWidgets import (QApplication, QWidget, QPushButton, QLabel, QComboBox,
    QHBoxLayout, QVBoxLayout, QTabWidget, QSlider, QCheckBox, QPlainTextEdit,
    QFileDialog, QSpinBox, QProgressBar)
from serial.tools import list_ports

from .link import Link
from .widgets import Grid, Trace
from .mock import Mock

STYLE = """
QWidget {background:#101e2e; color:#eaf3f9; font:10pt "Segoe UI";}
QPushButton,QComboBox,QSpinBox {background:#243a50;border:1px solid #36516a;border-radius:6px;padding:8px 13px;}
QPushButton:hover {background:#385671;}
QPushButton:checked,QPushButton#primary {background:#42daba;color:#102636;font-weight:bold;}
QPushButton:disabled {color:#8396a8;background:#1c3043;}
QLabel#title {font:bold 17pt "Segoe UI";}
QLabel#label {color:#61deca;font-weight:bold;}
QTabBar::tab {padding:11px 21px;color:#a5b9cb;}
QTabBar::tab:selected {border-bottom:2px solid #42daba;color:white;}
QTabWidget::pane {border:0px;border-top:1px solid #33495f;}
QSlider::groove:horizontal,QProgressBar {background:#284052;height:6px;border-radius:3px;}
QSlider::handle:horizontal {width:14px;background:#42daba;border-radius:7px;margin:-4px 0;}
QProgressBar::chunk {background:#42daba;}
QPlainTextEdit {font:10pt Consolas;}
"""


def row(layout,*items):
    line=QHBoxLayout()
    layout.addLayout(line)
    for item in items:
        if item is None:
            line.addStretch()
        else:
            line.addWidget(item)


def button(name,slot):
    b=QPushButton(name)
    b.clicked.connect(slot)
    return b


def label(text):
    w=QLabel(text)
    w.setObjectName("label")
    return w


class Window(QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Theater Stage  /  v3")
        self.setStyleSheet(STYLE)
        self.resize(950,700)
        self.link=self.mock=self.file=None
        self.number=0
        self.pending=None
        root=QVBoxLayout(self)
        root.setContentsMargins(24,20,24,20)
        title=QLabel("Theater Stage")
        title.setObjectName("title")
        self.port=QComboBox()
        self.refresh=button("Refresh",self.scan)
        self.scan()
        self.connect=button("Connect",self.toggle)
        row(root,title,label("  V3   /   USB"),None,self.port,self.refresh,self.connect)
        self.status=label("Offline")
        self.notice=QLabel("")
        row(root,self.status,None,self.notice)
        self.tabs=QTabWidget()
        root.addWidget(self.tabs,1)
        controls=QWidget()
        self.tabs.addTab(controls,"Stage control")
        body=QHBoxLayout(controls)
        body.setSpacing(30)
        left=QVBoxLayout()
        body.addLayout(left,3)
        row(left,label("MOTOR GRID    /    4 × 4"),None,QLabel("Amber target   •   Teal commanded"))
        self.grid=Grid()
        self.grid.edit.connect(self.edit)
        left.addWidget(self.grid,1)
        right=QVBoxLayout()
        body.addLayout(right,2)
        self.manual=button("Manual   /   Drag a cell",self.manual_changed)
        self.manual.setCheckable(True)
        right.addWidget(self.manual)
        right.addSpacing(12)
        right.addWidget(label("ONBOARD PATTERN"))
        self.pattern=QComboBox()
        self.pattern.addItems(["Wave","Plus / Cross","Ripple","Spiral"])
        right.addWidget(self.pattern)
        self.speed=self.slider(right,"Speed",3,20,10,lambda x:f"{x/10:.1f}×")
        self.height=self.slider(right,"Maximum height",20,100,100,lambda x:f"{x}%")
        self.repeat=QCheckBox("Repeat on ESP32")
        right.addWidget(self.repeat)
        play=button("Play pattern",self.play)
        play.setObjectName("primary")
        right.addWidget(play)
        self.progress=QProgressBar()
        self.progress.setTextVisible(False)
        self.progress.setFixedHeight(6)
        right.addWidget(self.progress)
        right.addStretch()
        setup=self.page("Setup")
        setup.addWidget(label("ASSEMBLY   /   PCA9685   •   0x40"))
        setup.addWidget(QLabel("Channels 0–15    •    0% = 157°    •    100% = 80°    •    50 Hz\n\n"
                              "Use Manual on Stage control to move one cell. Verify linkage clearance first.\n"
                              "Assembly Up is disabled. The v2 panel says 70° but the firmware used 0°."))
        row(setup,button("Assembly down",lambda:self.command("setup_down")),
            button("Return to run",lambda:self.command("run")),None)
        setup.addStretch()
        graph=self.page("Telemetry")
        self.channel=QSpinBox()
        self.channel.setRange(0,15)
        self.trace=Trace()
        self.channel.valueChanged.connect(self.trace.samples.clear)
        self.record=button("Record CSV",self.capture)
        row(graph,label("CHANNEL"),self.channel,QLabel("Amber target   •   Teal commanded   /   Last 200 samples"),None,self.record)
        graph.addWidget(self.trace,1)
        monitor=self.page("Serial monitor")
        self.log=QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(500)
        monitor.addWidget(self.log)
        row(monitor,button("Clear",self.log.clear),button("Save log",self.save),None)
        self.bar=QWidget()
        actions=QHBoxLayout(self.bar)
        for title,cmd in [("Stop / Hold","stop"),("Home","home"),("Release PWM","release"),("Resume","resume")]:
            actions.addWidget(button(title,lambda checked=False,c=cmd:self.command(c)))
        root.addWidget(self.bar)
        self.ready(False)
        self.timer=QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(50)
        self.phase=False

    def slider(self,layout,text,low,high,default,fmt):
        value=label(fmt(default))
        row(layout,QLabel(text),None,value)
        s=QSlider(Qt.Horizontal)
        s.setRange(low,high)
        s.setValue(default)
        s.valueChanged.connect(lambda v:value.setText(fmt(v)))
        layout.addWidget(s)
        return s

    def page(self,title):
        page=QWidget()
        self.tabs.addTab(page,title)
        return QVBoxLayout(page)

    def scan(self):
        self.port.clear()
        self.port.addItems([p.device for p in list_ports.comports()]+["Simulation"])

    def ready(self,on):
        self.bar.setEnabled(on)
        for i in (0,1):
            self.tabs.widget(i).setEnabled(on)
        if not on:
            self.cancel_manual()

    def toggle(self):
        if self.link:
            self.link.requestInterruption()
            self.connect.setEnabled(False)
        elif self.mock:
            self.offline()
        else:
            self.connect.setText("Disconnect")
            self.port.setEnabled(False)
            self.refresh.setEnabled(False)
            self.notice.clear()
            self.status.setText("Synchronizing…")
            if self.port.currentText()=="Simulation":
                self.mock=Mock()
                self.receive(self.mock.sample())
            else:
                self.link=Link(self.port.currentText())
                self.link.packet.connect(self.receive)
                self.link.message.connect(self.notice.setText)
                self.link.finished.connect(self.offline)
                self.link.start()

    def offline(self):
        self.mock=self.link=None
        self.ready(False)
        self.status.setText("Offline   /   Last sample frozen")
        self.connect.setText("Connect")
        for w in (self.connect,self.port,self.refresh):
            w.setEnabled(True)
        if self.file:
            self.capture()

    def manual_changed(self,enabled):
        self.grid.manual=enabled
        self.pending=None
        self.desired=self.grid.target[:]

    def cancel_manual(self):
        self.manual.setChecked(False)
        self.manual_changed(False)

    def edit(self,i,v):
        self.desired[i]=v
        self.pending=self.desired[:]

    def play(self):
        self.command("play",pattern=["wave","plus","ripple","spiral"][self.pattern.currentIndex()],
                     speed=self.speed.value()/10,max_h=self.height.value(),repeat=self.repeat.isChecked())

    def command(self,cmd,**args):
        self.cancel_manual()
        self.number+=1
        self.send(dict(type="cmd",id=self.number,cmd=cmd,**args))

    def send(self,p):
        p["v"]=1
        self.log.appendPlainText("TX "+json.dumps(p))
        if self.mock:
            self.receive(self.mock.apply(p))
        elif self.link:
            try:
                self.link.outbox.put_nowait(p)
            except queue.Full:
                self.notice.setText("Transmit queue full. Request dropped.")

    def tick(self):
        if self.pending is not None:
            self.number+=1
            self.send(dict(type="frame",seq=self.number,h=self.pending))
            self.pending=None
        self.phase=not self.phase
        if self.mock and self.phase:
            self.receive(self.mock.sample())

    def receive(self,p):
        self.log.appendPlainText("RX "+json.dumps(p))
        if p["type"]=="error":
            self.notice.setText(p.get("code","Error"))
            self.cancel_manual()
        if p["type"]=="ack":
            self.notice.setText(f"Accepted   #{p['id']}")
        if p["type"]!="telemetry":
            return
        self.ready(p["servo"] not in ("initializing","fault"))
        prefix="SIMULATION" if self.mock else self.port.currentText()
        self.status.setText(f"{prefix}    /    {p['mode'].upper()}  {p['pattern'].upper()}    /    {p['servo'].upper()}    /    {p['ms']//1000} s")
        self.grid.target,self.grid.current=p["target"],p["current"]
        self.grid.update()
        self.progress.setValue(round(p["progress"]*100))
        i=self.channel.value()
        self.trace.samples.append((p["target"][i],p["current"][i]))
        self.trace.samples=self.trace.samples[-200:]
        self.trace.update()
        if self.file:
            self.writer.writerow([datetime.now().isoformat(),p["ms"],p["mode"],p["servo"],*p["target"],*p["current"]])

    def save(self):
        path,_=QFileDialog.getSaveFileName(self,"Save log","stage.log")
        if path:
            with open(path,"w",encoding="utf8") as f:
                f.write(self.log.toPlainText())

    def capture(self):
        if self.file:
            self.file.close()
            self.file=None
            self.record.setText("Record CSV")
        else:
            path,_=QFileDialog.getSaveFileName(self,"Record telemetry","stage.csv")
            if path:
                self.file=open(path,"w",newline="",encoding="utf8")
                self.writer=csv.writer(self.file)
                self.writer.writerow(["local_time","ms","mode","servo"]+[f"{name}_{i}" for name in ("target","current") for i in range(16)])
                self.record.setText("Stop recording")

    def closeEvent(self,event):
        if self.link:
            self.link.requestInterruption()
            self.link.wait()
        if self.file:
            self.file.close()


def main():
    app=QApplication(sys.argv)
    window=Window()
    if "--mock" in sys.argv:
        window.port.setCurrentText("Simulation")
        window.toggle()
    window.show()
    sys.exit(app.exec())
