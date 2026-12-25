"""Run from docs with PySide6-Essentials and odfpy installed."""
from PySide6.QtGui import QGuiApplication,QPainter,QImage,QFont,QColor,QPdfWriter,QPen
from PySide6.QtCore import Qt,QRectF
from odf.opendocument import OpenDocumentText
from odf import text,style,draw
import sys
sys.path.insert(0,"../dashboard")
from theater_stage.mock import shape

app=QGuiApplication([])
navy="#11273d"
green="#08796e"
def canvas(h):
    global im,p
    im=QImage(1200,h,QImage.Format_RGB32)
    im.fill(navy)
    p=QPainter(im)
    p.setRenderHint(QPainter.Antialiasing)

def font(n,bold=False):
    f=QFont("Segoe UI")
    f.setPixelSize(n)
    f.setBold(bold)
    return f

def put(x,y,w,h,s,n=23,c="white",b=False):
    p.setFont(font(n,b))
    p.setPen(QColor(c))
    p.drawText(QRectF(x,y,w,h),Qt.AlignCenter,s)

def box(x,y,w,name,detail,color):
    p.setPen(Qt.NoPen)
    p.setBrush(QColor(color))
    p.drawRoundedRect(QRectF(x,y,w,106),13,13)
    put(x,y+10,w,40,name,26,"white",True)
    put(x,y+52,w,40,detail,21,"#d7eff4")

canvas(570)
put(30,16,1140,54,"CONTROL PATH    /    one request per 20 ms cycle",25,"#78e7d5",True)
for i,(a,b) in enumerate([("Python dashboard","Optional USB client"),("SerialController","Parse & validate"),("StageEngine","Mode + pattern"),("StageQueue","MotorFrame • 16 heights"),("ServoController","Synchronized steps"),("PCA9685","16 PWM outputs")]):
    x=[40,445,850,850,445,40][i]
    y=95 if i<3 else 303
    box(x,y,310,a,b,green if i in (2,3,4) else "#284762")
for x in (350,755):
    put(x,95,95,106,"→",45,"#ffd08a")
    put(x,303,95,106,"←",45,"#ffd08a")
put(850,201,310,102,"↓",45,"#ffd08a")
put(40,211,715,72,"USB 115200    •    Request FIFO 8    •    Motor frame slot 1",22,"#d4e4f0")
box(40,440,1120,"Return path    /    latest snapshot at 10 Hz","StageState   →   SerialController   →   USB   →   dashboard grid, graph and CSV","#213b52")
p.end()
im.save("architecture.png")

canvas(790)
put(20,12,1160,62,"TARGET HEIGHTS    /    one cycle at 1× speed",26,"#78e7d5",True)
for j,(name,duration) in enumerate(zip(["wave","plus","ripple","spiral"],[2.6,4,2.1,7.4])):
    y=90+168*j
    put(5,y+24,205,40,["Wave","Plus / Cross","Ripple","Spiral"][j],25,"white",True)
    put(5,y+66,205,40,f"{duration:.1f} s",23,"#ffd08a")
    for k in range(6):
        x=233+161*k
        t=(k+.5)*duration/6
        for i in range(16):
            v=shape(name,i,t)
            color=QColor.fromRgb(int(37+54*v),int(66+175*v),int(90+109*v))
            p.fillRect(x+i%4*29,y+i//4*29,26,26,color)
        put(x-20,y+117,154,32,f"{t:.2f} s",19,"#c9dce9")
p.end()
im.save("patterns.png")

pages=[
("System architecture","The ESP32 owns the show","architecture.png",[
("01   /   Standalone operation","At power-up the board checks the PCA9685 and commands home one channel at a time. After about 2.4 seconds the stage holds at zero. No computer, Wi-Fi or heartbeat is required. A reset repeats this sequence."),
("02   /   Timing and ownership","The core 1 control task runs StageEngine before ServoController every 20 ms. Only ServoController writes the driver. Core 0 handles USB independently. The Arduino loop updates GPIO 25 from the latest LED status."),
("03   /   What survives a disconnect","An onboard effect continues as long as the board stays powered and does not reset. A one-shot ends at home. Repeat continues until interrupted. Manual input expires after 500 ms and holds the interpolated command.")]),
("Operator console","Read the stage before moving it","dashboard.png",[
("Connect and observe","Start dashboard/run.bat --mock to rehearse. For hardware, start run.bat, select the COM port and connect. Close other serial tools first. Verify uptime and servo state. Some USB adapters reset the board when opened."),
("Manual and pattern controls","Select Manual, then drag inside a cell. Top is 100%. The amber line shows the target and teal shows the interpolated command. No height sensor is fitted. Play sends the current speed, amplitude and repeat settings once."),
("Stop, Home and Release","Stop holds the current command. Home lowers all channels. Release disables pulses while power remains connected. Resume reapplies stored angles. Support the mechanism before release because axes can drift.")]),
("Motion reference","Four effects on the ESP32","patterns.png",[
("Read across each row","Each sample shows 16 targets at the printed time. Bright mint means high. Dark blue means down. The upper left cell is channel 0. Channel 5 is the second cell of the second row. These previews use the simulator at maximum amplitude."),
("Time and amplitude","Wave staggers a sine bump by row plus column. Plus alternates two masks. Ripple delays each cell by distance from center. Spiral follows an inward path then reverses. Duration equals the listed time divided by speed. At 1.5× a ripple takes 1.4 seconds."),
("Trajectory limits","The controller scales each channel step by its share of the largest remaining angular difference. At 300° per second the largest step is 6° per tick. Fast patterns can change targets before every motor reaches its previous command.")]),
("Firmware integration","Send a complete motor frame",None,[
("One producer","StageEngine is the active producer. Add future wand or conductor selection inside this layer. An unrelated task writing the same queue could replace a pending pose. Do not instantiate a second StageQueue for the same stage."),
("Example   /   channel 5 at 50%","uint8_t heights[NUM_CELLS] = {};\nheights[5] = 50;\nmotors.sendMotorFrame(heights);\n\nCall this in the selected producer branch. The other 15 channels target zero. Supply 16 percentages, each from 0 to 100. The queue copies them, so a local array is sufficient."),
("Frame versus command","sendMotorFrame overwrites one pending frame. sendMotorCommand appends a discrete action to a four-entry FIFO. Check the Boolean result. Only the servo task calls receiveMotorFrame and receiveMotorCommand. A command discards a pending frame in that tick."),
("Modes and output states","Idle, manual, pattern and setup describe intent. Initializing, holding, moving, released and fault describe the output. During release only Release and Resume are accepted. During setup, play and frames are rejected. Return to run holds the current pose."),
("Calibration","ServoController.cpp retains the v2 tables. Zero maps to 157° and full travel to 80°. Each channel uses a nominal 450–2550 microsecond scale over 180°. Verify the actual linkage before extending travel. Assembly Up is disabled because the v2 label and code disagree.")]),
("Communication reference","Follow a USB session",None,[
("01   /   Identify the board","Use 115200 baud, 8N1. Send one UTF-8 JSON object per line, at most 512 bytes before LF. Ignore boot output. Send the following line and check for info with device MagicalTheaterStage.\n\n{\"v\":1,\"type\":\"hello\",\"id\":0}"),
("02   /   Read state","The board publishes a snapshot every 100 ms. Send ping once per second. After 3.5 seconds without hello or ping the board stops telemetry. This does not stop the control loop. Wait for the homing sequence to finish."),
("03   /   Play one ripple","{\"v\":1,\"type\":\"cmd\",\"id\":7,\"cmd\":\"play\",\"pattern\":\"ripple\",\n\"speed\":1.0,\"max_h\":80,\"repeat\":false}\n\nSend the example on a single line. The ack with id 7 confirms acceptance. Check mode, servo and progress to follow playback. Commands are never automatically replayed on reconnect."),
("04   /   Diagnose a rejected request","An error includes code and id. Check NOT_READY for boot or driver failure, RELEASED for disabled outputs and IN_SETUP for assembly mode. BUSY indicates a full request FIFO. Check state before retrying. See protocol.md for every field and error."),
("05   /   Capture evidence","Select a channel in Telemetry. The graph displays the latest 200 samples, about 20 seconds. CSV records all 16 target and commanded values. Stop recording to flush the file. Serial monitor retains the last 500 displayed lines.")]),
("Bench commissioning","Verify the physical stage",None,[
("01   /   Build and inspect","Select WEMOS LOLIN32 Lite in Arduino IDE. Use ESP32 3.x, ArduinoJson 7, Adafruit PWM Servo Driver and Adafruit BusIO. Open firmware/Magical_Theater_Stage/Magical_Theater_Stage.ino. The firmware contains no network service."),
("02   /   Confirm the wiring","Check SDA GPIO 19, SCL GPIO 23, PCA9685 address 0x40 and status LED GPIO 25. Confirm the dedicated servo supply and common ground. Reset causes motion. Test first with linkages isolated and clearance verified."),
("03   /   Read the indicator","Steady light indicates ordinary operation. Two flashes indicate released outputs. Rapid flashes indicate a driver or initialization problem. A missing driver at boot or a failed periodic address probe latches a fault. Correct the cause and reset. A fault cannot guarantee that the driver stopped generating pulses."),
("04   /   Commission in small steps","Check channel order with a small change on one channel. Home the grid, then run a low-amplitude wave. Verify Stop, Release and Resume with the mechanism supported. Check setup down and run. Keep Assembly Up unavailable until its angle is verified."),
("05   /   Prove independence","With independent power, start a repeating ripple. Close the app and observe continued movement. Reconnect and compare uptime to detect resets. Check a manual pose after 500 ms of silence. Record the results in bench.md. Simulation cannot establish mechanical travel or electrical behavior.")])]

doc=OpenDocumentText()
layout=style.PageLayout(name="A4")
layout.addElement(style.PageLayoutProperties(pagewidth="21cm",pageheight="29.7cm",margin="1.7cm"))
doc.automaticstyles.addElement(layout)
doc.masterstyles.addElement(style.MasterPage(name="Standard",pagelayoutname=layout))
def make_style(name,pt,c,b=False,before=False):
    st=style.Style(name=name,family="paragraph")
    st.addElement(style.TextProperties(fontfamily="Segoe UI",fontsize=f"{pt}pt",color=c,fontweight="bold" if b else "normal"))
    st.addElement(style.ParagraphProperties(marginbottom="0.22cm",lineheight="118%",breakbefore="page" if before else "auto"))
    doc.styles.addElement(st)
    return st

tag=make_style("Tag",10,green,True)
new=make_style("New",10,green,True,True)
title=make_style("Title",21,navy,True)
heading=make_style("Heading",12,green,True)
body=make_style("Body",10.5,navy)
pdf=QPdfWriter("Stage-v3.pdf")
pdf.setResolution(150)
pdf.setTitle("Theater Stage v3 | Operator and integration guide")
writer=QPainter(pdf)
sheet=QImage(900,850,QImage.Format_RGB32)
sheet.fill("#ccd7dd")
sp=QPainter(sheet)
for i,(category,name,pic,sections) in enumerate(pages):
    if i: pdf.newPage()
    banner=f"THEATER STAGE    /    V3.0     +     {category.upper()}                             0{i+1}   /   06"
    for st,s in [(new if i else tag,banner),(title,name)]:
        doc.text.addElement(text.P(stylename=st,text=s))
    if pic:
        a=QImage(pic)
        frame=draw.Frame(width="17cm",height=f"{17*a.height()/a.width():.3f}cm",anchortype="as-char")
        frame.addElement(draw.Image(href=doc.addPicture(pic),type="simple",show="embed",actuate="onLoad"))
        par=text.P(stylename=body)
        par.addElement(frame)
        doc.text.addElement(par)
    for h,s in sections:
        doc.text.addElement(text.P(stylename=heading,text=h))
        par=text.P(stylename=body)
        for j,line in enumerate(s.split("\n")):
            if j: par.addElement(text.LineBreak())
            par.addText(line)
        doc.text.addElement(par)

    page=QImage(1200,1697,QImage.Format_RGB32)
    page.fill("white")
    for device in [writer,QPainter(page)]:
        p=device
        p.save()
        p.scale(p.device().width()/1200,p.device().height()/1697)
        y=85
        def paragraph(s,n,c,b=False,gap=18):
            global y
            p.setFont(font(n,b))
            p.setPen(QColor(c))
            rect=p.drawText(QRectF(92,y,1016,1600),Qt.TextWordWrap|Qt.AlignLeft,s)
            y+=rect.height()+gap
        paragraph(banner,21,green,True,22)
        paragraph(name,49,navy,True,33)
        if pic:
            height=1016*a.height()/a.width()
            p.drawImage(QRectF(92,y,1016,height),a)
            y+=height+25
        for h,s in sections:
            paragraph(h,27,green,True,7)
            paragraph(s,23 if pic else 26,navy,False,20 if pic else 35)
        if y>1610: print("Check layout",i,y)
        p.restore()
        if p is not writer: p.end()
    sp.drawImage(300*(i%3),425*(i//3),page.scaledToWidth(296,Qt.SmoothTransformation))
writer.end()
sp.end()
sheet.save("../.build/pages.png")
doc.save("Stage-v3.odt")
