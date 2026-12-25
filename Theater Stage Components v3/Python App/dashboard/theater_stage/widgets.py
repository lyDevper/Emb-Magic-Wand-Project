from PySide6.QtCore import Qt, Signal, QRectF
from PySide6.QtGui import QColor, QPainter, QPen, QFont
from PySide6.QtWidgets import QWidget


class Grid(QWidget):
    edit = Signal(int,int)

    def __init__(self):
        super().__init__()
        self.setMinimumSize(370,340)
        self.target = self.current = [0]*16
        self.drag = None
        self.manual = False

    def cell(self,i):
        w,h = self.width()/4,self.height()/4
        return QRectF(i%4*w+4,i//4*h+4,w-8,h-8)

    def paintEvent(self,event):
        p=QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        for i in range(16):
            box=self.cell(i)
            p.setPen(Qt.NoPen)
            p.setBrush(QColor("#20364b"))
            p.drawRoundedRect(box,9,9)
            fill=box.adjusted(3,3,-3,-3)
            fill.setTop(fill.bottom()-fill.height()*self.current[i]/100)
            p.setBrush(QColor("#12796f"))
            p.drawRoundedRect(fill,6,6)
            y=int(box.bottom()-4-(box.height()-8)*self.target[i]/100)
            p.setPen(QPen(QColor("#ffc77c"),2))
            p.drawLine(int(box.left()+7),y,int(box.right()-7),y)
            p.setFont(QFont("Segoe UI",9))
            p.setPen(QColor("#c3d8e6"))
            p.drawText(box.adjusted(10,7,0,0),Qt.AlignLeft,str(i).zfill(2))
            p.setFont(QFont("Segoe UI",16,QFont.Bold))
            p.setPen(QColor("white"))
            p.drawText(box,Qt.AlignCenter,f"{self.current[i]}%")

    def mousePressEvent(self,event):
        if event.button()==Qt.LeftButton and self.manual:
            self.drag=next((i for i in range(16) if self.cell(i).contains(event.position())),None)
            self.mouseMoveEvent(event)

    def mouseMoveEvent(self,event):
        if self.drag is not None and self.manual:
            rect=self.cell(self.drag)
            v=round(100*(rect.bottom()-event.position().y())/rect.height())
            self.edit.emit(self.drag,max(0,min(v,100)))

    def mouseReleaseEvent(self,event):
        self.drag=None


class Trace(QWidget):
    def __init__(self):
        super().__init__()
        self.samples=[]

    def paintEvent(self,event):
        p=QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        for y in (0,25,50,75,100):
            p.setPen(QColor("#91aaba"))
            pos=20+int((100-y)*(self.height()-40)/100)
            p.drawText(0,pos+4,f"{y}%")
            p.setPen(QColor("#253e53"))
            p.drawLine(50,pos,self.width(),pos)
        for j,color in enumerate(("#ffc77c","#41ddba")):
            p.setPen(QPen(QColor(color),2))
            prev=None
            for i,pair in enumerate(self.samples):
                pt=(50+int(i*(self.width()-56)/199),20+int((100-pair[j])*(self.height()-40)/100))
                if prev:
                    p.drawLine(*prev,*pt)
                prev=pt
