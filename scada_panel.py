"""Functional axis diagram. Cable identifiers refer to cabinet and robot base."""
from collections import deque
from time import monotonic

from PyQt5.QtCore import Qt, QPointF, QRectF
from PyQt5.QtGui import QColor, QFontMetricsF, QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import QWidget
from control_runtime import OperatingMode
from scada_system import MOTORS
from scada_overview import draw_cell

# Commissioning records from the ACOPOS export, not live device discovery.
AXES = (
    ('Плечо', 'ST17.1', 'SA00158', '4816', '54116576'),
    ('Предплечье', 'ST18.3', 'SA00230', '4816', '53255619'),
    ('Ход Z', 'ST18.2', 'SA00363', '4916', '54896685'),
    ('Инструмент', 'ST18.1', 'SA00326', '4916', '54896710'),
)


class ScadaSchemaCanvas(QWidget):
    """Four signal loops and a selected-axis inspector. No command handlers."""

    def __init__(self, app):
        super().__init__()
        self.app = app
        self.colors = app.colors
        self.selected = 0
        self.rows = []
        self.history = deque(maxlen=400)
        self.source = None
        self.overview = True
        self.joint_hits = []
        self.drive_hits = []
        self.hover = None
        self.setMinimumSize(720, 440)
        self.setFocusPolicy(Qt.StrongFocus)
        self.setAccessibleName('Общая схема. Стрелками выберите ось, Enter откроет паспорт, Esc вернёт схему.')
        self.setMouseTracking(True)

    def sample(self, robot):
        mode = self.app._runtime_mode
        if mode != self.source:
            self.history.clear()
            self.source = mode
        now = monotonic()
        if (self.history and now - self.history[-1][0] < .05
                and (self.history[-1][1][0] is not None) == (self.app._fresh or mode is OperatingMode.SIMULATION)):
            return
        sim = mode is OperatingMode.SIMULATION
        values = tuple(a['curr'] if sim else a['pos'] if self.app._fresh else None
                       for a in robot.r1c4_axes)
        self.history.append((now, values))

    def toggle_view(self):
        self.overview = not self.overview
        self.app.scada_save.setVisible(not self.overview)
        self.app.scada_switch.setText('Паспорта осей  →' if self.overview else '←  Общая схема')
        self.rows = []
        self.joint_hits = []
        self.drive_hits = []
        self.hover = None
        self._size_panel()
        self.update()

    def _size_panel(self):
        self.setMinimumHeight(440 if self.overview else 460 if self.width() >= 1090 else 605)

    def resizeEvent(self, event):
        self._size_panel()
        super().resizeEvent(event)

    def hit(self, pos):
        for group in (self.rows, self.joint_hits, self.drive_hits):
            for i, rect in enumerate(group):
                if rect.contains(pos):
                    return i
        return None

    def mouseMoveEvent(self, event):
        self.hover = self.hit(event.pos())
        self.setCursor(Qt.PointingHandCursor if self.hover is not None else Qt.ArrowCursor)
        self.update()

    def leaveEvent(self, event):
        self.hover = None
        self.update()
        super().leaveEvent(event)

    def mousePressEvent(self, event):
        i = self.hit(event.pos())
        if i is not None and event.button()==Qt.LeftButton:
            self.selected = i
            if self.overview:
                self.toggle_view()
            self.update()

    def keyPressEvent(self, event):
        if event.key() in (Qt.Key_Down, Qt.Key_Up, Qt.Key_Left, Qt.Key_Right):
            step = 1 if event.key() in (Qt.Key_Down, Qt.Key_Right) else -1
            self.selected = (self.selected + step) % 4
            self.update()
        elif (self.overview and event.key() in (Qt.Key_Return,Qt.Key_Enter)) or (
                not self.overview and event.key()==Qt.Key_Escape):
            self.toggle_view()
        else:
            super().keyPressEvent(event)

    def paintEvent(self, event):
        robot = self.app.get_current_robot()
        if robot is None:
            return
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        try:
            if self.overview:
                draw_cell(self, p, robot, AXES)
            else:
                self._paint(p, robot)
        finally:
            p.end()

    def _paint(self, p, robot):
        c = dict(self.colors)
        dark = self.app.dark_mode
        c['signal'] = QColor('#54D6BE' if dark else '#00796B')
        c['power'] = QColor('#88BFFF' if dark else '#1659A4')
        c['muted'] = c['mid']
        c['focus'] = QColor('#21394B' if dark else '#E4F2FF')
        sim = self.app._runtime_mode is OperatingMode.SIMULATION
        fresh = sim or self.app._fresh
        if not fresh:
            c['signal'] = c['muted']
        active = sim and self.app.drive.isChecked() and robot.r1c4_estop
        w, h = self.width(), self.height()
        wide = w >= 1090
        left = w - min(405, int(w*.285)) - 14 if wide else w
        bottom = h - 62 if wide else h - 256
        row_h = (bottom-64)/4
        def box(rect, fill='panel', edge='border', radius=8):
            p.setBrush(c[fill])
            p.setPen(QPen(c[edge],1))
            p.drawRoundedRect(rect,radius,radius)

        def label(x,y,width,value,size=13,color='text',bold=False,align=Qt.AlignLeft):
            f = p.font()
            f.setPixelSize(size)
            f.setBold(bold)
            p.setFont(f)
            p.setPen(c[color])
            text = QFontMetricsF(f).elidedText(str(value), Qt.ElideRight, max(1,width))
            p.drawText(QRectF(x,y-12,width,24),align | Qt.AlignVCenter,text)

        def line(x,y,x2,y2,color='border',dash=False,weight=1):
            p.setPen(QPen(c[color],weight,Qt.DashLine if dash else Qt.SolidLine))
            p.drawLine(QPointF(x,y),QPointF(x2,y2))

        def arrow(x,y,x2,color,reverse=False):
            line(x,y,x2,y,color,reverse,1.7)
            dx = 7 if reverse else -7
            p.setBrush(c[color])
            p.setPen(Qt.NoPen)
            p.drawPolygon(QPolygonF([QPointF(x2,y),QPointF(x2+dx,y-4),QPointF(x2+dx,y+4)]))

        # Top line separates source, program state and the physical cable legend.
        box(QRectF(1,1,left-2,36))
        label(13,19,164,'R1C-4   /   ACOPOS P3',12,'text',True)
        label(181,19,left*.32,('DRIVE ON' if active else 'DRIVE OFF') if sim
              else ('ROS 2 · чтение' if fresh else 'Нет данных'),12,'muted',True)
        arrow(left-337,19,left-310,'power')
        label(left-302,19,122,'X60 → X2  Питание',12,'power')
        arrow(left-151,19,left-178,'signal',True)
        label(left-144,19,141,'X1 → X10  Сигнал',12,'signal')
        motor = left*.335
        encoder = left*.734
        for x,title in ((14,'КАНАЛ ПРИВОДА'),(motor,'ДВИГАТЕЛЬ'),(encoder,'ЭНКОДЕР')):
            label(x,52,left*.25,title,11,'muted',True)

        self.rows = []
        for i,(name,station,serial,date,enc) in enumerate(AXES):
            j,axis = robot.joints[i],robot.r1c4_axes[i]
            y=64+i*row_h
            rect=QRectF(1,y,left-2,row_h-6)
            self.rows.append(rect)
            chosen = i == self.selected
            box(rect,'focus' if chosen else 'panel','power' if chosen else 'border')
            cy = y+(row_h-6)*.5
            top = cy-9
            base = rect.bottom()-11
            unit='мм' if i==2 else '°'
            speed=f"{axis['speed']:.3f} {unit}/с" if fresh and (sim or axis.get('has_velocity')) else '—'
            pos=f"{j['angle']:+.3f} {unit}" if fresh else '—'
            alarm = sim and (j['load']>=88 or j['temp']>40 or self.app._delay_count[i]>=25)
            accent='warn' if alarm else 'power' if chosen else 'muted'
            label(15,top-10,46,'J'+str(i+1),19,accent,True)
            label(57,top-10,motor-117,name,13,'text',True)
            label(15,top+11,motor-88,station+'   ·   '+('Проверить' if alarm else 'P3'),12,accent)
            # Power goes out to the motor. Dashed route brings position back.
            arrow(motor-59,top,motor-10,'power')
            p.setBrush(Qt.NoBrush)
            p.setPen(QPen(c['power'],1.6))
            p.drawEllipse(QPointF(motor+16,top),15,15)
            label(motor,top,32,'M',15,'power',True,Qt.AlignCenter)
            label(motor+43,top-10,encoder-motor-92,
                  f"{axis['curr']:.3f} А   ·   {j['temp']:.3f} °C" if sim else 'Ток и t° недоступны',13,'text',True)
            label(motor+43,top+11,encoder-motor-92,speed,13,'muted')
            line(encoder-44,top-2,encoder-8,top-2,'muted')
            line(encoder-44,top+2,encoder-8,top+2,'muted')
            box(QRectF(encoder,top-13,26,26),'panel','signal',4)
            label(encoder,top,26,'E',14,'signal',True,Qt.AlignCenter)
            label(encoder+36,top-10,left-encoder-44,pos,16,'text',True)
            label(encoder+36,top+11,left-encoder-44,
                  'Модель' if sim else 'JointState' if fresh else 'Нет данных',12,'muted')
            line(encoder+13,top+13,encoder+13,base,'signal',True)
            arrow(encoder+13,base,43,'signal',True)
            line(43,base,43,top+22,'signal',True)

        # Auxiliaries do not form part of the motor feedback circuit.
        for i,(title,value) in enumerate((
            ('Шина модели',f'{robot.bus_voltage:.1f} В'),
            ('Мощность',self.app.energy_monitor_labels['power'].text()),
            ('AIR1 · сценарий','6,0 бар'),
            ('Вакуум · модель',f'−{robot.vacuum*10:.1f} кПа' if active and robot.vacuum else '0 кПа'))):
            width = left/4
            x = i*width
            box(QRectF(x+1,bottom+1,width-6,58))
            label(x+12,bottom+17,width-22,title,12,'muted')
            label(x+12,bottom+39,width-22,value if sim else 'Нет канала',15,'text',True)

        i = self.selected
        name,station,serial,date,enc = AXES[i]
        j,axis = robot.joints[i],robot.r1c4_axes[i]
        code,rated,kt=MOTORS[i]
        detail=QRectF(left+14,1,w-left-15,h-2) if wide else QRectF(1,bottom+70,w-2,185)
        box(detail)
        x,y=detail.left()+15,detail.top()+18
        width=detail.width()-30 if wide else detail.width()*.5-25
        label(x,y,width,f'J{i+1}  /  {name}',17,'text',True)
        label(x,y+24,width,'Паспорт  ·  выгрузка ACOPOS',12,'muted')
        step=31 if wide else 22
        for n,(title,val) in enumerate((('Привод',station),('Двигатель',code),
                       ('Серийный №',serial+' · '+date),('Энкодер',enc+' A - 1820725-02'),
                       ('I ном.',f'{rated:.3f} А'),('Kt',f'{kt:.4f} Н·м/А'))):
            yy=y+49+n*step
            label(x,yy,94,title,12,'muted')
            label(x+96,yy,width-96,val,12,'text',True,Qt.AlignRight)
        if wide:
            line(x,y+226,x+width,y+226)
            y+=251
        else:
            x=detail.center().x()+12
        units='мм' if i==2 else '°'
        label(x,y,width,('Ток модели, А' if sim else 'Положение, '+units)+'   ·   20 с',13,'text',True)
        # Shared monotonic clock, fixed engineering scale, explicit telemetry gaps.
        graph=QRectF(x+37,y+25,width-40,detail.bottom()-y-81)
        self.chart_rect=QRectF(x-8,y-15,width+16,detail.bottom()-y-3).toAlignedRect()
        low,high=(0,rated*1.2) if sim else (j['min'],j['max'])
        for k in range(3):
            yy=graph.top()+k*graph.height()/2
            line(graph.left(),yy,graph.right(),yy)
            label(x-4,yy,38,f'{high-k*(high-low)/2:.1f}' if sim else f'{high-k*(high-low)/2:.0f}',10,'muted')
        if sim:
            yy=graph.bottom()-graph.height()*rated/high
            line(graph.left(),yy,graph.right(),yy,'muted',True)
        prev=None
        now=monotonic()
        for stamp,values in (self.history if self.source is self.app._runtime_mode else ()):
            v=values[i]
            if v is None or now-stamp>20:
                prev=None
                continue
            xx=graph.right()-(now-stamp)*graph.width()/20
            yy=graph.bottom()-graph.height()*min(1,max(0,(v-low)/(high-low)))
            if prev and stamp-prev[2]<.5:
                line(prev[0],prev[1],xx,yy,'signal',False,2)
            prev=(xx,yy,stamp)
        value=f"{axis['curr']/rated:.0%} от I ном." if sim else ('ROS 2' if fresh else 'Нет данных')
        label(x,detail.bottom()-34,width*.48,value,13,'signal',True)
        effort=axis.get('effort') if fresh else None
        if effort is not None:
            unit='Н' if i==2 else 'Н·м'
            label(x+width*.48,detail.bottom()-34,width*.52,f'{effort:+.2f} {unit}',13,'text',True,Qt.AlignRight)
        label(x,detail.bottom()-14,width,'Выбор оси · щелчок по строке или ↑ ↓',11,'muted')
