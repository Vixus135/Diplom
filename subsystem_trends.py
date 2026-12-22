"""Short, in-memory time series. Sample every axis even when its page is hidden."""
from collections import deque
from time import monotonic

from PyQt5.QtCore import Qt, QPointF, QRectF
from PyQt5.QtGui import QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import QWidget, QVBoxLayout, QHBoxLayout, QLabel, QComboBox

from control_runtime import OperatingMode
from graph_export import trend_button

PAIRS = {
    'servo': ('Ток двигателя', 'Температура'),
    'mechanics': ('Скорость', 'Усилие привода'),
    'encoder': ('Положение', 'Задание − факт'),
    'air': ('Давление AIR-2', 'Вакуум'),
}


class Samples:
    def __init__(self):
        self.mode = None
        self.frames = deque(maxlen=400)

    def switch(self, mode):
        if mode != self.mode:
            self.frames.clear()
            self.mode = mode

    def append(self, app, r, gripped):
        self.switch(app._runtime_mode)
        now = monotonic()
        sim = self.mode is OperatingMode.SIMULATION
        valid = sim or app._fresh
        if self.frames:
            last, previous = self.frames[-1]
            if now-last < .08 and valid == (previous[0][4] is not None):
                return False
        frame = []
        for j,a in zip(r.joints,r.r1c4_axes):
            pos = j['angle']
            frame.append((a['curr'] if sim else None, j['temp'] if sim else None,
                          a['speed'] if valid and (sim or a.get('has_velocity')) else None,
                          a.get('effort') if valid else None, pos if valid else None,
                          j.get('target',pos)-pos if sim else None))
        frame.append(((5.5 if gripped else 0.) if sim else None,
                      (-10*r.vacuum if gripped else 0.) if sim else None))
        self.frames.append((now, frame))
        return True

    def series(self, kind, axis, index, now):
        offset = {'servo':0, 'mechanics':2, 'encoder':4, 'air':0}[kind]
        row = 4 if kind=='air' else axis
        return [(t,frame[row][offset+index]) for t,frame in self.frames if now-t<=30]


class Trend(QWidget):
    def __init__(self, app, kind, index):
        super().__init__()
        self.app, self.kind, self.index = app, kind, index
        self.setMinimumSize(250,148)
        self.setAccessibleName(PAIRS[kind][index])

    def paintEvent(self, event):
        p = QPainter(self)
        try:
            self.draw(p)
        finally:
            p.end()

    def draw(self,p):
        c = self.app.colors
        i = self.app.trend_axis
        linear = i==2
        units = {'servo':('А','°C'), 'mechanics':('мм/с','Н') if linear else ('°/с','Н·м'),
                 'encoder':('мм','мм') if linear else ('°','°'), 'air':('бар','кПа')}
        unit = units[self.kind][self.index]
        now = monotonic()
        points = self.app.samples.series(self.kind,i,self.index,now)
        color = c['accent' if not self.index else 'accent2']
        w,h = self.width(),self.height()
        p.setRenderHint(QPainter.Antialiasing)
        p.setBrush(c['card2'])
        p.setPen(Qt.NoPen)
        p.drawRoundedRect(QRectF(0,0,w,h),7,7)

        def text(x,y,width,s,tone,right=False,bold=False):
            f=p.font()
            f.setPixelSize(13 if bold else 11)
            f.setBold(bold)
            p.setFont(f)
            p.setPen(tone)
            p.drawText(QRectF(x,y-10,width,20),Qt.AlignVCenter |
                       (Qt.AlignRight if right else Qt.AlignLeft),s)

        text(12,18,w-112,PAIRS[self.kind][self.index],c['text'],bold=True)
        last=points[-1][1] if points else None
        text(w-115,18,103,f'{last:.3f} {unit}' if last is not None else '—',color,True,True)
        values=[v for _,v in points if v is not None]
        if not values:
            message='Ожидание данных' if not points else 'Нет данных по этому каналу'
            text(14,h/2,w-28,message,c['mid'])
            return
        lo,hi=min(values),max(values)
        pad=max((hi-lo)*.12,.05 if unit=='А' else .5)
        lo,hi=lo-pad,hi+pad
        left,right,top,bottom=62,w-14,43,h-26
        for n in range(3):
            y=top+(bottom-top)*n/2
            p.setPen(QPen(c['border'],1))
            p.drawLine(QPointF(left,y),QPointF(right,y))
            text(0,y,left-7,f'{hi-(hi-lo)*n/2:.2f}',c['mid'],True)
        text(left,h-12,65,'−30 с',c['mid'])
        text((left+right)/2-12,h-12,60,'−15 с',c['mid'])
        text(right-64,h-12,64,'сейчас',c['mid'],True)
        p.setPen(QPen(color,2))
        path=QPolygonF()
        prev=None
        for stamp,v in points:
            if v is None or (prev is not None and stamp-prev>.5):
                p.drawPolyline(path)
                path.clear()
            prev=stamp
            if v is not None:
                x=right-(now-stamp)*(right-left)/30
                y=bottom-(v-lo)*(bottom-top)/(hi-lo)
                path.append(QPointF(x,y))
                if len(path)==1:
                    p.drawPoint(path[0])
        p.drawPolyline(path)
        if len(path):
            p.setBrush(color)
            p.drawEllipse(path[-1],2,2)


def add_trends(app, layout, kind):
    group=QWidget()
    box=QVBoxLayout(group)
    box.setContentsMargins(0,0,0,0)
    header=QHBoxLayout()
    header.addWidget(QLabel('Последние 30 секунд' if kind!='air' else 'Пневматика   /   последние 30 секунд'))
    if kind!='air':
        combo=QComboBox()
        combo.addItems(['J1 · Плечо','J2 · Предплечье','J3 · Ход Z','J4 · Инструмент'])
        combo.currentIndexChanged.connect(lambda i: app.diag_table.selectRow(i))
        app.trend_selectors.append(combo)
        header.addWidget(combo)
    header.addStretch()
    box.addLayout(header)
    charts=QHBoxLayout()
    for index in range(2):
        chart=Trend(app,kind,index)
        charts.addWidget(chart,1)
        app.trends.append(chart)
    box.addLayout(charts,1)
    header.addWidget(trend_button(app,kind,app.trends[-2:],PAIRS[kind]))
    layout.addWidget(group,3)
