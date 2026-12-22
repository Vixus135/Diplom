"""Capture live Qt charts before a modal file dialog can change the data."""
from datetime import datetime
from pathlib import Path

from PyQt5.QtCore import QPoint
from PyQt5.QtGui import QImage, QPainter, QRegion
from PyQt5.QtWidgets import QPushButton, QFileDialog, QMessageBox, QMenu

from control_runtime import OperatingMode


def snapshot(app, charts, title, stamp):
    regions=[(widget,rect or widget.rect()) for widget,rect in charts]
    width=max(580,sum(rect.width()+12 for _,rect in regions)+12)
    height=max(rect.height() for _,rect in regions)+76
    image=QImage(width*2,height*2,QImage.Format_RGB32)
    image.setDevicePixelRatio(2)
    image.fill(app.colors['panel'])
    painter=QPainter(image)
    try:
        painter.setPen(app.colors['text'])
        font=painter.font()
        font.setPixelSize(16)
        font.setBold(True)
        painter.setFont(font)
        painter.drawText(14,24,title)
        font.setBold(False)
        font.setPixelSize(12)
        painter.setFont(font)
        source='Simulation · модель' if app._runtime_mode is OperatingMode.SIMULATION else 'ROS 2 · обратная связь'
        painter.drawText(14,46,f'COMAU Rebel S6    /    {source}    /    {stamp:%d.%m.%Y %H:%M:%S}')
        x=12
        for widget,rect in regions:
            widget.render(painter,QPoint(x,60),QRegion(rect))
            x+=rect.width()+12
    finally:
        painter.end()
    return image


def save_png(app, charts, title, stem):
    stamp=datetime.now()
    image=snapshot(app,charts,title,stamp)
    name,_=QFileDialog.getSaveFileName(app,'Сохранить график',
        f'{stem}_{stamp:%Y%m%d_%H%M%S}.png','PNG (*.png)')
    if not name:
        return
    path=Path(name)
    if path.suffix.lower()!='.png':
        path=Path(name+'.png')
        if path.exists() and QMessageBox.question(app,'График',f'Заменить {path.name}?')!=QMessageBox.Yes:
            return
    if not image.save(str(path),'PNG'):
        QMessageBox.warning(app,'Сохранение графика',f'Не удалось записать файл {path}')
        return
    app.statusBar().showMessage(f'График сохранён · {path}',5000)


def trend_button(app,kind,charts,titles):
    button=QPushButton('Сохранить PNG')
    menu=QMenu(button)
    def export(indices):
        axis='' if kind=='air' else f'J{app.trend_axis+1} · '
        names=' и '.join(titles[i] for i in indices)
        title=f'{axis}{names}   /   30 с'
        stem=kind+('' if kind=='air' else f'_J{app.trend_axis+1}')
        if len(indices)==1:
            stem+=f'_{indices[0]+1}'
        save_png(app,[(charts[i],None) for i in indices],title,stem)
    for name,indices in (('Оба графика',(0,1)),(titles[0],(0,)),(titles[1],(1,))):
        menu.addAction(name).triggered.connect(lambda _,ids=indices: export(ids))
    button.setMenu(menu)
    return button
