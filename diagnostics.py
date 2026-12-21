"""Rebel S6 diagnostic display and local, source-separated service records."""
import csv
import sqlite3
from contextlib import closing
from datetime import datetime

from PyQt5.QtCore import Qt, QDate, QTimer
from PyQt5.QtWidgets import (QWidget, QVBoxLayout, QHBoxLayout, QLabel, QPushButton,
    QTableWidget, QHeaderView, QGroupBox, QProgressBar, QAbstractItemView,
    QComboBox, QLineEdit, QDateEdit, QFileDialog, QMessageBox)
from control_runtime import OperatingMode
from scada_system import MOTORS

TASKS = (
    ('E110', 'Шкаф R1C-4', 'Очистка вентилятора',
     'Comau R1C-4, табл. 5.18 и § 5.6.4. Для типовой установки в стойке — 16 месяцев. Учитывайте запылённость. Работы выполняет специалист при отключённом питании.'),
    ('J12', 'J1 и J2', 'Редукторы', 'Сравните шум и люфт с результатом предыдущего осмотра. Укажите ось в комментарии.'),
    ('J3', 'J3', 'Вертикальный привод', 'Отметьте изменения плавности хода и состояние смазки винта по регламенту манипулятора.'),
    ('J4', 'J4', 'Крепление инструмента', 'Зафиксируйте состояние фланца и крепления инструмента.'),
    ('AIR', 'Пневматика', 'Захват и вакуум', 'Запишите результат проверки герметичности и показания внешнего манометра.'),
    ('IO', 'Кабели', 'Изоляция и разъёмы', 'Отметьте повреждения оболочки, перегибы и состояние разъёмов.'),
)
RESULTS = ('Выполнено', 'Есть замечание', 'Запланировано')
AXIS_TASK = (1,1,2,3)


def table(headers, rows=0):
    t=QTableWidget(rows,len(headers))
    t.setHorizontalHeaderLabels(headers)
    t.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
    t.verticalHeader().hide()
    t.setEditTriggers(QAbstractItemView.NoEditTriggers)
    t.setSelectionBehavior(QAbstractItemView.SelectRows)
    t.setSelectionMode(QAbstractItemView.SingleSelection)
    return t


def label(text=''):
    w=QLabel(text)
    w.setTextFormat(Qt.PlainText)
    w.setWordWrap(True)
    w.setStyleSheet("background:transparent")
    return w


def service_state(rows, today):
    """Newest first. Planning another visit does not close an open finding."""
    done=next((d for d,result,*_ in rows if result==RESULTS[0]),None)
    last=next((result for d,result,*_ in rows if result!=RESULTS[2]),None)
    due=rows[0][2] if rows else None
    status='Нет записей'
    if rows:
        status='Выполнено' if not due else 'В плане'
    if due and due<=today:
        status='Сегодня' if due==today else 'Просрочено'
    if last==RESULTS[1]:
        status='Замечание' + (' · срок прошёл' if due and due<today else '')
    return done,due,status


class ServicePage(QWidget):
    def __init__(self, app):
        super().__init__()
        self.app=app
        self.db=app.log_dir.parent/'service.sqlite3' if app.log_dir else None
        self.scope=None
        self.records=[]
        layout=QVBoxLayout(self)
        self.title=label()
        self.title.setStyleSheet("font-weight:bold; padding:8px;")
        layout.addWidget(self.title)
        self.plan=table(['Узел','Работа','Выполнено','Следующая дата','Состояние'],len(TASKS))
        self.plan.setMinimumHeight(216)
        self.plan.verticalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.plan.horizontalHeader().setSectionResizeMode(1,QHeaderView.ResizeToContents)
        layout.addWidget(self.plan,2)
        box=QGroupBox('Запись по выбранному узлу')
        form=QVBoxLayout(box)
        self.hint=label()
        form.addWidget(self.hint)
        row=QHBoxLayout()
        self.result=QComboBox()
        self.result.addItems(RESULTS)
        self.due=QDateEdit()
        self.due.setCalendarPopup(True)
        self.due.setDisplayFormat('dd.MM.yyyy')
        self.note=QLineEdit()
        self.note.setPlaceholderText('Комментарий к проверке')
        self.note.setMaxLength(500)
        self.save=QPushButton('Записать')
        for widget in (self.result,QLabel('Следующая дата'),self.due,self.note,self.save):
            row.addWidget(widget)
        row.setStretchFactor(self.note,1)
        form.addLayout(row)
        layout.addWidget(box)
        bar=QHBoxLayout()
        self.feedback=label()
        bar.addWidget(self.feedback,1)
        self.export=QPushButton('Выгрузить историю CSV')
        bar.addWidget(self.export)
        layout.addLayout(bar)
        self.history=table(['Дата и время','Узел','Результат','Следующая дата','Комментарий'])
        self.history.setMinimumHeight(106)
        self.history.horizontalHeader().setSectionResizeMode(0,QHeaderView.ResizeToContents)
        layout.addWidget(self.history,1)
        self.save.clicked.connect(self.record)
        self.export.clicked.connect(self.export_csv)
        self.plan.currentCellChanged.connect(self.choose)
        self.result.currentIndexChanged.connect(self.default_date)
        self.plan.selectRow(0)
        self.set_source(True)
        self.midnight=QTimer(self)
        self.midnight.timeout.connect(self.check_day)
        self.midnight.start(30000)

    def check_day(self):
        if self.today!=QDate.currentDate():
            self.reload()
            self.default_date()

    def set_source(self,sim):
        source='Simulation' if sim else 'R1C-4'
        if self.scope!=source:
            self.scope=source
            self.reload()
            self.choose()

    def choose(self):
        i=self.plan.currentRow()
        self.note.clear()
        self.result.setCurrentIndex(0)
        self.hint.setText(TASKS[i][1]+'   /   '+TASKS[i][3])
        self.default_date()

    def default_date(self):
        self.due.setMinimumDate(QDate.currentDate().addDays(-1))
        self.due.setSpecialValueText('Без даты')
        auto=self.plan.currentRow()==0 and self.result.currentIndex()==0
        self.due.setDate(QDate.currentDate().addMonths(16) if auto else self.due.minimumDate())

    def reload(self):
        self.today=QDate.currentDate()
        self.records=[]
        try:
            if not self.db:
                raise OSError('Папка данных недоступна')
            with closing(sqlite3.connect(self.db,timeout=.5)) as db:
                db.execute('CREATE TABLE IF NOT EXISTS service (scope TEXT, task TEXT, stamp TEXT, result TEXT, due TEXT, note TEXT)')
                self.records=db.execute('SELECT stamp,task,result,due,note FROM service WHERE scope=? ORDER BY rowid DESC',(self.scope,)).fetchall()
        except (OSError,sqlite3.Error) as exc:
            self.title.setText(f'Журнал ТО недоступен · {exc}')
            self.save.setEnabled(False)
            self.export.setEnabled(False)
            self.history.setRowCount(0)
            self.plan.clearContents()
            return
        self.save.setEnabled(True)
        self.history.setVisible(bool(self.records))
        self.export.setVisible(bool(self.records))
        self.export.setEnabled(bool(self.records))
        self.feedback.setText(f'История работ   /   {len(self.records)} записей')
        def display(d):
            return QDate.fromString(d,Qt.ISODate).toString('dd.MM.yyyy') if d else '—'
        count=0
        for i,(key,name,task,_) in enumerate(TASKS):
            rows=[(d[:10],r,due) for d,k,r,due,n in self.records if k==key]
            done,due,state=service_state(rows,self.today.toString(Qt.ISODate))
            flag=state.startswith(('Замечание','Просрочено','Сегодня'))
            count+=int(flag)
            self.app._fill_row(self.plan,i,[name,task,display(done),display(due),state])
            self.plan.item(i,4).setForeground(self.app.colors['warn' if flag else 'text'])
        self.title.setText(('Simulation   /   Учебные записи' if self.scope=='Simulation' else
                            'R1C-4   /   Записи оператора')+f'      •      Требуют внимания   {count} из {len(TASKS)}')
        if not self.records:
            self.feedback.setText('История пока пуста. Выберите строку, укажите результат или назначьте дату и нажмите «Записать».')
        self.history.setRowCount(len(self.records))
        names={k:name for k,name,*_ in TASKS}
        for i,(stamp,key,result,due,note) in enumerate(self.records):
            self.app._fill_row(self.history,i,[display(stamp[:10])+' '+stamp[11:19],names.get(key,key),result,display(due),note or '—'])

    def record(self):
        i=self.plan.currentRow()
        if i<0:
            return
        result=self.result.currentText()
        note=self.note.text().strip()
        due=self.due.date().toString(Qt.ISODate) if self.due.date()>self.due.minimumDate() else None
        if result==RESULTS[1] and not note:
            self.feedback.setText('Опишите замечание перед сохранением.')
            return
        if result==RESULTS[2] and not due:
            self.feedback.setText('Выберите дату проверки.')
            return
        if not due and i==0 and result==RESULTS[0]:
            self.feedback.setText('Укажите следующую дату очистки E110.')
            return
        if due and due<QDate.currentDate().toString(Qt.ISODate):
            self.feedback.setText('Выберите сегодняшнюю или будущую дату.')
            return
        if not due and result==RESULTS[1]:
            due=next((r[3] for r in self.records if r[1]==TASKS[i][0]),None)
        try:
            with closing(sqlite3.connect(self.db,timeout=.5)) as db, db:
                db.execute('INSERT INTO service VALUES(?,?,?,?,?,?)',
                    (self.scope,TASKS[i][0],datetime.now().isoformat(timespec='seconds'),result,due,note))
        except sqlite3.Error as exc:
            self.feedback.setText(f'Не сохранено · {exc}')
            return
        self.app._event(f'ТО · {self.scope} · {TASKS[i][1]} · {result}')
        self.reload()
        self.note.clear()
        if self.save.isEnabled():
            self.feedback.setText(f'Записано   /   {TASKS[i][1]} · {result}')

    def export_csv(self):
        path,_=QFileDialog.getSaveFileName(self,'История ТО',f'service-{self.scope}.csv','CSV (*.csv)')
        if not path:
            return
        try:
            with open(path,'w',encoding='utf-8-sig',newline='') as f:
                out=csv.writer(f,delimiter=';')
                out.writerow(['Источник','Время','Узел','Результат','Следующая дата','Комментарий'])
                for stamp,key,result,due,note in self.records:
                    if note.startswith(('=','+','-','@')):
                        note="'"+note
                    out.writerow([self.scope,stamp,key,result,due,note])
        except OSError as exc:
            QMessageBox.warning(self,'Экспорт ТО',str(exc))


def build_diagnostics(app):
    page=QWidget()
    layout=QVBoxLayout(page)
    layout.setSpacing(12)
    app.diag_state=label()
    layout.addWidget(app.diag_state)
    app.diag_table=table(['Ось','Задание','Факт','Разница','Ток, А','Темп., °C','Нагрузка','Состояние'],4)
    t=app.diag_table
    t.setMinimumHeight(190)
    t.setMaximumHeight(310)
    t.verticalHeader().setSectionResizeMode(QHeaderView.Stretch)
    t.horizontalHeader().setMinimumSectionSize(75)
    t.horizontalHeader().setSectionResizeMode(7,QHeaderView.ResizeToContents)
    layout.addWidget(t,3)
    app.diag_bars=[]
    for i in range(4):
        bar=QProgressBar()
        bar.setRange(0,100)
        bar.setAlignment(Qt.AlignCenter)
        wrap=QWidget()
        wrap.setAttribute(Qt.WA_TransparentForMouseEvents)
        wrap.setStyleSheet('background:transparent')
        group=QVBoxLayout(wrap)
        group.setContentsMargins(5,0,5,0)
        group.addWidget(bar)
        bar.setFixedHeight(19)
        t.setCellWidget(i,6,wrap)
        app.diag_bars.append(bar)
    t.selectRow(0)
    def select_axis(i,*_):
        if i<0:
            return
        app.trend_axis=i
        for combo in app.trend_selectors:
            combo.blockSignals(True)
            combo.setCurrentIndex(i)
            combo.blockSignals(False)
        for chart in app.trends:
            chart.update()
        app._redraw_diagnostics()
    t.currentCellChanged.connect(select_axis)
    for source in (app.mech_table,app.servo_table):
        source.cellClicked.connect(lambda i,_: t.selectRow(i))
    box=QGroupBox('Разбор выбранной оси')
    sub=QVBoxLayout(box)
    app.axis_report=label()
    app.axis_report.setStyleSheet('font-size:15px;font-weight:bold;background:transparent')
    sub.addWidget(app.axis_report)
    app.metrics=[]
    metrics=QHBoxLayout()
    for _ in range(3):
        value=label()
        metrics.addWidget(value,1)
        app.metrics.append(value)
    sub.addLayout(metrics)
    app.axis_details=label()
    sub.addWidget(app.axis_details)
    app.axis_action=label()
    sub.addWidget(app.axis_action)
    row=QHBoxLayout()
    passport=QPushButton('Паспорт SCADA  →')
    task=QPushButton('Открыть работу в плане ТО  →')
    row.addWidget(passport)
    row.addWidget(task)
    row.addStretch()
    sub.addLayout(row)
    layout.addWidget(box,1)
    app.diag_hint=label()
    layout.addWidget(app.diag_hint)
    app.service=ServicePage(app)
    app.scada_tabs.insertTab(0,page,'Состояние осей')
    app.scada_tabs.insertTab(1,app.service,'План и история ТО')
    app.scada_tabs.setCurrentIndex(0)

    def open_task():
        app.service.plan.selectRow(AXIS_TASK[t.currentRow()])
        app.scada_tabs.setCurrentWidget(app.service)

    def open_passport():
        canvas=app.scada_schema
        canvas.selected=t.currentRow()
        if canvas.overview:
            canvas.toggle_view()
        app.nav_bar.setCurrentWidget(app.page_scada_mnemo)
        canvas.window().raise_()
        canvas.update()

    task.clicked.connect(open_task)
    passport.clicked.connect(open_passport)


def update_axes(app, robot, sim, sample=True):
    app.service.set_source(sim)
    tracking=sim and app.physics.available and app.physics.connected and app.drive.isChecked() and robot.r1c4_estop and not app._hold_active
    warnings=[]
    if sim:
        if not robot.r1c4_estop:
            warnings.append('E-STOP · проверьте причину остановки')
        if not (app.physics.available and app.physics.connected):
            warnings.append('MuJoCo недоступен · проверьте загрузку модели')
        for alarm in robot.r1c4_alarms[-3:]:
            warnings.append(f"Пульт · {alarm['code']} · {alarm['msg']}")
    elif not app._fresh:
        warnings.append(app._feedback+' · проверьте /joint_states и ROS_DOMAIN_ID')
    for i,(j,axis) in enumerate(zip(robot.joints,robot.r1c4_axes)):
        unit=' мм' if i==2 else '°'
        limit=5 if i==2 else 3
        pos=j['angle']
        cmd=j.get('target',pos)
        delta=cmd-pos
        if sample:
            app._delay_count[i]=min(25,app._delay_count[i]+1) if tracking and abs(delta)>limit else 0
        issues=[]
        if app._delay_count[i]>=25:
            issues.append(('Отставание','Снизьте GenOVR в модели и сравните задание с положением на том же участке.'))
        if sim and j['temp']>40:
            issues.append(('Нагрев','Проверьте длительность цикла и интервалы охлаждения модели.'))
        if sim and j['load']>=88:
            issues.append(('Нагрузка','Проверьте резкие изменения скорости и ускорения на траектории.'))
        warnings.extend(j['name']+' · '+reason for reason,_ in issues)
        if issues:
            state=issues[0][0]
        elif sim:
            state='В пределах' if tracking else 'Пауза'
        else:
            state='Приём' if app._fresh else 'Нет данных'
        if len(issues)>1:
            state+=f' +{len(issues)-1}'
        err=f'{delta:+.2f}{unit}' if sim else '—'
        app.fe_labels[j['name']].setText(err)
        app._fill_row(app.diag_table,i,[j['name'],f'{cmd:.2f}{unit}' if sim else '—',
            f'{pos:.2f}{unit}' if sim or app._fresh else '—',err,
            f"{axis['curr']:.2f}" if sim else '—',f"{j['temp']:.1f}" if sim else '—','',state])
        col=app.colors['warn' if issues or not (sim or app._fresh) else 'ok' if tracking else 'mid']
        app.diag_table.item(i,7).setForeground(col)
        bar=app.diag_bars[i]
        bar.setValue(round(j['load']) if sim else 0)
        bar.setFormat('%p%' if sim else '—')
        color=app.colors['warn' if sim and j['load']>=88 else 'accent'].name()
        style='QProgressBar {border:0; margin:3px; background:%s} QProgressBar::chunk {background:%s}' % (app.colors['card2'].name(),color)
        if bar.styleSheet()!=style:
            bar.setStyleSheet(style)
        if app.diag_table.currentRow()==i:
            name=('Плечо','Предплечье','Вертикальный привод','Инструмент')[i]
            if sim:
                report='Контроль включён' if tracking else 'Остановка' if not robot.r1c4_estop else 'Пауза'
                readings=[('Разница',err,f'±{limit}{unit}',app._delay_count[i]>=25),
                          ('Температура',f"{j['temp']:.1f} °C",'40 °C',j['temp']>40),
                          ('Нагрузка',f"{j['load']:.1f} %",'88 %',j['load']>=88)]
                action='  '.join(reason+' — '+tip for reason,tip in issues)
                if not action:
                    action=('Тактов подряд за порогом рассогласования — '
                            f'{app._delay_count[i]} из 25.' if tracking else
                            'Контроль отставания приостановлен. Он включается при разрешении движения.')
            else:
                report=app._feedback
                speed=f"{axis['speed']:.2f}{unit}/с" if app._fresh and axis.get('has_velocity') else '—'
                effort=axis.get('effort') if app._fresh else None
                readings=[('Положение',f"{pos:.2f}{unit}" if app._fresh else '—','',False),
                          ('Скорость',speed,'',False),
                          ('Усилие',f"{effort:.2f} "+('Н' if i==2 else 'Н·м') if effort is not None else '—','',False)]
                action=('Получено положение. Для оценки отставания нужна отдельная команда задания.' if app._fresh
                        else 'Проверьте публикацию /joint_states и имена всех четырёх осей.')
            for tile,(title,value,limit_text,flag) in zip(app.metrics,readings):
                tile.setText(title+('   /   порог '+limit_text if limit_text else '')+'\n'+value)
                style='font-weight:bold; padding:10px; background:%s; border-left:3px solid %s' % (app.colors['card2'].name(),app.colors['warn' if flag else 'accent'].name())
                if tile.styleSheet()!=style:
                    tile.setStyleSheet(style)
            app.axis_report.setText(f"{j['name']}   /   {name}      ·      {report}")
            motor,rated,_=MOTORS[i]
            limits=f"Диапазон {j['min']:g}…{j['max']:g}{unit}"
            margin=f"До ближайшего предела {min(pos-j['min'],j['max']-pos):.1f}{unit}" if sim or app._fresh else 'Положение неизвестно'
            details=[motor,limits,margin]
            if sim:
                details.extend([f"Скорость {axis['speed']:.1f}{unit}/с",
                                f"Ток {axis['curr']:.2f} А из {rated:.3f} А ном."])
            app.axis_details.setText('     ·     '.join(details))
            app.axis_action.setText(action)
    app.diag_hint.setText('Разница = задание минус факт. Порог отставания превышен при отклонении более 3° (J3 — 5 мм) в течение 25 тактов. Пороги учебные.' if sim else
        'ROS 2 передаёт положения осей. Прочерк означает, что измерение недоступно. Состояние оборудования по одному положению определить нельзя.')
    return warnings
