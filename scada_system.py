"""SCADA/HMI layer for the COMAU Rebel S6 digital twin.

This module owns the SCADA pages and their view refresh routines. Values generated
by MuJoCo are simulation estimates until a verified R1C-4 telemetry adapter supplies
live snapshots.
"""
from __future__ import annotations

from control_runtime import OperatingMode
from graph_export import save_png
from subsystem_trends import Samples, add_trends

# ACOPOS export, parameters 40, 57, 55 (motor code, rated A, Nm/A).
MOTORS = (
    ('TMG CR82397915', 5.703125, .227294921875),
    ('TMG CR82397911', 3.09375, .22998046875),
    ('TMG CR82397901', 1.40625, .246826171875),
    ('TMG CR82397901', 1.40625, .24755859375),
)

from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import (
    QWidget, QPushButton, QVBoxLayout, QHBoxLayout, QGridLayout, QLabel, QGroupBox,
    QTabWidget, QTableWidget, QTableWidgetItem, QHeaderView,
)


class ScadaSystemMixin:
    """SCADA pages mixed into ``RobotTwinApp``."""

    # ---------------- СТРАНИЦА 2A: SCADA МНЕМОСХЕМА (#4: разделено на 2 вкладки) ----------------
    def _page_scada_mnemo(self):
        """Только мнемосхема оборудования — на всю страницу (больше места)."""
        page = QWidget()
        lay = QVBoxLayout(page)
        lay.setContentsMargins(16, 14, 16, 14)
        lay.setSpacing(8)
        top = QHBoxLayout()
        self.scada_title = self._page_title('🖥', 'SCADA — мнемосхема оборудования REBEL S6')
        top.addWidget(self.scada_title)
        self.scada_switch = QPushButton("Паспорта осей  →")
        top.addWidget(self.scada_switch)
        self.scada_save=QPushButton('Сохранить PNG')
        self.scada_save.hide()
        self.scada_save.clicked.connect(self._export_scada_chart)
        top.addWidget(self.scada_save)
        top.addStretch()
        self.scada_sync = QLabel('MuJoCo · модель')
        self.scada_sync.setWordWrap(True)
        top.addWidget(self.scada_sync)
        lay.addLayout(top)

        # Аларм-стрип
        self.alarm_strip = QHBoxLayout()
        self.alarm_strip.setSpacing(8)
        lay.addLayout(self.alarm_strip)

        self.scada_schema = self.ScadaSchemaCanvas(self)
        self.scada_switch.clicked.connect(self.scada_schema.toggle_view)
        lay.addWidget(self.scada_schema, 1)
        return page

    # ---------------- СТРАНИЦА 2B: SCADA ПРИВОДЫ И ПАРАМЕТРЫ (#4) ----------------
    def _export_scada_chart(self):
        canvas=self.scada_schema
        axis=f'J{canvas.selected+1}'
        if not canvas.overview:
            canvas.repaint()
            save_png(self,[(canvas,canvas.chart_rect)],f'{axis}   /   Паспорт оси',f'scada_{axis}')

    def _page_scada_drives(self):
        """Параметры приводов, редукторов, энкодеров, пневматики — на отдельной вкладке."""
        page = QWidget()
        lay = QVBoxLayout(page)
        lay.setContentsMargins(16, 14, 16, 14)
        lay.setSpacing(8)
        top = QHBoxLayout()
        top.addWidget(self._page_title('⚙️', 'SCADA — параметры приводов и подсистем'))
        top.addStretch()
        top.addWidget(QLabel('Источник: SIMULATION / ESTIMATED · live R1C-4 telemetry: NOT CONNECTED'))
        lay.addLayout(top)

        # Вкладки параметров — на всю страницу
        self.samples=Samples()
        self.trends=[]
        self.trend_selectors=[]
        self.trend_axis=0
        self.scada_tabs = QTabWidget()
        self._build_scada_tab_servo()
        self._build_scada_tab_mech()
        self._build_scada_tab_encoder_power()
        self._build_scada_tab_pneumatics()
        lay.addWidget(self.scada_tabs, 1)
        return page

    # Обратная совместимость — если что-то вызывает _page_scada()
    def _page_scada(self):
        return self._page_scada_mnemo()

    # --- SCADA: вкладка "Серводвигатели и приводы" ---
    def _build_scada_tab_servo(self):
        page = QWidget()
        gl = QVBoxLayout(page)
        gl.setContentsMargins(10, 10, 10, 10)
        gl.setSpacing(8)
        info = QLabel('Ток модели масштабирован по номиналу ACOPOS. Усилие привода MuJoCo указано в Н·м, для J3 в Н.')
        info.setWordWrap(True)
        info.setStyleSheet('background:transparent; padding: 6px;')
        gl.addWidget(info)

        # Таблица приводов J1..J4 + J5..J6 placeholder для расширения
        self.servo_table = QTableWidget(0, 7)
        self.servo_table.setHorizontalHeaderLabels(
            ['Ось', 'Двигатель', 'Ток, А', 'Н·м / Н', '°/с или мм/с', 't, °C', 'I / Iном']
        )
        self.servo_table.verticalHeader().setVisible(False)
        self.servo_table.setEditTriggers(QTableWidget.NoEditTriggers)
        # Растягиваем колонки равномерно по ширине таблицы — заголовки не обрезаются
        hdr = self.servo_table.horizontalHeader()
        try:
            from PyQt5.QtWidgets import QHeaderView
            hdr.setSectionResizeMode(QHeaderView.Stretch)
        except Exception:
            pass
        self.servo_table.verticalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.servo_table.setMinimumHeight(168)
        gl.addWidget(self.servo_table, 2)

        # Following Error (значения в мкм)
        fe_grp = QGroupBox('Рассогласование (Following Error)')
        fgl = QVBoxLayout(fe_grp)
        self.fe_labels = {}
        fgl_row = QHBoxLayout()
        for n in ['J1', 'J2', 'J3', 'J4']:
            lab = QLabel('0.000')
            lab.setStyleSheet('font-weight: bold; font-family: Consolas;')
            self.fe_labels[n] = lab
            wrap = QGroupBox(n)
            wl = QVBoxLayout(wrap)
            wl.setContentsMargins(6, 14, 6, 6)
            wl.addWidget(lab)
            fgl_row.addWidget(wrap)

        fgl.addLayout(fgl_row)
        gl.addWidget(fe_grp)
        add_trends(self,gl,'servo')
        self.scada_tabs.addTab(page, '🔌 Серводвигатели')

    # --- SCADA: вкладка "Редукторы и механика" ---
    def _build_scada_tab_mech(self):
        page = QWidget()
        gl = QVBoxLayout(page)
        gl.setContentsMargins(10, 10, 10, 10)
        gl.setSpacing(8)
        info = QLabel('Путь суммируется только в Simulation за текущий сеанс. Номинал относится к двигателю, нагрузка — к модели.')
        info.setWordWrap(True)
        info.setStyleSheet('background:transparent; padding: 6px;')
        gl.addWidget(info)

        self.mech_table = QTableWidget(0, 5)
        self.mech_table.setHorizontalHeaderLabels(
            ['Ось', 'Узел', 'Путь', 'Iном, А', 'Kt, Н·м/А']
        )
        self.mech_table.verticalHeader().setVisible(False)
        self.mech_table.setEditTriggers(QTableWidget.NoEditTriggers)
        try:
            from PyQt5.QtWidgets import QHeaderView
            self.mech_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        except Exception:
            pass
        self.mech_table.verticalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.mech_table.setMinimumHeight(168)
        gl.addWidget(self.mech_table, 2)

        # Цикл ТО
        to_grp = QGroupBox('Техническое обслуживание')
        tol = QGridLayout(to_grp)
        self.mech_to_labels = {}
        rows = [('J1 — плечо', '—'), ('J2 — предплечье', '—'),
                ('J3 — вертикальная ось', '—'), ('J4 — инструмент', '—')]
        for i, (k, v) in enumerate(rows):
            tol.addWidget(QLabel(k), i, 0)
            lab = QLabel(v); lab.setStyleSheet('font-weight: bold;')
            tol.addWidget(lab, i, 1)
            self.mech_to_labels[k] = lab
        gl.addWidget(to_grp)
        add_trends(self,gl,'mechanics')
        self.scada_tabs.addTab(page, '⚙️ Механика')

    # --- SCADA: вкладка "Энкодеры и питание" ---
    def _build_scada_tab_encoder_power(self):
        page = QWidget()
        gl = QVBoxLayout(page)
        gl.setContentsMargins(10, 10, 10, 10)
        gl.setSpacing(8)
        info = QLabel('Энкодеры показывают положения осей. Сигналы шкафа и тормозов в Simulation условные.')
        info.setWordWrap(True)
        info.setStyleSheet('background:transparent; padding: 6px;')
        gl.addWidget(info)

        # Энкодеры
        enc_grp = QGroupBox('Статус энкодеров')
        egl = QGridLayout(enc_grp)
        self.enc_labels = {}
        for i, n in enumerate(['J1', 'J2', 'J3', 'J4']):
            egl.addWidget(QLabel(f'Энкодер {n}'), i, 0)
            lab = QLabel('—')
            lab.setStyleSheet('font-weight:bold; background:transparent')
            egl.addWidget(lab, i, 1)
            self.enc_labels[n] = lab
        blocks=QHBoxLayout()
        blocks.addWidget(enc_grp)

        # Питание
        pw_grp = QGroupBox('Питание шкафа и DC Bus')
        pgl = QGridLayout(pw_grp)
        self.pw_labels = {}
        rows = [('Напряжение DC Bus', '—', ''),
                ('Питание шкафа 230V AC', '—', ''),
                ('Батарея энкодеров', '—', ''),
                ('Температура внутри R1C-4', '—', ''),
                ('Заряд батареи R1C-4 (CMOS)', '—', '')]
        for i, (k, v, u) in enumerate(rows):
            pgl.addWidget(QLabel(k), i, 0)
            lab = QLabel(v + (' ' + u if u else ''))
            lab.setStyleSheet('font-weight: bold;')
            pgl.addWidget(lab, i, 1)
            self.pw_labels[k] = lab
        blocks.addWidget(pw_grp)

        # Тормоза и реле безопасности
        bk_grp = QGroupBox('Тормоза и реле безопасности')
        bkl = QGridLayout(bk_grp)
        self.bk_labels = {}
        items = [('Brake J1', None), ('Brake J2', None),
                 ('Brake J3 (vertical)', None), ('Safety Relay STO', None),
                 ('Light Curtain (вход)', None), ('E-Stop chain', None)]
        for i, (k, val) in enumerate(items):
            bkl.addWidget(QLabel(k), i, 0)
            lab = QLabel('—')
            lab.setStyleSheet('font-weight:bold; background:transparent')
            bkl.addWidget(lab, i, 1)
            self.bk_labels[k] = lab
        blocks.addWidget(bk_grp)
        gl.addLayout(blocks)
        add_trends(self,gl,'encoder')
        self.scada_tabs.addTab(page, '⚡ Энкодеры и питание')

    # --- SCADA: вкладка "Пневматика" ---
    def _build_scada_tab_pneumatics(self):
        page = QWidget()
        gl = QVBoxLayout(page)
        gl.setContentsMargins(10, 10, 10, 10)
        gl.setSpacing(8)
        info = QLabel('Пневматика в Simulation — учебный сценарий с захватом. В ROS данные I/O не поступают.')
        info.setWordWrap(True)
        info.setStyleSheet('background:transparent; padding: 6px;')
        gl.addWidget(info)

        pn_grp = QGroupBox('Датчики давления и вакуума')
        pnl = QGridLayout(pn_grp)
        self.pn_labels = {}
        rows = [('Давление магистрали (AIR-1)', '—'),
                ('Давление на gripper (AIR-2)', '—'),
                ('Вакуум (Vacuum-1)', '—'),
                ('Вакуум (Vacuum-2)', '—'),
                ('Расход воздуха', '—')]
        for i, (k, v) in enumerate(rows):
            pnl.addWidget(QLabel(k), i, 0)
            lab = QLabel(v); lab.setStyleSheet('font-weight: bold;')
            pnl.addWidget(lab, i, 1)
            self.pn_labels[k] = lab
        blocks=QHBoxLayout()
        blocks.addWidget(pn_grp)

        # Клапаны
        vl_grp = QGroupBox('Электроклапаны (24VDC, время срабатывания)')
        vll = QGridLayout(vl_grp)
        self.vl_labels = {}
        rows = [('Y1 — Вакуум ON/OFF', '—'),
                ('Y2 — Gripper OPEN', '—'),
                ('Y3 — Gripper CLOSE', '—'),
                ('Y4 — Blow-off (сдув)', '—')]
        for i, (k, v) in enumerate(rows):
            vll.addWidget(QLabel(k), i, 0)
            lab = QLabel(v); lab.setStyleSheet('font-weight: bold;')
            vll.addWidget(lab, i, 1)
            self.vl_labels[k] = lab
        blocks.addWidget(vl_grp)
        gl.addLayout(blocks)
        add_trends(self,gl,'air')
        self.scada_tabs.addTab(page, '🌬 Пневматика')

    def _build_scada_side(self, robot):
        """Заглушка обратной совместимости (старая боковая панель удалена в v3.3).
        SCADA теперь использует QTabWidget — см. _build_scada_tab_*.
        """
        self.scada_bars = {}
        self.scada_vals = {}
        self.scada_grip = {}

    def _build_alarm_strip(self, robot):
        if not hasattr(self,'alarm_summary'):
            self.alarm_summary = QLabel()
            self.alarm_summary.setWordWrap(True)
            self.alarm_strip.addWidget(self.alarm_summary)
        if robot:
            status=self._diag_last or 'Ожидание диагностики'
            if getattr(self,'_alarm_style_key',None)!=(status,self.dark_mode):
                self._alarm_style_key=(status,self.dark_mode)
                self.alarm_summary.setText(status)
                normal=status.startswith(('Модель · отклонений','ROS 2 · получены'))
                tone='mid' if normal else 'err' if 'E-STOP' in status else 'warn'
                self.alarm_summary.setStyleSheet('padding: 4px 10px; border-left: 3px solid '+self.colors[tone].name()+';')

    @staticmethod
    def _fill_row(table,row,values):
        for col,value in enumerate(values):
            item=table.item(row,col)
            if item is None:
                item=QTableWidgetItem()
                item.setTextAlignment(Qt.AlignCenter)
                table.setItem(row,col,item)
            item.setText(value)
            item.setToolTip(value)

    def _update_scada_tabs(self,r):
        sim=self._runtime_mode is OperatingMode.SIMULATION
        source='Simulation   /   MuJoCo · расчётные значения' if sim else (
            'ReadOnly' if self._runtime_mode is OperatingMode.REAL_READ_ONLY else 'LiveSync · команды заблокированы')
        if not sim:
            age=getattr(self,'_feedback_age',None)
            source+=f'   /   {self.ros_state_worker.topic}   ·   {self._feedback}'
            if age is not None:
                source+=f'   ·   {age:.2f} с назад'
        self.scada_sync.setText(source)
        self.servo_table.setRowCount(4)
        self.mech_table.setRowCount(4)
        active=self.drive.isChecked() and r.r1c4_estop
        gripped=r.r1c4_io.get('GRIPPER_CLOSED',False) and active
        if self.samples.append(self,r,gripped):
            for chart in self.trends:
                if chart.isVisible():
                    chart.update()
        for i,(j,axis) in enumerate(zip(r.joints,r.r1c4_axes)):
            unit=' мм' if i==2 else '°'
            name=j['name']
            model,rated,kt=MOTORS[i]
            valid=sim or self._fresh
            pos=f"{j['angle']:.3f}{unit}" if valid else 'нет данных'
            self.enc_labels[name].setText(pos)
            speed=f"{axis['speed']:.3f}" if valid and (sim or axis.get('has_velocity')) else '—'
            effort=axis.get('effort') if valid else None
            self._fill_row(self.servo_table,i,[name,model,
                f"{axis['curr']:.3f}" if sim else '—',
                f'{effort:.3f}' if effort is not None else '—',speed,
                f"{j['temp']:.3f}" if sim else '—',
                f"{100*axis['curr']/rated:.0f} %" if sim else '—'])
            self._fill_row(self.mech_table,i,[name,('Плечо','Предплечье','Ход Z','Инструмент')[i],
                f"{j.get('travel',0):.1f}{unit}" if sim else "—",f'{rated:.3f}',f'{kt:.4f}'])
            list(self.mech_to_labels.values())[i].setText(('Проверить люфт','Проверить шум','Осмотреть винт','Проверить крепление')[i]+' · '+pos)
        def show(labels,values):
            for lab,value in zip(labels.values(),values):
                lab.setText(value if sim else 'Нет канала I/O')
        show(self.pw_labels,[f'{r.bus_voltage:.1f} В','230 В · сценарий',f'{r.battery:.0f} %',
                             'Без термодатчика','Без датчика'])
        show(self.bk_labels,['Отпущен' if active else 'Зажат']*3+
             ['Не моделируется','Не моделируется','Сброшен' if r.r1c4_estop else 'Нажат'])
        show(self.pn_labels,['6.0 бар','5.5 бар' if gripped else '0 бар',
                             f'−{r.vacuum*10:.1f} кПа' if gripped else '0 кПа',
                             'Не используется','Без расходомера'])
        show(self.vl_labels,['Вкл' if state else 'Выкл' for state in
                             (gripped,active and not gripped,gripped,False)])
