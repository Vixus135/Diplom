"""SCADA/HMI layer for the COMAU Rebel S6 digital twin.

This module owns the SCADA pages and their view refresh routines. Values generated
by MuJoCo are simulation estimates until a verified R1C-4 telemetry adapter supplies
live snapshots.
"""
from __future__ import annotations

import math
import random

from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import (
    QWidget, QVBoxLayout, QHBoxLayout, QGridLayout, QLabel, QGroupBox,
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
        top.addStretch()
        self.scada_sync = QLabel('🟡 Источник: SIMULATION · R1C-4: NOT CONNECTED')
        top.addWidget(self.scada_sync)
        lay.addLayout(top)

        # Аларм-стрип
        self.alarm_strip = QHBoxLayout()
        self.alarm_strip.setSpacing(8)
        lay.addLayout(self.alarm_strip)

        # === МНЕМОСХЕМА — на всю страницу (больше места) ===
        scada_main_group = QGroupBox('Мнемосхема оборудования (R1C-4 → моторы → датчики → пневматика)')
        smgl = QVBoxLayout(scada_main_group)
        smgl.setContentsMargins(8, 14, 8, 8)
        self.scada_schema = self.ScadaSchemaCanvas(self)
        self.scada_schema.setMinimumHeight(500)
        smgl.addWidget(self.scada_schema)
        lay.addWidget(scada_main_group, 1)
        return page

    # ---------------- СТРАНИЦА 2B: SCADA ПРИВОДЫ И ПАРАМЕТРЫ (#4) ----------------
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
        info = QLabel('Серводвигатели и приводы осей J1–J4 REBEL S6-0.75\n'
                      'J1/J2 — плечо/предплечье (вращение в горизонтальной плоскости)\n'
                      'J3 — вертикальный ход Z 200 мм, усилие 160 Н (призматическая ось)\n'
                      'J4 — вращение инструмента (SPindle / Tool axis)')
        info.setStyleSheet('background-color: %s; color: %s; border-radius: 6px; padding: 6px;' % (self.colors['card2'].name(), self.colors['dim'].name()))
        gl.addWidget(info)

        # Таблица приводов J1..J4 + J5..J6 placeholder для расширения
        self.servo_table = QTableWidget(0, 7)
        self.servo_table.setHorizontalHeaderLabels(
            ['Ось', 'Назначение', 'Ток (А)', 'Момент (Н·м)', 'Скор. (°/с)', 'T обм. (°C)', 'T драйв. (°C)']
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
        fgl_row.addStretch()
        fgl.addLayout(fgl_row)
        gl.addWidget(fe_grp)
        page.setLayout(gl)
        self.scada_tabs.addTab(page, '🔌 Серводвигатели')

    # --- SCADA: вкладка "Редукторы и механика" ---
    def _build_scada_tab_mech(self):
        page = QWidget()
        gl = QVBoxLayout(page)
        gl.setContentsMargins(10, 10, 10, 10)
        gl.setSpacing(8)
        info = QLabel('Редукторы и механические узлы REBEL S6-0.75\n'
                      'Передаточные отношения и типы редукторов: UNKNOWN — паспорт/телеметрия не подключены\n'
                      'J3: кинематическая модель имеет вертикальный ход; фактическая передача: UNKNOWN\n'
                      'Состояние узлов: NOT CONNECTED (нет диагностического канала R1C-4)')
        info.setStyleSheet('background-color: %s; color: %s; border-radius: 6px; padding: 6px;' % (self.colors['card2'].name(), self.colors['dim'].name()))
        gl.addWidget(info)

        self.mech_table = QTableWidget(0, 5)
        self.mech_table.setHorizontalHeaderLabels(
            ['Ось', 'Механика', 'Наработка', 'Смазка', 'Вибрация']
        )
        self.mech_table.verticalHeader().setVisible(False)
        self.mech_table.setEditTriggers(QTableWidget.NoEditTriggers)
        try:
            from PyQt5.QtWidgets import QHeaderView
            self.mech_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        except Exception:
            pass
        gl.addWidget(self.mech_table, 2)

        # Цикл ТО
        to_grp = QGroupBox('Техническое обслуживание')
        tol = QGridLayout(to_grp)
        self.mech_to_labels = {}
        rows = [('J1 — плечо', 'UNKNOWN'), ('J2 — предплечье', 'UNKNOWN'),
                ('J3 — вертикальная ось', 'UNKNOWN'), ('J4 — инструмент', 'UNKNOWN')]
        for i, (k, v) in enumerate(rows):
            tol.addWidget(QLabel(k), i, 0)
            lab = QLabel(v); lab.setStyleSheet('font-weight: bold;')
            tol.addWidget(lab, i, 1)
            self.mech_to_labels[k] = lab
        gl.addWidget(to_grp)
        page.setLayout(gl)
        self.scada_tabs.addTab(page, '⚙️ Редукторы')

    # --- SCADA: вкладка "Энкодеры и питание" ---
    def _build_scada_tab_encoder_power(self):
        page = QWidget()
        gl = QVBoxLayout(page)
        gl.setContentsMargins(10, 10, 10, 10)
        gl.setSpacing(8)
        info = QLabel('Энкодеры, питание, тормоза и реле безопасности\n'
                      'Тип, разрядность и батарейное резервирование энкодеров: UNKNOWN\n'
                      'R1C-4: доступность Ethernet/опций требует проверки на конкретном контроллере\n'
                      'Ниже не отображаются неподтверждённые live-значения')
        info.setStyleSheet('background-color: %s; color: %s; border-radius: 6px; padding: 6px;' % (self.colors['card2'].name(), self.colors['dim'].name()))
        gl.addWidget(info)

        # Энкодеры
        enc_grp = QGroupBox('Статус энкодеров')
        egl = QGridLayout(enc_grp)
        self.enc_labels = {}
        for i, n in enumerate(['J1', 'J2', 'J3', 'J4']):
            egl.addWidget(QLabel(f'Энкодер {n}'), i, 0)
            lab = QLabel('UNKNOWN · NOT CONNECTED')
            lab.setStyleSheet('font-weight: bold; color: %s;' % self.colors['dim'].name())
            egl.addWidget(lab, i, 1)
            self.enc_labels[n] = lab
        gl.addWidget(enc_grp)

        # Питание
        pw_grp = QGroupBox('Питание шкафа и DC Bus')
        pgl = QGridLayout(pw_grp)
        self.pw_labels = {}
        rows = [('Напряжение DC Bus', 'UNKNOWN', ''),
                ('Питание шкафа 230V AC', 'UNKNOWN', ''),
                ('Батарея энкодеров', 'UNKNOWN', ''),
                ('Температура внутри R1C-4', 'UNKNOWN', ''),
                ('Заряд батареи R1C-4 (CMOS)', 'UNKNOWN', '')]
        for i, (k, v, u) in enumerate(rows):
            pgl.addWidget(QLabel(k), i, 0)
            lab = QLabel(v + (' ' + u if u else ''))
            lab.setStyleSheet('font-weight: bold;')
            pgl.addWidget(lab, i, 1)
            self.pw_labels[k] = lab
        gl.addWidget(pw_grp)

        # Тормоза и реле безопасности
        bk_grp = QGroupBox('Тормоза и реле безопасности')
        bkl = QGridLayout(bk_grp)
        self.bk_labels = {}
        items = [('Brake J1', None), ('Brake J2', None),
                 ('Brake J3 (vertical)', None), ('Safety Relay STO', None),
                 ('Light Curtain (вход)', None), ('E-Stop chain', None)]
        for i, (k, val) in enumerate(items):
            bkl.addWidget(QLabel(k), i, 0)
            lab = QLabel('UNKNOWN · NOT CONNECTED')
            lab.setStyleSheet('font-weight: bold; color: %s;' % self.colors['dim'].name())
            bkl.addWidget(lab, i, 1)
            self.bk_labels[k] = lab
        gl.addWidget(bk_grp)
        page.setLayout(gl)
        self.scada_tabs.addTab(page, '⚡ Энкодеры и питание')

    # --- SCADA: вкладка "Пневматика" ---
    def _build_scada_tab_pneumatics(self):
        page = QWidget()
        gl = QVBoxLayout(page)
        gl.setContentsMargins(10, 10, 10, 10)
        gl.setSpacing(8)
        info = QLabel('Пневматическая система REBEL S6\n'
                      'Наличие пневмолиний, разъёмов и датчиков зависит от комплектации\n'
                      'Давления, расход и времена клапанов: UNKNOWN без I/O/датчиков контроллера\n'
                      'Экран не является подтверждением физического состояния пневматики')
        info.setStyleSheet('background-color: %s; color: %s; border-radius: 6px; padding: 6px;' % (self.colors['card2'].name(), self.colors['dim'].name()))
        gl.addWidget(info)

        pn_grp = QGroupBox('Датчики давления и вакуума')
        pnl = QGridLayout(pn_grp)
        self.pn_labels = {}
        rows = [('Давление магистрали (AIR-1)', 'UNKNOWN'),
                ('Давление на gripper (AIR-2)', 'UNKNOWN'),
                ('Вакуум (Vacuum-1)', 'UNKNOWN'),
                ('Вакуум (Vacuum-2)', 'UNKNOWN'),
                ('Расход воздуха', 'UNKNOWN')]
        for i, (k, v) in enumerate(rows):
            pnl.addWidget(QLabel(k), i, 0)
            lab = QLabel(v); lab.setStyleSheet('font-weight: bold;')
            pnl.addWidget(lab, i, 1)
            self.pn_labels[k] = lab
        gl.addWidget(pn_grp)

        # Клапаны
        vl_grp = QGroupBox('Электроклапаны (24VDC, время срабатывания)')
        vll = QGridLayout(vl_grp)
        self.vl_labels = {}
        rows = [('Y1 — Вакуум ON/OFF', 'UNKNOWN'),
                ('Y2 — Gripper OPEN', 'UNKNOWN'),
                ('Y3 — Gripper CLOSE', 'UNKNOWN'),
                ('Y4 — Blow-off (сдув)', 'UNKNOWN')]
        for i, (k, v) in enumerate(rows):
            vll.addWidget(QLabel(k), i, 0)
            lab = QLabel(v); lab.setStyleSheet('font-weight: bold;')
            vll.addWidget(lab, i, 1)
            self.vl_labels[k] = lab
        gl.addWidget(vl_grp)
        page.setLayout(gl)
        self.scada_tabs.addTab(page, '🌬 Пневматика')

    def _build_scada_side(self, robot):
        """Заглушка обратной совместимости (старая боковая панель удалена в v3.3).
        SCADA теперь использует QTabWidget — см. _build_scada_tab_*.
        """
        self.scada_bars = {}
        self.scada_vals = {}
        self.scada_grip = {}

    def _build_alarm_strip(self, robot):
        while self.alarm_strip.count():
            item = self.alarm_strip.takeAt(0)
            if item.widget(): item.widget().deleteLater()
        if robot is None: return
        warn = sum(1 for j in robot.joints if 70 <= j['load'] < 88 or j['temp'] > 40)
        crit = sum(1 for j in robot.joints if j['load'] >= 88)
        badges = [('CRIT', crit, self.colors['err']), ('WARN', warn, self.colors['warn']), ('INFO', 1, self.colors['accent']), ('OK', 1, self.colors['ok'])]
        for name, n, col in badges:
            b = QLabel(f'{name}: {n}')
            b.setStyleSheet('background-color: %s; color: #14181F; border-radius: 8px; padding: 4px 14px; font-weight: bold; font-size: 11px;' % col.name())
            b.setFixedHeight(24)
            self.alarm_strip.addWidget(b)
        self.alarm_strip.addStretch()


    def _update_scada_tabs(self, r):
        """Refresh SCADA views with an explicit source and trust label."""
        from control_runtime import OperatingMode
        mode = getattr(self, '_runtime_mode', OperatingMode.SIMULATION)
        simulation = mode is OperatingMode.SIMULATION
        source = 'SIMULATED' if simulation else ('LIVE FEEDBACK' if mode is OperatingMode.REAL_LIVE_SYNC else 'ROS 2 FEEDBACK')
        if hasattr(self, 'scada_sync'):
            if simulation:
                text = '🟡 Источник: SIMULATION · значения модели/оценки · R1C-4: NOT CONNECTED'
            elif mode is OperatingMode.REAL_LIVE_SYNC:
                text = '🔒 Источник: LIVE SYNC LOCKED · feedback only · command transport: NOT CONNECTED'
            else:
                text = '🔵 Источник: READ ONLY · /joint_states · command path: LOCKED'
            self.scada_sync.setText(text)
        if hasattr(self, 'servo_table'):
            axis_names = {
                'J1': 'Плечо (θ1)', 'J2': 'Предплечье (θ2)',
                'J3': 'Вертикальный ход Z', 'J4': 'Вращение инструмента',
            }
            self.servo_table.setRowCount(len(r.joints))
            for i, j in enumerate(r.joints):
                if simulation:
                    vals = [j['name'], axis_names.get(j['name'], '—'),
                            f"{r.r1c4_axes[i].get('curr', 0.0):.2f} (EST.)",
                            'UNKNOWN (EST.)',
                            f"{r.r1c4_axes[i].get('speed', 0.0):.1f} (EST.)",
                            f"{j.get('temp', 0.0):.1f} (EST.)", 'UNKNOWN']
                else:
                    # Joint positions/speeds may be available from JointState;
                    # effort, torque and temperatures are not inferred.
                    vals = [j['name'], axis_names.get(j['name'], '—'),
                            'UNKNOWN', 'UNKNOWN',
                            f"{r.r1c4_axes[i].get('speed', 0.0):.1f} (FEEDBACK)",
                            'UNKNOWN', 'UNKNOWN']
                for k, v in enumerate(vals):
                    it = QTableWidgetItem(v)
                    it.setTextAlignment(Qt.AlignCenter)
                    if k in (2, 3, 5, 6):
                        it.setForeground(self.colors['dim'])
                    self.servo_table.setItem(i, k, it)
            for n in ('J1', 'J2', 'J3', 'J4'):
                if n in self.fe_labels:
                    self.fe_labels[n].setText('SIMULATED · n/a' if simulation else 'UNKNOWN · NO FEEDBACK CHANNEL')
                    self.fe_labels[n].setStyleSheet('font-weight: bold; color: %s;' % self.colors['dim'].name())

        if hasattr(self, 'mech_table'):
            rows = [('J1', 'UNKNOWN', 'UNKNOWN', 'UNKNOWN', 'UNKNOWN'),
                    ('J2', 'UNKNOWN', 'UNKNOWN', 'UNKNOWN', 'UNKNOWN'),
                    ('J3', 'UNKNOWN', 'UNKNOWN', 'UNKNOWN', 'UNKNOWN'),
                    ('J4', 'UNKNOWN', 'UNKNOWN', 'UNKNOWN', 'UNKNOWN')]
            self.mech_table.setRowCount(len(rows))
            for i, row in enumerate(rows):
                for k, value in enumerate(row):
                    it = QTableWidgetItem(value)
                    it.setTextAlignment(Qt.AlignCenter)
                    if k > 0:
                        it.setForeground(self.colors['dim'])
                    self.mech_table.setItem(i, k, it)

        if hasattr(self, 'enc_labels'):
            for lab in self.enc_labels.values():
                lab.setText('SIMULATED · POSITION MODEL' if simulation else 'UNKNOWN · NOT CONNECTED')
        if hasattr(self, 'pw_labels'):
            for lab in self.pw_labels.values():
                lab.setText('UNKNOWN · NOT CONNECTED')
        if hasattr(self, 'bk_labels'):
            for lab in self.bk_labels.values():
                lab.setText('UNKNOWN · NOT CONNECTED')
        if hasattr(self, 'pn_labels'):
            for lab in self.pn_labels.values():
                lab.setText('UNKNOWN · NOT CONNECTED')
        if hasattr(self, 'vl_labels'):
            for lab in self.vl_labels.values():
                lab.setText('UNKNOWN · NOT CONNECTED')
