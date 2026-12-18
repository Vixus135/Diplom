"""COMAU Rebel-S6-0.75 · автономная симуляция MuJoCo, ограниченный PDL-2."""
from __future__ import annotations
import re
from PyQt5.QtWidgets import QScrollArea, QHeaderView, QBoxLayout
from PyQt5.QtCore import QEvent
import sys
import json
import csv
import math
import random
from datetime import datetime

# =====================================================================
# КИНЕМАТИЧЕСКИЕ КОНСТАНТЫ COMAU Rebel-S6-0.75
# По manual (Tab. 2.2): max horizontal reach = 750 мм (to wrist centre)
# L1+L2 = 750мм при J2=0 (рука полностью вытянута)
# Распределение: L1=428мм (base+2×spacer150), L2=321мм (wrist arm)
# =====================================================================
L1 = 428.0  # мм — расстояние J1→J2 (base arm + 2 spacers × 150мм)
L2 = 321.0  # мм — расстояние J2→J3 (wrist arm)
MAX_REACH = L1 + L2  # 749 ≈ 750 мм

# J3 geometry calibration.
# The supplied min/nominal/max STL files contain identical vertex geometry,
# so the only defensible default is a full 200 mm controller stroke around
# the nominal CAD pose.  The COMAU manual defines -50 mm as the lower end
# and +150 mm as the upper end of Axis 3.  Positive controller J3 moves up.
J3_CONTROLLER_MIN_MM = -50.0
J3_CONTROLLER_MAX_MM = 150.0
J3_VISUAL_REFERENCE_MM = 0.0
J3_VISUAL_SIGN = 1.0
# Requested engineering correction: lower the nominal CAD carriage/tool
# reference by 120 mm.  This is a frame correction, not a change of the
# controller stroke, which remains -50..+150 mm.
J3_NOMINAL_Z_SHIFT_M = -0.120
# The previous calibration used x=461 mm for J2.  The requested visual
# correction is +10 mm, so the active J2 pivot is now x=471 mm.  This is a
# calibration hypothesis, not a factory dimension, and is kept explicit.
J2_PIVOT_X_M = 0.471
# link4 bbox centre: (730.5144043+769.5)/2 = 750.0072 mm.
J3_J4_PIVOT_X_M = 0.7500072


def j3_visual_offset_m(controller_position_mm):
    """Return the signed visual translation of J3 from the nominal CAD pose.

    The function deliberately keeps the controller scale at 1:1.  A measured
    affine calibration can replace it once distinct endpoint geometry or
    metrology data is supplied.
    """
    position = float(controller_position_mm)
    if not (J3_CONTROLLER_MIN_MM <= position <= J3_CONTROLLER_MAX_MM):
        raise ValueError(
            f'J3 position {position} mm is outside '
            f'[{J3_CONTROLLER_MIN_MM}, {J3_CONTROLLER_MAX_MM}] mm'
        )
    return J3_VISUAL_SIGN * (position - J3_VISUAL_REFERENCE_MM) / 1000.0
from string import Template
from pathlib import Path
# Bundled control and SCADA support for standalone deployment.

from dataclasses import dataclass
from enum import Enum
import threading
import time
from typing import Callable, Iterable, Optional, Sequence


class OperatingMode(str, Enum):
    SIMULATION = "simulation"
    REAL_READ_ONLY = "real_read_only"
    REAL_SUPERVISED = "real_supervised"
    REAL_LIVE_SYNC = "real_live_sync"
    # Compatibility name retained for future validated transport work.
    REAL_COMMAND = "real_command"


@dataclass(frozen=True)
class JointStateSnapshot:
    names: tuple[str, ...]
    positions: tuple[float, ...]
    velocities: tuple[float, ...]
    efforts: tuple[float, ...]
    stamp_s: float


class CommandArbiter:
    """Single-writer policy shared by the pendant and runtime backends."""

    def __init__(self, joint_names: Iterable[str]):
        self._joint_names = tuple(joint_names)
        self._lock = threading.RLock()
        self._mode = OperatingMode.SIMULATION
        self._servo_on = False
        self._estop = False
        self._owner: Optional[str] = None
        self._targets = {name: 0.0 for name in self._joint_names}

    def snapshot(self) -> dict:
        with self._lock:
            return {
                "mode": self._mode,
                "servo_on": self._servo_on,
                "estop": self._estop,
                "owner": self._owner,
                "targets": dict(self._targets),
            }

    def set_mode(self, mode: OperatingMode, owner: str) -> None:
        with self._lock:
            if (self._servo_on and mode is not OperatingMode.SIMULATION
                    and self._owner not in (None, owner)):
                raise RuntimeError(f"command authority is owned by {self._owner}")
            self._mode = mode
            self._owner = None if mode is OperatingMode.SIMULATION else owner
            if mode is not OperatingMode.REAL_COMMAND:
                self._servo_on = False

    def set_servo(self, enabled: bool, owner: str) -> None:
        with self._lock:
            self._require_owner(owner)
            if enabled and (self._estop or self._mode is not OperatingMode.REAL_COMMAND):
                raise RuntimeError("servo-on requires REAL_COMMAND mode with E-stop reset")
            self._servo_on = bool(enabled)

    def set_estop(self, active: bool) -> None:
        with self._lock:
            self._estop = bool(active)
            if self._estop:
                self._servo_on = False

    def set_targets(self, values: Sequence[float], owner: str) -> tuple[float, ...]:
        with self._lock:
            if self._estop:
                raise RuntimeError("motion rejected: E-stop is active")
            if self._mode is OperatingMode.REAL_COMMAND:
                self._require_owner(owner)
                if not self._servo_on:
                    raise RuntimeError("motion rejected: servo is off")
            else:
                raise RuntimeError(
                    f"motion rejected: {self._mode.name} has no validated command transport"
                )
            if len(values) != len(self._joint_names):
                raise ValueError("joint target count does not match the configured robot")
            self._targets = dict(zip(self._joint_names, map(float, values)))
            return tuple(self._targets[name] for name in self._joint_names)

    def _require_owner(self, owner: str) -> None:
        if self._owner not in (None, owner):
            raise RuntimeError(f"command authority is owned by {self._owner}")
        self._owner = owner


class Ros2ReadOnlyWorker:
    """Optional rclpy worker that only subscribes to sensor state."""

    def __init__(self, topic: str = "/joint_states", on_state: Optional[Callable[[JointStateSnapshot], None]] = None):
        self.topic = topic
        self.on_state = on_state
        self._lock = threading.Lock()
        self._latest: Optional[JointStateSnapshot] = None
        self._thread: Optional[threading.Thread] = None
        self._stop = threading.Event()
        self.error: Optional[str] = None

    @property
    def latest(self) -> Optional[JointStateSnapshot]:
        with self._lock:
            return self._latest

    def start(self) -> None:
        if self._thread and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="ros2-joint-state", daemon=True)
        self._thread.start()

    def stop(self, timeout_s: float = 2.0) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout_s)
        self._thread = None

    def _run(self) -> None:
        try:
            import rclpy
            from rclpy.executors import SingleThreadedExecutor
            from sensor_msgs.msg import JointState
        except ImportError as exc:
            self.error = f"ROS 2 read-only worker unavailable: {exc}"
            return

        rclpy.init(args=None)
        node = rclpy.create_node("rebel_s6_joint_state_reader")
        executor = SingleThreadedExecutor()

        def callback(msg: JointState) -> None:
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if stamp <= 0:
                stamp = time.time()
            snapshot = JointStateSnapshot(
                tuple(msg.name), tuple(msg.position), tuple(msg.velocity), tuple(msg.effort), stamp
            )
            with self._lock:
                self._latest = snapshot
            if self.on_state:
                self.on_state(snapshot)

        node.create_subscription(JointState, self.topic, callback, 10)
        executor.add_node(node)
        try:
            while rclpy.ok() and not self._stop.is_set():
                executor.spin_once(timeout_sec=0.05)
        finally:
            executor.remove_node(node)
            node.destroy_node()
            rclpy.shutdown()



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


# 3D и STL (опционально)
_3D_AVAILABLE = False
try:
    import numpy as np
    import trimesh
    import pyqtgraph as pg
    import pyqtgraph.opengl as gl
    _3D_AVAILABLE = True
except ImportError:
    pass

# MuJoCo physics engine (опционально) — используется в v2 вместо PyBullet
_PHYSICS_AVAILABLE = False
try:
    import mujoco
    _PHYSICS_AVAILABLE = True
except ImportError:
    pass
from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QGridLayout, QLabel, QPushButton, QStyle, QListWidget, QListWidgetItem,
    QStackedWidget, QAction, QComboBox, QSlider, QCheckBox, QGroupBox,
    QFrame, QLineEdit, QTextEdit, QProgressBar, QFileDialog, QMessageBox,
    QTreeWidget, QTreeWidgetItem, QInputDialog, QSplitter, QTableWidget,
    QTableWidgetItem, QSizePolicy, QScrollArea, QTabWidget
)
from PyQt5.QtCore import Qt, QSize, QTimer, QRectF, QPointF
from PyQt5.QtGui import QColor, QFont, QPainter, QPen, QBrush, QPolygonF, QFontMetricsF, QFontMetrics, QVector3D

# =====================================================================
# ПАЛИТРЫ
# =====================================================================
DARK = {
    'bg':      QColor('#14181F'), 'panel':   QColor('#1D232E'),
    'card':    QColor('#252D3B'), 'card2':   QColor('#2C3648'),
    'border':  QColor('#3A465C'), 'text':    QColor('#E4EAF4'),
    'dim':     QColor('#8A96AC'), 'mid':     QColor('#B8C2D2'),  # #6: средний тон — заметнее dim
    'accent':  QColor('#4FC3F7'),
    'accent2': QColor('#FFB74D'), 'ok':      QColor('#66BB6A'),
    'warn':    QColor('#FFA726'), 'err':     QColor('#EF5350'),
}
LIGHT = {
    'bg':      QColor('#EEF2F7'), 'panel':   QColor('#FFFFFF'),
    'card':    QColor('#FFFFFF'), 'card2':   QColor('#F3F6FB'),
    'border':  QColor('#C9D4E4'), 'text':    QColor('#2A3242'),
    'dim':     QColor('#6B7789'), 'mid':     QColor('#4A5366'),  # #6: средний тон для светлой темы
    'accent':  QColor('#1E88E5'),
    'accent2': QColor('#F57C00'), 'ok':      QColor('#43A047'),
    'warn':    QColor('#FB8C00'), 'err':     QColor('#E53935'),
}

RULE_TYPES = {
    'Макс. скорость TCP, %':        ('max_speed',   'Порог, %',            '80'),
    'Запретная зона (x y r), мм':   ('zone',        'x y r',               '0 0 60'),
    'Безопасная зона (x y r), мм':  ('safe_zone',   'x y r',               '0 0 250'),
    'Безопасная зона (многоугольник)': ('safe_zone_poly', 'x1 y1; x2 y2; x3 y3; ...', '-300 -200; 300 -200; 300 200; -300 200'),
    'Радиус сглаживания, мм':       ('blend',       'мм',                  '5'),
    'Контроль пределов суставов':   ('joint_limits','—',                   ''),
    'Запрет сингулярностей':        ('singularity', '—',                   ''),
}

DEFAULT_WAYPOINTS = [
    {'type': 'PTP', 'x': 500.0, 'y':   0.0, 'z': 120.0, 'v': 50, 'blend': 0},
    {'type': 'LIN', 'x': 550.0, 'y': 200.0, 'z':  60.0, 'v': 75, 'blend': 5},
    {'type': 'LIN', 'x': 400.0, 'y': 300.0, 'z':  60.0, 'v': 75, 'blend': 5},
    {'type': 'PTP', 'x': 350.0, 'y': 100.0, 'z': 140.0, 'v': 40, 'blend': 0},
    {'type': 'LIN', 'x': 500.0, 'y':   0.0, 'z': 120.0, 'v': 60, 'blend': 0},
]

DEFAULT_RULES = [
    {'enabled': True,  'type': 'max_speed',   'value': '80',        'label': 'Макс. скорость TCP ≤ 80%'},
    {'enabled': True,  'type': 'zone',        'value': '0 0 60',    'label': 'Запретная зона: (0, 0) r=60'},
    {'enabled': True,  'type': 'safe_zone',   'value': '0 0 250',   'label': 'Безопасная зона: (0, 0) r=250'},
    {'enabled': False, 'type': 'safe_zone_poly', 'value': '-300 -200; 300 -200; 300 200; -300 200', 'label': 'Безопасная зона (многоугольник)'},
    {'enabled': False, 'type': 'singularity', 'value': '',          'label': 'Запрет сингулярностей'},
    {'enabled': True,  'type': 'blend',       'value': '5',         'label': 'Радиус сглаживания 5 мм'},
]

JOINT_DEFAULTS = {
    # По спецификации COMAU Rebel-S6 (Tab. 2.2 technical features):
    #   Axis 1: ±132° (450°/s)
    #   Axis 2: ±150° (720°/s)
    #   Axis 3: -50 mm / +150 mm (1300 mm/s) — вертикальный ход
    #   Axis 4: ±2700° (2400°/s) — вращение инструмента
    'SCARA': [
        {'name': 'J1', 'kind': 'rot', 'angle': 0.0,   'min': -132.0, 'max': 132.0, 'temp': 36.0, 'load': 30.0},
        {'name': 'J2', 'kind': 'rot', 'angle': 0.0,   'min': -150.0, 'max': 150.0, 'temp': 34.5, 'load': 25.0},
        {'name': 'J3', 'kind': 'lin', 'angle': 0.0,   'min': -50.0,  'max': 150.0, 'temp': 33.0, 'load': 15.0},
        {'name': 'J4', 'kind': 'rot', 'angle': 0.0,   'min': -2700.0,'max': 2700.0,'temp': 35.0, 'load': 10.0},
    ],
    'default': [
        {'name': 'J1', 'kind': 'rot', 'angle': 25.0,  'min': -170.0, 'max': 170.0, 'temp': 36.0, 'load': 30.0},
        {'name': 'J2', 'kind': 'rot', 'angle': -40.0, 'min': -120.0, 'max': 120.0, 'temp': 35.0, 'load': 28.0},
        {'name': 'J3', 'kind': 'rot', 'angle': 30.0,  'min': -150.0, 'max': 150.0, 'temp': 37.0, 'load': 32.0},
        {'name': 'J4', 'kind': 'rot', 'angle': 0.0,   'min': -180.0, 'max': 180.0, 'temp': 34.0, 'load': 12.0},
        {'name': 'J5', 'kind': 'rot', 'angle': 15.0,  'min': -125.0, 'max': 125.0, 'temp': 33.5, 'load': 8.0},
        {'name': 'J6', 'kind': 'rot', 'angle': -10.0, 'min': -360.0, 'max': 360.0, 'temp': 33.0, 'load': 6.0},
    ],
}

# =====================================================================
# РОБОТ (Модель данных)
# =====================================================================
class Robot:
    def __init__(self, name='Новый робот', robot_type='SCARA'):
        self.name = name
        self.robot_type = robot_type
        self.status = 'Автоматический цикл'
        self.battery = 87.0
        self.joints = [dict(j) for j in JOINT_DEFAULTS.get(robot_type, JOINT_DEFAULTS['default'])]
        self.tcp = {'x': 0.0, 'y': 0.0, 'z': 0.0}
        self.waypoints = [dict(w) for w in DEFAULT_WAYPOINTS]
        self.rules = [dict(r) for r in DEFAULT_RULES]
        self.logs = []
        
        # Метрики
        self.cycles_done = 0
        self.cycle_time_avg = 0.
        self.accuracy = 0.02
        self.errors_shift = 0
        self.uptime_h = 0.
        self.cycle_progress = 0.0
        
        # Сенсоры
        self.vacuum = 4.8
        self.grip = 62.0
        self.bus_voltage = 47.8
        self.current_a = 3.4

        # --- Специфика контроллера R1C-4 ---
        self.r1c4_mode = 'MANUAL'
        self.r1c4_prog_status = 'STOPPED'
        self.r1c4_estop = True  # $SLI[9] (True = OK, False = E-Stop активен)
        self.r1c4_alarms = []
        self.archive = []
        self.r1c4_io = {
            'GRIPPER_CLOSED': True, 'GRIPPER_OPEN': False,
            'LIMIT_X_PLUS': False, 'LIMIT_X_MINUS': False,
            'EXT_ENABLE': True, 'SAFETY_DOOR': True
        }
        self.r1c4_axes = []
        for j in self.joints:
            self.r1c4_axes.append({
                'name': j['name'], 'pos': j['angle'], 'speed': 0.0, 
                'curr': j['load'] / 10.0, 'temp': j['temp']
            })

    def to_dict(self):
        return {
            'name': self.name, 'type': self.robot_type, 'status': self.status,
            'battery': self.battery, 'joints': self.joints, 'tcp': self.tcp,
            'waypoints': self.waypoints, 'rules': self.rules, 'logs': self.logs,
            'cycles_done': self.cycles_done, 'cycle_time_avg': self.cycle_time_avg,
            'accuracy': self.accuracy, 'errors_shift': self.errors_shift, 'uptime_h': self.uptime_h,
            'r1c4_mode': self.r1c4_mode, 'r1c4_prog_status': self.r1c4_prog_status,
            'r1c4_estop': self.r1c4_estop, 'archive': self.archive, 'r1c4_alarms': self.r1c4_alarms, 'r1c4_io': self.r1c4_io
        }

    @classmethod
    def from_dict(cls, data):
        r = cls(data.get('name', 'Робот'), data.get('type', 'SCARA'))
        r.status = data.get('status', r.status)
        r.battery = data.get('battery', r.battery)
        r.joints = data.get('joints', r.joints)
        r.tcp = data.get('tcp', r.tcp)
        r.waypoints = data.get('waypoints', r.waypoints)
        r.rules = data.get('rules', r.rules)
        r.logs = data.get('logs', [])
        r.cycles_done = data.get('cycles_done', r.cycles_done)
        r.cycle_time_avg = data.get('cycle_time_avg', r.cycle_time_avg)
        r.accuracy = data.get('accuracy', r.accuracy)
        r.errors_shift = data.get('errors_shift', r.errors_shift)
        r.uptime_h = data.get('uptime_h', r.uptime_h)
        r.r1c4_mode = 'MANUAL'
        r.r1c4_prog_status = 'STOPPED'
        r.r1c4_estop = data.get('r1c4_estop', True)
        r.archive = data.get('archive',[])
        r.r1c4_alarms = data.get('r1c4_alarms', [])
        r.r1c4_io = data.get('r1c4_io', r.r1c4_io)
        return r

# =====================================================================
# ГЛОБАЛЬНЫЕ СТИЛИ
# =====================================================================
BASE_CSS = Template("""
QMainWindow, QWidget { background-color: $bg; color: $text; font-family: 'Segoe UI', 'Arial'; font-size: 12px; }
QToolTip { background-color: $card; color: $text; border: 1px solid $border; }
QMenuBar { background-color: $panel; color: $text; border-bottom: 1px solid $border; }
QMenuBar::item:selected { background-color: $accent; color: #14181F; }
QMenu { background-color: $panel; color: $text; border: 1px solid $border; }
QMenu::item:selected { background-color: $accent; color: #14181F; }
QGroupBox { border: 1px solid $border; border-radius: 10px; margin-top: 14px; font-weight: bold; color: $text; background-color: $card; }
QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 6px; background-color: $card; }
QPushButton { background-color: $card2; color: $text; border: 1px solid $border; border-radius: 6px; padding: 7px 14px; font-weight: bold; }
QPushButton:hover { border-color: $accent; color: $accent; }
QPushButton:pressed { background-color: $border; }
QPushButton:default { background-color: $accent; color: #14181F; border: none; }
QLineEdit, QComboBox, QSpinBox { background-color: $card2; color: $text; border: 1px solid $border; border-radius: 6px; padding: 5px 8px; }
QLineEdit:focus, QComboBox:focus { border-color: $accent; }
QComboBox QAbstractItemView { background-color: $card; color: $text; border: 1px solid $border; selection-background-color: $accent; selection-color: #14181F; }
QCheckBox { color: $text; spacing: 6px; }
QCheckBox::indicator { width: 15px; height: 15px; border-radius: 4px; border: 1px solid $border; background-color: $card2; }
QCheckBox::indicator:checked { background-color: $accent; border-color: $accent; }
QSlider::groove:horizontal { height: 5px; background: $border; border-radius: 2px; }
QSlider::handle:horizontal { background: $accent; width: 15px; margin: -6px 0; border-radius: 8px; }
QProgressBar { border: 1px solid $border; border-radius: 6px; text-align: center; color: $text; background-color: $card2; height: 18px; font-size: 10px; }
QProgressBar::chunk { background-color: $accent; border-radius: 5px; }
QProgressBar[alert="true"]::chunk { background-color: $warn; }
QTableWidget { background-color: $card; color: $text; gridline-color: $border; border: 1px solid $border; border-radius: 8px; selection-background-color: $border; selection-color: $text; }
QTableWidget::item { padding: 4px; }
QHeaderView::section { background-color: $card2; color: $dim; border: none; border-bottom: 1px solid $border; border-right: 1px solid $border; padding: 6px; font-weight: bold; }
QTreeWidget { background-color: $card; color: $text; border: 1px solid $border; border-radius: 8px; }
QTreeWidget::item { padding: 3px; }
QTextEdit { background-color: $card; color: $text; border: 1px solid $border; border-radius: 8px; font-family: 'Consolas', 'Courier New', monospace; font-size: 11px; padding: 6px; }
QScrollBar:vertical { background: $bg; width: 10px; border-radius: 5px; }
QScrollBar::handle:vertical { background: $border; min-height: 30px; border-radius: 5px; }
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical { height: 0; }
QScrollBar:horizontal { background: $bg; height: 10px; border-radius: 5px; }
QScrollBar::handle:horizontal { background: $border; min-width: 30px; border-radius: 5px; }
QScrollBar::add-line:horizontal, QScrollBar::sub-line:horizontal { width: 0; }
QStatusBar { background-color: $panel; color: $text; border-top: 1px solid $border; }
QMessageBox { background-color: $bg; }
""")

# =====================================================================
# ХОЛСТ: МАНИПУЛЯТОР (SCADA режим, теперь уменьшенный)
# =====================================================================
class ArmCanvas(QWidget):
    def __init__(self, app, mode='sim', parent=None):
        super().__init__(parent)
        self.app_ref = app
        self.mode = mode
        self.colors = DARK
        self.setMinimumSize(300, 200)

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        c = self.colors
        w, h = float(self.width()), float(self.height())
        p.setPen(QPen(c['border'], 1))
        p.setBrush(QBrush(c['card']))
        p.drawRoundedRect(QRectF(0.5, 0.5, w - 1, h - 1), 12, 12)
        
        robot = self.app_ref.get_current_robot()
        if robot is None:
            p.setPen(c['dim'])
            p.drawText(self.rect(), Qt.AlignCenter, 'Нет активного робота')
            p.end()
            return
            
        cx, cy = w * 0.5, h * 0.55
        R = min(w, h) * 0.35
        
        p.setPen(QPen(c['border'], 1))
        step = 30.0
        x = cx - int(cx // step) * step
        while x < w:
            p.drawLine(QPointF(x, 12), QPointF(x, h - 12)); x += step
        y = cy - int(cy // step) * step
        while y < h:
            p.drawLine(QPointF(12, y), QPointF(w - 12, y)); y += step
            
        p.setPen(QPen(c['dim'], 1, Qt.DashLine))
        p.setBrush(Qt.NoBrush)
        p.drawEllipse(QPointF(cx, cy), R, R)
        
        a1 = math.radians(robot.joints[0]['angle'])
        a2 = math.radians(robot.joints[1]['angle'])
        L1, L2 = R * 0.55, R * 0.42
        e1 = QPointF(cx + L1 * math.cos(a1), cy - L1 * math.sin(a1))
        tcp = QPointF(e1.x() + L2 * math.cos(a1 + a2), e1.y() - L2 * math.sin(a1 + a2))
        
        p.setPen(QPen(c['accent'], 5, Qt.SolidLine, Qt.RoundCap))
        p.drawLine(QPointF(cx, cy), e1)
        p.drawLine(e1, tcp)
        
        p.setPen(QPen(c['card'], 2))
        p.drawLine(QPointF(cx, cy), e1)
        p.drawLine(e1, tcp)
        
        for pos, j in ((QPointF(cx, cy), robot.joints[0]), (e1, robot.joints[1])):
            lamp = c['ok'] if j['load'] < 70 else (c['warn'] if j['load'] < 88 else c['err'])
            p.setPen(QPen(lamp, 2))
            p.setBrush(QBrush(c['card2']))
            p.drawEllipse(pos, 8, 8)
            p.setBrush(QBrush(lamp))
            p.drawEllipse(pos, 3, 3)
            
        p.setPen(c['text'])
        f = QFont(); f.setBold(True); f.setPointSize(9); p.setFont(f)
        title = "СХЕМА КОНТУРА (Мини)" if self.mode == 'scada' else "ВИД СВЕРХУ"
        p.drawText(QRectF(14, 10, w - 28, 20), Qt.AlignLeft, title)
        p.end()

# =====================================================================

# =====================================================================
# ФИЗИЧЕСКИЙ ДВИЖОК MuJoCo (v2 — замена PyBullet)
# =====================================================================
# MuJoCo (Multi-Joint dynamics with Contact) — высокопроизводительный движок
# с аналитическим решением контактов (не итеративным, как в PyBullet).
# Поддержка: трение, инерция, вязкое демпфирование, перебег, гравитация на J3.
# Загружает модель из MJCF XML (формирует автоматически из тех же STL-мешей,
# что использует PyBullet версия — URDF здесь не нужен).
class PhysicsEngine:
    """MuJoCo physics backend для симуляции динамики робота COMAU REBEL S6-0.75."""

    # Motor-side peak torques from ``manuals/manual/info of motor for axes.txt``.
    # No reducer ratios are present in the supplied files, therefore these are
    # deliberately not presented as robot-joint torque ratings.  J3 is linear:
    # ball-screw lead, pulley ratio and efficiency are missing, so its force
    # envelope remains a clearly labelled provisional simulation value.
    MOTOR_PEAK_TORQUES_NM = [4.453125, 2.234375, 1.109375, 1.109375]
    J3_PROVISIONAL_FORCE_N = 160.0
    # These are bounded joint-side simulation hold envelopes.  They are not
    # claimed gearbox ratings: reducer ratios are absent from the supplied
    # motor file.  Using motor-side torque directly here caused visible
    # saturation and pendulum-like motion in the digital twin.
    MOTOR_FORCES = [120.0, 100.0, 250.0, 40.0]
    PHYSICS_SUBSTEPS = 20

    def __init__(self):
        self.available = _PHYSICS_AVAILABLE
        self.connected = False
        self.model = None
        self.data = None
        self.joint_names = ['J1', 'J2', 'J3', 'J4']
        self.joint_qpos_addrs = []
        self.joint_dof_addrs = []
        self.joint_types = []
        self.target_positions = [0.0, 0.0, 0.0, 0.0]

        if self.available:
            self._init_physics()

    def _build_mjcf(self, meshes_dir):
        p1 = (0.0, 0.0, 0.700)
        p2 = (J2_PIVOT_X_M, 0.0, 0.700)
        p3 = (J3_J4_PIVOT_X_M, 0.0, 0.520 + J3_NOMINAL_Z_SHIFT_M)
        p4 = (J3_J4_PIVOT_X_M, 0.0, 0.331 + J3_NOMINAL_Z_SHIFT_M)

        mesh_files = {
            'base':  str(meshes_dir / 'base.stl'),
            'link1': str(meshes_dir / 'link1.stl'),
            'link2': str(meshes_dir / 'link2.stl'),
            'link4': str(meshes_dir / 'link4.stl'),
        }

        def rel(p, parent):
            return (p[0] - parent[0], p[1] - parent[1], p[2] - parent[2])

        body_link1 = p1
        body_link2 = rel(p2, p1)
        body_link4 = rel(p3, p2)
        body_tool  = rel(p4, p3)

        gp_base  = (0.0, 0.0, 0.0)
        gp_link1 = (-p1[0], -p1[1], -p1[2])
        gp_link2 = (-p2[0], -p2[1], -p2[2])
        # Mesh vertices are in assembled CAD/world coordinates.  Changing a
        # body pivot alone does not move the zero-pose mesh, so apply the
        # requested -120 mm nominal correction explicitly to link4 and tool.
        gp_link4 = (-p3[0], -p3[1], -p3[2] + J3_NOMINAL_Z_SHIFT_M)
        gp_tool  = (-p4[0], -p4[1], -p4[2] + J3_NOMINAL_Z_SHIFT_M)

        def fmt(t):
            return f"{t[0]} {t[1]} {t[2]}"

        xml = f"""<mujoco model="rebel_s6_v2">
        <compiler angle="degree"/>
  <option timestep="0.001" integrator="implicitfast" solver="Newton"
          iterations="80" tolerance="1e-8" cone="elliptic" impratio="10"
          gravity="0 0 -9.81">
    <flag warmstart="enable"/>
  </option>
  <default>
    <joint damping="0.15" frictionloss="0.02" armature="0.05"/>
    <geom contype="0" conaffinity="0" group="1" condim="1"
          solref="0.004 1" solimp="0.95 0.99 0.001"/>
  </default>
  <asset>
    <mesh name="base"  file="{mesh_files['base']}"  scale="0.001 0.001 0.001"/>
    <mesh name="link1" file="{mesh_files['link1']}" scale="0.001 0.001 0.001"/>
    <mesh name="link2" file="{mesh_files['link2']}" scale="0.001 0.001 0.001"/>
    <mesh name="link4" file="{mesh_files['link4']}" scale="0.001 0.001 0.001"/>
  </asset>
  <worldbody>
    <light pos="0 0 2" dir="0 0 -1" diffuse="0.5 0.5 0.5"/>
    <body name="base_link" pos="0 0 0">
      <geom type="mesh" mesh="base" pos="{fmt(gp_base)}" mass="3.0"/>
      <body name="link1" pos="{fmt(body_link1)}">
        <inertial pos="0.23 0 0" mass="1.8" diaginertia="0.05 0.15 0.15"/>
            <joint name="J1" type="hinge" axis="0 0 1" range="-132 132" damping="1.2" frictionloss="0.05" armature="0.01"/>
        <geom type="mesh" mesh="link1" pos="{fmt(gp_link1)}"/>
        <body name="link2" pos="{fmt(body_link2)}">
          <inertial pos="0.16 0 0" mass="1.2" diaginertia="0.02 0.06 0.06"/>
          <joint name="J2" type="hinge" axis="0 0 1" range="-150 150" damping="1.0" frictionloss="0.05" armature="0.01"/>
          <geom type="mesh" mesh="link2" pos="{fmt(gp_link2)}"/>
          <body name="link4" pos="{fmt(body_link4)}" gravcomp="1">
            <inertial pos="0 0 -0.1" mass="0.5" diaginertia="0.005 0.005 0.002"/>
            <joint name="J3" type="slide" axis="0 0 1" range="-0.05 0.15" damping="8.0" frictionloss="0.15" armature="0.01"/>
            <geom type="mesh" mesh="link4" pos="{fmt(gp_link4)}"/>
            <body name="tool" pos="{fmt(body_tool)}" gravcomp="1">
              <inertial pos="0 0 0" mass="0.1" diaginertia="0.001 0.001 0.001"/>
              <joint name="J4" type="hinge" axis="0 0 1" range="-2700 2700" damping="0.25" frictionloss="0.02" armature="0.002"/>
              <geom type="sphere" size="0.008" pos="{fmt(gp_tool)}" rgba="1 0.2 0.2 0.95"/>
            </body>
          </body>
        </body>
      </body>
    </body>
  </worldbody>
  <actuator>
    <!-- Position servos avoid the previous double-PD (Python PD + motor). -->
    <!-- Gains are numerical simulation baselines, not measured drive gains. -->
    <position name="M1" joint="J1" kp="1800" dampratio="2"
              ctrlrange="-2.303835 2.303835" forcelimited="true" forcerange="-120 120"/>
    <position name="M2" joint="J2" kp="1400" dampratio="2"
              ctrlrange="-2.617994 2.617994" forcelimited="true" forcerange="-100 100"/>
            <position name="M3" joint="J3" kp="4200" dampratio="2.5"
              ctrlrange="-0.05 0.15" forcelimited="true" forcerange="-250 250"/>
    <position name="M4" joint="J4" kp="300" dampratio="2"
              ctrlrange="-47.12389 47.12389" forcelimited="true" forcerange="-40 40"/>
  </actuator>
</mujoco>"""
        return xml

    def _init_physics(self):
        import shutil, tempfile
        try:
            script_dir = Path(__file__).resolve().parent if '__file__' in globals() else Path.cwd()
            search_dirs = [
                script_dir / 'public' / 'models' / 'rebel_s6' / 'meshes',
                script_dir.parent / 'public' / 'models' / 'rebel_s6' / 'meshes',
                Path.cwd() / 'public' / 'models' / 'rebel_s6' / 'meshes',
            ]
            meshes_dir = None
            for d in search_dirs:
                if d.exists() and (d / 'base.stl').exists():
                    meshes_dir = d
                    break
            if meshes_dir is None:
                print('[WARN] PhysicsEngine MuJoCo: meshes directory not found')
                self.available = False
                return

            meshes_path_str = str(meshes_dir.resolve())
            needs_copy = any(ch in meshes_path_str for ch in (' ', 'диплом')) or not meshes_path_str.isascii()
            if needs_copy:
                tmp_root = Path(tempfile.gettempdir()) / 'mujoco_rebel_s6'
                tmp_root.mkdir(parents=True, exist_ok=True)
                for stl_name in ('base.stl', 'link1.stl', 'link2.stl', 'link4.stl'):
                    src = meshes_dir / stl_name
                    dst = tmp_root / stl_name
                    if not dst.exists() or dst.stat().st_size != src.stat().st_size:
                        shutil.copy2(src, dst)
                meshes_dir = tmp_root

            xml_str = self._build_mjcf(meshes_dir)
            self.model = mujoco.MjModel.from_xml_string(xml_str)
            self.data = mujoco.MjData(self.model)

            for jname in self.joint_names:
                jid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, jname)
                if jid < 0:
                    continue
                jtype = self.model.jnt_type[jid]
                self.joint_types.append('prismatic' if jtype == mujoco.mjtJoint.mjJNT_SLIDE else 'revolute')
                self.joint_qpos_addrs.append(self.model.jnt_qposadr[jid])
                self.joint_dof_addrs.append(self.model.jnt_dofadr[jid])

            mujoco.mj_forward(self.model, self.data)
            self.connected = True
            print(f'[INFO] MuJoCo PhysicsEngine: loaded {len(self.joint_names)} joints')
        except Exception as e:
            print(f'[WARN] MuJoCo PhysicsEngine init failed: {e}')
            import traceback
            traceback.print_exc()
            self.available = False

    def set_target_positions(self, positions, forces=None):
        if not self.available or not self.connected:
            return
        # ``position`` actuators receive target positions in native MuJoCo
        # units: radians for hinge joints and metres for J3.  Servo gains,
        # damping and force limits are declared once in MJCF; do not add a
        # second Python PD loop here.
        for i, target in enumerate(positions):
            if i < self.model.nu:
                self.data.ctrl[i] = float(target)

    def step(self, num_steps=4):
        if not self.available or not self.connected:
            return [0.0] * 4, [0.0] * 4
        for _ in range(num_steps):
            mujoco.mj_step(self.model, self.data)
        positions = [self.data.qpos[addr] for addr in self.joint_qpos_addrs]
        velocities = [self.data.qvel[addr] for addr in self.joint_dof_addrs]
        return positions, velocities

    def get_joint_positions_deg(self):
        if not self.available or not self.connected:
            return [0.0, 0.0, 0.0, 0.0]
        result = []
        for i, addr in enumerate(self.joint_qpos_addrs):
            pos = self.data.qpos[addr]
            if self.joint_types[i] == 'prismatic':
                result.append(pos * 1000.0)
            else:
                result.append(pos * 57.2957795)
        return result

    def reset(self, positions_rad):
        if not self.available or not self.connected:
            return
        for i, (addr, pos) in enumerate(zip(self.joint_qpos_addrs, positions_rad)):
            self.data.qpos[addr] = pos
            self.data.qvel[self.joint_dof_addrs[i]] = 0.0
            # Position actuators otherwise start with ctrl=0.  On a vertical
            # J3 this creates an artificial initial drop before the first UI
            # tick writes the target.  Prime ctrl at the reset pose.
            if i < self.model.nu:
                self.data.ctrl[i] = pos
        # Recompute kinematics and constraint forces before the first step.
        # This prevents a vertical actuator from seeing a stale gravity load.
        mujoco.mj_forward(self.model, self.data)

    def disconnect(self):
        self.connected = False
        self.model = None
        self.data = None

    def is_prismatic(self, joint_idx):
        if joint_idx < len(self.joint_types):
            return self.joint_types[joint_idx] == 'prismatic'
        return False




# =====================================================================
# 3D-ВИДЖЕТ РОБОТА (pyqtgraph.opengl + STL)
# =====================================================================
class Robot3DView(gl.GLViewWidget if _3D_AVAILABLE else QWidget):
    """3D-виджет робота SCARA: 4 звена.

    Загружает STL из public/models/rebel_s6/meshes/.
    При изменении углов joint'ов обновляет 3D-модель.
    Камера: ЛКМ — orbit, ПКМ — pan, колесо — zoom.
    """

    def __init__(self, parent=None):
        if _3D_AVAILABLE:
            super().__init__(parent)
            # Камера не следует за базой робота: центр обзора фиксирован в мировой СК.
            # Увеличенная дистанция оставляет вокруг манипулятора свободное место.
            self._camera_center = QVector3D(0.35, 0.0, 0.35)
            self.opts['center'] = self._camera_center
            self.setCameraPosition(distance=1.75, elevation=24, azimuth=65)
        else:
            super().__init__(parent)
            self.setMinimumHeight(300)
            return
        self.setMinimumHeight(500)
        self.setWindowTitle('3D Robot View')

        self.mesh_items = {}        # name -> GLMeshItem
        self.original_meshes = {}   # name -> trimesh.Trimesh (CAD-позиция)

        self._loaded = False
        self._pan_last_pos = None
        self._load_meshes()

        self.tcp_item = None

        grid = gl.GLGridItem()
        grid.setSize(2.0, 2.0)
        grid.setSpacing(0.1, 0.1)
        self.addItem(grid)
        axes = gl.GLAxisItem()
        axes.setSize(0.3, 0.3, 0.3)
        self.addItem(axes)

    def mousePressEvent(self, event):
        """ПКМ + перетаскивание панорамирует сцену, как в RoboDK."""
        if _3D_AVAILABLE and event.button() == Qt.RightButton:
            self._pan_last_pos = event.pos()
            event.accept()
            return
        super().mousePressEvent(event)

    def mouseMoveEvent(self, event):
        if _3D_AVAILABLE and self._pan_last_pos is not None and (event.buttons() & Qt.RightButton):
            delta = event.pos() - self._pan_last_pos
            self._pan_last_pos = event.pos()
            # Масштаб зависит от дистанции, поэтому панорамирование остаётся
            # удобным и после zoom колесом.
            # Повышенная чувствительность: прежнее значение было слишком
            # медленным для перемещения сцены на большом окне.
            scale = max(0.001, float(self.opts.get('distance', 2.6))) * 0.045
            self.pan(-delta.x() * scale, delta.y() * scale, 0, relative='view')
            event.accept()
            return
        super().mouseMoveEvent(event)

    def mouseReleaseEvent(self, event):
        if _3D_AVAILABLE and event.button() == Qt.RightButton:
            self._pan_last_pos = None
            event.accept()
            return
        super().mouseReleaseEvent(event)

    def _load_meshes(self):
        """Загрузить STL из public/models/rebel_s6/meshes/."""
        script_dir = Path(__file__).resolve().parent if '__file__' in globals() else Path.cwd()
        candidates = [
            script_dir / 'public' / 'models' / 'rebel_s6' / 'meshes',
            script_dir.parent / 'public' / 'models' / 'rebel_s6' / 'meshes',
            Path.cwd() / 'public' / 'models' / 'rebel_s6' / 'meshes',
        ]
        meshes_dir = None
        for c in candidates:
            if c.exists():
                meshes_dir = c
                break
        if meshes_dir is None:
            print('[WARN] Robot3DView: meshes directory not found, using primitives')
            self._load_primitives()
            return

        files = {
            'base':  meshes_dir / 'base.stl',
            'link1': meshes_dir / 'link1.stl',
            'link2': meshes_dir / 'link2.stl',
            'link3': meshes_dir / 'link3.stl',
            'link4': meshes_dir / 'link4.stl',
        }
        colors = {
            'base':  (0.78, 0.78, 0.80, 1.0),
            'link1': (0.95, 0.55, 0.10, 1.0),
            'link2': (0.95, 0.55, 0.10, 1.0),
            'link3': (0.30, 0.30, 0.32, 1.0),
            'link4': (0.78, 0.78, 0.80, 1.0),
        }
        for name, path in files.items():
            mesh = None
            if path.exists() and path.stat().st_size > 100:
                try:
                    mesh = trimesh.load(str(path), force='mesh')
                    if isinstance(mesh, trimesh.Trimesh) and len(mesh.faces) > 0:
                        mesh.vertices = mesh.vertices * 0.001  # mm -> m
                        if name == 'link4':
                            bounds = mesh.bounds  # [[min_x, min_y, min_z], [max_x, max_y, max_z]]
                            center_xy = (bounds[0][:2] + bounds[1][:2]) / 2.0
                            # Use the documented calibration pivot, not an
                            # untracked per-mesh override.  The bbox centre
                            # is 0.7500072 m; this keeps render and physics
                            # on the same axis.
                            self.link4_pivot_xy = np.array([J3_J4_PIVOT_X_M, 0.0])
                    else:
                        mesh = None
                except Exception as e:
                    print(f'[WARN] Failed to load {path}: {e}')
                    mesh = None
            if mesh is None:
                # link3 STL пустой (84 байта) — НЕ создаём заглушку-цилиндр,
                # потому что link2.stl уже содержит вертикальную колонну на конце.
                # Раньше тут создавался cylinder(h=180, r=20) который выглядел как
                # «лишний цилиндр» и визуально «отставал» от link2.
                # Теперь link3 просто пропускается — кинематическая цепь остаётся
                # корректной (link4 следует за J3 через T_o3 в update_joints).
                if name == 'link3':
                    print('[INFO] link3: STL пустой — пропускаем (link2 уже имеет колонну)')
                    continue
                else:
                    print(f'[INFO] {name}: mesh empty/skipped (no placeholder)')
                    continue
            self.original_meshes[name] = mesh.copy()
            self._add_mesh_item(name, mesh, colors[name])

        self._loaded = True
        print(f'[INFO] Robot3DView: loaded {len(self.mesh_items)} meshes ({list(self.mesh_items.keys())})')

    def _load_primitives(self):
        colors = {
            'base':  (0.78, 0.78, 0.80, 1.0),
            'link1': (0.95, 0.55, 0.10, 1.0),
            'link2': (0.95, 0.55, 0.10, 1.0),
            'link3': (0.30, 0.30, 0.32, 1.0),
            'link4': (0.78, 0.78, 0.80, 1.0),
        }
        primitives = {
            'base':  trimesh.creation.box([0.15, 0.15, 0.30]),
            'link1': trimesh.creation.box([0.30, 0.05, 0.05]),
            'link2': trimesh.creation.box([0.20, 0.05, 0.05]),
            'link3': trimesh.creation.cylinder(radius=0.025, height=0.15),
            'link4': trimesh.creation.cylinder(radius=0.020, height=0.10),
        }
        for name, mesh in primitives.items():
            self.original_meshes[name] = mesh.copy()
            self._add_mesh_item(name, mesh, colors[name])
        self._loaded = True

    def _add_mesh_item(self, name, mesh, color):
        if not _3D_AVAILABLE:
            return
        vertices = np.array(mesh.vertices, dtype=np.float32)
        faces = np.array(mesh.faces, dtype=np.uint32)
        mesh_data = gl.MeshData(vertexes=vertices, faces=faces)
        item = gl.GLMeshItem(
            meshdata=mesh_data,
            smooth=True,
            shader='shaded',
            color=color,
            drawEdges=False,
        )
        self.addItem(item)
        self.mesh_items[name] = item

    def update_joints(self, joints):
        """Обновить 3D по списку joint-словарей (ОПТИМИЗИРОВАННАЯ версия).

        Кэшируем vertex/face массивы один раз, потом применяем
        delta-трансформацию через numpy (без trimesh.copy()).
        Throttle: если суммарное изменение углов < 0.05° — пропускаем кадр.
        #3: при пропуске кадра не делаем НИКАКОЙ работы — экономим ~40% CPU.
        """
        if not _3D_AVAILABLE or not self._loaded:
            return

        angles = {j['name']: j for j in joints}
        j1 = math.radians(angles.get('J1', {}).get('angle', 0.0))
        j2 = math.radians(angles.get('J2', {}).get('angle', 0.0))
        j3_mm = angles.get('J3', {}).get('angle', 0.0)

        # The supplied min/nominal/max STL files have identical vertices.
        # Use the explicit signed 200 mm controller stroke until endpoint
        # metrology or distinct endpoint meshes are supplied.
        j3_m = j3_visual_offset_m(j3_mm)
        j4 = math.radians(angles.get('J4', {}).get('angle', 0.0))

        # Throttle: пропускать кадр, если углы почти не изменились.
        # Точность 0.05° — плавнее при медленном движении.
        key = (round(math.degrees(j1), 2), round(math.degrees(j2), 2),
               round(j3_m * 1000, 2), round(math.degrees(j4), 2))
        if getattr(self, '_last_angles_key', None) == key:
            return
        self._last_angles_key = key

        # Пивоты кинематической цепи (в метрах, мировая СК).
        # p1 — ось J1 (вертикальная Z, верх базы)
        # p2 — ось J2 (вертикальная Z, стык link1/link2)
        # p3 — верх вертикальной колонны link2 (где крепится шарико-винт)
        # p4 — ось J4 (вращение инструмента, центр link4)
        # ВАЖНО: p4 = центр mesh link4; nominal reference is lowered by 120 mm.
        # Раньше было (0.807, 0, 0.340) — J4 вращал link4 вокруг точки на 63 мм
        # правее центра, что вызывало «раскачивание» инструмента.
        p1 = np.array([0.0, 0.0, 0.700])
        p2 = np.array([J2_PIVOT_X_M, 0.0, 0.700])
        cx, cy = getattr(self, 'link4_pivot_xy', (J3_J4_PIVOT_X_M, 0.0))
        p3 = np.array([cx, cy, 0.520 + J3_NOMINAL_Z_SHIFT_M])
        p4 = np.array([cx, cy, 0.331 + J3_NOMINAL_Z_SHIFT_M])

        T_o1 = self._T_translation(p1)
        T_o2 = self._T_translation(p2 - p1)
        T_o3 = self._T_translation(p3 - p2)
        T_o4 = self._T_translation(p4 - p3)

        T_r1 = self._T_rot_z(j1)
        T_r2 = self._T_rot_z(j2)
        # J3 — вертикальный ход шарико-винтовой передачи (Axis 3 в REBEL S6).
        # The manual defines J3=-50 mm as down and J3=+150 mm as up.
        # Therefore positive controller J3 produces positive world-Z motion.
        T_r3 = self._T_translation([0, 0, j3_m])
        T_r4 = self._T_rot_z(j4)

        zero_l1 = T_o1
        zero_l2 = T_o1 @ T_o2
        zero_l3 = T_o1 @ T_o2 @ T_o3
        zero_l4 = T_o1 @ T_o2 @ T_o3 @ T_o4

        cur_l1 = T_o1 @ T_r1
        cur_l2 = T_o1 @ T_r1 @ T_o2 @ T_r2
        cur_l3 = T_o1 @ T_r1 @ T_o2 @ T_r2 @ T_o3 @ T_r3
        cur_l4 = T_o1 @ T_r1 @ T_o2 @ T_r2 @ T_o3 @ T_r3 @ T_o4 @ T_r4

        deltas = {
            'link1': cur_l1 @ np.linalg.inv(zero_l1),
            'link2': cur_l2 @ np.linalg.inv(zero_l2),
            'link3': cur_l3 @ np.linalg.inv(zero_l3),
            'link4': cur_l4 @ np.linalg.inv(zero_l4),
        }
        # At zero pose the usual relative delta is identity.  Apply the
        # nominal CAD correction explicitly, otherwise link4 would not move
        # despite p3/p4 having been lowered.
        nominal_link4 = np.eye(4)
        nominal_link4[2, 3] = J3_NOMINAL_Z_SHIFT_M
        deltas['link4'] = nominal_link4 @ deltas['link4']

        for name, delta in deltas.items():
            item = self.mesh_items.get(name)
            if item is None:
                continue
            # Кэшируем исходные вершины и MeshData при первом вызове
            if not hasattr(item, '_cached_verts'):
                orig = self.original_meshes.get(name)
                if orig is None:
                    continue
                item._cached_verts = np.array(orig.vertices, dtype=np.float64)
                item._cached_faces = np.array(orig.faces, dtype=np.uint32)
                # Создаём MeshData ОДИН РАЗ — дальше обновляем in-place
                item._cached_md = gl.MeshData(
                    vertexes=np.array(orig.vertices, dtype=np.float32),
                    faces=item._cached_faces,
                )
                item.setMeshData(meshdata=item._cached_md, smooth=True, shader='shaded')

            # ОПТИМИЗАЦИЯ: обновляем вершины IN-PLACE в существующем MeshData
            # вместо создания нового объекта (setMeshData пересоздаёт VBO — ОЧЕНЬ медленно)
            verts = item._cached_verts @ delta[:3, :3].T + delta[:3, 3]
            item._cached_md._vertexes[:] = verts.astype(np.float32)
            item._cached_md._faceNormals = None
            # Инвалидируем indexed cache (если есть)
            if hasattr(item._cached_md, '_vertexesIndexedByFaces'):
                item._cached_md._vertexesIndexedByFaces = None
            # #3 FIX: вызвать meshDataChanged() чтобы GLMeshItem пересоздал VBO на GPU!
            # Раньше только меняли _vertexes[:] массив в Python, но VBO на GPU оставался
            # старым — модель на экране не двигалась. meshDataChanged() сбрасывает
            # self.vertexes = None, что заставляет paint() перечитать данные.
            try:
                item.meshDataChanged()
            except Exception:
                # Fallback: напрямую сбросить кэш GLMeshItem
                item.vertexes = None
                item.normals = None
                item.colors = None
            # Просто запрашиваем repaint — без пересоздания VBO
            item.update()

        # TCP
        tcp_pos = cur_l4[:3, 3] + np.array([0, 0, -0.200])
        self._update_tcp_marker(tcp_pos)

    def _update_tcp_marker(self, pos):
        """Отрисовать TCP как маленькую красную сферу (радиус 8 мм).

        Раньше использовался GLScatterPlotItem с size=5.0 (pxMode=False),
        что создавало огромный шар 5 метров — мешало видеть геометрию.
        Потом стал sphere(r=15мм) — всё ещё великоват. Теперь r=8мм.
        """
        if not _3D_AVAILABLE:
            return
        # Кэшируем сферу-меш один раз (только перемещаем)
        if self.tcp_item is None:
            sph = trimesh.creation.icosphere(subdivisions=2, radius=0.008)
            faces_arr = np.array(sph.faces, dtype=np.uint32)
            verts_arr = np.array(sph.vertices, dtype=np.float32)
            md = gl.MeshData(vertexes=verts_arr, faces=faces_arr)
            self.tcp_item = gl.GLMeshItem(
                meshdata=md, smooth=True, shader='shaded',
                color=(1.0, 0.2, 0.2, 0.95), drawEdges=False,
            )
            self.tcp_item._cached_verts = np.array(sph.vertices, dtype=np.float64)
            self.tcp_item._cached_faces = faces_arr
            self.tcp_item._cached_md = md
            self.addItem(self.tcp_item)
        # ОПТИМИЗАЦИЯ: обновляем in-place, без setMeshData
        verts = self.tcp_item._cached_verts + np.array(pos, dtype=np.float64)
        self.tcp_item._cached_md._vertexes[:] = verts.astype(np.float32)
        self.tcp_item._cached_md._vertexNormals = None
        self.tcp_item._cached_md._faceNormals = None
        if hasattr(self.tcp_item._cached_md, '_vertexesIndexedByFaces'):
            self.tcp_item._cached_md._vertexesIndexedByFaces = None
        # #3 FIX: сообщить GLMeshItem о изменении данных — иначе VBO не обновляется
        try:
            self.tcp_item.meshDataChanged()
        except Exception:
            self.tcp_item.vertexes = None
            self.tcp_item.normals = None
        self.tcp_item.update()

    @staticmethod
    def _T_translation(t):
        T = np.eye(4)
        T[:3, 3] = np.array(t, dtype=float)
        return T

    @staticmethod
    def _T_rot_z(angle):
        T = np.eye(4)
        c, s = math.cos(angle), math.sin(angle)
        T[0, 0] = c; T[0, 1] = -s
        T[1, 0] = s; T[1, 1] = c
        return T

    def paintEvent(self, event):
        if not _3D_AVAILABLE:
            p = QPainter(self)
            p.setRenderHint(QPainter.Antialiasing)
            p.setPen(QPen(QColor('#3A465C'), 2, Qt.DashLine))
            p.setBrush(QBrush(QColor('#252D3B')))
            p.drawRoundedRect(self.rect().adjusted(2, 2, -2, -2), 12, 12)
            p.setPen(QColor('#8A96AC'))
            p.setFont(QFont('Arial', 12))
            p.drawText(self.rect(), Qt.AlignCenter,
                       '3D недоступно\nУстановите: pixi add pyqtgraph trimesh numpy pyopengl')
            p.end()
        else:
            super().paintEvent(event)


# ХОЛСТ: ТРАЕКТОРИЯ
# =====================================================================
class TrajCanvas(QWidget):
    def __init__(self, app, parent=None):
        super().__init__(parent)
        self.app_ref = app
        self.colors = DARK
        self.setMinimumSize(360, 300)
        # Drag точек мышкой
        self.setMouseTracking(True)
        self._drag_idx = -1
        self._hover_idx = -1
        self._drag_offset = QPointF(0, 0)

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        c = self.colors
        w, h = float(self.width()), float(self.height())
        p.setPen(QPen(c['border'], 1))
        p.setBrush(QBrush(c['card']))
        p.drawRoundedRect(QRectF(0.5, 0.5, w - 1, h - 1), 12, 12)
        
        robot = self.app_ref.get_current_robot()
        cx, cy = w / 2, h / 2
        # Масштаб: досягаемость робота (max_reach) должна помещаться в 90% радиуса холста
        # L1, L2 — глобальные константы (по manual: reach=750мм)
        max_reach = L1 + L2  # 807 мм при J2=0
        R = min(w, h) * 0.42
        k = R / (max_reach * 1.05)  # 5% запас по краю
        
        # Сетка
        p.setPen(QPen(c['border'], 1))
        grid_step = 200  # мм
        for mm in range(-int(max_reach), int(max_reach) + 1, grid_step):
            x = cx + mm * k
            y = cy + mm * k
            if 0 <= x <= w:
                p.drawLine(QPointF(x, cy - R), QPointF(x, cy + R))
            if 0 <= y <= h:
                p.drawLine(QPointF(cx - R, y), QPointF(cx + R, y))
        
        # ---- ДОСЯГАЕМОСТЬ РОБОТА (по углам J1/J2) ----
        # Это НЕ окружность — это annular sector:
        #   outer = L1+L2 (при J2=0, рука полностью вытянута)
        #   inner = sqrt(L1²+L2²-2·L1·L2·cos(J2_max)) (при J2=±max, рука сложена)
        #   angular = J1 ∈ [J1_min, J1_max]
        if robot is not None and len(robot.joints) >= 2:
            j1_cfg = robot.joints[0]
            j2_cfg = robot.joints[1]
            j1_min_deg = j1_cfg['min']
            j1_max_deg = j1_cfg['max']
            j2_max_deg = max(abs(j2_cfg['min']), abs(j2_cfg['max']))
            j1_min = math.radians(j1_min_deg)
            j1_max = math.radians(j1_max_deg)
            j2_max = math.radians(j2_max_deg)
            outer_r = max_reach  # L1+L2 при J2=0
            # |TCP| = sqrt(L1² + L2² + 2·L1·L2·cos(J2)).
            # При J2=±J2_max (cos отрицательный) — это МИНИМАЛЬНЫЙ радиус.
            inner_r = math.sqrt(L1*L1 + L2*L2 + 2*L1*L2*math.cos(j2_max))
            # Заливка annular sector
            poly = QPolygonF()
            # Outer arc (from j1_min to j1_max)
            steps = 64
            for i in range(steps + 1):
                a = j1_min + (j1_max - j1_min) * i / steps
                poly.append(QPointF(cx + outer_r * k * math.cos(a),
                                    cy - outer_r * k * math.sin(a)))
            # Inner arc (reverse: from j1_max to j1_min)
            for i in range(steps + 1):
                a = j1_max - (j1_max - j1_min) * i / steps
                poly.append(QPointF(cx + inner_r * k * math.cos(a),
                                    cy - inner_r * k * math.sin(a)))
            p.setPen(QPen(c['accent'], 1, Qt.DashLine))
            p.setBrush(QBrush(QColor(c['accent'].red(), c['accent'].green(),
                                     c['accent'].blue(), 25)))
            p.drawPolygon(poly)
            # Подпись границ
            p.setPen(c['dim']); f_lab = QFont(); f_lab.setPointSize(7); p.setFont(f_lab)
            p.drawText(QPointF(cx + outer_r * k * 0.71, cy - outer_r * k * 0.71),
                       f'outer={outer_r:.0f}мм (J2=0)')
            p.drawText(QPointF(cx + inner_r * k * 0.71 + 4, cy - inner_r * k * 0.71),
                       f'inner={inner_r:.0f}мм (J2=±{j2_max_deg:.0f}°)')
            # Линии пределов J1
            p.setPen(QPen(c['warn'], 1, Qt.DotLine))
            for j1_deg, lbl in [(j1_min_deg, f'J1 min={j1_min_deg:.0f}°'),
                                (j1_max_deg, f'J1 max={j1_max_deg:.0f}°')]:
                a = math.radians(j1_deg)
                p.drawLine(QPointF(cx + inner_r * k * math.cos(a),
                                   cy - inner_r * k * math.sin(a)),
                           QPointF(cx + outer_r * k * math.cos(a),
                                   cy - outer_r * k * math.sin(a)))
        
        if robot is None:
            p.end(); return
            
        for r in robot.rules:
            if not r['enabled']: continue
            if r['type'] == 'zone':
                try:
                    zx, zy, zr = [float(v) for v in r['value'].split()]
                    p.setPen(QPen(c['err'], 1, Qt.DashLine))
                    p.setBrush(QBrush(QColor(c['err'].red(), c['err'].green(), c['err'].blue(), 40)))
                    p.drawEllipse(QPointF(cx + zx * k, cy - zy * k), zr * k, zr * k)
                except ValueError:
                    continue
            elif r['type'] == 'safe_zone':
                try:
                    sx, sy, sr = [float(v) for v in r['value'].split()]
                    p.setPen(QPen(c['ok'], 2, Qt.DashLine))
                    p.setBrush(QBrush(QColor(c['ok'].red(), c['ok'].green(), c['ok'].blue(), 30)))
                    p.drawEllipse(QPointF(cx + sx * k, cy - sy * k), sr * k, sr * k)
                except ValueError:
                    continue
            elif r['type'] == 'safe_zone_poly':
                # Многоугольник: "x1 y1; x2 y2; x3 y3; ..."
                try:
                    pts_str = r['value'].split(';')
                    poly = QPolygonF()
                    for ps in pts_str:
                        ps = ps.strip()
                        if not ps: continue
                        parts = ps.split()
                        if len(parts) >= 2:
                            px, py = float(parts[0]), float(parts[1])
                            poly.append(QPointF(cx + px * k, cy - py * k))
                    if poly.size() >= 3:
                        p.setPen(QPen(c['ok'], 2, Qt.SolidLine))
                        p.setBrush(QBrush(QColor(c['ok'].red(), c['ok'].green(), c['ok'].blue(), 40)))
                        p.drawPolygon(poly)
                        # Рисуем вершины многоугольника
                        for i in range(poly.size()):
                            pt = poly[i]
                            p.setPen(QPen(c['ok'], 1))
                            p.setBrush(QBrush(c['ok']))
                            p.drawEllipse(pt, 4, 4)
                            p.setPen(c['dim']); pf = QFont(); pf.setPointSize(7); p.setFont(pf)
                            p.drawText(QPointF(pt.x() + 6, pt.y() - 6), f'P{i+1}')
                except (ValueError, IndexError):
                    continue
                    
        # === ОТОБРАЖЕНИЕ ТРАЕКТОРИИ (#13: зависит от типа — точки или код) ===
        wps = robot.waypoints
        if self._is_traj_code_mode():
            # Режим "Код PDL2" — траектория определяется программой
            # Показываем сообщение и попытаемся парсить MOVE TO из кода
            p.setPen(c['accent2']); f_code = QFont(); f_code.setPointSize(9); f_code.setBold(True); p.setFont(f_code)
            p.drawText(QRectF(cx - 150, cy - 10, 300, 20), Qt.AlignCenter,
                       '📝 Траектория определяется программой PDL2')
            p.setPen(c['dim']); f_sm = QFont(); f_sm.setPointSize(7); p.setFont(f_sm)
            p.drawText(QRectF(cx - 200, cy + 8, 400, 14), Qt.AlignCenter,
                       '(переключите на вкладку «По точкам» для отображения waypoints)')
            # Попытка парсинга MOVE TO из PDL2 кода
            code_pts = self._parse_pdl2_trajectory(robot)
            if code_pts:
                p.setPen(QPen(c['accent'], 2))
                for i in range(len(code_pts) - 1):
                    p.drawLine(code_pts[i], code_pts[i + 1])
                for i, pt in enumerate(code_pts):
                    p.setPen(QPen(c['border'], 1))
                    p.setBrush(QBrush(c['accent2']))
                    p.drawEllipse(pt, 4, 4)
        elif wps:
            # Режим "По точкам" — показываем waypoints
            pts = [QPointF(cx + wp['x'] * k, cy - wp['y'] * k) for wp in wps]
            if len(pts) >= 2:
                p.setPen(QPen(c['accent'], 2))
                for i in range(len(pts) - 1):
                    p.drawLine(pts[i], pts[i + 1])
            f = QFont(); f.setPointSize(8); p.setFont(f)
            for i, pt in enumerate(pts):
                wp = wps[i]
                # Проверить сингулярность (#11)
                is_sing = self._check_wp_singularity(wp['x'], wp['y'])
                if is_sing:
                    p.setPen(QPen(c['err'], 2))
                    p.setBrush(QBrush(QColor(c['err'].red(), c['err'].green(), c['err'].blue(), 100)))
                    p.drawEllipse(pt, 9, 9)
                    col = c['err']
                else:
                    col = c['ok'] if i == 0 else (c['accent2'] if i == len(pts) - 1 else c['card2'])
                p.setPen(QPen(c['border'], 1))
                p.setBrush(QBrush(col))
                p.drawEllipse(pt, 6, 6)
                p.setPen(c['text'] if not is_sing else c['err'])
                lbl_txt = f'W{i+1}' + (' ⚠SING' if is_sing else '')
                p.drawText(QRectF(pt.x() + 8, pt.y() - 18, 80, 14), Qt.AlignLeft, lbl_txt)
                
        p.setPen(c['dim']); f = QFont(); f.setPointSize(8); p.setFont(f)
        p.drawText(QRectF(14, 10, w - 28, 16), Qt.AlignLeft, f'Траектория {robot.name}: {len(wps)} точек')
        p.end()

    def _scale(self):
        """Вернуть (cx, cy, k) — центр и масштаб холста (мм → пиксели)."""
        w, h = float(self.width()), float(self.height())
        cx, cy = w / 2, h / 2
        max_reach = L1 + L2
        R = min(w, h) * 0.42
        k = R / (max_reach * 1.05)
        return cx, cy, k

    @staticmethod
    def _check_wp_singularity(x, y, L1=L1, L2=L2, threshold_deg=5.0):
        """Проверить, попадает ли точка (x,y) в сингулярную конфигурацию SCARA (#11)."""
        r2 = x*x + y*y
        cos_j2 = (r2 - L1*L1 - L2*L2) / (2.0 * L1 * L2)
        if cos_j2 > 1.0 or cos_j2 < -1.0:
            return False
        j2_deg = abs(math.degrees(math.acos(cos_j2)))
        if j2_deg < threshold_deg:
            return True
        if abs(180.0 - j2_deg) < threshold_deg:
            return True
        return False

    def _is_traj_code_mode(self):
        """Проверить, активна ли вкладка 'Код PDL2' на странице Траектория (#13)."""
        if hasattr(self.app_ref, 'traj_tabs'):
            return self.app_ref.traj_tabs.currentIndex() == 1  # вкладка "Код PDL2"
        return False

    def _parse_pdl2_trajectory(self, robot):
        cx,cy,k = self._scale()
        try:
            plan = self.app_ref._compile(self.app_ref.pdl2_editor.toPlainText())
            return [QPointF(cx+x*k,cy-y*k) for x,y,z in
                    (self.app_ref._xyz(q) for q,v,lin in plan if q)]
        except (ValueError,SyntaxError):
            return []

    def _wp_points(self):
        """Вернуть список QPointF для всех waypoint-ов."""
        robot = self.app_ref.get_current_robot()
        if robot is None or not robot.waypoints:
            return []
        cx, cy, k = self._scale()
        return [QPointF(cx + wp['x'] * k, cy - wp['y'] * k) for wp in robot.waypoints]

    def _find_nearest_wp(self, pos, threshold=14):
        """Найти индекс ближайшей точки в пределах threshold px, иначе -1."""
        pts = self._wp_points()
        best, best_d = -1, threshold
        for i, pt in enumerate(pts):
            d = math.hypot(pt.x() - pos.x(), pt.y() - pos.y())
            if d < best_d:
                best, best_d = i, d
        return best

    def _screen_to_world(self, pos):
        """Преобразовать координаты экрана → X,Y в мм."""
        cx, cy, k = self._scale()
        return (pos.x() - cx) / k, -(pos.y() - cy) / k

    def _clamp_to_reach(self, x, y):
        """Ограничить точку (x, y) до annular sector досягаемости SCARA.
        
        Возвращает (x, y) спроецированную в ближайшую достижимую точку.
        Критерии:
        - inner_r ≤ dist ≤ outer_r
        - J1_min ≤ atan2(y, x) ≤ J1_max
        """
        robot = self.app_ref.get_current_robot()
        outer_r = L1 + L2  # 807 мм
        if robot is not None and len(robot.joints) >= 2:
            j1_min_deg = robot.joints[0]['min']
            j1_max_deg = robot.joints[0]['max']
            j2_max_deg = max(abs(robot.joints[1]['min']), abs(robot.joints[1]['max']))
        else:
            j1_min_deg, j1_max_deg = -170.0, 170.0
            j2_max_deg = 140.0
        inner_r = math.sqrt(L1*L1 + L2*L2 + 2*L1*L2*math.cos(math.radians(j2_max_deg)))
        
        dist = math.hypot(x, y)
        angle = math.degrees(math.atan2(y, x))
        
        # 1. Ограничение угла J1
        if angle < j1_min_deg or angle > j1_max_deg:
            # Проекция на ближайшую границу угла
            if angle < j1_min_deg:
                target_angle = j1_min_deg
            else:
                target_angle = j1_max_deg
            a = math.radians(target_angle)
            x = dist * math.cos(a)
            y = dist * math.sin(a)
        
        # 2. Ограничение радиуса (inner_r ≤ dist ≤ outer_r)
        dist = math.hypot(x, y)
        if dist < inner_r:
            if dist < 0.001:
                # точка в центре — направить на угол 0
                x = inner_r
                y = 0
            else:
                x = x * inner_r / dist
                y = y * inner_r / dist
        elif dist > outer_r:
            x = x * outer_r / dist
            y = y * outer_r / dist
        
        return x, y

    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton:
            # Если включён режим добавления точек зоны — клик добавляет точку
            if getattr(self, '_add_zone_point_mode', False):
                self._add_zone_point(event.pos())
                event.accept()
                return
            idx = self._find_nearest_wp(event.pos())
            if idx >= 0:
                self._drag_idx = idx
                self.setCursor(Qt.ClosedHandCursor)
            event.accept()

    def _add_zone_point(self, pos):
        """Добавить точку в многоугольную безопасную зону (selected rule)."""
        robot = self.app_ref.get_current_robot()
        if robot is None:
            return
        # Найти выбранное правило safe_zone_poly в rules_list
        if not hasattr(self.app_ref, 'rules_list'):
            return
        row = self.app_ref.rules_list.currentRow()
        if row < 0 or row >= len(robot.rules):
            return
        rule = robot.rules[row]
        if rule['type'] != 'safe_zone_poly':
            return
        x, y = self._screen_to_world(pos)
        # Добавить точку в value
        val = rule['value'].strip()
        new_pt = f'{x:.1f} {y:.1f}'
        if val:
            rule['value'] = val + '; ' + new_pt
        else:
            rule['value'] = new_pt
        rule['label'] = f'Безоп. зона ({rule["value"].count(";")+1} точек)'
        # Обновить список правил
        if hasattr(self.app_ref, '_render_rules'):
            self.app_ref._render_rules()
        self.update()

    def toggle_zone_point_mode(self):
        """Включить/выключить режим добавления точек зоны."""
        self._add_zone_point_mode = not getattr(self, '_add_zone_point_mode', False)
        if self._add_zone_point_mode:
            self.setCursor(Qt.CrossCursor)
        else:
            self.setCursor(Qt.ArrowCursor)
        self.update()

    def mouseMoveEvent(self, event):
        if self._drag_idx >= 0:
            robot = self.app_ref.get_current_robot()
            if robot and 0 <= self._drag_idx < len(robot.waypoints):
                x, y = self._screen_to_world(event.pos())
                # Ограничение точки до annular sector досягаемости:
                # inner_r ≤ dist ≤ outer_r, J1_min ≤ angle ≤ J1_max
                x, y = self._clamp_to_reach(x, y)
                wp = robot.waypoints[self._drag_idx]
                wp['x'] = x
                wp['y'] = y
                self.update()
                # Синхронизировать таблицу (без перерисовки всей)
                if hasattr(self.app_ref, 'traj_table') and not self.app_ref._loading_table:
                    self.app_ref._loading_table = True
                    it = self.app_ref.traj_table.item(self._drag_idx, 2)
                    if it: it.setText(f"{wp['x']:.1f}")
                    it = self.app_ref.traj_table.item(self._drag_idx, 3)
                    if it: it.setText(f"{wp['y']:.1f}")
                    self.app_ref._loading_table = False
        else:
            new_hover = self._find_nearest_wp(event.pos())
            if new_hover != self._hover_idx:
                self._hover_idx = new_hover
                self.setCursor(Qt.OpenHandCursor if new_hover >= 0 else Qt.ArrowCursor)
                self.update()
        event.accept()

    def mouseReleaseEvent(self, event):
        if event.button() == Qt.LeftButton and self._drag_idx >= 0:
            self._drag_idx = -1
            self.setCursor(Qt.ArrowCursor)
            self.update()
            # После перемещения точки проверяем уже новое положение всех
            # сегментов, чтобы старое сообщение об ошибке не сохранялось.
            if hasattr(self.app_ref, '_validate_trajectory_segments'):
                self.app_ref._validate_trajectory_segments()
            event.accept()

# =====================================================================

# =====================================================================
# SCADA МНЕМОСХЕМА (графическая, пропорциональная — не «съезжает»)
# =====================================================================
# Layout (в долях w/h):
#   ┌──────────────────────────────────────────────────────────────┐
#   │ title bar                                                     │
#   │ ┌────────────┐  ┌──── 230V AC ────┐  ┌──── AIR-1 6 бар ────┐  │
#   │ │            │  │                  │  │ фильтр→ 4мм / 2×6мм │  │
#   │ │   R1C-4    │  └────────┬─────────┘  └─────────┬───────────┘  │
#   │ │   19"      │           │ DC Bus 48V          │ пневмо         │
#   │ │  Контроллер│           ↓                     ↓                │
#   │ │            │  ┌────────────────────────────────────────────┐ │
#   │ │  $SLI[9]   │  │  M1 · J1 Плечо          I=.. T=.. v=.. °/с │ │
#   │ │  Eth 12ms  │  │  M2 · J2 Предплечье     I=.. T=.. v=.. °/с │ │
#   │ │  Bat 87%   │  │  M3 · J3 Z-ход 200 мм   I=.. T=.. F=160 Н  │ │
#   │ │  T=38°C    │  │  M4 · J4 Вращение инстр I=.. T=.. v=.. °/с │ │
#   │ │            │  └────────────────────────────────────────────┘ │
#   │ │  X50 X70   │  ┌──E1──┐ ┌──E2──┐ ┌──E3──┐ ┌──E4──┐           │
#   │ │            │  │17-bit│ │17-bit│ │17-bit│ │17-bit│           │
#   │ │            │  └──┬───┘ └──┬───┘ └──┬───┘ └──┬───┘           │
#   │ │            │  ┌──Y1──┐ ┌──Y2──┐ ┌──Y3──┐ ┌──Y4──┐           │
#   │ │            │  │Brake │ │Brake │ │Brake │ │Brake │           │
#   │ │            │  │24VDC │ │24VDC │ │24VDC │ │24VDC │           │
#   │ └────────────┘  └──────┴──┴──────┴──┴──────┴──┘                │
#   │  Safety: STO ✓  Light Curtain ✓   Tool Flange: 25-pin ✓        │
#   └──────────────────────────────────────────────────────────────┘
class ScadaSchemaCanvas(QWidget):
    """Графическая мнемосхема оборудования робота REBEL S6-0.75 + R1C-4.

    Все координаты — пропорционально widget width/height, поэтому
    при resize окна блоки остаются на своих местах.
    Значения цифровой модели отображаются только как SIMULATED/ESTIMATED.
    Подтверждённый канал live-телеметрии R1C-4 в приложении отсутствует.
    """

    def __init__(self, app, parent=None):
        super().__init__(parent)
        self.app_ref = app
        self.colors = DARK
        self.setMinimumSize(560, 460)
        # Кэш геометрии для кликов/ховеров (не используется, но пригодится)
        self._blocks = {}

    # --- helpers ----------------------------------------------------------
    def _draw_block(self, p, rect, title, color, sub='', footer='', small=False):
        c = self.colors
        # фон карточки
        p.setPen(QPen(c['border'], 1))
        p.setBrush(QBrush(c['card2']))
        p.drawRoundedRect(rect, 6, 6)
        # левая цветная полоска (status)
        p.setPen(QPen(color, 3))
        p.drawLine(rect.topLeft() + QPointF(2, 4),
                   rect.bottomLeft() + QPointF(2, -4))
        # CLIP: весь последующий текст — строго внутри rect
        p.save()
        clip = rect.adjusted(8, 2, -4, -2)
        p.setClipRect(clip)
        # заголовок (с эллипсисом если не влезает)
        p.setPen(c['text'])
        f = QFont(); f.setBold(True); f.setPointSize(8 if small else 9); p.setFont(f)
        fm = QFontMetrics(f)
        avail_w = int(rect.width() - 16)
        title_clean = title.replace('\\n', '\n')
        # для однострочного title используем elidedText
        if '\n' not in title_clean:
            title_disp = fm.elidedText(title_clean, Qt.ElideRight, avail_w)
        else:
            title_disp = title_clean
        has_footer = bool(footer)
        has_sub = bool(sub)
        # Layout: title (top), sub (ниже), footer (bottom)
        if has_sub and has_footer:
            title_rect = QRectF(rect.left() + 10, rect.top() + 3,
                                rect.width() - 16, 14)
            sub_rect = QRectF(rect.left() + 10, rect.top() + 16,
                              rect.width() - 16, rect.height() - 30)
            foot_rect = QRectF(rect.left() + 10, rect.bottom() - 14,
                               rect.width() - 16, 12)
        elif has_sub:
            title_rect = QRectF(rect.left() + 10, rect.top() + 3,
                                rect.width() - 16, 14)
            sub_rect = QRectF(rect.left() + 10, rect.top() + 18,
                              rect.width() - 16, rect.height() - 22)
            foot_rect = None
        elif has_footer:
            title_rect = QRectF(rect.left() + 10, rect.top() + 3,
                                rect.width() - 16, rect.height() - 18)
            sub_rect = None
            foot_rect = QRectF(rect.left() + 10, rect.bottom() - 14,
                               rect.width() - 16, 12)
        else:
            title_rect = QRectF(rect.left() + 10, rect.top() + 3,
                                rect.width() - 16, rect.height() - 6)
            sub_rect = None
            foot_rect = None
        p.drawText(title_rect, Qt.AlignTop | Qt.AlignLeft, title_disp)
        if sub_rect is not None:
            # #6: используем «mid»-цвет вместо «dim» для подзаголовков внутри блоков
            # (раньше серый текст сливался с фоном — VLM отметила «сливается с фоном»)
            p.setPen(c['text'] if 'mid' not in c else c['mid'])
            f2 = QFont(); f2.setPointSize(7); p.setFont(f2)
            p.drawText(sub_rect, Qt.AlignTop | Qt.AlignLeft, sub)
        if foot_rect is not None:
            p.setPen(color)
            f3 = QFont(); f3.setBold(True); f3.setPointSize(8); p.setFont(f3)
            p.drawText(foot_rect, Qt.AlignBottom | Qt.AlignLeft, footer)
        p.restore()

    def _draw_status_dot(self, p, cx, cy, color, label='', r=6):
        c = self.colors
        p.setBrush(QBrush(color))
        p.setPen(QPen(c['border'], 1))
        p.drawEllipse(QPointF(cx, cy), r, r)
        if label:
            p.setPen(c['text'])
            f = QFont(); f.setPointSize(7); p.setFont(f)
            p.drawText(QRectF(cx + r + 2, cy - 8, 110, 16),
                       Qt.AlignLeft | Qt.AlignVCenter, label)

    # --- main paint -------------------------------------------------------
    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        c = self.colors
        w, h = float(self.width()), float(self.height())

        # фон карточки
        p.setPen(QPen(c['border'], 1))
        p.setBrush(QBrush(c['card']))
        p.drawRoundedRect(QRectF(0.5, 0.5, w - 1, h - 1), 12, 12)

        robot = self.app_ref.get_current_robot()
        if robot is None:
            p.setPen(c['dim'])
            p.drawText(self.rect(), Qt.AlignCenter, 'Нет активного робота')
            p.end()
            return

        # ---- рабочая область ----
        M = 12
        top_bar = 22
        ix0, iy0 = M, M + top_bar
        iw, ih = w - 2 * M, h - M - (M + top_bar)

        # ---- заголовок мнемосхемы ----
        sync_ok = bool(robot.r1c4_estop)
        p.setPen(c['text'])
        f = QFont(); f.setBold(True); f.setPointSize(10); p.setFont(f)
        p.drawText(QRectF(M, 4, w * 0.65, 18), Qt.AlignLeft,
                   f'Мнемосхема REBEL S6-0.75 — {robot.name}')
        p.setPen(c['dim'])
        f2 = QFont(); f2.setPointSize(8); p.setFont(f2)
        p.drawText(QRectF(M + w * 0.65, 4, w - 2 * M - w * 0.65, 18), Qt.AlignRight,
                   'R1C-4 · READ-ONLY TELEMETRY: NOT CONNECTED')

        # ---- раскладка (доли от рабочей области) ----
        # 3 колонки: контроллер (26%) | моторы+питание (44%) | правая колонка (30%)
        # УВЕЛИЧЕННЫЕ ЗАЗОРЫ (#6: между блоками было шумно, не читались соединения)
        GAP_X = iw * 0.04   # горизонтальный зазор между колонками (~16-20px)
        GAP_Y = 14          # вертикальный зазор между блоками в колонке
        ctrl_w = iw * 0.26
        mid_x0 = ix0 + ctrl_w + GAP_X
        mid_w = iw * 0.42
        right_x0 = mid_x0 + mid_w + GAP_X
        right_w = ix0 + iw - right_x0

        inlet_h = ih * 0.08
        inlet_y = iy0
        bottom_h = ih * 0.13
        bottom_y = iy0 + ih - bottom_h
        motors_y0 = inlet_y + inlet_h + GAP_Y
        motors_h = bottom_y - motors_y0 - GAP_Y

        # Геометрия правой колонки — по спецификации COMAU REBEL S6:
        # 1) Энкодеры E1-E4 (4 блока)
        # 2) Тормоза ТОЛЬКО Y3 + Y4 + LAMP1 + 2 батареи = 5 блоков
        # 3) 3 пневмолинии AIR1/AIR2 (Ø6) + AIR3 (Ø4)
        # #6: сбалансированная высота секций — AIR-блокам нужно место для 3 строк текста
        enc_h = ih * 0.24
        enc_y0 = inlet_y
        bk_h = ih * 0.36
        bk_y0 = enc_y0 + enc_h + GAP_Y
        vl_h = ih * 0.20
        vl_y0 = bk_y0 + bk_h + GAP_Y

        # Геометрия блоков — с увеличенными зазорами (GAP_Y вместо 5)
        enc_block_h = (enc_h - 3 * GAP_Y) / 4
        bk_block_h = (bk_h - 4 * GAP_Y) / 5
        vl_block_h = (vl_h - 2 * GAP_Y) / 3
        motor_h_each = (motors_h - 3 * GAP_Y) / 4

        # Заготовим прямоугольники заранее — нужны для линий связей
        ctrl_rect = QRectF(ix0, inlet_y, ctrl_w, ih)
        ps_rect = QRectF(mid_x0, inlet_y, mid_w * 0.48, inlet_h)
        air_rect = QRectF(mid_x0 + mid_w * 0.52, inlet_y, mid_w * 0.48, inlet_h)
        motor_rects = []
        for i in range(4):
            y = motors_y0 + i * (motor_h_each + GAP_Y)
            motor_rects.append(QRectF(mid_x0, y, mid_w, motor_h_each))
        enc_rects = []
        for i in range(4):
            y = enc_y0 + i * (enc_block_h + GAP_Y)
            enc_rects.append(QRectF(right_x0, y, right_w, enc_block_h))
        bk_rects = []
        for i in range(5):
            y = bk_y0 + i * (bk_block_h + GAP_Y)
            bk_rects.append(QRectF(right_x0, y, right_w, bk_block_h))
        vl_rects = []
        for i in range(3):
            y = vl_y0 + i * (vl_block_h + GAP_Y)
            vl_rects.append(QRectF(right_x0, y, right_w, vl_block_h))
        tf_rect = QRectF(mid_x0, bottom_y, mid_w * 0.32, bottom_h)
        sf_rect = QRectF(mid_x0 + mid_w * 0.34, bottom_y, mid_w * 0.32, bottom_h)
        x70_rect = QRectF(mid_x0 + mid_w * 0.68, bottom_y, mid_w * 0.32, bottom_h)

        # ---- ЛИНИИ СВЯЗЕЙ (рисуем ПЕРВЫМИ, поверх фона но ПОД блоками) ----
        # #6: линии реорганизованы — прямые ортогональные маршруты по зазорам,
        # без пересечений с блоками и без «шума».
        ctrl_right_x = ctrl_rect.right()
        mid_left_x = mid_x0

        # (1) Контроллер → шина питания моторов: одна горизонталь в верхнем зазоре
        bus_y = inlet_y + inlet_h + GAP_Y * 0.5
        p.setPen(QPen(c['ok'], 2.2))
        p.drawLine(QPointF(ctrl_right_x, bus_y), QPointF(mid_left_x, bus_y))
        # Вертикаль от шины до середины блока моторов — по левому краю, в зазоре
        bus_center_y = motors_y0 + motors_h * 0.5
        tap_x = mid_left_x - GAP_X * 0.5
        p.drawLine(QPointF(tap_x, bus_y), QPointF(tap_x, bus_center_y))
        # Ответвления к каждому мотору — короткая горизонталь от tap_x до mr.left()
        for i, mr in enumerate(motor_rects):
            joint = robot.joints[i] if i < len(robot.joints) else None
            if joint and (joint['load'] >= 88 or joint['temp'] > 55):
                line_col = c['err']
            elif joint and (joint['load'] >= 70 or joint['temp'] > 45):
                line_col = c['warn']
            else:
                line_col = c['ok']
            p.setPen(QPen(line_col, 1.8))
            p.drawLine(QPointF(tap_x, mr.center().y()), QPointF(mr.left(), mr.center().y()))

        # (2) Мотор → энкодер: прямая L-связь в зазоре между mid и right колонками.
        # Зазор увеличен (GAP_X), вертикальный сегмент в середине зазора.
        for i, mr in enumerate(motor_rects):
            er = enc_rects[i] if i < len(enc_rects) else None
            if er:
                p.setPen(QPen(c['accent'], 1.2))
                gap_mid_x = (mr.right() + er.left()) * 0.5
                # прямые 3 сегмента: motor.right → gap_mid_x → er.center.y → er.left
                p.drawLine(QPointF(mr.right(), mr.center().y()), QPointF(gap_mid_x, mr.center().y()))
                p.drawLine(QPointF(gap_mid_x, mr.center().y()), QPointF(gap_mid_x, er.center().y()))
                p.drawLine(QPointF(gap_mid_x, er.center().y()), QPointF(er.left(), er.center().y()))

        # (3) AIR-1 → пневмолинии: воздух идёт ВВЕРХ от AIR-1, вправо к правой колонке,
        # затем ВНИЗ до уровня vl_y0, и короткие ответвления к каждой пневмолинии.
        p.setPen(QPen(c['accent2'], 1.8))
        air_tap_x = air_rect.center().x()
        air_top_y = air_rect.top() - GAP_Y * 0.5  # над AIR-1
        p.drawLine(QPointF(air_tap_x, air_rect.top()), QPointF(air_tap_x, air_top_y))
        air_col_x = right_x0 - GAP_X * 0.5  # слева от правой колонки, в зазоре
        p.drawLine(QPointF(air_tap_x, air_top_y), QPointF(air_col_x, air_top_y))
        p.drawLine(QPointF(air_col_x, air_top_y), QPointF(air_col_x, vl_y0 + vl_h * 0.5))
        for vr in vl_rects:
            p.setPen(QPen(c['accent2'], 1.4))
            p.drawLine(QPointF(air_col_x, vr.center().y()), QPointF(vr.left(), vr.center().y()))

        # (4) DC Bus → моторы (питание): от PS вниз до шины
        p.setPen(QPen(c['ok'], 1.8))
        ps_tap_x = ps_rect.center().x()
        ps_drop_y = ps_rect.bottom() + GAP_Y * 0.5
        p.drawLine(QPointF(ps_tap_x, ps_rect.bottom()), QPointF(ps_tap_x, ps_drop_y))
        p.drawLine(QPointF(ps_tap_x, ps_drop_y), QPointF(tap_x, ps_drop_y))

        # (5) Tool Flange → M4 (пунктирная связь)
        if len(motor_rects) >= 4:
            m4 = motor_rects[3]
            p.setPen(QPen(c['accent'], 1.4, Qt.DotLine))
            join_x = m4.left() + 30
            p.drawLine(QPointF(join_x, m4.bottom()), QPointF(join_x, tf_rect.top()))

        # (6) Контроллер → тормоза (Brake ON/OFF сигнал): короткая пунктирная связь
        # от правого края контроллера к вертикали в зазоре, и вниз до зоны тормозов.
        p.setPen(QPen(c['warn'] if not sync_ok else c['ok'], 1.4, Qt.DashLine))
        bk_signal_y_ctrl = ctrl_rect.center().y() + 60
        bk_signal_y_bk = bk_y0 + bk_h * 0.5
        # Горизонталь от контроллера в зазор (короткая)
        p.drawLine(QPointF(ctrl_right_x, bk_signal_y_ctrl), QPointF(tap_x, bk_signal_y_ctrl))
        # Вертикаль в зазоре вниз до зоны тормозов
        p.drawLine(QPointF(tap_x, bk_signal_y_ctrl), QPointF(tap_x, bk_signal_y_bk))
        # Горизонталь до правой колонки — но её перекроют блоки моторов;
        # поэтому проводим только в зазорах: пропускаем через зазор между моторами и right column
        # — упрощаем: вертикаль идёт до bk_signal_y_bk, затем горизонталь до bk_rects[0].left()
        p.drawLine(QPointF(tap_x, bk_signal_y_bk),
                   QPointF(right_x0 - GAP_X * 0.5, bk_signal_y_bk))
        p.drawLine(QPointF(right_x0 - GAP_X * 0.5, bk_signal_y_bk),
                   QPointF(bk_rects[0].left(), bk_signal_y_bk))

        # ============= РИСУЕМ БЛОКИ (поверх линий) =============
        # ---- КОНТРОЛЛЕР R1C-4 ----
        ax = robot.r1c4_axes[0] if robot.r1c4_axes else None
        t_ctrl = (ax['temp'] + 3.0) if ax else 36.0
        bat_enc = robot.battery
        # Сначала рамка контроллера (без текста — текст рисуем сами, плотно)
        p.setPen(QPen(c['border'], 1))
        p.setBrush(QBrush(c['card2']))
        p.drawRoundedRect(ctrl_rect, 6, 6)
        # Левая цветная полоска
        p.setPen(QPen(c['accent'], 3))
        p.drawLine(ctrl_rect.topLeft() + QPointF(2, 4),
                   ctrl_rect.bottomLeft() + QPointF(2, -4))

        # Заголовок контроллера — отдельная строка; ниже — строка status-дотов
        title_y = ctrl_rect.top() + 4
        title_rect = QRectF(ctrl_rect.left() + 10, title_y,
                            ctrl_rect.width() - 20, 16)
        p.setPen(c['text'])
        ft = QFont(); ft.setBold(True); ft.setPointSize(10); p.setFont(ft)
        p.drawText(title_rect, Qt.AlignLeft | Qt.AlignVCenter, 'R1C-4 Контроллер')

        # Status-доты — на отдельной строке ниже заголовка
        st_y = title_y + 20
        st_rect = QRectF(ctrl_rect.left() + 10, st_y, ctrl_rect.width() - 20, 14)
        # E-Stop dot
        estop_color = c['ok'] if sync_ok else c['err']
        p.setBrush(QBrush(estop_color))
        p.setPen(QPen(c['border'], 1))
        p.drawEllipse(QPointF(st_rect.left() + 4, st_rect.center().y()), 4, 4)
        p.setPen(c['text']); f_dot = QFont(); f_dot.setPointSize(7); p.setFont(f_dot)
        p.drawText(QRectF(st_rect.left() + 12, st_y, 50, 14),
                   Qt.AlignLeft | Qt.AlignVCenter,
                   'UNKNOWN')
        # Ethernet status is not a measured R1C-4 value in this build.
        eth_on = False
        eth_col = c['dim']
        p.setBrush(QBrush(eth_col))
        p.setPen(QPen(c['border'], 1))
        p.drawEllipse(QPointF(st_rect.left() + 70, st_rect.center().y()), 4, 4)
        p.setPen(c['text']); p.setFont(f_dot)
        p.drawText(QRectF(st_rect.left() + 78, st_y, 40, 14),
                   Qt.AlignLeft | Qt.AlignVCenter, 'ETH ?')

        # Подзаголовок-описание (построчно, компактно)
        # По структурной схеме COMAU: R1C-4 содержит OPS 1050 + ACOPOS P3 + BCM
        desc_y = st_y + 18
        desc_lines = [
            'Источник данных: SIMULATION',
            'Состояние связи: NOT CONNECTED',
            'PDL2/transport: UNKNOWN',
            'Safety I/O: UNKNOWN',
            'Температура шкафа: UNKNOWN',
            'Батарея/CMOS: UNKNOWN',
        ]
        p.setPen(c['dim'])
        fd = QFont(); fd.setPointSize(8); p.setFont(fd)
        for i, line in enumerate(desc_lines):
            p.drawText(QRectF(ctrl_rect.left() + 10, desc_y + i * 16,
                              ctrl_rect.width() - 20, 16),
                       Qt.AlignLeft | Qt.AlignVCenter, line)

        # Список аварий (живые алармы R1C-4) — сразу под описанием
        alarms_y = desc_y + len(desc_lines) * 16 + 12
        p.setPen(c['text'])
        fah = QFont(); fah.setBold(True); fah.setPointSize(8); p.setFont(fah)
        p.drawText(QRectF(ctrl_rect.left() + 10, alarms_y,
                          ctrl_rect.width() - 20, 14),
                   Qt.AlignLeft | Qt.AlignVCenter, 'Активные алармы:')
        fa = QFont(); fa.setPointSize(7); p.setFont(fa)
        shown = robot.r1c4_alarms[:5]
        alarm_row_end = alarms_y + 16
        for i, alarm in enumerate(shown):
            row_y = alarms_y + 16 + i * 14
            if row_y + 14 > ctrl_rect.bottom() - 80:  # не вылезать за X50-блок
                break
            # цвет по коду: E = error, W = warning, иначе info
            code = alarm.get('code', '')
            if code.startswith('E'):
                col = c['err']
            elif code.startswith('W'):
                col = c['warn']
            else:
                col = c['dim']
            p.setPen(col)
            p.drawText(QRectF(ctrl_rect.left() + 10, row_y, 36, 12),
                       Qt.AlignLeft | Qt.AlignVCenter, code)
            p.setPen(c['dim'])
            # обрезаем сообщение через elidedText (с многоточием)
            fm_alarm = QFontMetrics(fa)
            msg = fm_alarm.elidedText(alarm.get('msg', ''), Qt.ElideRight,
                                      int(ctrl_rect.width() - 56))
            p.drawText(QRectF(ctrl_rect.left() + 48, row_y,
                              ctrl_rect.width() - 56, 12),
                       Qt.AlignLeft | Qt.AlignVCenter, msg)
            alarm_row_end = row_y + 14
        if not shown:
            p.setPen(c['ok'])
            p.setFont(fa)
            p.drawText(QRectF(ctrl_rect.left() + 10, alarms_y + 16,
                              ctrl_rect.width() - 20, 12),
                       Qt.AlignLeft | Qt.AlignVCenter, '— нет активных —')
            alarm_row_end = alarms_y + 28

        # Системные метрики — под списком аварий
        metrics_y = alarm_row_end + 10
        p.setPen(c['text'])
        fmh = QFont(); fmh.setBold(True); fmh.setPointSize(8); p.setFont(fmh)
        p.drawText(QRectF(ctrl_rect.left() + 10, metrics_y,
                          ctrl_rect.width() - 20, 14),
                   Qt.AlignLeft | Qt.AlignVCenter, 'Системные метрики:')
        fmb = QFont(); fmb.setPointSize(7); p.setFont(fmb)
        metrics = [
            ('Uptime', f'{robot.uptime_h:.1f} ч'),
            ('Циклов', f'{robot.cycles_done}'),
            ('Ср. цикл', f'{robot.cycle_time_avg:.2f} с'),
            ('Точн. TCP', f'{robot.accuracy:.3f} мм'),
            ('Сдвиги ERR', f'{robot.errors_shift}'),
        ]
        for i, (k, v) in enumerate(metrics):
            row_y = metrics_y + 16 + i * 13
            if row_y + 13 > ctrl_rect.bottom() - 50:
                break
            p.setPen(c['dim'])
            p.drawText(QRectF(ctrl_rect.left() + 10, row_y,
                              ctrl_rect.width() * 0.65 - 20, 12),
                       Qt.AlignLeft | Qt.AlignVCenter, k)
            p.setPen(c['text'])
            p.drawText(QRectF(ctrl_rect.left() + ctrl_rect.width() * 0.65,
                              row_y, ctrl_rect.width() * 0.35 - 10, 12),
                       Qt.AlignRight | Qt.AlignVCenter, v)

        # X50 / X70 IO-индикатор — в самом низу блока контроллера
        io_y = ctrl_rect.bottom() - 36
        p.setPen(QPen(c['border'], 1))
        p.setBrush(QBrush(c['card']))
        p.drawRoundedRect(QRectF(ctrl_rect.left() + 8, io_y, ctrl_rect.width() - 16, 28), 4, 4)
        io_count = sum(1 for v in robot.r1c4_io.values() if v)
        io_total = len(robot.r1c4_io)
        p.setPen(c['text']); p.setFont(QFont('Arial', 8, QFont.Bold))
        p.drawText(QRectF(ctrl_rect.left() + 12, io_y + 2, ctrl_rect.width() - 20, 14),
                   Qt.AlignLeft | Qt.AlignVCenter, 'X50 I/O')
        p.setPen(c['dim']); p.setFont(QFont('Arial', 7))
        p.drawText(QRectF(ctrl_rect.left() + 12, io_y + 14, ctrl_rect.width() - 20, 12),
                   Qt.AlignLeft | Qt.AlignVCenter,
                   'I/O values: UNKNOWN · X70 Safe: UNKNOWN')

        # ---- ПИТАНИЕ 230V AC ----
        self._draw_block(p, ps_rect, '230V AC → DC Bus', c['dim'],
                         sub='SIMULATED topology', footer='Voltage: UNKNOWN', small=True)

        # ---- ВОЗДУХ AIR-1 (вход магистрали в шкаф) ----
        air1 = None
        self._draw_block(p, air_rect, 'AIR магистраль', c['dim'],
                         sub='Комплектация/датчики: UNKNOWN',
                         footer='Pressure: UNKNOWN', small=True)

        # ---- МОТОРЫ M1-M4 ----
        # По структурной схеме COMAU (ACOPOS-профили):
        #   M1 (Axis 1): ST17.1-TMG, 400W, 1.27 Н·м, CR82397915
        #   M2 (Axis 2): ST18.3-TMG, 200W, 0.64 Н·м, CR82397911
        #   M3 (Axis 3): ST18.2-TMG, 100W, 0.32 Н·м, CR82397901
        #   M4 (Axis 4): ST18.1-TMG, 100W, 0.32 Н·м, CR82397901
        joint_descs = {
            'J1': 'Плечо',
            'J2': 'Предплечье',
            'J3': 'Z-ход 0-200 мм',
            'J4': 'Вращ. инструм.',
        }
        motor_specs = {}
        for i in range(4):
            mr = motor_rects[i]
            joint = robot.joints[i] if i < len(robot.joints) else None
            axis = robot.r1c4_axes[i] if i < len(robot.r1c4_axes) else None
            if joint and axis:
                name = joint['name']
                title = f'M{i+1} · {name} · {joint_descs.get(name, "—")}'
                color = c['accent']
                sub = ('SIMULATED model state\n'
                       'Current/torque/temperature: NOT MEASURED\n'
                       'Following error: NOT MEASURED')
            else:
                title = f'M{i+1}'
                sub = 'UNKNOWN · NOT CONNECTED'
                color = c['dim']
            self._draw_block(p, mr, title, color, sub=sub, footer='', small=False)

        # ---- Энкодеры E1-E4 (EnDat 2.2) ----
        # По схеме: E1, E2 — в базе (с M1, M2); E3, E4 — в wrist (с M3, M4)
        # Тип: EnDat 2.2 (BiSS-подобный, абсолютный multi-turn)
        for i in range(4):
            er = enc_rects[i]
            joint = robot.joints[i] if i < len(robot.joints) else None
            name = joint['name'] if joint else f'J{i+1}'
            loc = 'база' if i < 2 else 'wrist'
            self._draw_block(p, er, f'E{i+1} · {name}', c['dim'],
                             sub=f'{loc} · type UNKNOWN', footer='UNKNOWN', small=True)

        # ---- Тормоза ТОЛЬКО Y3 + Y4 + LAMP1 + BAT1 + BAT2 (5 блоков) ----
        # По спецификации COMAU REBEL S6: только оси 3 и 4 имеют встроенные тормоза.
        # BAT1 — резервная батарея энкодеров осей 3-4
        # BAT2 — резервная батарея энкодеров осей 1-2
        bk_color = c['dim']
        state_txt = 'UNKNOWN · NOT CONNECTED'
        # Y3 Brake (axis 3)
        self._draw_block(p, bk_rects[0], 'Y3 Brake J3', bk_color,
                         sub='wrist · 24VDC', footer=state_txt, small=True)
        # Y4 Brake (axis 4)
        self._draw_block(p, bk_rects[1], 'Y4 Brake J4', bk_color,
                         sub='wrist · 24VDC', footer=state_txt, small=True)
        # LAMP1 — индикатор Drive On (на wrist plate)
        self._draw_block(p, bk_rects[2], 'LAMP1 Drive On', c['dim'],
                         sub='wrist plate', footer='UNKNOWN', small=True)
        # BAT1 — батарея энкодеров осей 3-4 (в wrist)
        bat_pct = None
        bat_col = c['dim']
        self._draw_block(p, bk_rects[3], 'BAT1 (оси 3-4)', bat_col,
                         sub='battery type UNKNOWN', footer='UNKNOWN', small=True)
        # BAT2 — батарея энкодеров осей 1-2 (в wrist)
        self._draw_block(p, bk_rects[4], 'BAT2 (оси 1-2)', bat_col,
                         sub='battery type UNKNOWN', footer='UNKNOWN', small=True)

        # ---- 3 пневмолинии AIR1/AIR2 (Ø6) + AIR3 (Ø4) ----
        # По manual: 3 quick-coupling fittings на base и 3 на wrist.
        # AIR1, AIR2 — труба Ø6 мм; AIR3 — труба Ø4 мм. Max pressure 1 MPa (10 бар).
        # Это PASSAGE линии (base → wrist без разрыва), а не клапаны.
        air_lines = [
            ('AIR1', 'line type UNKNOWN', None),
            ('AIR2', 'line type UNKNOWN', None),
            ('AIR3', 'line type UNKNOWN', None),
        ]
        for i, (ln, pipe, press) in enumerate(air_lines):
            vr = vl_rects[i]
            self._draw_block(p, vr, ln, c['accent2'],
                             sub=pipe, footer='Pressure: UNKNOWN', small=True)

        # ---- НИЖНЯЯ ПОЛОСА ----
        # Tool Flange — фланец инструмента ISO 9409-1-A40 (25-pin разъём X70)
        self._draw_block(p, tf_rect, 'Tool Flange', c['accent'],
                         sub='ISO 9409-1-A40\nX70 15-pin · wrist\n25-pin разъём инструмента',
                         footer='', small=True)
        self._draw_block(p, sf_rect, 'Safety цепь', c['dim'],
                         sub='STO: UNKNOWN\nLight Curtain: UNKNOWN\nDoor: UNKNOWN',
                         footer='', small=True)
        self._draw_block(p, x70_rect, 'X70 Service', c['accent2'],
                         sub='I/O protocol: UNKNOWN\nsource: NOT CONNECTED',
                         footer='', small=True)

        # ---- ЛЕГЕНДА СОЕДИНЕНИЙ (#6: VLM предложил добавить) ----
        # Небольшая плашка — помещается в свободной зоне под правой колонкой
        # (между AIR-линиями и нижней полосой Tool Flange/Safety).
        leg_w, leg_h = 210, 78
        # Поместить в правой части под vl_rects (там пусто)
        leg_x = right_x0
        leg_y = max(vl_y0 + vl_h + 8, bottom_y - leg_h - 4)
        # Если не помещается — сдвигаем к нижней грани
        if leg_y + leg_h > iy0 + ih:
            leg_y = iy0 + ih - leg_h
        leg_rect = QRectF(leg_x, leg_y, min(leg_w, right_w), leg_h)
        p.setPen(QPen(c['border'], 1))
        p.setBrush(QBrush(c['card']))
        p.drawRoundedRect(leg_rect, 6, 6)
        # Заголовок
        p.setPen(c['text'])
        f_lh = QFont(); f_lh.setBold(True); f_lh.setPointSize(8); p.setFont(f_lh)
        p.drawText(QRectF(leg_x + 8, leg_y + 3, leg_w - 16, 12),
                   Qt.AlignLeft | Qt.AlignVCenter, 'Легенда связей')
        # Цветные линии с подписями
        legend_items = [
            (c['ok'],      'Питание'),
            (c['accent'],  'Энкодеры'),
            (c['accent2'], 'Пневматика'),
            (c['warn'],    'Тормоза'),
        ]
        for i, (col, lbl) in enumerate(legend_items):
            ly = leg_y + 18 + i * 13
            p.setPen(QPen(col, 2.0))
            p.drawLine(QPointF(leg_x + 8, ly + 5), QPointF(leg_x + 26, ly + 5))
            p.setPen(c['mid'] if 'mid' in c else c['dim'])
            f_lbl = QFont(); f_lbl.setPointSize(7); p.setFont(f_lbl)
            p.drawText(QRectF(leg_x + 32, ly, leg_w - 40, 12),
                       Qt.AlignLeft | Qt.AlignVCenter, lbl)

        p.end()


# =====================================================================
# ОТДЕПЛЯЕМОЕ ОКНО (#6: detachable windows)
# =====================================================================
class DetachedWindow(QMainWindow):
    def __init__(self, label, page_widget, parent_app, return_callback):
        super().__init__(parent_app)
        self.label = label
        self.page_widget = page_widget
        self.return_callback = return_callback
        self._returned = False

        self.setWindowTitle(f'COMAU Rebel-S6 Digital Twin — {label}')
        self.setMinimumSize(800, 550)

        # Шапка с фиксированной высотой
        header = QFrame()
        header.setFixedHeight(44)
        header.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        hlay = QHBoxLayout(header)
        hlay.setContentsMargins(12, 4, 12, 4)

        title_lbl = QLabel(label)
        f = title_lbl.font()
        f.setPointSize(11)
        f.setBold(True)
        title_lbl.setFont(f)
        hlay.addWidget(title_lbl)
        hlay.addStretch()

        btn_return = QPushButton('🔄 Вернуть во вкладки')
        btn_return.setStyleSheet(
            'padding: 5px 14px; background-color: #2D5BA8; '
            'color: white; border: none; border-radius: 4px;'
        )
        btn_return.clicked.connect(self.close_window)
        hlay.addWidget(btn_return)

        # Центральный контейнер
        central = QWidget()
        cl = QVBoxLayout(central)
        cl.setContentsMargins(4, 4, 4, 4)
        cl.setSpacing(4)
        cl.addWidget(header, 0)         # stretch = 0 (не растягивать!)
        cl.addWidget(page_widget, 1)    # stretch = 1 (занимает всё оставшееся место)
        page_widget.show()              # обязательно после извлечения из QTabWidget
        self.setCentralWidget(central)

    def close_window(self):
        if self._returned:
            return
        self._returned = True
        central = self.centralWidget()
        if central and central.layout():
            central.layout().removeWidget(self.page_widget)
        if self.return_callback:
            self.return_callback(self.page_widget, self.label)
        self.close()

    def closeEvent(self, event):
        if not self._returned:
            self.close_window()
        super().closeEvent(event)



# ГЛАВНОЕ ОКНО
# =====================================================================
class RobotTwinApp(ScadaSystemMixin, QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle('Robot Digital Twin Manager v3.5-v2 MuJoCo (R1C-4)')
        screen = self.screen().availableGeometry()
        self.resize(min(1600,screen.width()-48),min(1000,screen.height()-80))
        self.dark_mode = True
        self.colors = DARK
        self.app_style = self.style()
        self.robots = []
        self.current_robot_index = 0
        self.sim_t = 0.0
        self._loading_table = False
        self._log_tick = 0
        # Режим воспроизведения траектории: робот движется по waypoint-ам
        self._traj_mode = False
        self._manual_mode = True   # По умолчанию MANUAL (mode_combo index=0)
        self._traj_wp_idx = 0       # текущий waypoint (откуда едем)
        self._traj_progress = 0.0   # 0.0 → 1.0 между wp[idx] и wp[idx+1]
        self._traj_approach_active = False  # переход из текущей позиции к W1
        self._traj_approach_progress = 0.0
        self._traj_approach_time = 0.0
        self._runtime_mode = OperatingMode.SIMULATION
        self._hold_active = False
        self._live_sync_transport = None
        # Физический движок MuJoCo v2 (трение, инерция, демпфирование, перебег)
        self.physics = PhysicsEngine()
        if not self.physics.connected:
            raise RuntimeError('Для запуска необходимы MuJoCo и STL в public/models/rebel_s6/meshes')
        self._physics_enabled = True
        self._plan = []
        # SCADA mixin is kept in a separate module; pass the host-owned canvas
        # class explicitly to avoid a circular import back into this file.
        self.ScadaSchemaCanvas = ScadaSchemaCanvas
        # Единый арбитр: симуляция и ROS не могут одновременно быть источником
        # команд. REAL_READ_ONLY только отображает /joint_states и не управляет
        # приводами; физический R1C-4 transport намеренно не реализован.
        self.control_arbiter = CommandArbiter(['J1', 'J2', 'J3', 'J4'])
        self.ros_state_worker = Ros2ReadOnlyWorker(on_state=self._on_ros_joint_state)
        # Энергетический монитор: интегрируем расчётную электрическую мощность.
        self.energy_total_wh = 0.0
        self.energy_axis_wh = [0.0, 0.0, 0.0, 0.0]
        self.energy_peak_w = 0.0
        self.energy_history = []
        
        self._build_ui()
        self.apply_theme()
        # Только один робот — COMAU Rebel-S6 (выбор избыточен)
        self.add_robot('COMAU Rebel-S6', 'SCARA')
        self._on_mode_changed(0)
        self._pdl2_emulate_run()
        self._util_search()
        self.sim_timer = QTimer(self)
        self.sim_timer.timeout.connect(self.sim_tick)
        # 20 мс таймер → 50 FPS (раньше 30 мс = 33 FPS).
        # sim_t инкремент масштабирован: 0.06 * speed * 4 * (20/80) = 0.06 * speed
        # Скорость анимации та же (~3.0 ед/сек), но рендер в 1.5× плавнее.
        self.sim_timer.start(20)
        
        self.clock_timer = QTimer(self)
        self.clock_timer.timeout.connect(self._update_clock)
        self.clock_timer.start(1000)
        
        self.statusBar().showMessage('Готов к работе. Подключение к R1C-4: эмуляция')

    def _build_ui(self):
        self._create_menu()
        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(8, 6, 8, 6)
        root.setSpacing(6)
        root.addWidget(self._make_header())
        
        # === НАВИГАЦИЯ — ВЕРХНЯЯ СТРОКА (как меню-бар) ===
        self.nav_bar = QTabWidget()
        self.nav_bar.setDocumentMode(True)

        self.page_pendant = self._page_pendant()
        self.page_overview = self._page_overview()
        self.page_energy = self._page_energy()
        self.page_traj = self._page_traj()
        self.page_rules = self._page_rules()
        self.page_scada_mnemo = self._page_scada_mnemo()
        self.page_scada_drives = self._page_scada_drives()
        self.page_logs = self._page_logs()

        # Фиксированный список для сохранения исходного порядка при возврате
        self._all_pages = [
            ('🎮 Пульт R1C-4', self.page_pendant),
            ('🧊 Обзор 3D', self.page_overview),
            ('⚡ Энергопотребление', self.page_energy),
            ('📐 Траектория', self.page_traj),
            ('📏 Правила и зоны', self.page_rules),
            ('🖥 SCADA Мнемо', self.page_scada_mnemo),
            ('🔧 Диагностика и ТО', self.page_scada_drives),
            ('📋 Журнал событий', self.page_logs),
        ]

        for i,(label,page) in enumerate(self._all_pages):
            if page is not self.page_overview:
                wrap = QScrollArea()
                wrap.setWidgetResizable(True)
                wrap.setFrameShape(QScrollArea.NoFrame)
                wrap.setWidget(page)
                page = wrap
                self._all_pages[i] = label,page
            self.nav_bar.addTab(page,label)
        self.page_scada_mnemo = self._all_pages[5][1]

        detach_btn = QPushButton('🔓 Открепить')
        detach_btn.setToolTip('Открыть текущую вкладку в отдельном окне')
        detach_btn.setStyleSheet('padding: 4px 10px;')
        detach_btn.clicked.connect(self._detach_current_tab)
        self.nav_bar.setCornerWidget(detach_btn, Qt.TopRightCorner)
        self._detached_windows = []

        root.addWidget(self.nav_bar, 1)  
        self._make_bottom_bar()
        self.nav_bar.setCurrentIndex(0)


    def _make_header(self):
        self.header = QFrame()
        self.header.setFixedHeight(58)
        lay = QHBoxLayout(self.header)
        lay.setContentsMargins(14, 6, 14, 6)
        logo = QLabel('🤖')
        logo.setStyleSheet('font-size: 26px; background: transparent;')
        lay.addWidget(logo)
        titles = QVBoxLayout()
        t1 = QLabel('COMAU Rebel-S6 Digital Twin')
        f = t1.font(); f.setPointSize(13); f.setBold(True); t1.setFont(f)
        self.header_sub = QLabel('Контроллер R1C-4 · PDL2 boundary · transport not connected')
        self.header_sub.setStyleSheet('color: %s; font-size: 10px;' % self.colors['dim'].name())
        titles.addWidget(t1); titles.addWidget(self.header_sub)
        lay.addLayout(titles)
        lay.addStretch()
        # Плашка режима управления (Manual / Auto / Trajectory)
        self.mode_badge = QLabel('🔧 MANUAL')
        self.mode_badge.setStyleSheet(
            'background-color: %s; color: #14181F; border-radius: 10px; '
            'padding: 4px 14px; font-weight: bold; font-size: 11px;'
            % self.colors['accent'].name())
        lay.addWidget(self.mode_badge)
        # Кнопки (без селектора робота и кнопки "➕ Робот")
        for text, slot in (('📂 Открыть', self.open_project), ('💾 Сохранить', self.save_project)):
            b = QPushButton(text)
            b.setStyleSheet('background: transparent; border: 1px solid %s;' % self.colors['border'].name())
            b.clicked.connect(slot)
            lay.addWidget(b)
        self.theme_btn = QPushButton('☀️ Светлая тема')
        self.theme_btn.setStyleSheet('background-color: %s; color: #14181F; border: none;' % self.colors['accent'].name())
        self.theme_btn.clicked.connect(self.toggle_theme)
        lay.addWidget(self.theme_btn)
        return self.header

    def _make_nav(self):
        nav = QFrame()
        nav.setFixedWidth(230)
        lay = QVBoxLayout(nav)
        lay.setContentsMargins(10, 12, 10, 10)
        lay.setSpacing(8)
        cap = QLabel('МОДУЛИ')
        cap.setStyleSheet('color: %s; font-size: 10px; letter-spacing: 2px; font-weight: bold; background: transparent;' % self.colors['dim'].name())
        lay.addWidget(cap)
        self.nav = QListWidget()
        self.nav.setIconSize(QSize(20, 20))
        nav_items = [
            (QStyle.SP_ComputerIcon,           '🎮  Пульт R1C-4'),
            (QStyle.SP_DesktopIcon,            '🧊  Обзор 3D'),
            (QStyle.SP_ArrowForward,           '📐  Траектория'),
            (QStyle.SP_FileDialogDetailedView, '📏  Правила и зоны'),
            (QStyle.SP_FileDialogDetailedView, '📟  SCADA'),
            (QStyle.SP_MessageBoxWarning,      '📋  Журнал событий'),
        ]
        for icon, text in nav_items:
            QListWidgetItem(self.app_style.standardIcon(icon), text, self.nav)
        self.nav.setCurrentRow(0)
        self.nav.currentRowChanged.connect(self.stack.setCurrentIndex)
        lay.addWidget(self.nav, 1)
        v = QLabel('v3.3.0 R1C-4')
        v.setAlignment(Qt.AlignCenter)
        v.setStyleSheet('color: %s; font-size: 10px; background: transparent;' % self.colors['dim'].name())
        lay.addWidget(v)
        return nav

    def _page_title(self, icon, text):
        lbl = QLabel(f'{icon}  {text}')
        f = lbl.font(); f.setPointSize(13); f.setBold(True); lbl.setFont(f)
        return lbl

    # ---------------- СТРАНИЦА: ОБЗОР 3D ----------------
    def _page_scada_drives(self):
        page = super()._page_scada_drives()
        top = page.layout().itemAt(0).layout()
        top.itemAt(0).widget().setText('Диагностика и ТО')
        self.diag_source = top.itemAt(2).widget()
        summary = QWidget()
        lay = QVBoxLayout(summary)
        self.diag_state = QLabel()
        self.diag_state.setWordWrap(True)
        lay.addWidget(self.diag_state)
        self.diag_table = QTableWidget(4,6)
        self.diag_table.setHorizontalHeaderLabels(['Ось','Задание','Факт','Ошибка','Ток, А','t, °C'])
        self.diag_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.diag_table.verticalHeader().hide()
        self.diag_table.verticalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.diag_table.setEditTriggers(QTableWidget.NoEditTriggers)
        lay.addWidget(self.diag_table,2)
        box = QGroupBox('План обслуживания · отметки за текущий сеанс')
        grid = QGridLayout(box)
        for i,title in enumerate(('J1 / J2 · люфт и шум редукторов','J3 · ход и смазка винта',
                                  'J4 · крепление инструмента','Шкаф · вентиляция и фильтры',
                                  'Пневматика · утечки и вакуум','Кабели · изоляция и разъёмы')):
            check = QCheckBox(title)
            check.toggled.connect(lambda done,t=title:self._record_check(t,done))
            grid.addWidget(check,i//2,i%2)
        lay.addWidget(box)
        lay.addWidget(QLabel('Остаточный ресурс не рассчитан. Нужны данные измерений и эталонный цикл.'))
        self.scada_tabs.insertTab(0,summary,'Сводка и ТО')
        self.scada_tabs.setCurrentIndex(0)
        return page

    def _record_check(self,title,done):
        r = self.get_current_robot()
        state = 'выполнено' if done else 'отметка снята'
        r.logs.append(f'[{datetime.now():%H:%M:%S}] INFO: ТО · {title} · {state}')
        self._render_logs()

    def _refresh_summary(self,r,sim):
        self.diag_source.setText('MuJoCo · расчётные значения' if sim else 'ROS 2 · только обратная связь')
        self.diag_state.setText(f'{r.status}   ·   Активных ошибок: {len(r.r1c4_alarms)}   ·   Циклов: {r.cycles_done}')
        for i,j in enumerate(r.joints):
            unit = ' мм' if i==2 else '°'
            pos = j['angle']
            cmd = j.get('target',pos)
            err = f'{cmd-pos:+.2f}'+unit if sim else '—'
            values = [j['name'],f'{cmd:.2f}'+unit if sim else '—',f'{pos:.2f}'+unit,
                      err, f"{r.r1c4_axes[i]['curr']:.2f}" if sim else '—',
                      f"{j['temp']:.1f}" if sim else '—']
            self.fe_labels[j['name']].setText(err)
            for k,val in enumerate(values):
                item = QTableWidgetItem(val)
                item.setTextAlignment(Qt.AlignCenter)
                self.diag_table.setItem(i,k,item)

    def _page_overview(self):
        page = QWidget()
        lay = QVBoxLayout(page)
        lay.setContentsMargins(16, 14, 16, 14)
        lay.setSpacing(12)
        top = QHBoxLayout()
        self.ov_title = self._page_title('🧊', 'Обзор 3D')
        top.addWidget(self.ov_title)
        self.ov_type = QLabel('SCARA Rebel-S6')
        self.ov_type.setStyleSheet('background-color: %s; color: #14181F; border-radius: 10px; padding: 3px 12px; font-weight: bold;' % self.colors['accent2'].name())
        top.addWidget(self.ov_type)
        self.ov_status = QLabel('● Автоматический цикл')
        top.addWidget(self.ov_status)
        top.addStretch()

        lay.addLayout(top)
        
        # 3D-ВИДЖЕТ РОБОТА — без слайдеров (они на пульте R1C-4)
        view3d_group = QGroupBox('3D-модель робота (ЛКМ — orbit, ПКМ — pan, колесо — zoom)')
        vgl = QVBoxLayout(view3d_group)
        vgl.setContentsMargins(8, 14, 8, 8)
        vgl.setSpacing(8)
        self.view_3d = Robot3DView()
        self.view_3d.setMinimumHeight(220)
        vgl.addWidget(self.view_3d, 5)
        self.overview_box = QBoxLayout(QBoxLayout.TopToBottom)
        lay.addLayout(self.overview_box,1)
        self.overview_box.addWidget(view3d_group,1)
        
        # Таблица суставов (внизу)
        self.joint_table = QTableWidget(0, 6)
        self.joint_table.setHorizontalHeaderLabels(['Сустав', '° / мм', 'Min', 'Max', 't, °C', 'Нагрузка, %'])
        self.joint_table.verticalHeader().setVisible(False)
        self.joint_table.setEditTriggers(QTableWidget.NoEditTriggers)
        self.joint_table.setSelectionBehavior(QTableWidget.SelectRows)
        self.joint_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.joint_table.verticalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.overview_box.addWidget(self.joint_table,1)
        page.installEventFilter(self)
        return page

    def eventFilter(self,obj,event):
        if event.type()==QEvent.Resize and obj is getattr(self,'page_overview',None):
            wide = obj.width() >= 1120 and obj.width() > self.screen().availableGeometry().width()*.57
            self.overview_box.setDirection(QBoxLayout.LeftToRight if wide else QBoxLayout.TopToBottom)
            self.joint_table.setMinimumHeight(180)
            self.joint_table.setMaximumHeight(16777215 if wide else 205)
        return super().eventFilter(obj,event)

    def _update_status_panels(self, r):
        """Обновить панели статуса без движения робота (для E-Stop режима)."""
        if not hasattr(self, 'st_status'): return
        self.st_status.setText('🔴 E-STOP')
        self.st_status.setStyleSheet(f'color: {self.colors["err"].name()}; font-weight: bold; font-size: 11px; padding: 0 10px;')
        if hasattr(self, 'r1c4_estop_lbl'):
            self.r1c4_estop_lbl.setText('E-Stop: АКТИВЕН ($SLI[9]=0)')
            self.r1c4_estop_lbl.setStyleSheet(f'font-weight: bold; font-size: 13px; color: {self.colors["err"].name()};')
        if hasattr(self, 'scada_schema'): self.scada_schema.update()
        if hasattr(self, 'view_3d'): self.view_3d.update_joints(r.joints)

    # ---------------- СТРАНИЦА: ЭНЕРГОПОТРЕБЛЕНИЕ ----------------
    def _page_energy(self):
        """Мониторинг фактической расчётной мощности и прогноз по циклу."""
        page = QWidget()
        lay = QVBoxLayout(page)
        lay.setContentsMargins(16, 14, 16, 14)
        lay.setSpacing(10)
        top = QHBoxLayout()
        top.addWidget(self._page_title('⚡', 'Энергопотребление робота'))
        top.addStretch()
        top.addWidget(QLabel('Модель: 48 В DC · η приводов 82% · Paux 36 Вт'))
        lay.addLayout(top)

        self.energy_tabs = QTabWidget()

        # Мониторинг
        monitor = QWidget()
        ml = QVBoxLayout(monitor)
        summary = QHBoxLayout()
        self.energy_monitor_labels = {}
        for key, title, suffix in (
            ('power', 'Текущая мощность', ' Вт'),
            ('total', 'Накопленная энергия', ' Вт·ч'),
            ('peak', 'Пиковая мощность', ' Вт'),
        ):
            box = QGroupBox(title)
            bl = QVBoxLayout(box)
            value = QLabel('0.0' + suffix)
            value.setAlignment(Qt.AlignCenter)
            value.setStyleSheet('font-size: 20px; font-weight: bold; color: %s;' % self.colors['accent'].name())
            bl.addWidget(value)
            self.energy_monitor_labels[key] = value
            summary.addWidget(box)
        ml.addLayout(summary)
        self.energy_axis_table = QTableWidget(4, 5)
        self.energy_axis_table.setHorizontalHeaderLabels(['Ось', 'Ток, А', 'Мощность, Вт', 'Энергия, Вт·ч', 'Доля'])
        self.energy_axis_table.verticalHeader().setVisible(False)
        self.energy_axis_table.setEditTriggers(QTableWidget.NoEditTriggers)
        try:
            from PyQt5.QtWidgets import QHeaderView
            self.energy_axis_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        except Exception:
            pass
        self.energy_axis_table.verticalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.energy_axis_table.setMinimumHeight(175)
        ml.addWidget(self.energy_axis_table,2)
        self.power_plot = QWidget()
        self.power_plot.setMinimumHeight(150)
        self.power_plot.paintEvent = self._plot_power
        ml.addWidget(self.power_plot,3)
        mon_bottom = QHBoxLayout()
        mon_bottom.addWidget(QLabel('Метод: P = U·I, E = ΣP·Δt; вспомогательное потребление контроллера включено.'))
        mon_bottom.addStretch()
        reset_btn = QPushButton('Сбросить накопленную энергию')
        reset_btn.clicked.connect(self._reset_energy_monitor)
        mon_bottom.addWidget(reset_btn)
        ml.addLayout(mon_bottom)
        self.energy_tabs.addTab(monitor, '📈 Мониторинг')

        # Прогноз
        forecast = QWidget()
        fl = QVBoxLayout(forecast)
        controls = QGridLayout()
        controls.addWidget(QLabel('Источник цикла:'), 0, 0)
        self.energy_source_combo = QComboBox()
        self.energy_source_combo.addItems(['Текущие точки траектории', 'Код PDL2 из редактора', 'Код PDL2 ниже'])
        controls.addWidget(self.energy_source_combo, 0, 1, 1, 2)
        controls.addWidget(QLabel('Скорость:'), 1, 0)
        self.energy_speed_combo = QComboBox()
        self.energy_speed_combo.addItems(['25 %', '50 %', '75 %', '100 %'])
        self.energy_speed_combo.setCurrentIndex(2)
        controls.addWidget(self.energy_speed_combo, 1, 1)
        controls.addWidget(QLabel('Полезная нагрузка, кг:'), 1, 2)
        self.energy_payload_edit = QLineEdit('0.0')
        controls.addWidget(self.energy_payload_edit, 1, 3)
        fl.addLayout(controls)
        self.energy_code_edit = QTextEdit()
        self.energy_code_edit.setMaximumHeight(150)
        self.energy_code_edit.setPlainText(self._pdl2_template())
        fl.addWidget(self.energy_code_edit)
        calc_row = QHBoxLayout()
        calc_row.addWidget(QLabel('Прогноз считается до запуска цикла по кинематической и упрощённой динамической модели.'))
        calc_row.addStretch()
        calc_btn = QPushButton('⚡ Рассчитать прогноз')
        calc_btn.setDefault(True)
        calc_btn.clicked.connect(self._calculate_energy_forecast)
        calc_row.addWidget(calc_btn)
        fl.addLayout(calc_row)
        self.energy_forecast_labels = {}
        result_row = QHBoxLayout()
        for key, title, suffix in (
            ('energy', 'Энергия цикла', ' Вт·ч'),
            ('time', 'Время цикла', ' с'),
            ('avg', 'Средняя мощность', ' Вт'),
            ('peak', 'Пиковая мощность', ' Вт'),
        ):
            box = QGroupBox(title)
            bl = QVBoxLayout(box)
            value = QLabel('—' + suffix)
            value.setAlignment(Qt.AlignCenter)
            value.setStyleSheet('font-size: 18px; font-weight: bold; color: %s;' % self.colors['ok'].name())
            bl.addWidget(value)
            self.energy_forecast_labels[key] = value
            result_row.addWidget(box)
        fl.addLayout(result_row)
        self.energy_forecast_table = QTableWidget(0, 4)
        self.energy_forecast_table.setHorizontalHeaderLabels(['Ось', 'Энергия, Вт·ч', 'Средняя мощность, Вт', 'Доля'])
        self.energy_forecast_table.verticalHeader().setVisible(False)
        self.energy_forecast_table.setEditTriggers(QTableWidget.NoEditTriggers)
        try:
            from PyQt5.QtWidgets import QHeaderView
            self.energy_forecast_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        except Exception:
            pass
        fl.addWidget(self.energy_forecast_table, 1)
        self.energy_forecast_status = QLabel('Введите точки или PDL2-код и нажмите «Рассчитать прогноз».')
        self.energy_forecast_status.setStyleSheet('color: %s;' % self.colors['dim'].name())
        fl.addWidget(self.energy_forecast_status)
        self.energy_tabs.addTab(forecast, '🔮 Прогноз')
        lay.addWidget(self.energy_tabs, 1)
        return page

    def _reset_energy_monitor(self):
        self.energy_total_wh = 0.0
        self.energy_axis_wh = [0.0, 0.0, 0.0, 0.0]
        self.energy_peak_w = 0.0
        self.energy_history = []
        self._update_energy_monitor(self.get_current_robot(), 0.0)

    def _update_energy_monitor(self, r, dt=0.02):
        """Интегрировать расчётную электрическую мощность по данным осей."""
        if r is None or not hasattr(self, 'energy_monitor_labels'):
            return
        voltage = 47.8
        axis_power = []
        for i in range(4):
            current = r.r1c4_axes[i]['curr'] if i < len(r.r1c4_axes) else 0.0
            power = max(0.0, voltage * max(0.0, current))
            axis_power.append(power)
            if dt > 0:
                self.energy_axis_wh[i] += power * dt / 3600.0
        aux_power = 36.0
        total_power = sum(axis_power) + aux_power
        if dt > 0:
            self.energy_total_wh += total_power * dt / 3600.0
        self.energy_peak_w = max(self.energy_peak_w, total_power)
        self.energy_history.append((self.sim_t, total_power))
        self.energy_history = self.energy_history[-1500:]
        self.energy_monitor_labels['power'].setText(f'{total_power:.1f} Вт')
        self.energy_monitor_labels['total'].setText(f'{self.energy_total_wh:.3f} Вт·ч')
        self.energy_monitor_labels['peak'].setText(f'{self.energy_peak_w:.1f} Вт')
        total_axis_energy = sum(self.energy_axis_wh)
        self.energy_axis_table.setRowCount(4)
        for i in range(4):
            name = f'J{i + 1}'
            current = r.r1c4_axes[i]['curr'] if i < len(r.r1c4_axes) else 0.0
            share = (self.energy_axis_wh[i] / total_axis_energy * 100.0) if total_axis_energy else 0.0
            values = [name, f'{current:.2f}', f'{axis_power[i]:.1f}',
                      f'{self.energy_axis_wh[i]:.4f}', f'{share:.1f} %']
            for col, value in enumerate(values):
                item = QTableWidgetItem(value)
                item.setTextAlignment(Qt.AlignCenter)
                self.energy_axis_table.setItem(i, col, item)

        self.power_plot.update()

    def _plot_power(self,event):
        p = QPainter(self.power_plot)
        p.setRenderHint(QPainter.Antialiasing)
        data = [v for _,v in self.energy_history]
        peak = max([1]+data)
        h,w = self.power_plot.height()-45,self.power_plot.width()-24
        p.setPen(self.colors['text'])
        p.drawText(12,18,f'Мощность за последние 30 с   ·   максимум {peak:.1f} Вт')
        p.setPen(self.colors['border'])
        for i in range(5):
            p.drawLine(12,30+h*i//4,w+12,30+h*i//4)
        p.setPen(QPen(self.colors['accent'],2))
        p.drawPolyline(QPolygonF([QPointF(12+w*(1500-len(data)+i)/1499,30+h*(1-v/peak))
                                   for i,v in enumerate(data)]))
        p.end()

    def _energy_build_cycle(self):
        r = self.get_current_robot()
        source = self.energy_source_combo.currentIndex()
        try:
            plan = self._points(r) if not source else self._compile(
                (self.pdl2_editor if source==1 else self.energy_code_edit).toPlainText())
            return [(*q,v) for q,v,lin in plan if q], 'Движения без задержек DELAY'
        except (SyntaxError,ValueError) as exc:
            return [],str(exc)

    def _calculate_energy_forecast(self):
        r = self.get_current_robot()
        points, source_text = self._energy_build_cycle()
        if r is None or not points:
            self.energy_forecast_status.setText(source_text)
            return
        try:
            payload = max(0.0, float(self.energy_payload_edit.text().replace(',', '.')))
        except ValueError:
            payload = 0.0
            self.energy_payload_edit.setText('0.0')
        speed_factor = [0.25, 0.5, 0.75, 1.0][self.energy_speed_combo.currentIndex()]
        nominal_speed = [450.0, 720.0, 1300.0, 2400.0]
        inertia = [0.35, 0.22, 0.04, 0.01]
        damping = [0.8, 0.6, 0.25, 0.08]
        kt = [0.60, 0.50, 0.35, 0.15]
        rated = [5.7, 3.1, 1.4, 1.4]
        static = [0.45, 0.30, 12.0 + payload * 9.81, 0.08]
        start = tuple(j['angle'] for j in r.joints[:4])
        targets = [start] + [tuple(float(v) for v in p[:4]) for p in points]
        samples = [([*start], 0.0)]
        total_time = 0.0
        for a, b, p in zip(targets[:-1], targets[1:], points):
            durations = []
            for i in range(4):
                delta = abs(b[i] - a[i])
                if i == 2:
                    durations.append(delta / (nominal_speed[i] * speed_factor))
                else:
                    durations.append(math.radians(delta) / (math.radians(nominal_speed[i]) * speed_factor))
            duration = max(0.15, max(durations, default=0.15))
            count = max(2, int(math.ceil(duration / 0.05)))
            for n in range(1, count + 1):
                frac = n / count
                samples.append(([a[i] + (b[i] - a[i]) * frac for i in range(4)], total_time + duration * frac))
            total_time += duration
        powers = []
        axis_powers = []
        prev_v = [0.0] * 4
        prev_t = 0.0
        for sample_index, (q, timestamp) in enumerate(samples):
            dt = max(0.001, timestamp - prev_t)
            # Скорость берём по соседним отсчётам построенной траектории.
            if sample_index == 0:
                vel = [0.0] * 4
            else:
                prev_q = samples[sample_index - 1][0]
                vel = [(q[i] - prev_q[i]) / dt for i in range(4)]
            accel = [(vel[i] - prev_v[i]) / dt for i in range(4)]
            p_axes = []
            for i in range(4):
                if i == 2:
                    force = static[i] + inertia[i] * accel[i] + damping[i] * vel[i]
                    mech = abs(force * vel[i])
                    current = min(rated[i], abs(force) / 80.0 + 0.2)
                else:
                    qvel = math.radians(vel[i])
                    qacc = math.radians(accel[i])
                    torque = static[i] * (1 if qvel >= 0 else -1) + inertia[i] * qacc + damping[i] * qvel
                    mech = abs(torque * qvel)
                    current = min(rated[i], abs(torque) / kt[i] + 0.2)
                p_axes.append(max(0.0, mech / 0.82 + 2.0 * current))
            axis_powers.append(p_axes)
            powers.append(sum(p_axes) + 36.0)
            prev_v, prev_t = vel, timestamp
        axis_energy_j = [0.0] * 4
        total_energy_j = 0.0
        for k in range(1, len(samples)):
            dt = samples[k][1] - samples[k - 1][1]
            total_energy_j += (powers[k] + powers[k - 1]) * 0.5 * dt
            for i in range(4):
                axis_energy_j[i] += (axis_powers[k][i] + axis_powers[k - 1][i]) * 0.5 * dt
        energy_wh = total_energy_j / 3600.0
        axis_wh = [value / 3600.0 for value in axis_energy_j]
        avg_power = total_energy_j / max(0.001, total_time)
        peak_power = max(powers, default=0.0)
        self.energy_forecast_labels['energy'].setText(f'{energy_wh:.3f} Вт·ч')
        self.energy_forecast_labels['time'].setText(f'{total_time:.2f} с')
        self.energy_forecast_labels['avg'].setText(f'{avg_power:.1f} Вт')
        self.energy_forecast_labels['peak'].setText(f'{peak_power:.1f} Вт')
        self.energy_forecast_table.setRowCount(4)
        for i in range(4):
            share = axis_energy_j[i] / total_energy_j * 100.0 if total_energy_j else 0.0
            values = [f'J{i + 1}', f'{axis_wh[i]:.4f}', f'{axis_energy_j[i] / max(0.001, total_time):.1f}', f'{share:.1f} %']
            for col, value in enumerate(values):
                item = QTableWidgetItem(value)
                item.setTextAlignment(Qt.AlignCenter)
                self.energy_forecast_table.setItem(i, col, item)
        self.energy_forecast_status.setText(f'{source_text}. Учтены 4 привода, потери η=82%, Paux=36 Вт, нагрузка {payload:.1f} кг.')

    # ---------------- СТРАНИЦА: ПРАВИЛА И ЗОНЫ ----------------
    def _page_rules(self):
        """Отдельная вкладка для правил траектории, зон и валидации."""
        page = QWidget()
        lay = QVBoxLayout(page)
        lay.setContentsMargins(16, 14, 16, 14)
        lay.setSpacing(10)
        top = QHBoxLayout()
        top.addWidget(self._page_title('📏', 'Правила и зоны'))
        top.addStretch()
        lay.addLayout(top)

        split = QSplitter(Qt.Horizontal)
        # Левая часть: управление правилами
        left = QWidget()
        ll = QVBoxLayout(left)
        ll.setContentsMargins(0, 0, 0, 0)
        self.rules_group = QGroupBox('Правила траектории (зелёная/запретная зона)')
        rl = QVBoxLayout(self.rules_group)
        row = QHBoxLayout()
        self.rule_type_combo = QComboBox(); self.rule_type_combo.addItems(list(RULE_TYPES.keys()))
        row.addWidget(self.rule_type_combo)
        b_add = QPushButton('➕ Добавить'); b_add.clicked.connect(self.add_rule)
        row.addWidget(b_add)
        b_del = QPushButton('🗑 Удалить'); b_del.clicked.connect(self.del_rule)
        row.addWidget(b_del)
        self.b_zone_pts = QPushButton('📐 Точки зоны')
        self.b_zone_pts.setCheckable(True)
        self.b_zone_pts.setToolTip('Включить режим добавления точек многоугольной зоны кликами по холсту.\n'
                                   'Сначала выберите правило "Безопасная зона (многоугольник)" в списке выше.')
        self.b_zone_pts.clicked.connect(self._toggle_zone_point_mode)
        row.addWidget(self.b_zone_pts)
        row.addStretch()
        rl.addLayout(row)
        self.rules_list = QListWidget()
        self.rules_list.setMaximumHeight(200)
        rl.addWidget(self.rules_list)
        row2 = QHBoxLayout()
        for text, slot in (('📥 Импорт', self.import_rules), ('📤 Экспорт', self.export_rules), ('✔ Применить', self.apply_rules)):
            b = QPushButton(text); b.clicked.connect(slot); row2.addWidget(b)
        row2.addStretch()
        rl.addLayout(row2)
        # Кнопка валидации зон
        b_validate = QPushButton('✔ Валидация зон')
        b_validate.clicked.connect(self._validate_zones)
        rl.addWidget(b_validate)
        # Лейбл для результатов валидации
        self.zone_validation_lbl = QLabel('Нажмите «Валидация зон» для проверки')
        self.zone_validation_lbl.setStyleSheet(f'color: {self.colors["dim"].name()}; font-size: 10px; padding: 4px;')
        self.zone_validation_lbl.setWordWrap(True)
        rl.addWidget(self.zone_validation_lbl)
        ll.addWidget(self.rules_group)
        split.addWidget(left)

        # Правая часть: холст для редактирования зон
        right = QWidget()
        rll = QVBoxLayout(right)
        rll.setContentsMargins(0, 0, 0, 0)
        self.rules_canvas = TrajCanvas(self)
        rll.addWidget(self.rules_canvas, 3)
        hint = QLabel('💡 Тяни точки мышкой · досягаемость показана сектором · '
                      'для многоугольной зоны: выбери правило → «Точки зоны» → кликай по холсту')
        hint.setStyleSheet(f'color: {self.colors["dim"].name()}; font-size: 10px;')
        hint.setWordWrap(True)
        rll.addWidget(hint)
        split.addWidget(right)
        split.setSizes([400, 600])
        lay.addWidget(split, 1)
        return page

    @staticmethod
    def _segment_circle_intersection(x1, y1, x2, y2, cx, cy, radius):
        """Проверить пересечение отрезка с кругом запретной зоны."""
        dx, dy = x2 - x1, y2 - y1
        length2 = dx * dx + dy * dy
        if length2 <= 1e-9:
            return math.hypot(x1 - cx, y1 - cy) <= radius
        t = max(0.0, min(1.0, ((cx - x1) * dx + (cy - y1) * dy) / length2))
        px, py = x1 + t * dx, y1 + t * dy
        return math.hypot(px - cx, py - cy) <= radius

    def _validate_trajectory_segments(self, update_label=True):
        """Проверить не только Wn, но и весь путь между соседними waypoint-ами.

        Точка может быть достижима отдельно, но прямой сегмент между двумя
        точками может пройти через внутреннюю недостижимую область, выйти за
        лимиты J1/J2/J3 или пересечь запретную зону.
        """
        r = self.get_current_robot()
        if r is None or len(r.waypoints) < 2:
            if update_label and hasattr(self, 'traj_path_validation_lbl'):
                self.traj_path_validation_lbl.setText('ℹ️ Недостаточно точек для проверки сегментов')
                self.traj_path_validation_lbl.setStyleSheet(f'color: {self.colors["dim"].name()}; padding: 4px;')
            return []
        issues = []
        wps = r.waypoints
        # Playback после последней точки возвращается к первой, поэтому
        # проверяем и замыкающий сегмент Wn→W1.
        for index in range(len(wps)):
            a, b = wps[index], wps[(index + 1) % len(wps)]
            segment_name = f'W{index + 1}→W{(index + 1) % len(wps) + 1}'
            samples = max(20, int(math.ceil(math.hypot(b['x'] - a['x'], b['y'] - a['y']) / 10.0)))
            segment_issue = None
            for sample_idx in range(samples + 1):
                fraction = sample_idx / samples
                x = a['x'] + (b['x'] - a['x']) * fraction
                y = a['y'] + (b['y'] - a['y']) * fraction
                z = a['z'] + (b['z'] - a['z']) * fraction
                ik = self._scara_ik(x, y, z)
                if ik is None:
                    segment_issue = f'{segment_name}: путь проходит через недостижимую область около ({x:.0f}, {y:.0f}) мм'
                    break
                values = (*ik, 0.0)
                for joint, value in zip(r.joints[:4], values):
                    if value < joint['min'] - 1e-6 or value > joint['max'] + 1e-6:
                        segment_issue = f'{segment_name}: нарушается предел {joint["name"]} около ({x:.0f}, {y:.0f}) мм'
                        break
                if segment_issue:
                    break
            if segment_issue is None:
                for rule in r.rules:
                    if not rule.get('enabled') or rule.get('type') != 'zone':
                        continue
                    try:
                        cx, cy, radius = [float(v) for v in rule['value'].split()]
                    except (ValueError, KeyError):
                        continue
                    if self._segment_circle_intersection(a['x'], a['y'], b['x'], b['y'], cx, cy, radius):
                        segment_issue = f'{segment_name}: пересечение запретной зоны ({cx:.0f}, {cy:.0f}), r={radius:.0f} мм'
                        break
            if segment_issue:
                issues.append(segment_issue)

        if update_label and hasattr(self, 'traj_path_validation_lbl'):
            if issues:
                self.traj_path_validation_lbl.setText('❌ Непроходимые сегменты:\n' + '\n'.join(issues))
                self.traj_path_validation_lbl.setStyleSheet(f'color: {self.colors["err"].name()}; font-weight: bold; padding: 4px;')
            else:
                self.traj_path_validation_lbl.setText(f'✅ Все {len(wps)} сегментов траектории проверены: переходы достижимы')
                self.traj_path_validation_lbl.setStyleSheet(f'color: {self.colors["ok"].name()}; font-weight: bold; padding: 4px;')
        return issues

    def _validate_zones(self):
        """Валидация: проверить пересечение безопасной зоны с рабочей зоной робота (#10)."""
        r = self.get_current_robot()
        if r is None: return
        outer_r = L1 + L2  # 807мм
        j2_max = max(abs(r.joints[1]['min']), abs(r.joints[1]['max']))
        inner_r = math.sqrt(L1*L1 + L2*L2 + 2*L1*L2*math.cos(math.radians(j2_max)))
        issues = []
        ok_count = 0
        for rule in r.rules:
            if not rule['enabled']: continue
            if rule['type'] == 'safe_zone':
                try:
                    sx, sy, sr = [float(v) for v in rule['value'].split()]
                    # Проверить: пересекается ли круг (sx,sy,sr) с annular sector [inner_r, outer_r]
                    dist = math.hypot(sx, sy)
                    # Ближайшая точка annular sector к центру зоны
                    if dist <= inner_r:
                        # Центр зоны внутри внутреннего отверстия
                        if dist + sr <= inner_r:
                            issues.append(f'❌ Безопасная зона ({sx:.0f},{sy:.0f}) r={sr:.0f} — '
                                         f'полностью внутри недосягаемой зоны (<{inner_r:.0f}мм)')
                        else:
                            issues.append(f'⚠️ Безопасная зона ({sx:.0f},{sy:.0f}) r={sr:.0f} — '
                                         f'частично в недосягаемой зоне')
                    elif dist > outer_r:
                        if dist - sr > outer_r:
                            issues.append(f'❌ Безопасная зона ({sx:.0f},{sy:.0f}) r={sr:.0f} — '
                                         f'полностью вне досягаемости (>{outer_r:.0f}мм)')
                        else:
                            issues.append(f'⚠️ Безопасная зона ({sx:.0f},{sy:.0f}) r={sr:.0f} — '
                                         f'частично вне досягаемости')
                    else:
                        ok_count += 1
                except ValueError:
                    pass
            elif rule['type'] == 'safe_zone_poly':
                try:
                    pts_str = rule['value'].split(';')
                    pts = []
                    for ps in pts_str:
                        ps = ps.strip()
                        if ps:
                            parts = ps.split()
                            if len(parts) >= 2:
                                pts.append((float(parts[0]), float(parts[1])))
                    if len(pts) >= 3:
                        unreachable = 0
                        for px, py in pts:
                            dist = math.hypot(px, py)
                            if dist < inner_r or dist > outer_r:
                                unreachable += 1
                        if unreachable == len(pts):
                            issues.append(f'❌ Многоугольная зона — все {len(pts)} точек вне досягаемости')
                        elif unreachable > 0:
                            issues.append(f'⚠️ Многоугольная зона — {unreachable}/{len(pts)} точек вне досягаемости')
                        else:
                            ok_count += 1
                except (ValueError, IndexError):
                    pass
        if not issues and ok_count > 0:
            self.zone_validation_lbl.setText(f'✅ Все {ok_count} безопасных зон пересекаются с рабочей зоной робота')
            self.zone_validation_lbl.setStyleSheet(f'color: {self.colors["ok"].name()}; font-weight: bold; padding: 4px;')
        elif issues:
            self.zone_validation_lbl.setText('\n'.join(issues))
            self.zone_validation_lbl.setStyleSheet(f'color: {self.colors["err"].name()}; font-weight: bold; padding: 4px;')
        else:
            self.zone_validation_lbl.setText('Нет активных безопасных зон для проверки')
            self.zone_validation_lbl.setStyleSheet(f'color: {self.colors["dim"].name()}; padding: 4px;')

    # ---------------- СТРАНИЦА 3: ТРАЕКТОРИЯ (3 ВКЛАДКИ) ----------------
    def _page_traj(self):
        page = QWidget()
        lay = QVBoxLayout(page)
        lay.setContentsMargins(16, 14, 16, 14)
        lay.setSpacing(10)
        top = QHBoxLayout()
        self.traj_title = self._page_title('📐', 'Траектория и программирование')
        top.addWidget(self.traj_title)
        top.addStretch()
        lay.addLayout(top)

        # QTabWidget: 1) По точкам, 2) Код PDL2, 3) Утилиты WinRC4
        self.traj_tabs = QTabWidget()

        # --- Вкладка 1: По точкам (с постоянной скоростью) ---
        tab_pts = QWidget()
        tpl = QVBoxLayout(tab_pts)
        tpl.setContentsMargins(8, 8, 8, 8)
        tpl.setSpacing(8)
        toprow = QHBoxLayout()
        toprow.addWidget(QLabel('Скорость прохода регулируется GenOVR на пульте'))
        toprow.addStretch()
        for text, slot in (('➕ Точка', self.add_waypoint), ('🗑 Удалить', self.del_waypoint),
                           ('📥 Импорт', self.import_trajectory), ('📤 Экспорт', self.export_trajectory)):
            b = QPushButton(text); b.clicked.connect(slot); toprow.addWidget(b)
        tpl.addLayout(toprow)

        split = QSplitter(Qt.Horizontal)
        left = QWidget()
        ll = QVBoxLayout(left)
        ll.setContentsMargins(0, 0, 0, 0)
        self.traj_table = QTableWidget(0, 7)
        self.traj_table.setHorizontalHeaderLabels(['№', 'Тип', 'X, мм', 'Y, мм', 'Z, мм', 'V, %', 'Blend'])
        self.traj_table.itemChanged.connect(self._table_edited)
        ll.addWidget(self.traj_table, 3)
        # Rules moved to separate page — just a hint here
        hint_rules = QLabel('📐 Правила и зоны → отдельная вкладка «Правила и зоны»')
        hint_rules.setStyleSheet(f'color: {self.colors["dim"].name()}; font-size: 10px; padding: 4px;')
        ll.addWidget(hint_rules)

        right = QWidget()
        rll = QVBoxLayout(right)
        rll.setContentsMargins(0, 0, 0, 0)
        self.traj_canvas = TrajCanvas(self)
        rll.addWidget(self.traj_canvas, 3)
        hint = QLabel('💡 Тяни точки W1..Wn мышкой · досягаемость показана сектором по J1/J2 · '
                      'для многоугольной зоны: выбери правило → нажми "📐 Точки зоны" → кликай по холсту')
        hint.setStyleSheet(f'color: {self.colors["dim"].name()}; font-size: 10px;')
        hint.setWordWrap(True)
        rll.addWidget(hint)
        self.viol_label = QLabel('Нарушений правил не обнаружено')
        self.viol_label.setStyleSheet(f'color: {self.colors["ok"].name()}; padding: 4px;')
        rll.addWidget(self.viol_label)
        self.traj_path_validation_lbl = QLabel('Проверка сегментов траектории: выполняется...')
        self.traj_path_validation_lbl.setWordWrap(True)
        self.traj_path_validation_lbl.setStyleSheet(f'color: {self.colors["dim"].name()}; padding: 4px;')
        rll.addWidget(self.traj_path_validation_lbl)

        split.addWidget(left)
        split.addWidget(right)
        split.setSizes([620, 560])
        tpl.addWidget(split, 1)
        self.traj_tabs.addTab(tab_pts, '📍 По точкам')

        # --- Вкладка 2: Код PDL2 (как в winR1C-4) ---
        tab_code = QWidget()
        cdl = QVBoxLayout(tab_code)
        cdl.setContentsMargins(8, 8, 8, 8)
        cdl.setSpacing(6)
        cdl_top = QHBoxLayout()
        cdl_top.addWidget(QLabel('Программа PDL2 (Programming and Diagnosis Language):'))
        cdl_top.addStretch()
        b_run = QPushButton('▶ Проверить PDL'); b_run.clicked.connect(self._pdl2_emulate_run)
        cdl_top.addWidget(b_run)
        b_save = QPushButton('💾 Сохранить .pdl'); b_save.clicked.connect(self._pdl2_save)
        cdl_top.addWidget(b_save)
        b_load = QPushButton('📂 Открыть .pdl/.txt'); b_load.clicked.connect(self._pdl2_load)
        cdl_top.addWidget(b_load)
        cdl.addLayout(cdl_top)
        self.pdl2_editor = QTextEdit()
        self.pdl2_editor.setFont(QFont('Consolas', 10))
        self.pdl2_editor.setPlainText(self._pdl2_template())
        cdl.addWidget(self.pdl2_editor, 3)
        # PDL2 автодополнение (#7)
        self._setup_pdl2_autocomplete()
        self.pdl2_console = QTextEdit()
        self.pdl2_console.setReadOnly(True)
        self.pdl2_console.setMaximumHeight(120)
        self.pdl2_console.setPlaceholderText('Консоль winR1C-4 — вывод эмуляции запуска программы...')
        cdl.addWidget(self.pdl2_console)
        self.pdl2_editor.textChanged.connect(self._pdl2_emulate_run)
        self.traj_tabs.addTab(tab_code, '💻 Код PDL')

        # --- Вкладка 3: Утилиты WinRC4 (#8: поиск по утилитам) ---
        tab_util = QWidget()
        utl = QVBoxLayout(tab_util)
        utl.setContentsMargins(8, 8, 8, 8)
        utl.setSpacing(8)
        # Поиск по базе утилит (#8)
        search_row = QHBoxLayout()
        search_row.addWidget(QLabel('🔍 Поиск утилиты:'))
        self.util_search_edit = QLineEdit()
        self.util_search_edit.setPlaceholderText('Введите название или ключевое слово (например: backup, calibration, brake)...')
        self.util_search_edit.textChanged.connect(self._util_search)
        search_row.addWidget(self.util_search_edit, 3)
        utl.addLayout(search_row)
        # Список найденных утилит (компактнее — было 150px, стало 100px)
        self.util_list = QListWidget()
        self.util_list.setMaximumHeight(100)
        # Отключить нативный Windows autocomplete popup (если есть)
        try:
            from PyQt5.QtWidgets import QCompleter
            empty_completer = QCompleter([])  # пустой completer → нет выпадающего списка
            empty_completer.setCaseSensitivity(Qt.CaseInsensitive)
            self.util_search_edit.setCompleter(empty_completer)
        except Exception:
            pass
        utl.addWidget(self.util_list)
        # Описание выбранной утилиты
        self.util_desc = QLabel('')
        self.util_desc.setWordWrap(True)
        self.util_desc.setStyleSheet('background-color: %s; color: %s; border-radius: 6px; padding: 6px;' % (self.colors['card2'].name(), self.colors['dim'].name()))
        utl.addWidget(self.util_desc)
        # Таблица параметров утилиты (#7: $-переменные и итоговые параметры)
        utl.addWidget(QLabel('Параметры утилиты:'))
        self._util_params_table = QTableWidget(0, 3)
        self._util_params_table.setHorizontalHeaderLabels(['Параметр', 'Тип', 'Описание'])
        self._util_params_table.verticalHeader().setVisible(False)
        self._util_params_table.setEditTriggers(QTableWidget.NoEditTriggers)
        self._util_params_table.setSelectionBehavior(QTableWidget.SelectRows)
        self._util_params_table.setMinimumHeight(160)
        try:
            from PyQt5.QtWidgets import QHeaderView
            self._util_params_table.horizontalHeader().setSectionResizeMode(0, QHeaderView.ResizeToContents)
            self._util_params_table.horizontalHeader().setSectionResizeMode(1, QHeaderView.ResizeToContents)
            self._util_params_table.horizontalHeader().setSectionResizeMode(2, QHeaderView.Stretch)
        except Exception:
            pass
        utl.addWidget(self._util_params_table)
        # Подключить выбор из списка
        self.util_list.itemSelectionChanged.connect(self._util_selected)
        # Просмотр файла утилиты
        utl_top = QHBoxLayout()
        utl_top.addWidget(QLabel('Файл:'))
        self.util_path_edit = QLineEdit()
        self.util_path_edit.setPlaceholderText('Выберите файл утилиты winR1C-4 (.pdl / .txt / .log)')
        utl_top.addWidget(self.util_path_edit, 3)
        b_browse = QPushButton('📂 Обзор...'); b_browse.clicked.connect(self._util_browse)
        utl_top.addWidget(b_browse)
        b_view = QPushButton('👁 Просмотр'); b_view.clicked.connect(self._util_view)
        utl_top.addWidget(b_view)
        utl.addLayout(utl_top)
        self.util_view = QTextEdit()
        self.util_view.setReadOnly(True)
        self.util_view.setFont(QFont('Consolas', 10))
        self.util_view.setPlaceholderText('Содержимое выбранного файла утилиты появится здесь...')
        utl.addWidget(self.util_view, 2)
        self.traj_tabs.addTab(tab_util, '🛠 Утилиты WinRC4')

        lay.addWidget(self.traj_tabs, 1)
        return page

    # --- PDL2 автодополнение (#7) ---
    PDL2_KEYWORDS = [
        'PROGRAM', 'END', 'BEGIN', 'CYCLE', 'EXIT CYCLE',
        'MOVE', 'MOVE LINEAR', 'MOVE CIRCULAR', 'MOVE FLY', 'TO',
        'JOINT', 'POSITION', 'JOINTPOS', 'XTNDPOS',
        'VAR', 'TYPE', 'RECORD', 'ENDRECORD', 'ARRAY', 'OF',
        'INTEGER', 'REAL', 'BOOLEAN', 'STRING', 'POSITION',
        'IF', 'THEN', 'ELSE', 'ENDIF', 'ELSIF',
        'FOR', 'TO', 'ENDFOR', 'WHILE', 'ENDWHILE',
        'CASE', 'ENDCASE', 'SELECT', 'ENDSELECT',
        'ROUTINE', 'END', 'EXPORTED FROM', 'GLOBAL', 'NOSAVE',
        'DELAY', 'WAIT FOR', 'SIGNAL', 'EVENT',
        'DOUT', 'DIN', 'ON', 'OFF', 'INVERT', 'PULSE',
        'ACTIVATE', 'DEACTIVATE', 'PAUSE', 'UNPAUSE',
        'CALL', 'CALLS', 'CALL_PROG', 'SUB',
        'CONDITION', 'WHEN', 'DO', 'ENDCONDITION', 'ENABLE', 'DISABLE',
        'GOTO', 'LABEL',
        'WRITE', 'READ',
        'OPEN_HAND', 'CLOSE_HAND', 'RELAX_HAND',
        'IMPORT', 'TABLE_ADD', 'TABLE_DEL',
        # Predefined variables
        '$ARM_POS', '$ARM_JNTP', '$CYCLE', '$ERROR', '$OVR',
        '$ARM_OVR', '$JNT_OVR', '$LIN_SPD', '$TOOL', '$UFRAME', '$BASE',
        '$SLI[9]', '$SLI[1]', '$SLO[1]', '$DIN', '$DOUT',
        '$ARM_DATA', '$CNTRL_CNFG', '$STARTUP', '$CUSTOM_ID',
        '$RB_NAME', '$SYS_ID', '$PROG_NAME',
        # Built-in routines
        'CONV_TRACK', 'TABLE_ADD', 'TABLE_DEL', 'ERR_POST',
        'BIT_TEST', 'BIT_SET', 'BIT_CLEAR',
        'AUX_COOP', 'ARM_ATTACH', 'ARM_DETACH',
        'LOCK', 'RESUME', 'CANCEL', 'HOLD',
        'TOOLFRAME', 'RMTTOOLFRAME', 'BASE',
    ]

    # База утилит winR1C-4: каждая запись — словарь с описанием, параметрами ($-переменные
    # и опции утилиты) и итоговыми параметрами (результаты выполнения утилиты).
    # #7: расширено — для каждой утилиты выписаны $-переменные и итоговые параметры.
    PDL2_UTILITIES = {
        'Backup/Restore осей': {
            'desc': 'Создание резервной копии параметров всех осей (калибровка, stroke-ends, конфигурация).',
            'command': 'CONFIGURE SAVE CATEGORY ARM (CSCA)',
            'params': [
                ('$ARM_DATA', 'RECORD', 'Данные осей: позиции, смещения, лимиты'),
                ('$CNTRL_CNFG', 'RECORD', 'Конфигурация контроллера: сетевые/приводные параметры'),
                ('$CUSTOM_ID', 'STRING', 'Идентификатор робота (CFI-файл)'),
                ('$RB_NAME', 'STRING', 'Имя робота (до 16 символов)'),
                ('$SYS_ID', 'STRING', 'Системный идентификатор R1C-4'),
                ('CATEGORY', 'ARM | SYS | PROG', 'Категория данных для сохранения'),
                ('DEVICE', 'USB | FDISK', 'Целевое устройство'),
            ],
            'results': [
                ('backup.arm', 'FILE', 'Бинарный файл с параметрами всех осей'),
                ('backup.sys', 'FILE', 'Системные параметры R1C-4'),
                ('$STARTUP', 'RECORD', 'Обновлённый блок Startup-данных'),
            ],
        },
        'Encoder Calibration': {
            'desc': 'Калибровка абсолютных энкодеров: AbsEnc ResetTurn + AbsEnc ResetError. Требуется после замены батарей.',
            'command': 'CONFIGURE ARM ENCODER RESET (CAER)',
            'params': [
                ('$AXIS', 'INT (1..4)', 'Номер оси для калибровки'),
                ('$TURN_CNT', 'INT', 'Счётчик оборотов (multi-turn)'),
                ('$ZERO_POS', 'REAL', 'Позиция механического нуля в мм или °'),
                ('$ENC_TYPE', 'EnDat 2.2', 'Тип энкодера (для REBEL S6 — фиксированный)'),
                ('BATTERY_OK', 'BOOL', 'Проверка заряда BAT1/BAT2 (>20%)'),
            ],
            'results': [
                ('$ENC_POS', 'REAL', 'Сброшенная позиция энкодера = 0'),
                ('$TURN_CNT', 'INT', 'Сброшенный счётчик оборотов'),
                ('$CALIB_FLAG', 'BOOL', 'Флаг успешной калибровки'),
            ],
        },
        'Brake Test': {
            'desc': 'Тест электромагнитных тормозов Y3/Y4: отпускание, проверка свободного хода, зажатие.',
            'command': 'BRAKE TEST (BRT)',
            'params': [
                ('$AXIS', 'INT (3..4)', 'Номер оси (Y3 или Y4 на REBEL S6)'),
                ('$BRAKE_STATE', 'BOOL', 'Состояние: ON=зажат, OFF=отпущен'),
                ('$HOLD_TORQUE', 'REAL', 'Удерживающий момент тормоза, Н·м'),
                ('$SLI[9]', 'BOOL', 'E-Stop цепь должна быть OK'),
                ('$DROP_DIST', 'REAL', 'Допустимое проседание оси за тест, мм'),
            ],
            'results': [
                ('$BRAKE_OK', 'BOOL', 'Тормоз прошёл тест'),
                ('$DROP_MEAS', 'REAL', 'Измеренное проседание, мм'),
                ('$TEST_TIME', 'REAL', 'Длительность теста, с'),
            ],
        },
        'Following Error Monitor': {
            'desc': 'Мониторинг рассогласования (Following Error) по осям J1-J4 в реальном времени.',
            'command': 'DISPLAY ARM FOLLOWING (DAF)',
            'params': [
                ('$FE_LIMIT[1..4]', 'REAL', 'Порог рассогласования оси, мкм'),
                ('$FE_WINDOW', 'REAL', 'Окно наблюдения, мс'),
                ('$AXIS_MASK', 'INT', 'Маска осей (битовое поле)'),
                ('$FE_MODE', 'ABS | REL', 'Абсолютное или относительное значение'),
            ],
            'results': [
                ('$FE_CURR[1..4]', 'REAL', 'Текущее рассогласование, мкм'),
                ('$FE_PEAK[1..4]', 'REAL', 'Пиковое рассогласование за смену'),
                ('$FE_ALARM', 'BOOL', 'Флаг аварии по превышению порога'),
            ],
        },
        'Axis Data Display': {
            'desc': 'Отображение позиции, скорости, тока, температуры по осям J1-J4 в реальном времени.',
            'command': 'DAP / DAJ / DAC / DAT / DAS',
            'params': [
                ('$ARM_POS', 'RECORD', 'Текущая позиция TCP: X/Y/Z/A/E/R'),
                ('$ARM_JNTP', 'RECORD', 'Текущие углы суставов J1-J4'),
                ('$CURR[1..4]', 'REAL', 'Ток обмоток моторов, А'),
                ('$TEMP[1..4]', 'REAL', 'Температура обмоток, °C'),
                ('$SPD[1..4]', 'REAL', 'Скорость осей (°/с или мм/с)'),
                ('$OVR', 'INT', 'Override программы, %'),
            ],
            'results': [
                ('$AXIS_DATA', 'RECORD', 'Полный пакет данных осей'),
                ('$LOAD[1..4]', 'REAL', 'Расчётная нагрузка, %'),
            ],
        },
        'I/O Configuration': {
            'desc': 'Настройка модулей ввода/вывода (Profinet, EtherCAT, DeviceNet).',
            'command': 'IO_CNFG',
            'params': [
                ('$IO_MODULE', 'STRING', 'Имя модуля (например, X50-8DI8DO)'),
                ('$BUS_TYPE', 'PN | EC | DN', 'Тип шины (Profinet/EtherCAT/DeviceNet)'),
                ('$NODE_ADDR', 'INT', 'Адрес узла (1..127)'),
                ('$BAUDRATE', 'INT', 'Скорость шины, Мбит/с'),
                ('$WATCHDOG', 'REAL', 'Watchdog таймер, мс'),
            ],
            'results': [
                ('$IO_STATE', 'BOOL', 'Модуль активен'),
                ('$IO_ERROR', 'INT', 'Код ошибки (0 = OK)'),
            ],
        },
        'I/O Mapping': {
            'desc': 'Маппинг портов ввода/вывода на логические сигналы PDL2.',
            'command': 'IO_MAP',
            'params': [
                ('$DIN[n]', 'BOOL', 'Физический вход n (n=0..63)'),
                ('$DOUT[n]', 'BOOL', 'Физический выход n (n=0..63)'),
                ('$SLO[1]', 'BOOL', 'Системный логический выход'),
                ('$SLI[1]', 'BOOL', 'Системный логический вход'),
                ('$LOG_NAME', 'STRING', 'Имя логического сигнала в PDL2-программе'),
            ],
            'results': [
                ('$MAP_TABLE', 'ARRAY', 'Таблица маппинга физических↔логических'),
                ('$DIN', 'RECORD', 'Готовые к использованию входы'),
                ('$DOUT', 'RECORD', 'Готовые к использованию выходы'),
            ],
        },
        'Tool/Uframe Calculation': {
            'desc': 'Автоматический расчёт TOOL и UFRAME по 4 точкам.',
            'command': 'Setup → Frames → Tool/Uframe',
            'params': [
                ('$TOOL', 'RECORD', 'Координаты TCP относительно фланца: X/Y/Z/A/E/R'),
                ('$UFRAME', 'RECORD', 'Пользовательский фрейм: X/Y/Z/A/E/R'),
                ('$CALIB_PTS', 'ARRAY(4) OF POSITION', '4 точки для калибровки'),
                ('$METHOD', '4PT | 6PT', 'Метод калибровки'),
                ('$FLANGE', 'POSITION', 'ISO 9409-1-A40 — фланец REBEL S6'),
            ],
            'results': [
                ('$TOOL', 'RECORD', 'Рассчитанный TOOL-фрейм'),
                ('$UFRAME', 'RECORD', 'Рассчитанный UFRAME'),
                ('$CALIB_ERR', 'REAL', 'Ошибка калибровки, мм'),
            ],
        },
        'Payload Identification': {
            'desc': 'Автоматическая идентификация нагрузки на фланце (SMART Payload).',
            'command': 'Setup → Payload (SMART Payload)',
            'params': [
                ('$PAYLD_MASS', 'REAL', 'Масса нагрузки, кг'),
                ('$PAYLD_COG', 'RECORD', 'Центр тяжести нагрузки: X/Y/Z'),
                ('$PAYLD_INERT', 'RECORD', 'Моменты инерции: Ixx/Iyy/Izz'),
                ('$TEST_SPEED', 'INT', 'Скорость теста, %'),
                ('$AXIS_LIMIT', 'REAL', 'Предел по моменту моторов, Н·м'),
            ],
            'results': [
                ('$PAYLOAD', 'RECORD', 'Полная модель нагрузки'),
                ('$IDENT_ERR', 'REAL', 'Ошибка идентификации, %'),
                ('$STAB_FLAG', 'BOOL', 'Флаг устойчивости модели'),
            ],
        },
        'Collision Detection': {
            'desc': 'Детекция столкновений (опционально). PDL2 программа CDetect.',
            'command': 'Setup → Collision (CDetect)',
            'params': [
                ('$TORQUE_THR[1..4]', 'REAL', 'Порог момента по каждой оси, Н·м'),
                ('$COLL_SENS', 'REAL', 'Чувствительность (0.5..2.0)'),
                ('$REACT_MODE', 'STOP | RETRACT', 'Реакция на столкновение'),
                ('$MODEL', 'RECORD', 'Модель нагрузки для расчёта моментов'),
            ],
            'results': [
                ('$COLL_FLAG', 'BOOL', 'Флаг обнаружения столкновения'),
                ('$COLL_AXIS', 'INT', 'Ось, на которой обнаружено столкновение'),
                ('$COLL_TIME', 'REAL', 'Время до обнаружения, мс'),
            ],
        },
        'Conveyor Tracking': {
            'desc': 'Синхронизация движения с конвейером (опционально).',
            'command': 'Setup → Conveyor (CONV_TRACK)',
            'params': [
                ('$CONV_SPEED', 'REAL', 'Скорость конвейера, мм/с'),
                ('$CONV_DIR', 'RECORD', 'Направление: единичный вектор'),
                ('$CONV_ZERO', 'POSITION', 'Точка синхронизации'),
                ('$TRACK_AXIS', 'INT', 'Главная ось отслеживания'),
                ('$ENC_SRC', 'INT', 'Источник энкодера конвейера'),
            ],
            'results': [
                ('$CONV_OFFSET', 'REAL', 'Текущее смещение, мм'),
                ('$TRACK_OK', 'BOOL', 'Синхронизация установлена'),
                ('$CONV_VEL', 'REAL', 'Фактическая скорость, мм/с'),
            ],
        },
        'Cold Restart': {
            'desc': 'Полный перезапуск контроллера с очисткой памяти.',
            'command': 'CCRC',
            'params': [
                ('$CONFIRM', 'BOOL', 'Подтверждение оператора (требуется CCLA)'),
                ('$BACKUP_DONE', 'BOOL', 'Признак выполненного backup'),
                ('$SHUTDOWN_MODE', 'COLD | WARM', 'Тип перезапуска'),
            ],
            'results': [
                ('$STARTUP', 'RECORD', 'Стартовая конфигурация после перезапуска'),
                ('$UPTIME_H', 'REAL', 'Обнуление счётчика аптайма'),
                ('$RB_NAME', 'STRING', 'Восстановлено имя робота'),
            ],
        },
        'Shutdown': {
            'desc': 'Корректное выключение контроллера с сохранением данных.',
            'command': 'CCRS',
            'params': [
                ('$CONFIRM', 'BOOL', 'Подтверждение оператора'),
                ('$SAVE_FLAG', 'BOOL', 'Флаг сохранения данных перед выключением'),
                ('$LOGOUT', 'BOOL', 'Завершить пользовательскую сессию'),
            ],
            'results': [
                ('$SHUTDOWN_DONE', 'BOOL', 'Контроллер выключен корректно'),
                ('$LAST_CYCLE', 'INT', 'Номер последнего цикла'),
                ('$SAVE_TIME', 'REAL', 'Время сохранения данных, с'),
            ],
        },
        'Login Management': {
            'desc': 'Управление пользователями (Admin/Programmer/Maintenance/Service).',
            'command': 'CCLA / CCLD / CCLM',
            'params': [
                ('$USER', 'STRING', 'Имя пользователя'),
                ('$PASSWORD', 'STRING', 'Пароль (хэш хранится в системе)'),
                ('$ROLE', 'ADMIN | PROG | MAINT | SVC', 'Уровень доступа'),
                ('$LOGIN_TIME', 'REAL', 'Время сессии, ч'),
            ],
            'results': [
                ('$CUR_ROLE', 'STRING', 'Текущая активная роль'),
                ('$SESSION_ID', 'INT', 'Идентификатор сессии'),
                ('$PRIVILEGES', 'ARRAY', 'Активные привилегии'),
            ],
        },
        'File Backup': {
            'desc': 'Резервное копирование файлов на USB.',
            'command': 'FUB (FILER UTILITY BACKUP)',
            'params': [
                ('$USB_PATH', 'STRING', 'Путь к USB-накопителю'),
                ('$CATEGORY', 'ALL | ARM | SYS | PROG', 'Категория файлов'),
                ('$OVERWRITE', 'BOOL', 'Перезаписать существующий backup'),
            ],
            'results': [
                ('$FILES_COPIED', 'INT', 'Число скопированных файлов'),
                ('$BYTES_TOTAL', 'REAL', 'Общий объём, МБ'),
                ('$BKUP_NAME', 'STRING', 'Имя папки backup'),
            ],
        },
        'File Restore': {
            'desc': 'Восстановление файлов с USB.',
            'command': 'FUR (FILER UTILITY RESTORE)',
            'params': [
                ('$USB_PATH', 'STRING', 'Путь к USB-накопителю'),
                ('$BKUP_NAME', 'STRING', 'Имя папки backup для восстановления'),
                ('$VERIFY', 'BOOL', 'Проверка контрольных сумм'),
            ],
            'results': [
                ('$FILES_RESTORED', 'INT', 'Число восстановленных файлов'),
                ('$VERIFY_OK', 'BOOL', 'Контрольные суммы совпали'),
                ('$RESTART_REQ', 'BOOL', 'Требуется перезапуск'),
            ],
        },
        'Calibration Check': {
            'desc': 'Проверка калибровки через Tool Master L=117мм.',
            'command': 'Setup → Motion → Calib.',
            'params': [
                ('$TOOL_MASTER', 'POSITION', 'Точка Master Tool (L=117 мм)'),
                ('$CALIB_REF', 'POSITION', 'Опорная точка на стенде'),
                ('$TOLERANCE', 'REAL', 'Допустимое отклонение, мм'),
                ('$AXIS_CHECK', 'INT', 'Маска осей для проверки'),
            ],
            'results': [
                ('$CALIB_ERR', 'REAL', 'Измеренная ошибка, мм'),
                ('$CALIB_OK', 'BOOL', 'Калибровка в допуске'),
                ('$AXIS_DRIFT[1..4]', 'REAL', 'Смещение по каждой оси'),
            ],
        },
        'Turn Set': {
            'desc': 'Установка счётчика оборотов энкодера (Multi-turn).',
            'command': 'CAT (CONFIGURE ARM TURN_SET)',
            'params': [
                ('$AXIS', 'INT (1..4)', 'Номер оси'),
                ('$TURN_CNT', 'INT', 'Счётчик оборотов для записи'),
                ('$CURR_POS', 'REAL', 'Текущая позиция оси'),
                ('$ENC_TYPE', 'EnDat 2.2', 'Тип энкодера'),
            ],
            'results': [
                ('$TURN_CNT', 'INT', 'Установленный счётчик оборотов'),
                ('$SET_TIME', 'REAL', 'Время установки, с'),
            ],
        },
        'Network Configuration': {
            'desc': 'Настройка Ethernet (IP, маска, gateway).',
            'command': 'Setup → System → Network → Ethernet',
            'params': [
                ('$IP_ADDR', 'STRING', 'IP-адрес R1C-4 (например, 192.168.1.50)'),
                ('$NETMASK', 'STRING', 'Маска подсети (например, 255.255.255.0)'),
                ('$GATEWAY', 'STRING', 'Шлюз по умолчанию'),
                ('$PORT', 'INT', 'Порт Modbus TCP (по умолчанию 502)'),
                ('$PROTOCOL', 'TCP | UDP', 'Транспортный протокол'),
            ],
            'results': [
                ('$NET_STATE', 'BOOL', 'Сеть активна'),
                ('$PING_OK', 'BOOL', 'Тест ping прошёл'),
                ('$CONN_CNT', 'INT', 'Число активных соединений'),
            ],
        },
        'Software Reload': {
            'desc': 'Загрузка/обновление системного ПО с USB.',
            'command': 'Setup → System → Reload-Sw',
            'params': [
                ('$USB_PATH', 'STRING', 'Путь к USB с файлом ПО'),
                ('$SW_VERSION', 'STRING', 'Версия ПО для установки'),
                ('$VERIFY_HASH', 'BOOL', 'Проверка SHA-256'),
                ('$BACKUP_REQ', 'BOOL', 'Требуется ли backup перед обновлением'),
            ],
            'results': [
                ('$CUR_VERSION', 'STRING', 'Установленная версия ПО'),
                ('$INSTALL_OK', 'BOOL', 'Установка завершена успешно'),
                ('$RESTART_REQ', 'BOOL', 'Требуется перезапуск'),
            ],
        },
        # === Доп. утилиты (расширение базы #7) ===
        'Joint Range Setup': {
            'desc': 'Настройка программных лимитов осей (soft limits) — меньше механических пределов.',
            'command': 'CONFIGURE ARM RANGE (CAR)',
            'params': [
                ('$AXIS', 'INT (1..4)', 'Номер оси'),
                ('$MIN_SOFT', 'REAL', 'Программный минимум, ° или мм'),
                ('$MAX_SOFT', 'REAL', 'Программный максимум, ° или мм'),
                ('$VELOCITY_LIM', 'REAL', 'Макс. скорость, °/с или мм/с'),
            ],
            'results': [
                ('$SOFT_MIN[1..4]', 'REAL', 'Установленные программные лимиты'),
                ('$RANGE_OK', 'BOOL', 'Лимиты применены'),
            ],
        },
        'Home Position Set': {
            'desc': 'Установка HOME позиции робота — куда он возвращается при Cold Restart.',
            'command': 'CONFIGURE ARM HOME (CAH)',
            'params': [
                ('$HOME_POS', 'POSITION', 'Координаты HOME: X/Y/Z/A/E/R'),
                ('$HOME_JNTP', 'JOINTPOS', 'Углы суставов HOME: J1-J4'),
                ('$SAFE_RETRACT', 'BOOL', 'Использовать безопасный путь к HOME'),
            ],
            'results': [
                ('$HOME_SET', 'BOOL', 'HOME позиция сохранена'),
                ('$HOME_NAME', 'STRING', 'Имя HOME позиции (по умолчанию "HOME")'),
            ],
        },
        'Speed Limit Override': {
            'desc': 'Глобальное ограничение скорости всех осей (T1/T2/AUTO режимы).',
            'command': 'CONFIGURE ARM SPEED (CAS)',
            'params': [
                ('$SPD_OVR', 'INT (1..100)', 'Глобальный override скорости, %'),
                ('$T1_LIMIT', 'INT', 'Лимит в режиме T1 (ручной), %'),
                ('$T2_LIMIT', 'INT', 'Лимит в режиме T2 (тест), %'),
                ('$AUTO_LIMIT', 'INT', 'Лимит в режиме AUTO, %'),
            ],
            'results': [
                ('$CUR_SPD_OVR', 'INT', 'Текущий override, %'),
                ('$SPD_MODE', 'STRING', 'Активный режим ограничения'),
            ],
        },
        'Servo Tuning': {
            'desc': 'Тюнинг PD-параметров серводвигателей (Kp, Kd, Kff). Только для Service-инженера.',
            'command': 'CONFIGURE ARM TUNE (CATUNE)',
            'params': [
                ('$AXIS', 'INT (1..4)', 'Номер оси для тюнинга'),
                ('$KP', 'REAL', 'Пропорциональный коэффициент, Н·м/рад'),
                ('$KD', 'REAL', 'Дифференциальный коэффициент, Н·м·с/рад'),
                ('$KFF', 'REAL', 'Feed-forward коэффициент'),
                ('$BW', 'REAL', 'Полоса пропускания, Гц'),
            ],
            'results': [
                ('$TUNE_CURR', 'RECORD', 'Текущие значения Kp/Kd/Kff'),
                ('$TUNE_STAB', 'BOOL', 'Тюнинг стабильный (без колебаний)'),
                ('$STEP_RESP', 'REAL', 'Время отклика 5%→95%, мс'),
            ],
        },
        'Digital Scope': {
            'desc': 'Цифровой осциллограф для записи сигналов осей (position/velocity/torque) с частотой 1 кГц.',
            'command': 'DISPLAY ARM SCOPE (DAS)',
            'params': [
                ('$SCOPE_SRC', 'ARRAY', 'Источники сигналов: J1..J4 / pos / vel / curr'),
                ('$SCOPE_TG', 'REAL', 'Время развёртки, сек'),
                ('$TRIG_LVL', 'REAL', 'Уровень триггера'),
                ('$TRIG_EDGE', 'RISE | FALL', 'Фронт триггера'),
                ('$SAMPLE_HZ', 'INT', 'Частота дискретизации, Гц'),
            ],
            'results': [
                ('$SCOPE_DATA', 'ARRAY', 'Записанные данные осциллограммы'),
                ('$SCOPE_TIME', 'ARRAY', 'Метки времени'),
                ('$SCOPE_PEAK', 'REAL', 'Пиковое значение'),
            ],
        },
        'Power Consumption Log': {
            'desc': 'Логирование энергопотребления по каждой оси (Вт·ч) за смену.',
            'command': 'DISPLAY ARM POWER (DAPW)',
            'params': [
                ('$LOG_INTERVAL', 'REAL', 'Интервал записи, сек'),
                ('$AXIS_MASK', 'INT', 'Маска осей для логирования'),
                ('$SHIFT_ID', 'INT', 'Идентификатор смены'),
            ],
            'results': [
                ('$PWR_TOTAL', 'REAL', 'Суммарное потребление, Вт·ч'),
                ('$PWR_AXIS[1..4]', 'REAL', 'Потребление по каждой оси, Вт·ч'),
                ('$PWR_PEAK', 'REAL', 'Пиковая мощность, Вт'),
            ],
        },
        'Cycle Time Analyzer': {
            'desc': 'Анализ времени цикла: разбивка по фазам (approach/pick/retract/place).',
            'command': 'DISPLAY ARM CYCLE (DAC)',
            'params': [
                ('$CYCLE_ID', 'INT', 'Идентификатор цикла'),
                ('$PHASE_CNT', 'INT', 'Число фаз для разбивки (4 или 6)'),
                ('$TARGET_TIME', 'REAL', 'Целевое время цикла, сек'),
            ],
            'results': [
                ('$PHASE_TIME', 'ARRAY', 'Время каждой фазы, сек'),
                ('$PHASE_NAME', 'ARRAY', 'Имена фаз'),
                ('$CYCLE_AVG', 'REAL', 'Среднее время цикла, сек'),
                ('$CYCLE_OVR', 'REAL', 'Превышение над целевым, %'),
            ],
        },
        'Robot Status Report': {
            'desc': 'Генерация отчёта о состоянии робота: наработка, ошибки, ТО, калибровка.',
            'command': 'DISPLAY ARM REPORT (DAR)',
            'params': [
                ('$REPORT_TYPE', 'FULL | SHORT | MAINT', 'Тип отчёта'),
                ('$DATE_FROM', 'STRING', 'Дата начала периода'),
                ('$DATE_TO', 'STRING', 'Дата конца периода'),
                ('$EXPORT_FMT', 'PDF | CSV | XML', 'Формат экспорта'),
            ],
            'results': [
                ('$REPORT_FILE', 'STRING', 'Путь к файлу отчёта'),
                ('$UPTIME_H', 'REAL', 'Аптайм за период, ч'),
                ('$ERROR_CNT', 'INT', 'Число ошибок за период'),
                ('$MAINT_REQ', 'BOOL', 'Требуется ТО'),
            ],
        },
        'Fieldbus Diagnostics': {
            'desc': 'Диагностика промышленной сети (EtherCAT/PROFINET/Ethernet/IP): пакеты, ошибки, цикл.',
            'command': 'DISPLAY IO FIELDBUS (DIF)',
            'params': [
                ('$BUS_IFACE', 'STRING', 'Имя интерфейса (например, "ECAT0")'),
                ('$DIAG_MODE', 'STAT | CAPTURE', 'Статистика или захват пакетов'),
                ('$CAP_LEN', 'INT', 'Длительность захвата, сек'),
            ],
            'results': [
                ('$PKT_TX', 'INT', 'Передано пакетов'),
                ('$PKT_RX', 'INT', 'Принято пакетов'),
                ('$PKT_ERR', 'INT', 'Ошибок CRC/timeout'),
                ('$CYCLE_US', 'REAL', 'Время цикла, мкс'),
            ],
        },
        'Robot Zeroing': {
            'desc': 'Установка механического нуля (Zero Position) — референс для всех энкодеров.',
            'command': 'CONFIGURE ARM ZERO (CAZ)',
            'params': [
                ('$AXIS', 'INT (1..4)', 'Номер оси'),
                ('$ZERO_OFFSET', 'REAL', 'Смещение нуля, ° или мм'),
                ('$CALIB_PIN', 'BOOL', 'Использовать калибровочный штифт'),
                ('$VERIFY', 'BOOL', 'Проверка через 4 точки'),
            ],
            'results': [
                ('$ZERO_OK', 'BOOL', 'Механический ноль установлен'),
                ('$ZERO_DRIFT', 'REAL', 'Измеренное отклонение, мм'),
                ('$CALIB_TIME', 'REAL', 'Время калибровки, сек'),
            ],
        },
    }

    def _setup_pdl2_autocomplete(self):
        """Настроить автодополнение PDL2 в редакторе кода (#7)."""
        try:
            from PyQt5.QtWidgets import QCompleter
            completer = QCompleter(self.PDL2_KEYWORDS)
            completer.setCaseSensitivity(Qt.CaseInsensitive)
            completer.setWrapAround(False)
            self.pdl2_editor.setCompleter(completer)
        except Exception:
            pass

    def _util_search(self):
        query = self.util_search_edit.text().strip().casefold()
        self.util_list.clear()
        for name,entry in sorted(self.PDL2_UTILITIES.items()):
            if query in (name+' '+str(entry)).casefold():
                self.util_list.addItem(name)
        if self.util_list.count():
            self.util_list.setCurrentRow(0)
        else:
            self.util_desc.setText('Совпадений нет')
            self._util_params_table.setRowCount(0)

    def _util_selected(self):
        """Обработчик выбора утилиты из списка. Показывает описание + таблицу параметров."""
        item = self.util_list.currentItem()
        if not item:
            return
        name = item.text()
        entry = self.PDL2_UTILITIES.get(name)
        if not entry:
            self.util_desc.setText('Описание недоступно.')
            self._util_params_table.setRowCount(0)
            return
        if isinstance(entry, str):
            # Старый формат (просто строка) — обратная совместимость
            self.util_desc.setText(f'📋 {name}\n\n{entry}')
            self._util_params_table.setRowCount(0)
            return
        # Новый формат: dict с desc / command / params / results
        desc = entry.get('desc', '')
        command = entry.get('command', '')
        example = 'robot := ARM_JNTP'
        if 'I/O' in name or 'Fieldbus' in name:
            example = '$DOUT[17] := FALSE'
        elif 'Tool' in name or 'Home' in name or 'Conveyor' in name:
            example = 'p1 := ARM_POS(1)'
        elif 'Cycle' in name:
            example = 'time_slice := $TIMER[1]'
        elif any(k in name for k in ('Backup','Restore','Reload')):
            example = 'exist_bool := FL_STATE(file_name_str, size_int, time_int)'
        elif any(k in name for k in ('Status','Restart','Shutdown','Login')):
            example = 'cur_time := CLOCK'
        elif 'Speed' in name or 'Joint' in name:
            example = 'MOVE TO { , , gamma, delta}'
        self.util_desc.setText(f'📋 {name}  ·  {desc}\n{command}\nPDL-2 · фрагмент из справочника Comau (не вызов утилиты):  {example}')
        # Заполнить таблицу параметров: $-переменные | тип | описание | категория
        params = entry.get('params', [])
        results = entry.get('results', [])
        self._util_params_table.setRowCount(len(params) + len(results) + 1)
        row = 0
        # Заголовок секции "Параметры утилиты"
        hdr_item = QTableWidgetItem('▼ Входные параметры ($-переменные)')
        hdr_item.setBackground(QBrush(self.colors['card2']))
        hdr_item.setForeground(QBrush(self.colors['accent']))
        f = hdr_item.font(); f.setBold(True); hdr_item.setFont(f)
        self._util_params_table.setSpan(row, 0, 1, 3)
        self._util_params_table.setItem(row, 0, hdr_item)
        self._util_params_table.setItem(row, 1, QTableWidgetItem(''))
        self._util_params_table.setItem(row, 2, QTableWidgetItem(''))
        row += 1
        for p_name, p_type, p_desc in params:
            it_name = QTableWidgetItem(p_name)
            it_name.setForeground(QBrush(self.colors['accent']))
            f = it_name.font(); f.setBold(True); it_name.setFont(f)
            it_type = QTableWidgetItem(p_type)
            it_type.setForeground(QBrush(self.colors['dim']))
            it_desc = QTableWidgetItem(p_desc)
            it_desc.setForeground(QBrush(self.colors['text']))
            self._util_params_table.setItem(row, 0, it_name)
            self._util_params_table.setItem(row, 1, it_type)
            self._util_params_table.setItem(row, 2, it_desc)
            row += 1
        # Заголовок секции "Итоговые параметры"
        hdr_item = QTableWidgetItem('▼ Итоговые параметры (результат выполнения)')
        hdr_item.setBackground(QBrush(self.colors['card2']))
        hdr_item.setForeground(QBrush(self.colors['ok']))
        f = hdr_item.font(); f.setBold(True); hdr_item.setFont(f)
        self._util_params_table.setSpan(row, 0, 1, 3)
        self._util_params_table.setItem(row, 0, hdr_item)
        self._util_params_table.setItem(row, 1, QTableWidgetItem(''))
        self._util_params_table.setItem(row, 2, QTableWidgetItem(''))
        row += 1
        for r_name, r_type, r_desc in results:
            it_name = QTableWidgetItem(r_name)
            it_name.setForeground(QBrush(self.colors['ok']))
            f = it_name.font(); f.setBold(True); it_name.setFont(f)
            it_type = QTableWidgetItem(r_type)
            it_type.setForeground(QBrush(self.colors['dim']))
            it_desc = QTableWidgetItem(r_desc)
            it_desc.setForeground(QBrush(self.colors['text']))
            self._util_params_table.setItem(row, 0, it_name)
            self._util_params_table.setItem(row, 1, it_type)
            self._util_params_table.setItem(row, 2, it_desc)
            row += 1

    def _checked(self, q, line):
        if len(q) != 4:
            raise ValueError(f'SIM-104 · {line}: требуется 4 оси, задано {len(q)}')
        for v, j in zip(q, JOINT_DEFAULTS['SCARA']):
            if not j['min'] <= v <= j['max']:
                raise ValueError(f"SIM-101 · {line}: {j['name']} = {v:g}, допустимо {j['min']}…{j['max']}")
        return tuple(q)

    def _cart(self, xyz, line):
        ik = self._scara_ik(*xyz)
        if not ik:
            raise ValueError(f'SIM-102 · {line}: точка вне рабочей зоны')
        return self._checked((*ik, 0.), line)

    @staticmethod
    def _xyz(q):
        a,b = map(math.radians, q[:2])
        return (L1*math.cos(a)+L2*math.cos(a+b), L1*math.sin(a)+L2*math.sin(a+b), q[2])

    def _compile(self, code):
        # Restricted interpreter. No eval, external calls or physical I/O.
        lines = [(i, s.split('--')[0].strip().upper()) for i,s in enumerate(code.splitlines(),1)]
        lines = [(i,s) for i,s in lines if s]
        if not lines:
            raise SyntaxError('Нет программы')
        ident = r'[A-Z][A-Z0-9_]*'
        header = re.fullmatch(r'PROGRAM\s+('+ident+')', lines[0][1])
        if not header:
            raise SyntaxError(f'{lines[0][0]}: ожидается PROGRAM имя')
        if not re.fullmatch(r'END\s+'+header[1], lines[-1][1]):
            raise SyntaxError('Ожидается END '+header[1])
        variables, plan = {}, []
        phase, v = 'header', 100.
        for n,s in lines[1:-1]:
            line = f'строка {n}'
            def number(token):
                token = token.strip()
                if token in variables:
                    if variables[token][1] is None:
                        raise ValueError(f'SIM-105 · {line}: {token} не задана')
                    return variables[token][1]
                if not re.fullmatch(r'[+-]?(?:\d+(?:\.\d*)?|\.\d+)',token):
                    raise SyntaxError(f'{line}: ожидается число или объявленная переменная — {token}')
                value = float(token)
                if not math.isfinite(value):
                    raise ValueError(f'SIM-106 · {line}: переполнение')
                return value
            if phase == 'header' and s == 'VAR':
                phase = 'var'
            elif phase != 'body' and s == 'BEGIN':
                phase = 'body'
            elif phase == 'var' and (m := re.fullmatch('('+ident+r')\s*:\s*(INTEGER|REAL)',s)):
                if m[1] in variables:
                    raise SyntaxError(f'{line}: повторное объявление')
                variables[m[1]] = (m[2],None)
            elif phase != 'body':
                raise SyntaxError(f'{line}: ожидается BEGIN или описание переменной')
            elif m := re.fullmatch(r'(\$PROG_SPD_OVR|'+ident+r')\s*:=\s*(.+)',s):
                val = number(m[2])
                if m[1] == '$PROG_SPD_OVR':
                    if not 1 <= val <= 100 or not val.is_integer():
                        raise ValueError(f'SIM-103 · {line}: скорость вне 1…100 %')
                    v = val
                elif m[1] in variables:
                    kind = variables[m[1]][0]
                    if kind == 'INTEGER' and not val.is_integer():
                        raise SyntaxError(f'{line}: требуется целое число')
                    variables[m[1]] = (kind,val)
                else:
                    raise SyntaxError(f'{line}: неизвестная переменная {m[1]}')
            elif m := re.fullmatch(r'MOVE\s+TO\s*\{([^{}]+)\}',s):
                plan.append((self._checked([number(t) for t in m[1].split(',')],line),v,False))
            elif m := re.fullmatch(r"MOVE\s+(LINEAR\s+)?TO\s+POS\s*\(([^()]+)\)",s):
                parts = [t.strip() for t in m[2].split(',')]
                if len(parts)!=7 or parts[-1] != "''":
                    raise SyntaxError(f"{line}: поддерживается POS(x,y,z,0,0,0,'')")
                vals = list(map(number,parts[:6]))
                if any(vals[3:]):
                    raise ValueError(f'SIM-107 · {line}: ориентация POS не поддерживается, используйте список осей')
                plan.append((self._cart(vals[:3],line),v,bool(m[1])))
            elif m := re.fullmatch(r'DELAY\s+(.+)',s):
                ms = number(m[1])
                if not ms.is_integer() or not 0 <= ms <= 2147483647:
                    raise ValueError(f'SIM-108 · {line}: неверная задержка в мс')
                plan.append((None,ms/1000,False))
            else:
                raise SyntaxError(f'{line}: ошибка или неподдерживаемая инструкция — {s}')
        if phase != 'body' or not any(p[0] for p in plan):
            raise SyntaxError('Требуются BEGIN и хотя бы одна команда MOVE')
        return plan

    def _pdl2_template(self):
        return """PROGRAM Demo
VAR
  height : REAL
BEGIN
  height := 80
  $PROG_SPD_OVR := 50
  MOVE TO {10, 35, height, 0}
  DELAY 300
  MOVE TO {-20, 70, 40, 15}
  MOVE TO {0, 0, 0, 0}
END Demo"""

    def _pdl2_emulate_run(self):
        try:
            plan = self._compile(self.pdl2_editor.toPlainText())
            msg = f'Проверено команд: {len(plan)}. Для запуска выберите «Траектория из файла» и START.'
        except SyntaxError as exc:
            msg = 'Синтаксис PDL-2 · '+str(exc)
        except ValueError as exc:
            msg = str(exc)
        if self.mode_combo.currentIndex()==2 and self._plan:
            self._on_mode_changed(2)
        self.pdl2_console.setPlainText(msg)
        self.traj_canvas.update()

    def _alarm(self,msg):
        r = self.get_current_robot()
        code,_,detail = msg.partition(' · ')
        if not any(a['code']==code and a['msg']==detail for a in r.r1c4_alarms):
            r.r1c4_alarms.append(dict(time=datetime.now().strftime('%H:%M:%S'),code=code,msg=detail))
            r.errors_shift += 1
            r.logs.append(f'[{datetime.now():%H:%M:%S}] ERROR: '+msg)
            self._fill_error_tree(r)
        self.statusBar().showMessage(msg)

    def _freeze(self,r):
        self._hold_active = True
        for j in r.joints:
            j['target'] = j['angle']
        self.physics.reset([j['angle']/1000 if j['kind']=='lin' else math.radians(j['angle']) for j in r.joints])

    def _on_mode_changed(self, idx):
        r = self.get_current_robot()
        if not r or self._runtime_mode is not OperatingMode.SIMULATION:
            return
        self._freeze(r)
        self._plan = []
        self._manual_mode = idx==0
        self._traj_mode = idx!=0
        self._hold_active = not (self._manual_mode and r.r1c4_estop and self.drive.isChecked())
        r.r1c4_mode = ('MANUAL','POINTS','PDL')[idx]
        r.r1c4_prog_status = 'STOPPED'
        self.mode_badge.setText(r.r1c4_mode)
        self._apply_runtime_interlock()

    def _drive_change(self,on):
        self.drive.setText('● DRIVE ON' if on else '○ DRIVE OFF')
        self._on_mode_changed(self.mode_combo.currentIndex())

    def _source(self,r):
        return self.pdl2_editor.toPlainText() if self.mode_combo.currentIndex()==2 else repr(r.waypoints)

    def _points(self,r):
        plan = []
        for i,p in enumerate(r.waypoints,1):
            if p['type'] not in ('LIN','PTP'):
                raise ValueError(f'SIM-109 · W{i}: поддерживаются LIN и PTP')
            if not 1 <= p['v'] <= 100:
                raise ValueError(f'SIM-103 · W{i}: скорость вне 1…100 %')
            plan.append((self._cart((p['x'],p['y'],p['z']),f'W{i}'),p['v'],p['type']=='LIN'))
        if not plan:
            raise ValueError('SIM-100 · Добавьте точки')
        return plan

    def _pendant_start(self):
        if self._runtime_mode is not OperatingMode.SIMULATION:
            return
        r = self.get_current_robot()
        if not r or not r.r1c4_estop or not self.drive.isChecked() or not self.physics.connected:
            self.statusBar().showMessage('Для START нужны MuJoCo, сброс E-STOP и DRIVE ON')
            return
        if not self._hold_active:
            return
        if self._traj_mode:
            source = self._source(r)
            if not self._plan or source != self._loaded:
                try:
                    plan = self._compile(source) if self.mode_combo.currentIndex()==2 else self._points(r)
                except SyntaxError as exc:
                    self._alarm('PDL-001 · '+str(exc))
                    return
                except ValueError as exc:
                    self._alarm(str(exc))
                    return
                self._loaded,self._plan,self._step,self._fraction = source,plan,0,0.
                self._origin = tuple(j['angle'] for j in r.joints)
                self._settle_ticks = 0
                self._elapsed = 0.
        self._hold_active = False
        self._apply_runtime_interlock()
        r.r1c4_prog_status = 'RUNNING' if self._traj_mode else 'STOPPED'

    def _pendant_hold(self):
        if self._runtime_mode is OperatingMode.SIMULATION:
            r = self.get_current_robot()
            self._freeze(r)
            self._apply_runtime_interlock()
            r.r1c4_prog_status = 'HELD'
            self.statusBar().showMessage('HOLD · продолжение по START')

    def _advance(self,r):
        if not self._plan or self._loaded != self._source(r):
            self._on_mode_changed(self.mode_combo.currentIndex())
            self.statusBar().showMessage('Программа изменена. Требуется START')
            return
        q,v,linear = self._plan[self._step]
        a = self._origin
        self._elapsed += .02
        if q is None:
            self._fraction += .02/max(.02,v)
        else:
            duration = max(.25, 1.5*max(abs(x-y)/limit for x,y,limit in zip(a,q,(450,720,1300,2400))))
            scale = self.gen_ovr_slider.value()/100 * v/100
            self._fraction = min(1., self._fraction+.02*scale/duration)
            t = self._fraction**2 * (3 - 2*self._fraction)
            def interpolate(x,y):
                return tuple(u+(w-u)*t for u,w in zip(x,y))
            target = interpolate(a,q)
            if linear:
                try:
                    xyz = interpolate(self._xyz(a),self._xyz(q))
                    target = (*self._cart(xyz,'LIN')[:3],target[3])
                except ValueError as exc:
                    self._pendant_hold()
                    self._plan = []
                    self._alarm(str(exc))
                    return
            for j,value in zip(r.joints,target):
                j['target'] = value
        r.cycle_progress = 100*(self._step+min(1,self._fraction))/len(self._plan)
        if self._fraction < 1:
            return
        if q is not None:
            if any(abs(j['angle']-x) > .25 for j,x in zip(r.joints,q)):
                self._settle_ticks += 1
                if self._settle_ticks > 250:
                    self._pendant_hold()
                    self._plan = []
                    self._alarm('SIM-111 · Позиция не достигнута за 5 секунд')
                return
            self._settle_ticks = 0
            self._origin = q
        self._step += 1
        self._fraction = 0.
        if self._step == len(self._plan):
            r.cycles_done += 1
            r.cycle_time_avg += (self._elapsed-r.cycle_time_avg)/r.cycles_done
            r.logs.append(f'[{datetime.now():%H:%M:%S}] INFO: Завершён цикл {r.cycles_done} за {self._elapsed:.2f} с')
            self._on_mode_changed(self.mode_combo.currentIndex())
            self.statusBar().showMessage('Цикл завершён. Повтор по START')
        elif self.single_step.isChecked():
            self._pendant_hold()


    def _pdl2_save(self):
        path, _ = QFileDialog.getSaveFileName(self, 'Сохранить PDL2 программу',
                                              'program.pdl', 'PDL2 (*.pdl);;Текст (*.txt);;Все файлы (*.*)')
        if not path: return
        try:
            with open(path, 'w', encoding='utf-8') as f:
                f.write(self.pdl2_editor.toPlainText())
            self.statusBar().showMessage(f'PDL2 программа сохранена: {path}')
        except Exception as e:
            QMessageBox.critical(self, 'Ошибка сохранения', str(e))

    def _pdl2_load(self):
        path, _ = QFileDialog.getOpenFileName(self, 'Открыть PDL2 программу',
                                              '', 'PDL2 (*.pdl);;Текст (*.txt);;Все файлы (*.*)')
        if not path: return
        try:
            with open(path, encoding='utf-8-sig') as f:
                self.pdl2_editor.setPlainText(f.read())
            self.mode_combo.setCurrentIndex(2)
            self._on_mode_changed(2)
            self.statusBar().showMessage(self.pdl2_console.toPlainText())
        except Exception as e:
            QMessageBox.critical(self, 'Ошибка загрузки', str(e))

    def _util_browse(self):
        path, _ = QFileDialog.getOpenFileName(self, 'Открыть файл утилиты winR1C-4',
                                              '', 'PDL2 (*.pdl);;Текст (*.txt);;Лог (*.log);;CSV (*.csv);;JSON (*.json);;Все файлы (*.*)')
        if path:
            self.util_path_edit.setText(path)

    def _util_view(self):
        path = self.util_path_edit.text().strip()
        if not path:
            QMessageBox.information(self, 'Просмотр утилиты', 'Сначала выберите файл.')
            return
        try:
            with open(path, encoding='utf-8') as f:
                self.util_view.setPlainText(f.read())
            self.statusBar().showMessage(f'Файл утилиты загружен: {path}')
        except Exception as e:
            QMessageBox.critical(self, 'Ошибка чтения файла', str(e))

    # ---------------- СТРАНИЦА 4: ПРОГРЕСС И R1C-4 ДИАГНОСТИКА ----------------
    def _page_pendant(self):
        """Пульт R1C-4: режим управления, ручной jog, E-Stop, диагностика."""
        page = QWidget()
        lay = QVBoxLayout(page)
        lay.setContentsMargins(16, 14, 16, 14)
        lay.setSpacing(12)
        
        top = QHBoxLayout()
        top.addWidget(self._page_title('🎮', 'Пульт R1C-4 — управление и диагностика'))
        top.addStretch()
        lay.addLayout(top)
        
        # === ПЛАШКА РЕЖИМА + E-STOP ===
        mode_row = QHBoxLayout()
        mode_row.setSpacing(12)
        mode_row.addWidget(QLabel('Режим управления:'))
        self.mode_combo = QComboBox()
        self.mode_combo.addItems(['Manual','Траектория по точкам','Траектория из файла'])
        self.mode_combo.currentIndexChanged.connect(self._on_mode_changed)
        self.mode_combo.setMinimumWidth(220)
        mode_row.addWidget(self.mode_combo)

        mode_row.addWidget(QLabel('Источник:'))
        self.runtime_mode_combo = QComboBox()
        self.runtime_mode_combo.addItems([
            'SIMULATION',
            'REAL ROBOT (READ-ONLY)',
            'REAL ROBOT (LIVE SYNC — LOCKED)',
        ])
        self.runtime_mode_combo.currentIndexChanged.connect(self._on_runtime_mode_changed)
        self.runtime_mode_combo.setToolTip(
            'SIMULATION: пульт управляет MuJoCo. REAL ROBOT: только чтение /joint_states; '
            'физические команды отключены.'
        )
        mode_row.addWidget(self.runtime_mode_combo)
        
        # E-STOP кнопка (крупная, красная, РАБОТАЕТ)
        mode_row.addStretch()
        self.estop_btn = QPushButton('⏹  E-STOP')
        self.estop_btn.setFixedSize(140, 60)
        self.estop_btn.setStyleSheet(
            'background-color: %s; color: white; border: 3px solid #8B0000; '
            'border-radius: 8px; font-size: 16px; font-weight: bold;'
            % self.colors['err'].name())
        self.estop_btn.setToolTip('Экстренный стоп: останавливает симуляцию и зажимает тормоза Y3/Y4')
        self.estop_btn.clicked.connect(self._pendant_estop)
        mode_row.addWidget(self.estop_btn)
        # Кнопка RESET (сброс E-Stop)
        self.estop_reset_btn = QPushButton('🔄 RESET')
        self.estop_reset_btn.setFixedSize(90, 60)
        self.estop_reset_btn.setStyleSheet(
            'background-color: %s; color: #14181F; border: 2px solid %s; '
            'border-radius: 8px; font-size: 12px; font-weight: bold;'
            % (self.colors['ok'].name(), self.colors['border'].name()))
        self.estop_reset_btn.setToolTip('Сброс аварии без запуска')
        self.estop_reset_btn.clicked.connect(self._pendant_estop_reset)
        mode_row.addWidget(self.estop_reset_btn)
        lay.addLayout(mode_row)
        
        self.runtime_status_lbl = QLabel()
        self.r1c4_prog_lbl = QLabel('STOPPED')
        # === JOG-КНОПКИ (по образцу TP5: стрелки + «+»/«−», без джойстиков) ===
        self.jog_grp = QGroupBox('Ручное управление (JOG — кнопки +/−, только в MANUAL)')
        jog_lay = QGridLayout(self.jog_grp)
        jog_lay.setSpacing(4)
        self.pendant_sliders = {}  #保留兼容性 (для sim_tick)
        self.pendant_slider_labels = {}
        self.pendant_jog_edits = {}
        self.pendant_jog_values = {}  # внутренние значения -10000..10000
        for col, jname in enumerate(['J1', 'J2', 'J3', 'J4']):
            # Заголовок
            unit = 'мм' if jname == 'J3' else '°'
            lbl = QLabel(f'{jname} ({unit}):')
            lbl.setStyleSheet('font-weight: bold; font-size: 11px;')
            lbl.setAlignment(Qt.AlignCenter)
            jog_lay.addWidget(lbl, 0, col * 3, 1, 3)
            # Кнопка «−»
            btn_minus = QPushButton('−')
            btn_minus.setFixedSize(36, 36)
            btn_minus.setStyleSheet('font-size: 16px; font-weight: bold;')
            btn_minus.setAutoRepeat(True)
            btn_minus.setAutoRepeatInterval(50)
            btn_minus.clicked.connect(lambda _, n=jname: self._jog_decrement(n))
            jog_lay.addWidget(btn_minus, 1, col * 3)
            # Значение — редактируемая ячейка; Enter/выход применяет число.
            val_edit = QLineEdit('0.0')
            val_edit.setAlignment(Qt.AlignCenter)
            val_edit.setStyleSheet(f'color: {self.colors["accent"].name()}; font-weight: bold; font-size: 10px;')
            val_edit.setMinimumWidth(70)
            val_edit.setPlaceholderText('значение')
            val_edit.editingFinished.connect(
                lambda n=jname, edit=val_edit: self._on_joint_edit_finished(n, edit)
            )
            jog_lay.addWidget(val_edit, 1, col * 3 + 1)
            # Кнопка «+»
            btn_plus = QPushButton('+')
            btn_plus.setFixedSize(36, 36)
            btn_plus.setStyleSheet('font-size: 16px; font-weight: bold;')
            btn_plus.setAutoRepeat(True)
            btn_plus.setAutoRepeatInterval(50)
            btn_plus.clicked.connect(lambda _, n=jname: self._jog_increment(n))
            jog_lay.addWidget(btn_plus, 1, col * 3 + 2)
            # Кэш для совместимости с sim_tick (обновляется через кнопки)
            self.pendant_sliders[jname] = btn_plus  # заглушка (hasattr проверка)
            self.pendant_slider_labels[jname] = val_edit
            self.pendant_jog_edits[jname] = val_edit
            self.pendant_jog_values[jname] = 0
        lay.addWidget(self.jog_grp)

        # === MOTION PAGE (по образцу TP5) — Override, COORD, ARM position ===
        motion_row = QHBoxLayout()
        motion_row.setSpacing(8)
        # Override (GenOVR) — как в TP5 Status bar
        motion_row.addWidget(QLabel('GenOVR:'))
        self.gen_ovr_slider = QSlider(Qt.Horizontal)
        self.gen_ovr_slider.setMinimum(1)
        self.gen_ovr_slider.setMaximum(100)
        self.gen_ovr_slider.setValue(100)
        self.gen_ovr_slider.setFixedWidth(120)
        self.gen_ovr_lbl = QLabel('100%')
        self.gen_ovr_lbl.setStyleSheet('font-weight: bold;')
        self.gen_ovr_slider.valueChanged.connect(lambda v: self.gen_ovr_lbl.setText(f'{v}%'))
        motion_row.addWidget(self.gen_ovr_slider)
        motion_row.addWidget(self.gen_ovr_lbl)
        self.gen_ovr_slider.setToolTip('General Override · коэффициент скорости программы и JOG')
        self.drive = QPushButton('● DRIVE ON')
        self.drive.setCheckable(True)
        self.drive.setChecked(True)
        self.drive.toggled.connect(self._drive_change)
        motion_row.addWidget(self.drive)
        self.single_step = QCheckBox('Шаг')
        self.single_step.setToolTip('Одна команда или точка на каждое нажатие START')
        motion_row.addWidget(self.single_step)
        motion_row.addWidget(self.r1c4_prog_lbl)
        load = QPushButton('Открыть .pdl')
        load.clicked.connect(self._pdl2_load)
        motion_row.addWidget(load)
        # START / HOLD buttons (как в TP5)
        motion_row.addStretch()
        self.start_btn = QPushButton('▶ START')
        self.start_btn.setFixedSize(80, 36)
        self.start_btn.setStyleSheet('background-color: %s; color: white; border: none; border-radius: 6px; font-weight: bold;'
                                     % self.colors['ok'].name())
        self.start_btn.clicked.connect(self._pendant_start)
        motion_row.addWidget(self.start_btn)
        self.hold_btn = QPushButton('⏸ HOLD')
        self.hold_btn.setFixedSize(80, 36)
        self.hold_btn.setStyleSheet('background-color: %s; color: #14181F; border: none; border-radius: 6px; font-weight: bold;'
                                     % self.colors['warn'].name())
        self.hold_btn.clicked.connect(self._pendant_hold)
        motion_row.addWidget(self.hold_btn)
        lay.addLayout(motion_row)

        # === ARM POSITION (по образцу TP5 Motion Page Basic) ===
        pos_grp = QGroupBox('Текущее положение рабочего органа')
        pos_lay = QGridLayout(pos_grp)
        pos_lay.setSpacing(4)
        self.arm_pos_labels = {}
        labels = ['X', 'Y', 'Z', 'A', 'E', 'R', 'J1', 'J2', 'J3', 'J4']
        for i, lbl in enumerate(labels):
            row, col = i // 5, i % 5
            pos_lay.addWidget(QLabel(f'{lbl}:'), row, col * 2)
            val_lbl = QLabel('---')
            val_lbl.setStyleSheet('font-weight: bold; font-family: Consolas;')
            pos_lay.addWidget(val_lbl, row, col * 2 + 1)
            self.arm_pos_labels[lbl] = val_lbl
        lay.addWidget(pos_grp)
        
        # === ДАННЫЕ ОСЕЙ + I/O ===
        mid_split = QHBoxLayout()
        
        # Таблица осей
        axis_grp = QGroupBox('Данные осей и приводов (PDL2 переменные)')
        axis_lay = QVBoxLayout(axis_grp)
        self.axis_table = QTableWidget(0, 5)
        self.axis_table.setHorizontalHeaderLabels(['Ось', 'Позиция (°/мм)', 'Скорость', 'Ток (А)', 'Темп (°C)'])
        self.axis_table.verticalHeader().setVisible(False)
        self.axis_table.setEditTriggers(QTableWidget.NoEditTriggers)
        axis_lay.addWidget(self.axis_table)
        mid_split.addWidget(axis_grp, 3)
        
        self.axis_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.axis_table.setMinimumHeight(160)
        lay.addLayout(mid_split)
        
        # === СЧЕТЧИКИ + АВАРИИ ===
        low = QHBoxLayout()
        low.setSpacing(12)
        stats = QGroupBox('Производственные счетчики')
        sl = QGridLayout(stats)
        self.stat_vals = {}
        stat_rows = [('Циклов выполнено', 'cycles_done', ''), ('Среднее время цикла', 'cycle_time_avg', ' с'), ('Аптайм', 'uptime_h', ' ч'), ('Ошибок за смену', 'errors_shift', '')]
        for i, (k, attr, fmt) in enumerate(stat_rows):
            sl.addWidget(QLabel(k), i, 0)
            lab = QLabel('-'); lab.setStyleSheet('font-weight: bold;')
            sl.addWidget(lab, i, 1)
            self.stat_vals[attr] = lab
        low.addWidget(stats, 1)
        
        errg = QGroupBox('Активные аварии и архив (Alarms)')
        el = QVBoxLayout(errg)
        self.err_tree = QTreeWidget()
        self.err_tree.setHeaderHidden(True)
        el.addWidget(self.err_tree)
        row = QHBoxLayout()
        b1 = QPushButton('🗑 Очистить'); b1.clicked.connect(self.clear_errors)
        b2 = QPushButton('📤 Экспорт'); b2.clicked.connect(self.export_errors)
        row.addWidget(b1); row.addWidget(b2); row.addStretch()
        el.addLayout(row)
        low.addWidget(errg, 2)
        lay.addLayout(low, 2)
        return page

    def _on_runtime_mode_changed(self, idx):
        """Select source and apply a fail-closed interlock outside Simulation."""
        if idx == 0:
            self._runtime_mode = OperatingMode.SIMULATION
            self.control_arbiter.set_mode(OperatingMode.SIMULATION, owner='pendant')
            self.ros_state_worker.stop()
            self._on_mode_changed(self.mode_combo.currentIndex())
        elif idx == 1:
            self._runtime_mode = OperatingMode.REAL_READ_ONLY
            self.control_arbiter.set_mode(OperatingMode.REAL_READ_ONLY, owner='ros2')
            self.control_arbiter.set_estop(False)
            self.ros_state_worker.start()
            self._hold_active = True
            self.runtime_status_lbl.setText('REAL ROBOT / READ-ONLY / awaiting /joint_states')
            self.drive.setChecked(False)
        else:
            self._runtime_mode = OperatingMode.REAL_LIVE_SYNC
            self.control_arbiter.set_mode(OperatingMode.REAL_LIVE_SYNC, owner='live_sync')
            self.control_arbiter.set_estop(False)
            self.ros_state_worker.start()
            self._hold_active = True
            self.runtime_status_lbl.setText(
                'REAL ROBOT / LIVE SYNC / LOCKED — adapter and safety chain required'
            )
            self.drive.setChecked(False)
        self._apply_runtime_interlock()
        self.st_sync.setText(('MuJoCo · симуляция','ROS 2 · чтение','Live Sync · заблокирован')[idx])

    def _apply_runtime_interlock(self):
        """Lock all command widgets unless the source is local Simulation."""
        simulation = self._runtime_mode is OperatingMode.SIMULATION
        # The runtime selector is a source selector, not a motion command.  It
        # must remain enabled so the operator can leave Read Only/Live Sync.
        if hasattr(self, 'mode_combo'):
            self.mode_combo.setEnabled(simulation)
        self.jog_grp.setEnabled(simulation and self._manual_mode and not self._hold_active)
        for name in ('start_btn','hold_btn','gen_ovr_slider','drive',
                     'estop_btn', 'estop_reset_btn'):
            widget = getattr(self, name, None)
            if widget is not None:
                widget.setEnabled(simulation)
        r = self.get_current_robot()
        self.drive.setEnabled(simulation and bool(r and r.r1c4_estop))


    def _on_ros_joint_state(self, snapshot):
        self._ros_snapshot = snapshot

    def _update_pendant_runtime_status(self):
        if not hasattr(self, 'runtime_status_lbl'):
            return
        snap = self.control_arbiter.snapshot()
        self.runtime_status_lbl.setText(
            f"{snap['mode'].value.upper()} / servo={'ON' if snap['servo_on'] else 'OFF'} / "
            f"E-stop={'ACTIVE' if snap['estop'] else 'RESET'}"
        )


    def _jog_increment(self, name):
        """Увеличить положение сустава на один целый шаг."""
        if self._runtime_mode is not OperatingMode.SIMULATION or not getattr(self, '_manual_mode', False) or self._hold_active:
            return
        r = self.get_current_robot()
        if r is None:
            return
        for j in r.joints:
            if j['name'] == name:
                base = j.get('target', j['angle'])
                new_val = min(j['max'], math.floor(base + 0.5) + 1.0)
                j['target'] = new_val
                if not self._physics_enabled:
                    j['angle'] = new_val
                self._update_jog_label(name, new_val)
                return


    def _jog_decrement(self, name):
        """Уменьшить положение сустава на один целый шаг."""
        if self._runtime_mode is not OperatingMode.SIMULATION or not getattr(self, '_manual_mode', False) or self._hold_active:
            return
        r = self.get_current_robot()
        if r is None:
            return
        for j in r.joints:
            if j['name'] == name:
                base = j.get('target', j['angle'])
                new_val = max(j['min'], math.ceil(base - 0.5) - 1.0)
                j['target'] = new_val
                if not self._physics_enabled:
                    j['angle'] = new_val
                self._update_jog_label(name, new_val)
                return



    def _update_jog_label(self, name, value):
        """Обновить редактируемое поле JOG, не затирая ввод в процессе."""
        edit = self.pendant_jog_edits.get(name)
        if edit is None or edit.hasFocus():
            return
        edit.setText(f'{value:.1f}')

    def _on_joint_edit_finished(self, name, edit):
        """Применить значение, введённое оператором в ячейку J1..J4."""
        if self._runtime_mode is not OperatingMode.SIMULATION or not getattr(self, '_manual_mode', False) or self._hold_active:
            return
        r = self.get_current_robot()
        if r is None:
            return
        text = edit.text().strip().replace(',', '.')
        try:
            value = float(text)
        except ValueError:
            self.statusBar().showMessage(f'{name}: введите число')
            for j in r.joints:
                if j['name'] == name:
                    edit.setText(f'{j["angle"]:.1f}')
                    return
            return
        for j in r.joints:
            if j['name'] != name:
                continue
            if not j['min'] <= value <= j['max']:
                self._alarm(f"SIM-101 · {name}: {value}, допустимо {j['min']}…{j['max']}")
                edit.setText(str(j['angle']))
                return
            j['target'] = value
            if not self._physics_enabled:
                j['angle'] = value
            edit.setText(f'{value:.1f}')
            unit = 'мм' if j['kind'] == 'lin' else '°'
            self.statusBar().showMessage(f'{name}: установлено {value:.1f} {unit}')
            return


    def _pendant_estop(self):
        """Simulation E-stop: latch alarm and freeze targets without fake hardware I/O."""
        if self._runtime_mode is not OperatingMode.SIMULATION:
            return
        r = self.get_current_robot()
        if r is None: return
        if getattr(self,'_latched',False):
            self._latched = False
            self.estop_btn.setText('E-STOP')
            self.statusBar().showMessage('Кнопка отпущена. Нажмите RESET')
            return
        r.r1c4_estop = False
        self.control_arbiter.set_estop(True)
        self._freeze(r)
        self.drive.setChecked(False)
        self._plan = []
        self._alarm('SIM-001 · E-STOP')
        r.status = 'E-STOP АКТИВЕН'
        r.r1c4_prog_status = 'STOPPED'
        r.logs.append(f'[{datetime.now().strftime("%H:%M:%S")}] E-STOP: нажат на пульте R1C-4')
        self.estop_btn.setStyleSheet(
            'background-color: #8B0000; color: white; border: 3px solid #FF0000; '
            'border-radius: 8px; font-size: 16px; font-weight: bold;')
        self.estop_btn.setText('Отжать E-STOP')
        self._latched = True
        self._apply_runtime_interlock()
        self.statusBar().showMessage('Отожмите E-STOP, затем нажмите RESET')
        if hasattr(self, 'scada_schema'): self.scada_schema.update()

    def _pendant_estop_reset(self):
        """RESET clears the local alarm; START is still required to resume a cycle."""
        if self._runtime_mode is not OperatingMode.SIMULATION:
            return
        r = self.get_current_robot()
        if r is None: return
        if getattr(self,'_latched',False):
            self.statusBar().showMessage('Сначала отожмите E-STOP')
            return
        r.r1c4_estop = True
        self.control_arbiter.set_estop(False)
        self.clear_errors()
        self._on_mode_changed(self.mode_combo.currentIndex())
        r.status = 'Готов к запуску'
        r.r1c4_prog_status = 'STOPPED'
        r.logs.append(f'[{datetime.now().strftime("%H:%M:%S")}] E-STOP: сброшен оператором')
        self.estop_btn.setStyleSheet(
            'background-color: %s; color: white; border: 3px solid #8B0000; '
            'border-radius: 8px; font-size: 16px; font-weight: bold;'
            % self.colors['err'].name())
        self.estop_btn.setText('⏹ E-STOP')
        self.statusBar().showMessage('RESET · проверьте DRIVE ON, затем нажмите START')
        if hasattr(self, 'scada_schema'): self.scada_schema.update()


    def _fill_error_tree(self, robot):
        self.err_tree.clear()
        arch = QTreeWidgetItem(self.err_tree,[f'Архив ({len(robot.archive)})'])
        for a in reversed(robot.archive):
            QTreeWidgetItem(arch,[f"{a['time']}  {a['code']}  {a['msg']}"])
        if not robot.r1c4_alarms:
            warns = QTreeWidgetItem(self.err_tree)
            warns.setText(0, '⚠️ Активных аварий нет')
            warns.setForeground(0, self.colors['ok'])
            return
            
        errs = QTreeWidgetItem(self.err_tree)
        errs.setText(0, f'⛔ Активные ошибки ({len(robot.r1c4_alarms)})')
        errs.setExpanded(True)
        for alarm in robot.r1c4_alarms:
            ch = QTreeWidgetItem(errs)
            ch.setText(0, f"[{alarm['time']}] Код: {alarm['code']} | {alarm['msg']}")
            ch.setForeground(0, self.colors['err'])

    # ---------------- СТРАНИЦА 5: ЖУРНАЛ ----------------
    def _page_logs(self):
        page = QWidget()
        lay = QVBoxLayout(page)
        lay.setContentsMargins(16, 14, 16, 14)
        lay.setSpacing(10)
        top = QHBoxLayout()
        self.log_title = self._page_title('📋', 'Журнал событий')
        top.addWidget(self.log_title)
        top.addStretch()
        top.addWidget(QLabel('Фильтр:'))
        self.log_filter = QComboBox()
        self.log_filter.addItems(['Все', 'INFO', 'WARN', 'ERROR'])
        self.log_filter.currentTextChanged.connect(self._render_logs)
        top.addWidget(self.log_filter)
        lay.addLayout(top)
        self.log_view = QTextEdit()
        self.log_view.setReadOnly(True)
        lay.addWidget(self.log_view, 1)
        row = QHBoxLayout()
        b1 = QPushButton('🗑 Очистить журнал'); b1.clicked.connect(self.clear_logs)
        b2 = QPushButton('📤 Экспорт журнала'); b2.clicked.connect(self.export_logs)
        row.addWidget(b1); row.addWidget(b2); row.addStretch()
        lay.addLayout(row)
        return page


    def _make_bottom_bar(self):
        bar = self.statusBar()
        self.st_status = QLabel('🟢 ОНЛАЙН')
        self.st_sync = QLabel('MuJoCo · симуляция')
        self.st_batt = QLabel('🔋 87 %')
        self.st_clock = QLabel('v3.4.0 | --:--:--')
        for wdg in (self.st_status, self.st_sync, self.st_batt, self.st_clock):
            wdg.setStyleSheet('color: %s; font-weight: bold; font-size: 11px; padding: 0 10px;' % self.colors['text'].name())
            bar.addPermanentWidget(wdg)

    def _create_menu(self):
        mb = self.menuBar()
        m = mb.addMenu('Файл')
        for text, slot in (('Новый робот', self.add_new_robot), ('Открыть проект', self.open_project), ('Сохранить проект', self.save_project), (None, None), ('Выход', self.close)):
            if text is None: m.addSeparator(); continue
            a = QAction(text, self); a.triggered.connect(slot); m.addAction(a)
        m2 = mb.addMenu('Робот')
        a = QAction('Экстренный стоп', self); a.triggered.connect(self.emergency_stop); m2.addAction(a)
        m3 = mb.addMenu('Вид')
        a = QAction('Переключить тему', self); a.triggered.connect(self.toggle_theme); m3.addAction(a)
        a = QAction('Открепить текущую вкладку', self); a.triggered.connect(self._detach_current_tab); m3.addAction(a)
        a = QAction('Закрыть все откреплённые окна', self); a.triggered.connect(self._close_all_detached); m3.addAction(a)

    def _detach_current_tab(self):
        idx = self.nav_bar.currentIndex()
        if idx < 0:
            return
        page = self.nav_bar.widget(idx)
        label = self.nav_bar.tabText(idx)

        if page is self.page_overview:
            QMessageBox.warning(
                self, 'Открепление недоступно',
                'Вкладка «🧊 Обзор 3D» не может быть откреплена (ограничение OpenGL context).'
            )
            return

        # Удаляем вкладку (виджет при этом не удаляется, а просто отвязывается)
        self.nav_bar.removeTab(idx)

        win = DetachedWindow(label, page, self, return_callback=self._reattach_page)
        win.resize(1100, 750)
        win.show()
        self._detached_windows.append(win)
        self.statusBar().showMessage(f'Вкладка «{label}» откреплена в отдельное окно')

    def _reattach_page(self, page, label):
        # Вычисляем правильный индекс вставки по эталонному списку self._all_pages
        target_order = [p for _, p in self._all_pages]
        my_pos = target_order.index(page) if page in target_order else len(target_order)

        insert_idx = 0
        for i in range(self.nav_bar.count()):
            existing_page = self.nav_bar.widget(i)
            if existing_page in target_order and target_order.index(existing_page) < my_pos:
                insert_idx += 1

        self.nav_bar.insertTab(insert_idx, page, label)
        self.nav_bar.setCurrentIndex(insert_idx)
        self._detached_windows = [w for w in self._detached_windows if w.page_widget is not page]
        self.statusBar().showMessage(f'Вкладка «{label}» возвращена')


    def _close_all_detached(self):
        """Закрыть все откреплённые окна (вернуть вкладки)."""
        for w in list(self._detached_windows):
            w.close_window()
        self._detached_windows.clear()

    def apply_theme(self):
        self.colors = DARK if self.dark_mode else LIGHT
        c = self.colors
        css_map = {k: v.name() for k, v in c.items()}
        QApplication.instance().setStyleSheet(BASE_CSS.substitute(**css_map))
        self.header.setStyleSheet('QFrame { background-color: %s; border: 1px solid %s; border-radius: 12px; }' % (c['panel'].name(), c['border'].name()))
        self.header_sub.setStyleSheet('color: %s; font-size: 10px; background: transparent;' % c['dim'].name())
        self.theme_btn.setText('🌙 Тёмная тема' if not self.dark_mode else '☀️ Светлая тема')
        self.theme_btn.setStyleSheet('background-color: %s; color: #14181F; border: none;' % c['accent'].name())
        # Навигация теперь в верхней строке (QTabWidget вместо QListWidget)
        self.nav_bar.setStyleSheet("""
            QTabWidget::pane { border: 1px solid %s; border-radius: 8px; background-color: %s; }
            QTabBar::tab { padding: 6px 16px; margin: 2px; border-radius: 6px; color: %s; }
            QTabBar::tab:selected { background-color: %s; color: #14181F; font-weight: bold; }
            QTabBar::tab:hover { background-color: %s; }
        """ % (c['border'].name(), c['panel'].name(), c['text'].name(), c['accent'].name(), c['card2'].name()))
        # ComboBox роботов убран — используем только COMAU Rebel-S6
        self.ov_type.setStyleSheet('background-color: %s; color: #14181F; border-radius: 10px; padding: 3px 12px; font-weight: bold;' % c['accent2'].name())
        self.viol_label.setStyleSheet(f'color: {c["ok"].name()}; padding: 4px;')
        for canvas_name in ('traj_canvas', 'scada_schema'):
            canvas = getattr(self, canvas_name, None)
            if canvas is not None:
                canvas.colors = c
                canvas.update()
        self.refresh_all()

    def toggle_theme(self):
        self.dark_mode = not self.dark_mode
        self.apply_theme()

    def add_robot(self, name, robot_type='SCARA'):
        r = Robot(name, robot_type)
        self.robots.append(r)
        self.current_robot_index = len(self.robots) - 1
        self.refresh_all()

    def add_new_robot(self):
        """Заглушка — селектор робота убран, используется только COMAU Rebel-S6."""
        QMessageBox.information(self, 'Робот', 
            'Используется только COMAU Rebel-S6.\nСелектор робота убран из интерфейса.')

    def get_current_robot(self):
        if 0 <= self.current_robot_index < len(self.robots):
            return self.robots[self.current_robot_index]
        return None

    def on_robot_changed(self, idx):
        """Заглушка — селектор робота убран."""
        pass

    def refresh_all(self):
        r = self.get_current_robot()
        if r is None: return
        self.ov_title.setText(f'🧊  {r.name} — обзор')
        self.ov_type.setText(r.robot_type)
        self.scada_title.setText(f'📟  SCADA — внутренности: {r.name}')
        self.traj_title.setText(f'📐  Траектория и правила: {r.name}')
        self.log_title.setText(f'📋  Журнал событий: {r.name}')
        self._load_traj_table()
        self._load_rules_list()
        self._build_scada_side(r)
        self._build_alarm_strip(r)
        self._fill_error_tree(r)
        self._render_logs()
        for attr, lab in self.stat_vals.items():
            v = getattr(r, attr)
            suffix = ' с' if attr == 'cycle_time_avg' else (' ч' if attr == 'uptime_h' else '')
            lab.setText(f'{v}{suffix}')
        self.traj_canvas.update()
        if hasattr(self, 'rules_canvas'): self.rules_canvas.update()
        if hasattr(self, 'scada_schema'): self.scada_schema.update()

    def _scara_ik(self, x, y, z, L1=L1, L2=L2):
        """SCARA inverse kinematics: (x, y, z) → (J1°, J2°, J3 мм).
        
        2-link planar IK для J1, J2 (elbow-up).
        J3 = z (вертикальный ход инструмента).
        Если точка недосягаема — возвращает None.
        """
        r2 = x*x + y*y
        cos_j2 = (r2 - L1*L1 - L2*L2) / (2.0 * L1 * L2)
        if cos_j2 > 1.0 or cos_j2 < -1.0:
            return None  # точка вне досягаемости
        j2 = math.acos(cos_j2)  # elbow-up (J2 > 0)
        j1 = math.atan2(y, x) - math.atan2(L2 * math.sin(j2), L1 + L2 * math.cos(j2))
        return math.degrees(j1), math.degrees(j2), z

    def _check_singularity(self, x, y, L1=L1, L2=L2, threshold_deg=5.0):
        """Проверить, попадает ли точка (x,y) в сингулярную конфигурацию SCARA.
        
        Сингулярности SCARA:
        1. J2=0 (arm fully extended) — dist ≈ L1+L2 (outer boundary)
        2. J2=±180° (arm folded back) — dist ≈ |L1-L2| (inner boundary)
        
        threshold_deg: если |J2| < threshold или |180-|J2|| < threshold → сингулярность.
        Возвращает True если точка сингулярна.
        """
        r2 = x*x + y*y
        cos_j2 = (r2 - L1*L1 - L2*L2) / (2.0 * L1 * L2)
        if cos_j2 > 1.0 or cos_j2 < -1.0:
            return False  # недосягаема — не сингулярна
        j2_deg = abs(math.degrees(math.acos(cos_j2)))
        # Сингулярность 1: J2 ≈ 0 (полностью вытянута)
        if j2_deg < threshold_deg:
            return True
        # Сингулярность 2: J2 ≈ 180° (сложена)
        if abs(180.0 - j2_deg) < threshold_deg:
            return True
        return False

    def _detect_singular_waypoints(self):
        """Найти все waypoint-ы, попадающие в сингулярные конфигурации (#11)."""
        r = self.get_current_robot()
        if r is None: return []
        singular_wps = []
        for i, wp in enumerate(r.waypoints):
            if self._check_singularity(wp['x'], wp['y']):
                dist = math.hypot(wp['x'], wp['y'])
                singular_wps.append((i, wp, dist))
        return singular_wps


    def sim_tick(self):
        r = self.get_current_robot()
        if r is None: return
        
        # E-Stop останавливает только движение. Телеметрия должна продолжать
        # обновляться, иначе токи, температуры, шкаф и пневматика «замирают».
        runtime_snapshot = self.control_arbiter.snapshot()
        real_read_only = runtime_snapshot['mode'] is OperatingMode.REAL_READ_ONLY
        live_sync = runtime_snapshot['mode'] is OperatingMode.REAL_LIVE_SYNC
        motion_enabled = (
            runtime_snapshot['mode'] is OperatingMode.SIMULATION
            and bool(r.r1c4_estop) and self.drive.isChecked()
            and not self._hold_active
        )
        if real_read_only:
            ros_snapshot = self.ros_state_worker.latest
            if ros_snapshot:
                by_name = {name: pos for name, pos in zip(ros_snapshot.names, ros_snapshot.positions)}
                for j in r.joints:
                    if j['name'] not in by_name:
                        continue
                    value = by_name[j['name']]
                    # ROS JointState uses radians for revolute joints and metres
                    # for prismatic joints; the pendant model uses deg/mm.
                    value = value * 1000.0 if j['kind'] == 'lin' else math.degrees(value)
                    j['angle'] = max(j['min'], min(j['max'], value))
                    j['target'] = j['angle']
                    if r.joints.index(j) < len(r.r1c4_axes):
                        axis = r.r1c4_axes[r.joints.index(j)]
                        axis['pos'] = j['angle']
                        axis['speed'] = 0.0
            r.status = 'READ-ONLY: ожидание /joint_states' if not ros_snapshot else 'READ-ONLY: ROS 2 telemetry'
            self._update_status_panels(r)
        elif live_sync:
            # Feedback may still update the twin, but no command path is
            # enabled until a reviewed transport adapter is attached.
            ros_snapshot = self.ros_state_worker.latest
            if ros_snapshot:
                by_name = {name: pos for name, pos in zip(ros_snapshot.names, ros_snapshot.positions)}
                for j in r.joints:
                    if j['name'] not in by_name:
                        continue
                    value = by_name[j['name']]
                    value = value * 1000.0 if j['kind'] == 'lin' else math.degrees(value)
                    j['angle'] = max(j['min'], min(j['max'], value))
                    j['target'] = j['angle']
                    if r.joints.index(j) < len(r.r1c4_axes):
                        r.r1c4_axes[r.joints.index(j)]['pos'] = j['angle']
                        r.r1c4_axes[r.joints.index(j)]['speed'] = 0.0
            r.status = 'LIVE SYNC: LOCKED / feedback only'
            self._update_status_panels(r)
        elif not motion_enabled:
            self._update_status_panels(r)
        
        speed = self.gen_ovr_slider.value()/100
        # 20 мс таймер → scale = 20/80 = 0.25; инкремент = 0.06 * speed * 4 * 0.25 = 0.06 * speed
        self.sim_t += 0.06 * speed * 4 * 0.25
        t = self.sim_t
        
        if real_read_only or live_sync:
            pass
        elif not motion_enabled:
            pass
        elif self._traj_mode:
            self._advance(r)
            motion_enabled = not self._hold_active

        # Состояние покоя: в MANUAL/HOLD при совпадении target и фактической
        # позиции робот не движется, поэтому датчики должны удерживать значения.
        target_delta = [
            abs(j.get('target', j['angle']) - j['angle']) for j in r.joints
        ]
        axis_speed = [abs(ax.get('speed', 0.0)) for ax in r.r1c4_axes]
        self._robot_stationary = (
            not motion_enabled
            or (self._manual_mode and max(target_delta, default=0.0) < 0.05
                and max(axis_speed, default=0.0) < 0.1)
            or (r.r1c4_prog_status in ('HELD', 'STOPPED')
                and max(target_delta, default=0.0) < 0.05)
        )

        # 2. Если включена физика MuJoCo — пропускаем целевые углы через физический движок
        if real_read_only or live_sync:
            # Never synthesize drive current, temperature, load or pneumatic
            # state over a real-robot feedback mode.
            pass
        elif motion_enabled and self._physics_enabled and self.physics.available and self.physics.connected:
            target_rad = [
                (j.get('target', j['angle']) / 1000.0 if j['kind'] == 'lin'
                 else math.radians(j.get('target', j['angle'])))
                for j in r.joints
            ]
            if self._manual_mode:
                for i,rate in enumerate((450,720,1.3,2400)):
                    step = .02*speed*(rate if i==2 else math.radians(rate))
                    current = self.physics.data.ctrl[i]
                    target_rad[i] = min(current+step,max(current-step,target_rad[i]))
            self.physics.set_target_positions(target_rad)
            positions, velocities = self.physics.step(self.physics.PHYSICS_SUBSTEPS)

            for i, j in enumerate(r.joints):
                if i < len(positions):
                    raw = positions[i] * 1000.0 if j['kind'] == 'lin' else math.degrees(positions[i])
                    j['angle'] = max(j['min'], min(j['max'], raw))
                    r.r1c4_axes[i]['pos'] = j['angle']
                    if j['kind'] == 'lin':
                        r.r1c4_axes[i]['speed'] = abs(velocities[i] * 1000.0)  # м/с → мм/с
                    else:
                        r.r1c4_axes[i]['speed'] = abs(math.degrees(velocities[i]))
                    # Position actuator stores its target in data.ctrl.  The
                    # actual bounded actuator effort is data.actuator_force.
                    # This remains a simulation estimate, not live current.
                    rated_curr = [5.7, 3.1, 1.4, 1.4][i]
                    actuator_effort = abs(self.physics.data.actuator_force[i])
                    torque_ratio = min(1.0, actuator_effort / self.physics.MOTOR_FORCES[i])
                    r.r1c4_axes[i]['curr'] = round(0.3 + torque_ratio * rated_curr, 2)
                    j['load'] = max(5, min(95, torque_ratio * 65.0))
                    if self._robot_stationary:
                        j.setdefault('rest_temp', float(j['temp']))
                        j['temp'] = j['rest_temp']
                    else:
                        j['temp'] = 34 + 3 * abs(math.sin(t * 0.1 + i)) + random.uniform(-0.2, 0.2)
                    r.r1c4_axes[i]['temp'] = j['temp']

        else:
            # Робот стоит. Значения фиксированы, чтобы неподвижный робот не
            # «рандомился» на экране.
            for i, j in enumerate(r.joints):
                j.setdefault('rest_load', max(2.0, min(97.0, j['load'])))
                j.setdefault('rest_temp', float(j['temp']))
                j['load'] = j['rest_load']
                j['temp'] = j['rest_temp']
                r.r1c4_axes[i]['pos'] = j['angle']
                r.r1c4_axes[i]['speed'] = 0.0
                r.r1c4_axes[i]['curr'] = max(0.2, j['load'] / 10.0)
                r.r1c4_axes[i]['temp'] = j['temp']

        # 3. Прямая кинематика TCP по фактическим углам j['angle']
        a1 = math.radians(r.joints[0]['angle'])
        a2 = math.radians(r.joints[1]['angle'])
        r.tcp['x'] = L1 * math.cos(a1) + L2 * math.cos(a1 + a2)
        r.tcp['y'] = L1 * math.sin(a1) + L2 * math.sin(a1 + a2)
        r.tcp['z'] = r.joints[2]['angle'] if len(r.joints) > 2 else 0

        
        if not self._robot_stationary:

            r.vacuum = max(0, 4.8 + 0.6 * math.sin(t * 0.9) + random.uniform(-0.1, 0.1))
            r.current_a = max(0.5, 3.4 + 1.2 * math.sin(t * 0.7) + random.uniform(-0.2, 0.2))
        else:
            r.vacuum = getattr(r, 'rest_vacuum', r.vacuum)
            r.current_a = getattr(r, 'rest_current_a', r.current_a)
            r.rest_vacuum = r.vacuum
            r.rest_current_a = r.current_a

        # Энергия интегрируется независимо от того, открыта ли вкладка.
        if not (real_read_only or live_sync):
            self._update_energy_monitor(r, 0.02)
        

            
        # Статус R1C-4
        crit = any(j['load'] >= 88 for j in r.joints)
        warn = any(j['load'] >= 70 or j['temp'] > 40 for j in r.joints)
        
        if real_read_only:
            r.status = 'READ-ONLY: ROS 2 telemetry' if self.ros_state_worker.latest else 'READ-ONLY: ожидание /joint_states'
            r.r1c4_prog_status = 'FEEDBACK ONLY'
            col = self.colors['accent']
        elif live_sync:
            r.status = 'LIVE SYNC: LOCKED / feedback only'
            r.r1c4_prog_status = 'FEEDBACK ONLY'
            col = self.colors['accent']
        elif not r.r1c4_estop:
            r.status = 'E-STOP АКТИВЕН'
            r.r1c4_prog_status = 'STOPPED'
            col = self.colors['err']
        else:
            r.status = 'Перегрузка!' if crit else r.r1c4_mode+' · '+r.r1c4_prog_status
            col = self.colors['err'] if crit else (self.colors['warn'] if warn else self.colors['ok'])
            
        self.ov_status.setText(f'● {r.status}')
        self.ov_status.setStyleSheet(f'color: {col.name()}; font-weight: bold;')
        if hasattr(self, 'st_status'):
            self.st_status.setText('🔴 E-STOP' if not r.r1c4_estop else ('🔴 ПЕРЕГРУЗКА' if crit else '🟢 ОНЛАЙН'))
            self.st_status.setStyleSheet(f'color: {col.name()}; font-weight: bold; font-size: 11px; padding: 0 10px;')
            self.st_batt.setText(f'🔋 {r.battery:.0f} %')
        
        # Обновление UI R1C-4

        self.r1c4_prog_lbl.setText(f'Программа: {r.r1c4_prog_status}')
        self.r1c4_prog_lbl.setStyleSheet(f'font-weight: bold; font-size: 13px; color: {self.colors["accent"].name()};')
        

        
        # Таблица осей
        self.axis_table.setRowCount(len(r.r1c4_axes))
        for i, ax in enumerate(r.r1c4_axes):
            self.axis_table.setItem(i, 0, QTableWidgetItem(ax['name']))
            self.axis_table.setItem(i, 1, QTableWidgetItem(f"{ax['pos']:+.1f}"))
            self.axis_table.setItem(i, 2, QTableWidgetItem(f"{ax['speed']:.1f}"))
            self.axis_table.setItem(i, 3, QTableWidgetItem(f"{ax['curr']:.1f}"))
            self.axis_table.setItem(i, 4, QTableWidgetItem(f"{ax['temp']:.1f}"))
            

        # Таблица суставов (обзор)
        self.joint_table.setRowCount(len(r.joints))
        for i, j in enumerate(r.joints):
            vals = [j['name'], f"{j['angle']:+.1f}", f"{j['min']:.0f}", f"{j['max']:.0f}", f"{j['temp']:.1f}", f"{j['load']:.0f}"]
            for kcol, v in enumerate(vals):
                item = QTableWidgetItem(v)
                item.setTextAlignment(Qt.AlignCenter)
                if kcol == 5:
                    lc = self.colors['err'] if j['load'] >= 88 else (self.colors['warn'] if j['load'] >= 70 else self.colors['ok'])
                    item.setForeground(lc)
                self.joint_table.setItem(i, kcol, item)
                
        # SCADA-таблицы (4 категории)
        self._update_scada_tabs(r)
        self._refresh_summary(r,not (live_sync or real_read_only))
        r.uptime_h += .02/3600
        for key,label in self.stat_vals.items():
            value = getattr(r,key)
            label.setText(f'{value:.2f} с' if key=='cycle_time_avg' else
                          f'{value:.3f} ч' if key=='uptime_h' else str(value))
                
        self._build_alarm_strip(r)

        # Keep the 3D state hot even when the pendant tab is active.  The
        # previous visibility optimisation left link3/link4 visually stale
        # until the overview page was revisited, which looked like a frozen Z
        # axis during pendant edits.
        if hasattr(self, 'view_3d'):
            self.view_3d.update_joints(r.joints)
        # Обновить jog-метки на пульте (кнопки +/−, не слайдеры) — всегда
        if hasattr(self, 'pendant_slider_labels'):
            for j in r.joints:
                if j['name'] in self.pendant_slider_labels:
                    self._update_jog_label(j['name'], j['angle'])
                    # Обновить внутреннее jog_values для синхронизации
                    if hasattr(self, 'pendant_jog_values'):
                        ratio = (j['angle'] - j['min']) / (j['max'] - j['min']) if j['max'] != j['min'] else 0.5
                        self.pendant_jog_values[j['name']] = int(ratio * 20000 - 10000)

        # Обновить SCADA-мнемосхему — только если её вкладка активна
        # (или откреплена). Раньше update вызывался ДВАЖДЫ за тик (#3 — убираем дубль).
        is_mnemo_visible = (self.nav_bar.currentWidget() is self.page_scada_mnemo)
        for w in getattr(self, '_detached_windows', []):
            if w.page_widget is self.page_scada_mnemo:
                is_mnemo_visible = True
                break
        if hasattr(self, 'scada_schema') and is_mnemo_visible:
            self.scada_schema.update()

        # Обновить ARM_POS / ARM_JNTP на пульте (по образцу TP5 Motion Page) — всегда,
        # потому что пульт должен показывать live данные даже когда не активен
        if hasattr(self, 'arm_pos_labels'):
            self.arm_pos_labels['X'].setText(f'{r.tcp["x"]:.1f}')
            self.arm_pos_labels['Y'].setText(f'{r.tcp["y"]:.1f}')
            self.arm_pos_labels['Z'].setText(f'{r.tcp["z"]:.1f}')
            a1 = math.radians(r.joints[0]['angle'])
            a2 = math.radians(r.joints[1]['angle'])
            # Euler angles (упрощённо для SCARA: A=J1+J2, E=0, R=0)
            self.arm_pos_labels['A'].setText(f'{r.joints[0]["angle"] + r.joints[1]["angle"]:.1f}°')
            self.arm_pos_labels['E'].setText('0.0°')
            self.arm_pos_labels['R'].setText('0.0°')
            for i, jn in enumerate(['J1', 'J2', 'J3', 'J4']):
                if i < len(r.joints):
                    unit = 'мм' if r.joints[i]['kind'] == 'lin' else '°'
                    self.arm_pos_labels[jn].setText(f'{r.joints[i]["angle"]:.1f}{unit}')

        # Журнал: редкие события

        self._log_tick += 1
        if self._log_tick % 80 == 0:
            msgs = []
            if not r.r1c4_estop:
                msgs.append(('ERROR', 'Сработал аварийный стоп E-Stop ($SLI[9])'))
            elif crit:
                msgs.append(('ERROR', f'Перегрузка сустава: {max(r.joints, key=lambda x: x["load"])["name"]}'))
            elif warn:
                msgs.append(('WARN', 'Нагрузка сустава выше 70 %'))
            for lvl, m in msgs:
                r.logs.append(f'[{datetime.now().strftime("%H:%M:%S")}] {lvl}: {m}')
            r.logs = r.logs[-500:]
            self._render_logs()

        # #3: убран ДУБЛЬ self.scada_schema.update() — раньше вызывался дважды за тик

    def _update_clock(self):
        self.st_clock.setText(f'v3.4.0 | {datetime.now().strftime("%H:%M:%S")}')

    def _update_joint_table_only(self):
        """Обновить только таблицу суставов (без полной перерисовки)."""
        r = self.get_current_robot()
        if r is None:
            return
        for i, j in enumerate(r.joints):
            if i < self.joint_table.rowCount():
                item = self.joint_table.item(i, 1)
                if item:
                    item.setText(f"{j['angle']:+.1f}")

    def emergency_stop(self):
        if not getattr(self,'_latched',False):
            self._pendant_estop()

    def _load_traj_table(self):
        r = self.get_current_robot()
        self._loading_table = True
        self.traj_table.setRowCount(len(r.waypoints))
        for i, wp in enumerate(r.waypoints):
            vals = [str(i + 1), wp['type'], f"{wp['x']:.1f}", f"{wp['y']:.1f}", f"{wp['z']:.1f}", str(wp['v']), str(wp.get('blend', 0))]
            for kcol, v in enumerate(vals):
                item = QTableWidgetItem(v)
                item.setTextAlignment(Qt.AlignCenter)
                if kcol == 0: item.setFlags(item.flags() & ~Qt.ItemIsEditable)
                self.traj_table.setItem(i, kcol, item)
        self._loading_table = False
        self._validate_trajectory_segments()

    def _table_edited(self, item):
        if self._loading_table: return
        r = self.get_current_robot()
        row, col = item.row(), item.column()
        if not (0 <= row < len(r.waypoints)): return
        wp = r.waypoints[row]
        previous = wp.copy()
        text = item.text().strip()
        try:
            if col == 1:
                t = text.upper()
                if t not in ('PTP', 'LIN'): raise ValueError
                wp['type'] = t
            elif col in (2, 3, 4):
                val = float(text)
                if col == 2:  # X
                    wp['x'] = val
                elif col == 3:  # Y
                    wp['y'] = val
                else:  # Z
                    wp['z'] = val
                self._cart((wp['x'],wp['y'],wp['z']),f'W{row+1}')
            elif col == 5:
                v = float(text)
                if not 1<=v<=100 or not v.is_integer():
                    raise ValueError('SIM-103 · Скорость должна быть целой от 1 до 100')
                wp['v'] = int(v)
            elif col == 6:
                blend = float(text)
                if not math.isfinite(blend) or blend<0:
                    raise ValueError('SIM-110 · Недопустимый Blend')
                wp['blend'] = blend
        except ValueError as exc:
            r.waypoints[row] = previous
            self._alarm(str(exc) if str(exc).startswith('SIM-') else 'SIM-110 · Неверный формат точки')
            self._load_traj_table()
            return
        self.traj_canvas.update()
        self._validate_trajectory_segments()

    def add_waypoint(self):
        r = self.get_current_robot()
        last = r.waypoints[-1] if r.waypoints else {'type': 'PTP', 'x': 500, 'y': 0, 'z': 100, 'v': 50, 'blend': 0}
        # Новая точка сдвигается от последней; ограничиваем досягаемостью
        new_x = last['x'] + 30
        new_y = last['y'] - 20
        # Ограничение до annular sector
        if hasattr(self, 'traj_canvas'):
            new_x, new_y = self.traj_canvas._clamp_to_reach(new_x, new_y)
        r.waypoints.append({'type': last['type'], 'x': new_x, 'y': new_y, 'z': last['z'], 'v': last['v'], 'blend': last.get('blend', 0)})
        self._load_traj_table()
        self.traj_canvas.update()

    def del_waypoint(self):
        r = self.get_current_robot()
        row = self.traj_table.currentRow()
        if 0 <= row < len(r.waypoints):
            del r.waypoints[row]
            self._load_traj_table()
            self.traj_canvas.update()

    def import_trajectory(self):
        path, _ = QFileDialog.getOpenFileName(self, 'Импорт траектории', '', 'JSON (*.json);;CSV (*.csv);;Все файлы (*.*)')
        if not path: return
        r = self.get_current_robot()
        try:
            if path.lower().endswith('.csv'):
                with open(path, newline='', encoding='utf-8') as f:
                    rows = list(csv.DictReader(f))
                wps = [{'type': str(x.get('type', 'LIN')).upper(), 'x': float(x['x']), 'y': float(x['y']), 'z': float(x['z']), 'v': int(float(x.get('v', 50))), 'blend': float(x.get('blend', 0))} for x in rows]
            else:
                with open(path, encoding='utf-8') as f:
                    data = json.load(f)
                wps = [{'type': str(w.get('type', 'LIN')).upper(), 'x': float(w['x']), 'y': float(w['y']), 'z': float(w['z']), 'v': int(w.get('v', 50)), 'blend': float(w.get('blend', 0))} for w in data]
            if not wps: raise ValueError('Файл не содержит точек')
            r.waypoints = wps
            self._load_traj_table()
            self.traj_canvas.update()
            self.statusBar().showMessage(f'Траектория загружена: {len(wps)} точек из {path}')
        except Exception as e:
            QMessageBox.critical(self, 'Ошибка импорта', f'Не удалось прочитать траекторию:\n{e}')

    def export_trajectory(self):
        r = self.get_current_robot()
        path, _ = QFileDialog.getSaveFileName(self, 'Экспорт траектории', f'{r.name}_trajectory.json', 'JSON (*.json);;CSV (*.csv)')
        if not path: return
        try:
            if path.lower().endswith('.csv'):
                with open(path, 'w', newline='', encoding='utf-8') as f:
                    w = csv.DictWriter(f, fieldnames=['type', 'x', 'y', 'z', 'v', 'blend'])
                    w.writeheader()
                    w.writerows(r.waypoints)
            else:
                with open(path, 'w', encoding='utf-8') as f:
                    json.dump(r.waypoints, f, ensure_ascii=False, indent=2)
            self.statusBar().showMessage(f'Траектория сохранена: {path}')
        except Exception as e:
            QMessageBox.critical(self, 'Ошибка экспорта', str(e))

    def _load_rules_list(self):
        r = self.get_current_robot()
        self.rules_list.clear()
        for rule in r.rules:
            item = QListWidgetItem(rule['label'])
            item.setFlags(item.flags() | Qt.ItemIsUserCheckable)
            item.setCheckState(Qt.Checked if rule['enabled'] else Qt.Unchecked)
            item.setData(Qt.UserRole, id(rule))
            self.rules_list.addItem(item)

    def _sync_rules_checks(self):
        r = self.get_current_robot()
        for i in range(self.rules_list.count()):
            item = self.rules_list.item(i)
            if i < len(r.rules):
                r.rules[i]['enabled'] = item.checkState() == Qt.Checked

    def add_rule(self):
        r = self.get_current_robot()
        label = self.rule_type_combo.currentText()
        key, hint, default = RULE_TYPES[label]
        value, ok = QInputDialog.getText(self, f'Параметр: {label}', f'Введите значение ({hint}):', text=default)
        if not ok: return
        text = f'{label}' + (f': {value}' if value else '')
        r.rules.append({'enabled': True, 'type': key, 'value': value.strip(), 'label': text})
        self._load_rules_list()
        self.traj_canvas.update()

    def del_rule(self):
        r = self.get_current_robot()
        row = self.rules_list.currentRow()
        if 0 <= row < len(r.rules):
            del r.rules[row]
            self._load_rules_list()
            self.traj_canvas.update()

    def _toggle_zone_point_mode(self):
        """Включить/выключить режим простановки точек многоугольной зоны."""
        r = self.get_current_robot()
        if r is None: return
        # Проверить, что выбрано правило safe_zone_poly
        row = self.rules_list.currentRow()
        if row < 0 or row >= len(r.rules):
            QMessageBox.information(self, 'Точки зоны',
                'Сначала выберите в списке правило типа "Безопасная зона (многоугольник)".')
            self.b_zone_pts.setChecked(False)
            return
        rule = r.rules[row]
        if rule['type'] != 'safe_zone_poly':
            QMessageBox.information(self, 'Точки зоны',
                'Выберите правило типа "Безопасная зона (многоугольник)" в списке правил.')
            self.b_zone_pts.setChecked(False)
            return
        # Переключить режим в rules_canvas (на странице «Правила и зоны»)
        canvas = getattr(self, 'rules_canvas', None) or self.traj_canvas
        canvas.toggle_zone_point_mode()
        if canvas._add_zone_point_mode:
            self.statusBar().showMessage('Режим простановки точек зоны: кликайте по холсту. '
                                         'Выключите кнопку чтобы продолжить перетаскивание точек.')
        else:
            self.statusBar().showMessage('Режим простановки точек зоны выключен.')

    def import_rules(self):
        path, _ = QFileDialog.getOpenFileName(self, 'Импорт правил', '', 'JSON (*.json)')
        if not path: return
        r = self.get_current_robot()
        try:
            with open(path, encoding='utf-8') as f:
                data = json.load(f)
            r.rules = [{'enabled': bool(x.get('enabled', True)), 'type': x['type'], 'value': str(x.get('value', '')), 'label': x.get('label', f"{x['type']}: {x.get('value','')}")} for x in data]
            self._load_rules_list()
            self.traj_canvas.update()
        except Exception as e:
            QMessageBox.critical(self, 'Ошибка импорта правил', str(e))

    def export_rules(self):
        r = self.get_current_robot()
        path, _ = QFileDialog.getSaveFileName(self, 'Экспорт правил', f'{r.name}_rules.json', 'JSON (*.json)')
        if not path: return
        try:
            with open(path, 'w', encoding='utf-8') as f:
                json.dump(r.rules, f, ensure_ascii=False, indent=2)
        except Exception as e:
            QMessageBox.critical(self, 'Ошибка экспорта правил', str(e))

    def apply_rules(self):
        r = self.get_current_robot()
        self._sync_rules_checks()
        self._load_traj_table()
        violations = {}
        for idx, wp in enumerate(r.waypoints):
            for rule in r.rules:
                if not rule['enabled']: continue
                if rule['type'] == 'max_speed':
                    try:
                        if wp['v'] > float(rule['value']):
                            violations.setdefault(idx, []).append(f'V={wp["v"]}% > {rule["value"]}%')
                    except ValueError: pass
                elif rule['type'] == 'zone':
                    try:
                        zx, zy, zr = [float(v) for v in rule['value'].split()]
                        if math.hypot(wp['x'] - zx, wp['y'] - zy) < zr:
                            violations.setdefault(idx, []).append('в запретной зоне')
                    except ValueError: pass
                elif rule['type'] == 'safe_zone':
                    try:
                        sx, sy, sr = [float(v) for v in rule['value'].split()]
                        if math.hypot(wp['x'] - sx, wp['y'] - sy) > sr:
                            violations.setdefault(idx, []).append('вне безопасной зоны')
                    except ValueError: pass
                elif rule['type'] == 'singularity':
                    if math.hypot(wp['x'], wp['y']) < 60:
                        violations.setdefault(idx, []).append('близко к сингулярности')
        for idx, reasons in violations.items():
            for col in range(self.traj_table.columnCount()):
                item = self.traj_table.item(idx, col)
                if item:
                    item.setBackground(QBrush(QColor(self.colors['err'].red(), self.colors['err'].green(), self.colors['err'].blue(), 70)))
        if violations:
            self.viol_label.setText(f'⛔ Нарушений: {len(violations)} — ' + '; '.join(f'W{i+1}: {", ".join(rs)}' for i, rs in list(violations.items())[:3]))
            self.viol_label.setStyleSheet(f'color: {self.colors["err"].name()}; padding: 4px;')
        else:
            self.viol_label.setText('✔ Правила соблюдены, нарушений нет')
            self.viol_label.setStyleSheet(f'color: {self.colors["ok"].name()}; padding: 4px;')
        self.traj_canvas.update()

    def _render_logs(self):
        r = self.get_current_robot()
        if r is None: return
        flt = self.log_filter.currentText()
        if not r.logs:
            seed = [('INFO', f'{r.name} · симуляция, физический контроллер не подключён')]
            r.logs = [f'[--:--:--] {lvl}: {m}' for lvl, m in seed]
        lines = [l for l in r.logs if flt == 'Все' or f' {flt}:' in l]
        self.log_view.setPlainText('\n'.join(lines[-300:]))

    def clear_logs(self):
        r = self.get_current_robot()
        if r:
            r.logs.clear()
            self._render_logs()

    def export_logs(self):
        r = self.get_current_robot()
        path, _ = QFileDialog.getSaveFileName(self, 'Экспорт журнала', f'{r.name}_logs.txt', 'TXT (*.txt)')
        if path:
            with open(path, 'w', encoding='utf-8') as f:
                f.write(self.log_view.toPlainText())

    def clear_errors(self):
        r = self.get_current_robot()
        active = [a for a in r.r1c4_alarms if a['code']=='SIM-001' and not r.r1c4_estop]
        r.archive.extend(a for a in r.r1c4_alarms if a not in active)
        r.r1c4_alarms = active
        self._fill_error_tree(r)

    def export_errors(self):
        path, _ = QFileDialog.getSaveFileName(self, 'Экспорт ошибок', 'errors.txt', 'TXT (*.txt)')
        if path:
            with open(path, 'w', encoding='utf-8') as f:
                r = self.get_current_robot()
                for title,items in [('Активные',r.r1c4_alarms),('Архив',r.archive)]:
                    f.write(title+'\n')
                    for alarm in items:
                        f.write("{time}  {code}  {msg}\n".format(**alarm))

    def save_project(self):
        path, _ = QFileDialog.getSaveFileName(self, 'Сохранить проект', 'project.json', 'JSON (*.json)')
        if not path: return
        try:
            data = {'robots': [r.to_dict() for r in self.robots], 'current_index': self.current_robot_index}
            with open(path, 'w', encoding='utf-8') as f:
                json.dump(data, f, ensure_ascii=False, indent=2)
            QMessageBox.information(self, 'Успех', 'Проект сохранён.')
        except Exception as e:
            QMessageBox.critical(self, 'Ошибка', str(e))

    def open_project(self):
        path, _ = QFileDialog.getOpenFileName(self, 'Открыть проект', '', 'JSON (*.json)')
        if not path: return
        try:
            with open(path, encoding='utf-8') as f:
                data = json.load(f)
            robots = [Robot.from_dict(d) for d in data.get('robots', [])]
            idx = data.get('current_index',0)
            if robots and not (isinstance(idx,int) and 0 <= idx < len(robots)):
                raise ValueError('Некорректный индекс робота')
            for robot in robots:
                self._checked([j['angle'] for j in robot.joints],'проект')
                for j,axis in zip(robot.joints,JOINT_DEFAULTS['SCARA']):
                    for key in ('name','kind','min','max'):
                        j[key] = axis[key]
                if robot.waypoints:
                    self._points(robot)
            self.robots,self.current_robot_index = robots,idx
            if not self.robots:
                # Если файл пуст — создать дефолтный SCARA
                self.add_robot('COMAU Rebel-S6', 'SCARA')
            self._plan = []
            self._hold_active = True
            if getattr(self,'_latched',False):
                self.get_current_robot().r1c4_estop = False
            self._on_mode_changed(self.mode_combo.currentIndex())
            self.refresh_all()
            QMessageBox.information(self, 'Успех', 'Проект загружен.')
        except Exception as e:
            QMessageBox.critical(self, 'Ошибка', str(e))

# =====================================================================
if __name__ == '__main__':
    app = QApplication(sys.argv)
    app.setStyle('Fusion')
    win = RobotTwinApp()
    win.show()
    sys.exit(app.exec_())
