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
SIM_DT = 0.020
AXIS_SPEEDS = (450., 720., 1300., 2400.)  # °/s, °/s, mm/s, °/s
MANUAL_TCP_RATE = 250.  # mm/s, nominal model command, not a safety monitor
WRIST_JOG_RATE = 90.  # °/s, simulation setting for a centred tool


def manual_rates(j2_deg, override):
    """Single-axis joint jog rates in display units per second."""
    radius = math.hypot(L1 + L2*math.cos(math.radians(j2_deg)),
                        L2*math.sin(math.radians(j2_deg)))
    caps = (math.degrees(MANUAL_TCP_RATE/max(L1,radius)),
            math.degrees(MANUAL_TCP_RATE/L2), MANUAL_TCP_RATE, WRIST_JOG_RATE)
    return tuple(min(cap,limit)*override/100 for cap,limit in zip(caps,AXIS_SPEEDS))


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
import time
import logging
from logging.handlers import RotatingFileHandler
from PyQt5.QtCore import QStandardPaths
from control_runtime import (CommandArbiter, OperatingMode, Ros2ReadOnlyWorker,
                             MOCK_STATE_TOPIC, state_topic_from_environment)
from scada_system import ScadaSystemMixin, MOTORS
from motor_thermal import AMBIENT_C, update_motor_temperatures
from pdl_runtime import Machine, Motion, PdlError, Position, RunLogs, Snapshot, parse_program
from pdl_telemetry import RunTelemetry
from motor_current import FeedbackCurrentModel, estimate_j3_hold_current, IDLE_A
from pdl_scan import run_pdl_batch, PdlScanClock, PDL_SCAN_PERIOD_S
from motion_profile import profile_metadata
from graph_export import save_png
from diagnostics import build_diagnostics, update_axes
from scada_panel import ScadaSchemaCanvas
from trajectory_rules import DEFAULT_POLYGON, HELP, parse_rules, check_segment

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
    'Безопасная зона (многоугольник)': ('safe_zone_poly', 'x1 y1; x2 y2; x3 y3; ...', DEFAULT_POLYGON),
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
    dict(enabled=True,type='safe_zone_poly',value=DEFAULT_POLYGON,label='Рабочая область XY, мм'),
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
        {'name': 'J1', 'kind': 'rot', 'angle': 0.0,   'min': -132.0, 'max': 132.0, 'temp': AMBIENT_C, 'load': 30.0},
        {'name': 'J2', 'kind': 'rot', 'angle': 0.0,   'min': -150.0, 'max': 150.0, 'temp': AMBIENT_C, 'load': 25.0},
        {'name': 'J3', 'kind': 'lin', 'angle': 0.0,   'min': -50.0,  'max': 150.0, 'temp': AMBIENT_C, 'load': 15.0},
        {'name': 'J4', 'kind': 'rot', 'angle': 0.0,   'min': -2700.0,'max': 2700.0,'temp': AMBIENT_C, 'load': 10.0},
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
            <joint name="J3" type="slide" axis="0 0 1" range="-0.05 0.15" actuatorgravcomp="true" actuatorfrcrange="-250 250" damping="8.0" frictionloss="0.15" armature="0.01"/>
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

    def resizeEvent(self, event):
        # GLViewWidget uses horizontal FOV. Keep the vertical framing on shallow views.
        if _3D_AVAILABLE and hasattr(self,'opts'):
            size=event.size()
            factor=max(1.,size.width()/max(1,size.height())*.66)
            self.opts['distance']*=factor/getattr(self,'_aspect_factor',1.)
            self._aspect_factor=factor
        super().resizeEvent(event)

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
            trace=getattr(self.app_ref,'_path_trace',[])
            if len(trace)>1:
                p.setPen(QPen(c['err' if self.app_ref._path_invalid else 'accent'],2))
                p.drawPolyline(QPolygonF([QPointF(cx+x*k,cy-y*k) for x,y in trace]))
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
        if self is getattr(self.app_ref,'traj_canvas',None) and hasattr(self.app_ref, 'traj_tabs'):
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
        self.app_ref._load_rules_list()
        self.app_ref.rules_list.setCurrentRow(row)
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
            self.app_ref._refresh_path()
            event.accept()

# =====================================================================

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
        self._jog = None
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
        self._pdl_vm = None
        self._pdl_motion = None
        self._pdl_log_dir = None
        self._pdl_needs_frame = False
        self._pdl_scan_clock = None
        self._current_feedback = FeedbackCurrentModel()
        # SCADA mixin is kept in a separate module; pass the host-owned canvas
        # class explicitly to avoid a circular import back into this file.
        self.ScadaSchemaCanvas = ScadaSchemaCanvas
        # Единый арбитр: симуляция и ROS не могут одновременно быть источником
        # команд. REAL_READ_ONLY только отображает /joint_states и не управляет
        # приводами; физический R1C-4 transport намеренно не реализован.
        self.control_arbiter = CommandArbiter(['J1', 'J2', 'J3', 'J4'])
        self.ros_state_worker = Ros2ReadOnlyWorker(topic=state_topic_from_environment(), on_state=self._on_ros_joint_state)
        self._mock_telemetry = self.ros_state_worker.topic == MOCK_STATE_TOPIC
        # Энергетический монитор: интегрируем расчётную электрическую мощность.
        self.energy_total_wh = 0.0
        self.energy_axis_wh = [0.0, 0.0, 0.0, 0.0]
        self.energy_peak_w = 0.0
        self.energy_history = []
        self._feedback = 'Ожидание ROS 2'
        self._fresh = False
        self._delay_count = [0]*4
        self._diag_last = ''
        self._init_log()
        self.PDL2_UTILITIES = json.loads(Path(__file__).with_name('pdl_library.json').read_text(encoding='utf-8'))
        self._build_ui()
        self.apply_theme()
        # Только один робот — COMAU Rebel-S6 (выбор избыточен)
        self.add_robot('COMAU Rebel-S6', 'SCARA')
        self._on_mode_changed(0)
        self._pdl2_emulate_run()
        self._util_search()
        self._event('Запуск · Simulation')
        self.nav_bar.currentChanged.connect(self._refresh_path)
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
            ('SCADA', self.page_scada_mnemo),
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
        self.header_sub = QLabel('MuJoCo · локальная симуляция')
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
        build_diagnostics(self)
        return page

    def _redraw_diagnostics(self):
        r=self.get_current_robot()
        if r and hasattr(self,'service'):
            self._refresh_summary(r,self._runtime_mode is OperatingMode.SIMULATION,sample=False)

    def _refresh_summary(self,r,sim,sample=True):
        self.diag_source.setText('Simulation   /   MuJoCo · расчётные значения' if sim else 'ROS 2   /   только обратная связь')
        warnings=update_axes(self,r,sim,sample)
        status=' | '.join(warnings) or ('Модель · отклонений не обнаружено' if sim else 'ROS 2 · получены положения четырёх осей')
        if sample and status!=self._diag_last:
            self._diag_last=status
            self._event(status,'WARN' if warnings else 'INFO')
        self.diag_state.setText(status)
        tone='err' if sim and not r.r1c4_estop else 'warn' if warnings else 'ok' if sim else 'accent'
        style='font-weight:bold; padding:12px; border-left:4px solid %s; background:%s' % (self.colors[tone].name(),self.colors['card2'].name())
        if self.diag_state.styleSheet()!=style:
            self.diag_state.setStyleSheet(style)
        values=[self.energy_monitor_labels[k].text() if sim else 'Нет измерения' for k in ('power','total')]
        values.append('   '.join(f'{key.upper()} {v:.3f}' for key,v in r.tcp.items())
                      if sim or self._fresh else 'Нет данных')
        for card,value in zip(self.card_values,values):
            card.setText(value)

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
        self.joint_table.horizontalHeaderItem(4).setToolTip('Расчётная температура обмоток в симуляции; не показание датчика. В режиме ROS 2 — нет данных.')
        self.joint_table.verticalHeader().setVisible(False)
        self.joint_table.setEditTriggers(QTableWidget.NoEditTriggers)
        self.joint_table.setSelectionBehavior(QTableWidget.SelectRows)
        self.joint_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.joint_table.verticalHeader().setSectionResizeMode(QHeaderView.Stretch)
        panel = QWidget()
        side = QVBoxLayout(panel)
        side.setContentsMargins(0,0,0,0)
        side.addWidget(self.joint_table)
        self.cards = QWidget()
        grid = QHBoxLayout(self.cards)
        grid.setContentsMargins(0,0,0,0)
        self.card_values = []
        for i,name in enumerate(('Мощность','Энергия за сеанс','Центр инструмента · мм')):
            group = QGroupBox(name)
            value = QLabel('—')
            value.setStyleSheet('font-size: 13px; font-weight: bold; background: transparent')
            value.setAlignment(Qt.AlignCenter)
            QVBoxLayout(group).addWidget(value)
            self.card_values.append(value)
            grid.addWidget(group,(3,4,7)[i])
        side.addWidget(self.cards)
        self.ov_controls=QGroupBox()
        controls=QGridLayout(self.ov_controls)
        self.ov_mode=QComboBox()
        self.ov_mode.addItems([self.mode_combo.itemText(i) for i in range(self.mode_combo.count())])
        self.ov_mode.currentIndexChanged.connect(self.mode_combo.setCurrentIndex)
        self.mode_combo.currentIndexChanged.connect(self.ov_mode.setCurrentIndex)
        controls.addWidget(self.ov_mode,0,0)
        controls.setContentsMargins(9,15,9,8)
        self.ov_drive=QPushButton()
        self.ov_drive.clicked.connect(self.drive.click)
        controls.addWidget(self.ov_drive,0,1)
        self.ov_rate=QSlider(Qt.Horizontal)
        self.ov_rate.setRange(1,100)
        self.ov_rate.setValue(self.gen_ovr_slider.value())
        self.ov_rate.valueChanged.connect(self.gen_ovr_slider.setValue)
        self.gen_ovr_slider.valueChanged.connect(self.ov_rate.setValue)
        self.ov_rate.setToolTip('GenOVR · скорость движения в процентах')
        controls.addWidget(self.ov_rate,1,1)
        self.ov_info=QLabel()
        self.ov_info.setAlignment(Qt.AlignCenter)
        self.ov_info.setStyleSheet('background:transparent;font-weight:bold')
        controls.addWidget(self.ov_info,1,0)
        self.ov_jog=QWidget()
        jog=QGridLayout(self.ov_jog)
        jog.setContentsMargins(0,0,0,0)
        self.ov_steps={}
        self.ov_names=[]
        for i in range(4):
            axis=f'J{i+1}'
            name=QLabel(axis+(' · мм' if i==2 else ' · °'))
            name.setAlignment(Qt.AlignCenter)
            self.ov_names.append(name)
            jog.addWidget(name,0,i*2,1,2)
            for k,sign in enumerate(('−','+')):
                button=QPushButton(sign)
                button.setAccessibleName(axis+' '+sign)
                self._bind_jog(button,i,2*k-1)
                self.ov_steps[axis,sign]=button
                jog.addWidget(button,1,i*2+k)
        controls.addWidget(self.ov_jog,2,0,1,2)
        self.ov_start=QPushButton('▶  START')
        self.ov_hold=QPushButton('Ⅱ  HOLD')
        self.ov_start.clicked.connect(self.start_btn.click)
        self.ov_hold.clicked.connect(self.hold_btn.click)
        controls.addWidget(self.ov_start,2,0)
        controls.addWidget(self.ov_hold,2,1)
        for button in (self.ov_start,self.ov_hold,self.ov_drive,*self.ov_steps.values()):
            button.setStyleSheet("QPushButton:disabled {color:#8291a4; background:transparent;}")
        side.addWidget(self.ov_controls)
        side.addStretch(1)
        self.overview_panel=panel
        self.overview_box.addWidget(panel,1)
        page.installEventFilter(self)
        return page

    def eventFilter(self,obj,event):
        if (self._jog and self._jog[0] is obj and event.type() in
                (QEvent.Hide,QEvent.WindowDeactivate,QEvent.FocusOut,QEvent.EnabledChange)):
            self._jog=None
        if event.type()==QEvent.Resize and obj is getattr(self,'page_overview',None):
            wide = obj.width() >= 1050 and obj.width() > self.screen().availableGeometry().width()*.57
            self.overview_box.setDirection(QBoxLayout.LeftToRight if wide else QBoxLayout.TopToBottom)
            self.cards.setVisible(wide)
            full=wide and obj.height()>=545
            self.ov_info.setVisible(full or self._manual_mode)
            self.ov_rate.setVisible(self._manual_mode)
            if getattr(self,'_ov_full',None)!=full:
                self._ov_full=full
                jog=self.ov_jog.layout()
                for i,name in enumerate(self.ov_names):
                    axis=f'J{i+1}'
                    name.setText(axis+('  ·  '+('Плечо','Предплечье','Ход Z','Инструмент')[i] if full else ''))
                    jog.addWidget(name,i if full else 0,0 if full else 2*i,1,1 if full else 2)
                    for k,sign in enumerate(('−','+')):
                        button=self.ov_steps[axis,sign]
                        button.setText(sign)
                        button.setMinimumHeight(38 if full else 26)
                        jog.addWidget(button,i if full else 1,k+1 if full else 2*i+k)
                for btn in (self.ov_start,self.ov_hold):
                    btn.setMinimumHeight(52 if full else 26)
            self.overview_panel.setMaximumHeight(16777215 if wide else 320)
            self.view_3d.setMinimumHeight(220 if wide else 130)
            self.joint_table.setFixedHeight(min(265,max(165,obj.height()//3)) if wide else 160)
            self.overview_box.setStretch(1,1 if wide else 0)
        return super().eventFilter(obj,event)

    def _sync_overview_controls(self):
        if not hasattr(self,'ov_controls'):
            return
        sim=self._runtime_mode is OperatingMode.SIMULATION
        self.ov_controls.setVisible(sim)
        if not sim:
            return
        manual=self._manual_mode
        self.ov_controls.setTitle('Пульт · Simulation')
        self.ov_mode.setEnabled(self.mode_combo.isEnabled())
        info='Привод выключен' if not self.drive.isChecked() else 'Привод включён'
        if not self.drive.isEnabled():
            info='E-STOP · сброс на основном пульте'
        elif not manual and self._pdl_vm is not None:
            info+=f'    /    PDL · строка {self._pdl_vm.line}'
        elif not manual and self._plan:
            info+=f'    /    Шаг {self._step+1} из {len(self._plan)}'
        self.ov_info.setText(info+f'   ·   GenOVR {self.gen_ovr_slider.value()} %')
        self.ov_info.setVisible(manual or getattr(self,'_ov_full',False))
        self.ov_rate.setVisible(manual)
        if getattr(self,'_ov_manual',None)!=manual:
            self.ov_controls.layout().addWidget(self.ov_info,1,0,1,1 if manual else 2)
        self._ov_manual=manual
        self.ov_drive.setText('Отключить привод' if self.drive.isChecked() else 'Включить привод')
        self.ov_drive.setEnabled(self.drive.isEnabled())
        self.ov_jog.setVisible(manual)
        self.ov_jog.setEnabled(self.jog_grp.isEnabled() and self.drive.isChecked())
        self.ov_start.setVisible(not manual)
        self.ov_hold.setVisible(not manual)
        ready=self.drive.isEnabled() and self.drive.isChecked()
        self.ov_start.setEnabled(ready and self._hold_active)
        self.ov_hold.setEnabled(ready and not self._hold_active)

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
        save_power=QPushButton('Сохранить PNG')
        save_power.clicked.connect(lambda: save_png(self,[(self.power_plot,None)],'Потребляемая мощность, Вт','power'))
        mon_bottom.addWidget(save_power)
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

    def _update_energy_monitor(self, r, dt=0.02, integrated_currents=None):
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
                self.energy_axis_wh[i] += (voltage*integrated_currents[i] if integrated_currents is not None else power*dt) / 3600.0
        aux_power = 36.0
        total_power = sum(axis_power) + aux_power
        if dt > 0:
            self.energy_total_wh += (voltage*sum(integrated_currents)+aux_power*dt if integrated_currents is not None else total_power*dt) / 3600.0
        self.energy_peak_w = max(self.energy_peak_w, total_power)
        self.energy_history.append((self.sim_t, total_power))
        self.energy_history = self.energy_history[-1500:]
        self.energy_monitor_labels['power'].setText(f'{total_power:.3f} Вт')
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
            if source:
                try:
                    parse_program((self.pdl2_editor if source==1 else self.energy_code_edit).toPlainText())
                except (SyntaxError,RecursionError):
                    pass
                else:
                    return [], 'Динамическая PDL: прогноз по статическому плану недоступен. Используйте фактический монитор Simulation.'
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
        kt = [motor[2] for motor in MOTORS]
        rated = [motor[1] for motor in MOTORS]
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
            duration = max(.25/speed_factor,1.5*max(durations))*100/p[4]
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
                    mech = abs(force * vel[i] / 1000.)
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
        self.rules_list.itemChanged.connect(self._rules_changed)
        self.rules_list.itemDoubleClicked.connect(self._edit_rule)
        self.rules_list.setToolTip('Двойной щелчок — изменить значение')
        self.rule_help = QLabel()
        self.rule_help.setWordWrap(True)
        self.rule_type_combo.currentTextChanged.connect(self._rule_help)
        self.rules_list.currentRowChanged.connect(self._rule_help)
        rl.addWidget(self.rule_help)
        self._rule_help(self.rule_type_combo.currentText())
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

    def _rule_help(self,selection):
        if isinstance(selection,str):
            kind=RULE_TYPES[selection][0]
        else:
            r=self.get_current_robot()
            if not r or not 0<=selection<len(r.rules):
                return
            kind=r.rules[selection]['type']
        self.rule_help.setText(HELP.get(kind,'Неизвестный тип правила'))

    def _refresh_path(self,*args):
        if self.rules_canvas.isVisible() or self.traj_canvas.isVisible():
            self._validate_trajectory_segments()
            self.rules_canvas.update()
            self.traj_canvas.update()

    def _rules_changed(self,*args):
        self._sync_rules_checks()
        self._validate_trajectory_segments()
        self.rules_canvas.update()
        self.traj_canvas.update()

    def _preflight(self,r,plan,points=False,trace=None):
        rules=parse_rules(r.rules)
        a=tuple(j['angle'] for j in r.joints)
        for i,(q,v,linear) in enumerate(plan):
            if q is None:
                continue
            label=('W' if points else 'MOVE / шаг ')+str(i+1)
            blend=float(r.waypoints[i].get('blend',0)) if points else 0
            start,end=self._xyz(a),self._xyz(q)
            # Sample at <= 1 mm of potential XY travel. Check each chord too.
            length=math.dist(start,end) if linear else (
                MAX_REACH*abs(math.radians(q[0]-a[0]))+L2*abs(math.radians(q[1]-a[1])))
            n=max(1,math.ceil(length))
            prev=start[:2]
            last=a
            for k in range(n+1):
                t=k/n
                if linear:
                    xyz=tuple(x+(y-x)*t for x,y in zip(start,end))
                    angles=self._cart(xyz,label)
                    if abs(angles[1]-last[1])>20 or abs(angles[0]-last[0])>20:
                        raise ValueError(f'SIM-122 · {label}: разрыв обратной кинематики, нужен подход PTP')
                else:
                    angles=tuple(x+(y-x)*t for x,y in zip(a,q))
                    xyz=self._xyz(angles)
                if trace is not None and (k%5==0 or k==n):
                    trace.append(xyz[:2])
                check_segment(rules,prev,xyz[:2],angles[1],v,blend,label)
                prev,last=xyz[:2],angles
            a=q

    def _validate_trajectory_segments(self,update_label=True):
        r=self.get_current_robot()
        if not r:
            return []
        try:
            self._path_trace=[]
            self._preflight(r,self._points(r),True,self._path_trace)
            issues=[]
        except ValueError as exc:
            issues=[str(exc)]
        self._path_invalid=bool(issues)
        if update_label:
            message=issues[0] if issues else 'Путь от текущей позы через все точки допустим'
            for label in (self.traj_path_validation_lbl,self.zone_validation_lbl,self.viol_label):
                label.setWordWrap(True)
                label.setText(message)
                label.setStyleSheet('padding:4px;color:'+self.colors['err' if issues else 'ok'].name())
        return issues

    def _validate_zones(self):
        self._rules_changed()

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
        self.viol_label = QLabel('Проверка рабочей области')
        self.viol_label.hide()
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
        self.code_start=QPushButton('▶ START · PDL')
        self.code_start.clicked.connect(self._run_editor)
        cdl_top.addWidget(self.code_start)
        pause=QPushButton('HOLD')
        pause.clicked.connect(self._pendant_hold)
        cdl_top.addWidget(pause)
        cdl_top.addStretch()
        b_run = QPushButton('▶ Проверить PDL'); b_run.clicked.connect(self._pdl2_emulate_run)
        cdl_top.addWidget(b_run)
        b_save = QPushButton('💾 Сохранить .pdl'); b_save.clicked.connect(self._pdl2_save)
        cdl_top.addWidget(b_save)
        b_load = QPushButton('📂 Открыть .pdl/.txt'); b_load.clicked.connect(self._pdl2_load)
        cdl_top.addWidget(b_load)
        b_logs = QPushButton('Логи PDL')
        b_logs.clicked.connect(self._open_pdl_logs)
        b_stop = QPushButton('STOP PDL')
        b_stop.clicked.connect(self._stop_pdl)
        cdl.addLayout(cdl_top)
        self.pdl2_editor = QTextEdit()
        self.pdl2_editor.setAcceptRichText(False)
        self.pdl2_editor.setFont(QFont('Consolas', 10))
        self.pdl2_editor.setPlainText(self._pdl2_template())
        cdl.addWidget(self.pdl2_editor, 3)
        # PDL2 автодополнение (#7)
        self._setup_pdl2_autocomplete()
        self.pdl2_console = QTextEdit()
        self.pdl2_console.setReadOnly(True)
        self.pdl2_console.document().setMaximumBlockCount(300)
        self.pdl2_console.setMaximumHeight(120)
        self.pdl2_console.setPlaceholderText('Консоль winR1C-4 — вывод эмуляции запуска программы...')
        cdl.addWidget(self.pdl2_console)
        log_controls = QHBoxLayout()
        log_controls.addWidget(b_stop)
        self.pdl_trace_status = QLabel('Отсчёты MuJoCo: — · WRITE: —')
        log_controls.addWidget(self.pdl_trace_status, 1)
        b_export = QPushButton('Экспорт файла…')
        b_export.clicked.connect(self._export_pdl_log)
        log_controls.addWidget(b_export)
        log_controls.addWidget(b_logs)
        cdl.addLayout(log_controls)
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
        self.util_search_edit.setPlaceholderText('Ток / current, скорость / speed, MOVE, POS…')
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
        self.util_list.currentItemChanged.connect(self._util_selected)
        self.util_view=QTextEdit()
        self.util_view.setReadOnly(True)
        self.util_view.setFont(QFont('Consolas',11))
        utl.addWidget(self.util_view,2)
        self.insert_example=QPushButton('Добавить пример в редактор перед END')
        self.insert_example.clicked.connect(self._insert_example)
        utl.addWidget(self.insert_example)
        self.traj_tabs.addTab(tab_util,'Справочник PDL-2 / Motion')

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
        term=self.util_search_edit.text().strip().casefold()
        terms={term}
        for words in [('ток','current','ампер','mtr_curr'),('движение','move','motion'),
                      ('скорость','speed','velocity'),('момент','torque'),('позиция','position'),
                      ('задержка','delay'),('ускорение','acceleration'),('температура','temperature')]:
            if term in words:
                terms.update(words)
        self.util_list.clear()
        hits=[]
        for name,entry in self.PDL2_UTILITIES.items():
            body=' '.join((name,entry['description'],entry['syntax'],entry.get('example',''),str(entry['parameters']))).casefold()
            if term in ('ток','current','ампер','тока','токи','током'):
                if 'ток' in body or 'motor current' in body or name=='$MTR_CURR':
                    hits.append(name)
            elif any(w in body for w in terms):
                hits.append(name)
        hits.sort(key=lambda name:(name!='$MTR_CURR' if 'ток' in terms or term in ('тока','токи','током') else name.casefold()!=term,
                                   not self.PDL2_UTILITIES[name].get('simulation'),name))
        self.util_list.addItems(hits)
        if hits:
            self.util_list.setCurrentRow(0)
        else:
            self.util_desc.setText('Нет совпадений')
            self.util_view.clear()
            self.insert_example.setEnabled(False)

    def _util_selected(self,item,*args):
        if not item:
            return
        entry=self.PDL2_UTILITIES[item.text()]
        self.util_desc.setText(f"{item.text()}   ·   {entry['source']}   ·   Найдено: {self.util_list.count()}")
        lines=[entry['description'],'','СИНТАКСИС',entry['syntax'],'']
        lines.extend(f'{key} — {value}' for key,value in entry['parameters'])
        if entry.get('example'):
            lines.extend(['','ПРИМЕР',entry['example']])
        runnable=bool(entry.get('simulation'))
        lines.extend(['','Поддерживается в Simulation' if runnable else 'Для изучения. См. раздел руководства выше.'])
        self.util_view.setPlainText('\n'.join(lines))
        self.insert_example.setEnabled(runnable)

    def _insert_example(self):
        entry=self.PDL2_UTILITIES[self.util_list.currentItem().text()]
        if not entry.get('simulation'):
            return
        editor=self.pdl2_editor
        cursor=editor.textCursor()
        cursor.movePosition(cursor.End)
        while cursor.blockNumber()>0 and not re.match(r'(?i)^\s*END\b',cursor.block().text()):
            cursor.movePosition(cursor.PreviousBlock)
        if re.match(r'(?i)^\s*END\b',cursor.block().text()):
            cursor.movePosition(cursor.StartOfBlock)
        else:
            cursor.movePosition(cursor.End)
            cursor.insertText('\n')
        cursor.insertText('  '+entry['example']+'\n')
        self.traj_tabs.setCurrentIndex(1)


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
        phase, v = 'header', 80.  # Simulation default within the project speed rule.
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
            elif m := re.fullmatch(r'MOVE\s+(?:JOINT\s+)?TO\s*\{([^{}]+)\}',s):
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
        if self.sender() is self.pdl2_editor and self._pdl_vm is not None:
            self._stop_pdl()
            self._event('Редактирование остановило выполнение PDL','WARN')
        try:
            program = parse_program(self.pdl2_editor.toPlainText())
            msg = f'Проверен синтаксис {program.name}: {len(program.code)} инструкций. START · PDL для запуска. Цели MOVE проверяются при выполнении.'
            try:
                plan = self._compile(self.pdl2_editor.toPlainText())
                self._preflight(self.get_current_robot(),plan)
            except SyntaxError:
                msg += ' Динамическая программа: статический предпросмотр недоступен.'
            except ValueError as exc:
                msg += ' Статическая проверка пути: '+str(exc)
        except (SyntaxError, RecursionError) as exc:
            msg = 'Синтаксис PDL-2 · '+str(exc)
        if isinstance(self.sender(),QPushButton):
            self._event('Проверка PDL · '+msg,'INFO' if msg.startswith('Проверен') else 'ERROR')
        if self._pdl_vm is not None:
            self._pdl_console(msg+'\n')
        else:
            self.pdl2_console.setPlainText(msg)
        self.traj_canvas.update()

    def _pdl_console(self, text):
        cursor = self.pdl2_console.textCursor()
        cursor.movePosition(cursor.End)
        cursor.insertText(str(text))
        self.pdl2_console.setTextCursor(cursor)
        self.pdl2_console.ensureCursorVisible()

    def _open_pdl_logs(self):
        from PyQt5.QtCore import QUrl
        from PyQt5.QtGui import QDesktopServices
        if self._pdl_log_dir is None:
            self.statusBar().showMessage('Запустите PDL в Simulation: папка логов создаётся на каждый запуск.')
            return
        if not QDesktopServices.openUrl(QUrl.fromLocalFile(str(self._pdl_log_dir))):
            self.statusBar().showMessage(str(self._pdl_log_dir))

    def _export_pdl_log(self):
        import shutil
        if self._pdl_log_dir is None:
            self.statusBar().showMessage('Сначала запустите PDL в Simulation.')
            return
        try:
            root = self._pdl_log_dir
            files = sorted(str(p.relative_to(root)) for p in root.rglob('*')
                           if p.is_file() and not p.is_symlink() and not p.name.endswith('.tmp'))
            if not files:
                self.statusBar().showMessage('В последнем запуске пока нет файлов.')
                return
            selected, ok = QInputDialog.getItem(self, 'Экспорт логов последнего запуска',
                'Выберите файл (telemetry — отдельная запись MuJoCo):', files, 0, False)
            if not ok:
                return
            src = root / selected
            path, _ = QFileDialog.getSaveFileName(self, 'Сохранить копию лога',
                src.name, 'Все файлы (*.*)')
            if not path:
                return
            dst = Path(path)
            if src.resolve() == dst.resolve():
                self.statusBar().showMessage(f'Файл уже находится здесь: {src}')
                return
            shutil.copyfile(src, dst)
            self.statusBar().showMessage(f'Экспорт: {dst} · {dst.stat().st_size} байт')
        except OSError as exc:
            QMessageBox.warning(self, 'Экспорт лога', str(exc))

    def _trace_counts(self, trace):
        if trace is not None:
            self.pdl_trace_status.setText(f'Отсчёты MuJoCo: {trace.samples} · WRITE: {trace.writes}')

    def _abort_pdl(self, reason='STOP'):
        vm = self._pdl_vm
        self._pdl_vm = self._pdl_motion = None
        self._pdl_needs_frame = False
        self._pdl_scan_clock = None
        if vm is not None:
            vm.logs.close_all()
            trace = vm.logs.telemetry
            if trace is not None:
                try:
                    trace.finish(completed=vm.finished, reason=reason, pdl_files=vm.logs.file_stats)
                except OSError as exc:
                    self._pdl_console(f'Ошибка сохранения метаданных: {exc}\n')
                self._trace_counts(trace)
                self._pdl_console(f'\nMuJoCo: {trace.samples} отсчётов, WRITE: {trace.writes}.\n')
                if not trace.samples:
                    self._pdl_console('Нет фактических шагов MuJoCo: сравнивать движение пока нельзя.\n')
                if not trace.writes:
                    self._pdl_console('PDL не выполнила WRITE: см. причину остановки ниже.\n')
            for name, stats in vm.logs.file_stats.items():
                self._pdl_console(f"{name}: {stats['writes']} WRITE, {stats['newlines']} строк с NL, {stats['bytes']} байт.\n")
            self._pdl_console(f'\nPDL · {reason} · логи: {vm.logs.directory}\n')

    def _stop_pdl(self):
        if self._runtime_mode is not OperatingMode.SIMULATION or self.mode_combo.currentIndex() != 2:
            return
        self._on_mode_changed(2)
        self.statusBar().showMessage('PDL остановлена. Новый запуск по START')

    def _start_pdl(self, r):
        source = self._source(r)
        actual = tuple(j['angle'] for j in r.joints)
        if self._pdl_vm is not None and source == self._loaded and repr(r.rules) == self._active_rules:
            if self._pdl_motion is not None:
                self._pdl_motion.resume(actual)
            self._pdl_needs_frame = True
            self._current_feedback.reset()
            self._pdl_console('HOLD → START\n')
            return True
        self._abort_pdl('новый запуск')
        logs = None
        trace = None
        try:
            program = parse_program(source)
            bounds = parse_rules(r.rules)
            root = Path(QStandardPaths.writableLocation(QStandardPaths.AppLocalDataLocation))/'RebelS6'/'pdl_logs'
            logs = RunLogs(root, self._pdl_console)
            self._pdl_log_dir = logs.directory
            vm = Machine(program, logs)
            trace = RunTelemetry(logs.directory, program.name, source, float(self.physics.model.opt.timestep))
            logs.telemetry = trace
            trace.meta.update({"motion_profile":profile_metadata(),
                               "pdl_scan_period_s":PDL_SCAN_PERIOD_S,
                               "motion_target_period_s":float(self.physics.model.opt.timestep),
                               "joint_effort":"qfrc_actuator including J3 gravity compensation"})
            if logs.unavailable_parameters:
                trace.meta["unavailable_controller_parameters"] = sorted(logs.unavailable_parameters)
            logs.write_observer = trace.record_write
            self._pdl_vm = vm
            self._pdl_scan_clock = PdlScanClock()
            self._current_feedback.reset()
            self._pdl_needs_frame = True
            self._trace_counts(trace)
            self._loaded, self._active_rules, self._run_bounds = source,repr(r.rules),bounds
            self._previous_xy = self._xyz(actual)[:2]
            self._plan = []
            r.cycle_progress = 0.
            self.pdl2_console.setPlainText(f'PDL · {program.name} · Simulation (не реальный робот)\nЛоги: {logs.directory}\n')
            return True
        except (SyntaxError, ValueError, OSError, ArithmeticError, RecursionError) as exc:
            if logs is not None:
                logs.close_all()
            if trace is not None:
                try:
                    trace.finish(completed=False, reason=str(exc), pdl_files=logs.file_stats)
                except OSError:
                    pass
            self.pdl2_console.setPlainText(f'PDL-001 · {exc}')
            self._alarm(f'PDL-001 · {exc}')
            return False

    def _advance_pdl(self, r, step_dt=SIM_DT, first_in_batch=True):
        vm = self._pdl_vm
        if vm is not None and not (self._physics_enabled and self.physics.available and self.physics.connected):
            msg = 'PDL-003 · MuJoCo недоступен: выполнение и запись фактических данных остановлены'
            self._abort_pdl(msg)
            self._on_mode_changed(2)
            self._alarm(msg)
            return
        if vm is None or (first_in_batch and (self._loaded != self._source(r) or repr(r.rules) != self._active_rules)):
            self._on_mode_changed(2)
            self.statusBar().showMessage('Программа или правила изменены. Требуется START')
            return
        # The idle UI overwrites motor current with its hold estimate. Do not
        # let PDL read that at START/resume; first obtain a valid physics frame.
        if self._pdl_needs_frame:
            return
        actual = tuple(j['angle'] for j in r.joints)
        snapshot = Snapshot(actual, tuple(ax['curr_signed'] for ax in r.r1c4_axes),
                            time_s=vm.logs.telemetry.time_s)
        def submit(move):
            line = f'PDL строка {move.line}'
            q = self._cart(move.goal.xyz,line) if isinstance(move.goal,Position) else self._checked(move.goal,line)
            self._preflight(r,[(q,move.speed,move.linear)])
            self._pdl_motion = Motion(actual,q,move.speed,move.linear)
            self._event(f'PDL · строка {move.line} · MOVE {q} · {move.speed:g}%')
        try:
            if self._pdl_motion is not None:
                target, done = self._pdl_motion.update(
                    actual,step_dt,self.gen_ovr_slider.value(),AXIS_SPEEDS,self._xyz,
                    lambda xyz:self._cart(xyz,'PDL LIN'))
                for joint,value in zip(r.joints,target):
                    joint['target'] = value
                if done:
                    self._pdl_motion = None
                    if self.single_step.isChecked():
                        self._pendant_hold()
                        return
            scan_dt = self._pdl_scan_clock.consume(snapshot.time_s)
            if scan_dt is None:
                return
            vm.tick(scan_dt,snapshot,self._pdl_motion is not None,submit)
            r.cycle_progress = min(99.,100*vm.pc/max(1,len(vm.program.code)))
            if vm.finished:
                r.cycles_done += 1
                r.cycle_time_avg += (vm.elapsed-r.cycle_time_avg)/r.cycles_done
                r.cycle_progress = 100.
                self._abort_pdl(f'завершена за {vm.elapsed:.2f} с симуляции')
                self._on_mode_changed(2)
                self.statusBar().showMessage('PDL завершена. Логи PDL — открыть папку')
        except (ValueError, ArithmeticError, OSError, RecursionError) as exc:
            self._abort_pdl(str(exc))
            self._on_mode_changed(2)
            self._alarm(f'PDL-002 · {exc}')

    def _alarm(self,msg):
        r = self.get_current_robot()
        code,_,detail = msg.partition(' · ')
        if not any(a['code']==code and a['msg']==detail for a in r.r1c4_alarms):
            r.r1c4_alarms.append(dict(time=datetime.now().strftime('%H:%M:%S'),code=code,msg=detail))
            r.errors_shift += 1
            self._event(msg,'ERROR')
            self._fill_error_tree(r)
        self.statusBar().showMessage(msg)

    def _freeze(self,r):
        self._jog=None
        self._hold_active = True
        for j in r.joints:
            j['target'] = j['angle']
        self.physics.reset([j['angle']/1000 if j['kind']=='lin' else math.radians(j['angle']) for j in r.joints])

    def _on_mode_changed(self, idx):
        r = self.get_current_robot()
        if not r or self._runtime_mode is not OperatingMode.SIMULATION:
            return
        self._freeze(r)
        self._abort_pdl()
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
        return (self.pdl2_editor.toPlainText() if self.mode_combo.currentIndex()==2 else repr(r.waypoints))

    def _run_editor(self):
        if self._runtime_mode is not OperatingMode.SIMULATION:
            msg=('ReadOnly принимает только /joint_states' if self._runtime_mode is OperatingMode.REAL_READ_ONLY
                 else 'LiveSync: команды заблокированы. Нет проверенного адаптера R1C-4 и подтверждения цепи безопасности.')
            self.pdl2_console.setPlainText(msg)
            self._event(msg,'WARN')
            return
        self.mode_combo.setCurrentIndex(2)
        self._pendant_start()
        if self._pdl_vm is None and self._hold_active:
            self._pdl_console('\n'+self.statusBar().currentMessage()+'\n')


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
        if self._traj_mode and self.mode_combo.currentIndex()==2:
            if not self._start_pdl(r):
                return
        elif self._traj_mode:
            source = self._source(r)
            if not self._plan or source != self._loaded or repr(r.rules)!=self._active_rules:
                try:
                    plan = self._points(r)
                    self._preflight(r,plan,self.mode_combo.currentIndex()==1)
                    self._active_rules=repr(r.rules)
                    self._run_bounds=parse_rules(r.rules)
                    self._previous_xy=self._xyz(tuple(j['angle'] for j in r.joints))[:2]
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
        self._event('START · '+r.r1c4_mode)
        if self._traj_mode:
            self._reported_step=None

    def _pendant_hold(self):
        if self._runtime_mode is OperatingMode.SIMULATION:
            r = self.get_current_robot()
            if not r.r1c4_estop or not self.drive.isChecked():
                return
            self._freeze(r)
            self._apply_runtime_interlock()
            r.r1c4_prog_status = 'HELD'
            self._event('HOLD · продолжение по START')

    def _advance(self,r):
        if self.mode_combo.currentIndex()==2:
            self._advance_pdl(r)
            return
        if not self._plan or self._loaded != self._source(r) or repr(r.rules)!=self._active_rules:
            self._on_mode_changed(self.mode_combo.currentIndex())
            self._event('Изменились правила или траектория. Требуется START','WARN')
            self.statusBar().showMessage('Программа изменена. Требуется START')
            return
        q,v,linear = self._plan[self._step]
        if self._reported_step!=self._step:
            self._reported_step=self._step
            self._event(f'{r.r1c4_mode} · шаг {self._step+1}/{len(self._plan)} · '+
                        (f'DELAY {v:g} с' if q is None else f'{"LIN" if linear else "PTP"} {q} · {v:g}%'))
        a = self._origin
        self._elapsed += .02
        if q is None:
            self._fraction += .02/max(.02,v)
        else:
            duration = max(.25, 1.5*max(abs(x-y)/limit for x,y,limit in zip(a,q,AXIS_SPEEDS)))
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
            self._event(f'Завершён цикл {r.cycles_done} за {self._elapsed:.2f} с')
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
            data=Path(path).read_bytes()
            try:
                code=data.decode('utf-8-sig')
            except UnicodeDecodeError:
                code=data.decode('cp1251')
            self.pdl2_editor.setPlainText(code)
            self.mode_combo.setCurrentIndex(2)
            self._on_mode_changed(2)
            self._pdl2_emulate_run()
            self.traj_tabs.setCurrentIndex(1)
            host=self.traj_tabs
            while host and self.nav_bar.indexOf(host)<0:
                host=host.parentWidget()
            if host:
                self.nav_bar.setCurrentWidget(host)
            self._event('Загружен '+Path(path).name+' · '+self.pdl2_console.toPlainText())
        except Exception as e:
            QMessageBox.critical(self, 'Ошибка загрузки', str(e))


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
            'Simulation','RealRobotReadOnly','RealRobotLiveSync · заблокирован',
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
        self.jog_grp = QGroupBox('Ручное управление · удерживайте − / + для движения · скорость задания при текущем GenOVR')
        self.jog_labels=[]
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
            self.jog_labels.append(lbl)
            jog_lay.addWidget(lbl, 0, col * 3, 1, 3)
            # Кнопка «−»
            btn_minus = QPushButton('−')
            btn_minus.setFixedSize(36, 36)
            btn_minus.setStyleSheet('font-size: 16px; font-weight: bold;')
            self._bind_jog(btn_minus,col,-1)
            jog_lay.addWidget(btn_minus, 1, col * 3)
            # Значение — редактируемая ячейка; Enter/выход применяет число.
            val_edit = QLineEdit('0.000')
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
            self._bind_jog(btn_plus,col,1)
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
        self.axis_table.setHorizontalHeaderLabels(['Ось', 'Позиция (°/мм)', 'Скорость', 'Ток со знаком (А)', 'Темп (°C)'])
        self.axis_table.horizontalHeaderItem(3).setToolTip('Оценка знакового тока по усилию актуатора (PDL). Энергетический/тепловой монитор использует неотрицательный модуль.')
        self.axis_table.horizontalHeaderItem(4).setToolTip('Расчётная температура обмоток в симуляции; не показание датчика. В режиме ROS 2 — нет данных.')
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
        r=self.get_current_robot()
        if self._runtime_mode is OperatingMode.SIMULATION and idx:
            self._sim_pose=[j['angle'] for j in r.joints]
            self._freeze(r)
            self._abort_pdl('смена режима Simulation')
            self._plan=[]
        self._fresh=False
        self._delay_count=[0]*4
        self._event('Источник · '+self.runtime_mode_combo.currentText())
        self.header_sub.setText(('MuJoCo · локальная симуляция','ROS 2 · только /joint_states','LiveSync · нет канала команд R1C-4')[idx])
        self.code_start.setText(('▶ START · PDL','Только чтение','LiveSync · почему заблокировано?')[idx])
        self.mode_badge.setText(('SIM','ReadOnly','LiveSync · LOCK')[idx])
        if idx and self._mock_telemetry:
            self.header_sub.setText('ROS 2 · MOCK / синтетические данные')
            self.mode_badge.setText('MOCK · LOCK')
        self.energy_tabs.setTabEnabled(0,idx==0)
        if idx:
            self.energy_tabs.setCurrentIndex(1)
        if idx == 0:
            for j,pos in zip(r.joints,self._sim_pose):
                j['angle']=pos
            self.control_arbiter.set_estop(not r.r1c4_estop)
            self._runtime_mode = OperatingMode.SIMULATION
            self.control_arbiter.set_mode(OperatingMode.SIMULATION, owner='pendant')
            self.ros_state_worker.stop()
            self._on_mode_changed(self.mode_combo.currentIndex())
            self.energy_tabs.setCurrentIndex(0)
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
        self.samples.switch(self._runtime_mode)
        self.service.set_source(idx==0)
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
        self._sync_overview_controls()


    def _on_ros_joint_state(self, snapshot):
        self._ros_snapshot=snapshot

    def _feedback_tick(self,r):
        worker=self.ros_state_worker
        sample=worker.latest
        self._fresh=False
        self._feedback_age=None
        if worker.error:
            return 'Ошибка ROS 2: '+worker.error
        if worker.sample_error:
            return 'Некорректный JointState: '+worker.sample_error
        if sample is None:
            return 'Ожидание '+worker.topic
        age=time.monotonic()-sample.received_s if sample.received_s else time.time()-sample.stamp_s
        if not math.isfinite(age) or age<0:
            return 'Ошибка времени ROS 2'
        self._feedback_age=age
        if age>2:
            return 'Нет связи более 2 с'
        if age>.5:
            return 'Данные старше 0,5 с'
        names=[re.sub(r'^JOINT_A([1-4])$',r'J\1',name.upper()) for name in sample.names]
        if len(sample.positions)!=len(names) or any(names.count('J'+str(i))!=1 for i in range(1,5)):
            return 'Неполный набор J1…J4'
        updates=[]
        for j in r.joints:
            i=names.index(j['name'])
            scale=1000 if j['kind']=='lin' else 180/math.pi
            pos=sample.positions[i]*scale
            if not j['min']-1e-4<=pos<=j['max']+1e-4:
                return 'Вне диапазона '+j['name']
            speed=sample.velocities[i]*scale if len(sample.velocities)==len(names) else None
            effort=sample.efforts[i] if len(sample.efforts)==len(names) else None
            if any(x is not None and not math.isfinite(x) for x in (speed,effort)):
                return 'Ошибка данных ROS 2'
            updates.append((max(j['min'],min(j['max'],pos)),speed,effort))
        for j,axis,(pos,speed,effort) in zip(r.joints,r.r1c4_axes,updates):
            j['target']=j['angle']=pos
            axis.update(pos=pos,speed=speed or 0.,has_velocity=speed is not None,effort=effort)
        self._fresh=True
        return 'ROS 2 · данные актуальны'


    def _update_pendant_runtime_status(self):
        if not hasattr(self, 'runtime_status_lbl'):
            return
        snap = self.control_arbiter.snapshot()
        self.runtime_status_lbl.setText(
            f"{'MOCK / ' if self._mock_telemetry and self._runtime_mode is not OperatingMode.SIMULATION else ''}{snap['mode'].value.upper()} / servo={'ON' if snap['servo_on'] else 'OFF'} / "
            f"E-stop={'ACTIVE' if snap['estop'] else 'RESET'}"
        )


    def _bind_jog(self,button,index,direction):
        button.setAutoRepeat(False)
        button.setToolTip('Удерживайте для движения. Скорость задаёт GenOVR.')
        button.pressed.connect(lambda: self._begin_jog(button,index,direction))
        button.released.connect(lambda: self._end_jog(button))
        button.installEventFilter(self)

    def _jog_ready(self,r):
        return (r is not None and self._runtime_mode is OperatingMode.SIMULATION
                and self._manual_mode and not self._hold_active and r.r1c4_estop
                and self.drive.isChecked() and self.physics.connected)

    def _begin_jog(self,button,index,direction):
        r=self.get_current_robot()
        if not self._jog_ready(r) or self._jog is not None:
            return
        self._jog=(button,index,direction,False)

    def _end_jog(self,button):
        if self._jog and self._jog[0] is button:
            r=self.get_current_robot()
            # A tap entirely between timer ticks is one control period.
            if not self._jog[3] and self._jog_ready(r):
                self._step_jog(r)
            self._jog=None

    def _step_jog(self,r):
        button,i,direction,started=self._jog
        j=r.joints[i]
        rate=manual_rates(r.joints[1]['angle'],self.gen_ovr_slider.value())[i]
        # Replace pending typed destinations with the current actuator command.
        if not started:
            for k,joint in enumerate(r.joints):
                ctrl=self.physics.data.ctrl[k]
                joint['target']=float(ctrl*1000 if k==2 else math.degrees(ctrl))
        value=j['target']+direction*rate*SIM_DT
        j['target']=min(j['max'],max(j['min'],value))
        self._jog=(button,i,direction,True)

    def _update_jog_rates(self,r):
        rates=manual_rates(r.joints[1]['angle'],self.gen_ovr_slider.value())
        for i,rate in enumerate(rates):
            unit='мм/с' if i==2 else '°/с'
            title=f'J{i+1}   ·   {rate:.3f} {unit}'
            self.jog_labels[i].setText(title)
            if getattr(self,'_ov_full',False):
                self.ov_names[i].setText(title)

    def _update_jog_label(self, name, value):
        """Обновить редактируемое поле JOG, не затирая ввод в процессе."""
        edit = self.pendant_jog_edits.get(name)
        if edit is None or edit.hasFocus():
            return
        edit.setText(f'{value:.3f}')

    def _on_joint_edit_finished(self, name, edit):
        """Применить значение, введённое оператором в ячейку J1..J4."""
        if self._runtime_mode is not OperatingMode.SIMULATION or not getattr(self, '_manual_mode', False) or self._hold_active:
            return
        r = self.get_current_robot()
        if r is None:
            return
        if not edit.isModified():
            return
        text = edit.text().strip().replace(',', '.')
        try:
            value = float(text)
        except ValueError:
            self.statusBar().showMessage(f'{name}: введите число')
            for j in r.joints:
                if j['name'] == name:
                    edit.setText(f'{j["angle"]:.3f}')
                    return
            return
        for j in r.joints:
            if j['name'] != name:
                continue
            if not j['min'] <= value <= j['max']:
                self._alarm(f"SIM-101 · {name}: {value}, допустимо {j['min']}…{j['max']}")
                edit.setText(f"{j['angle']:.3f}")
                return
            j['target'] = value
            if not self._physics_enabled:
                j['angle'] = value
            edit.setText(f'{value:.3f}')
            unit = 'мм' if j['kind'] == 'lin' else '°'
            self.statusBar().showMessage(f'{name}: установлено {value:.3f} {unit}')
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
        self._abort_pdl('E-STOP')
        self._plan = []
        self._alarm('SIM-001 · E-STOP')
        r.status = 'E-STOP АКТИВЕН'
        r.r1c4_prog_status = 'STOPPED'
        self._event('E-STOP нажат','WARN')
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
        self._event('RESET · ошибка сброшена')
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
        b2 = QPushButton('Экспорт сеанса'); b2.clicked.connect(self.export_logs)
        if self.log_dir:
            from PyQt5.QtGui import QDesktopServices
            from PyQt5.QtCore import QUrl
            folder=QPushButton('Открыть папку логов')
            folder.clicked.connect(lambda:QDesktopServices.openUrl(QUrl.fromLocalFile(str(self.log_dir))))
            row.addWidget(folder)
        else:
            row.addWidget(QLabel('Нет доступа к папке логов. Используйте экспорт.'))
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
        self.service.reload()
        self._redraw_diagnostics()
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
        self.scada_title.setText(f'SCADA   /   {r.name}')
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


    def _apply_physics_feedback(self, r, positions, velocities, dt_s=SIM_DT):
        if len(positions) != 4 or len(velocities) != 4 or len(r.joints) != 4:
            raise ValueError('нет полного кадра четырёх осей')
        # Joint-side generalized actuator force also includes J3's modeled
        # active gravity compensation (unlike actuator_force).
        efforts = tuple(float(self.physics.data.qfrc_actuator[d])
                        for d in self.physics.joint_dof_addrs)
        accelerations = tuple(float(self.physics.data.qacc[d])
                              for d in self.physics.joint_dof_addrs)
        currents = self._current_feedback.update(
            position=positions,velocity=velocities,acceleration=accelerations,
            efforts=efforts,effort_limits=self.physics.MOTOR_FORCES,
            rated_currents=tuple(MOTORS[i][1] for i in range(4)),dt=dt_s)
        signed_velocities = []
        for i,j in enumerate(r.joints):
            raw = float(positions[i])*1000. if j['kind']=='lin' else math.degrees(positions[i])
            vel = float(velocities[i])*1000. if j['kind']=='lin' else math.degrees(velocities[i])
            if not math.isfinite(raw) or not math.isfinite(vel):
                raise ValueError('нечисловая позиция или скорость MuJoCo')
            position = max(j['min'], min(j['max'], raw))
            j['travel'] = j.get('travel',0.) + abs(position-j['angle'])
            j['angle'] = position
            axis = r.r1c4_axes[i]
            effort = efforts[i]
            cur = currents[i]
            axis.update(pos=position,speed=abs(vel),effort=effort,
                        curr=cur.heating_a,curr_signed=cur.signed_a)
            j['load'] = 100*cur.effort_ratio
            signed_velocities.append(vel)
        return tuple(signed_velocities)

    def _run_pdl_physics(self, r):
        """One target/feedback per 1 ms step; VM scan every 2 ms of model time."""
        trace = self._pdl_vm.logs.telemetry
        elapsed = 0.
        current_integrals = [0.]*4
        try:
            if not (self._physics_enabled and self.physics.available and self.physics.connected):
                raise ValueError('MuJoCo недоступен')
            step_dt = float(self.physics.model.opt.timestep)
            def advance(dt, first):
                if self._hold_active or self._pdl_vm is None:
                    return False
                self._advance_pdl(r,step_dt=dt,first_in_batch=first)
                return self._pdl_vm is not None and not self._hold_active

            def step():
                before = float(self.physics.data.time)
                self.physics.set_target_positions([
                    j.get('target',j['angle'])/1000. if j['kind']=='lin'
                    else math.radians(j.get('target',j['angle'])) for j in r.joints])
                positions,velocities = self.physics.step(1)
                return float(self.physics.data.time)-before,positions,velocities

            def record(frame):
                nonlocal elapsed
                dt,positions,velocities = frame
                if not math.isfinite(dt) or dt <= 0:
                    raise ValueError('физическое время MuJoCo не изменилось')
                vm = self._pdl_vm
                signed_vel = self._apply_physics_feedback(r,positions,velocities,dt_s=dt)
                update_motor_temperatures(r.joints,r.r1c4_axes,simulation=True,powered=True,dt_s=dt)
                elapsed += dt
                for i,axis in enumerate(r.r1c4_axes):
                    current_integrals[i] += axis['curr']*dt
                if self._pdl_needs_frame:
                    phase = 'initial_feedback' if trace.samples == 0 else 'resume_feedback'
                else:
                    phase = ('move_blocking' if vm.wait_motion else 'move_advance') if self._pdl_motion is not None else ('delay' if vm.wait > 0 else 'run')
                trace.record_step(dt=dt,actual=tuple(j['angle'] for j in r.joints),
                    target=tuple(j.get('target',j['angle']) for j in r.joints),
                    velocity=signed_vel,current=tuple(ax['curr'] for ax in r.r1c4_axes),
                    signed_current=tuple(ax['curr_signed'] for ax in r.r1c4_axes),
                    effort=tuple(ax['effort'] for ax in r.r1c4_axes),
                    temperature=tuple(j['temp'] for j in r.joints),
                    cycle=vm.values.get('CYCLE_COUNT'),pdl_sample=vm.values.get('SAMPLE_COUNT'),
                    line=vm.line,phase=phase,gen_override=self.gen_ovr_slider.value(),
                    program_override=vm.values['$PROG_SPD_OVR'])
                self._pdl_needs_frame = False
                xy = self._xyz(tuple(j['angle'] for j in r.joints))[:2]
                check_segment(self._run_bounds,self._previous_xy,xy,r.joints[1]['angle'],0,0,'Фактический TCP')
                self._previous_xy = xy
                return True

            run_pdl_batch(self.physics.PHYSICS_SUBSTEPS,step_dt,advance,step,record)
            self._trace_counts(trace)
        except (OSError,ValueError,TypeError,RuntimeError,ArithmeticError) as exc:
            msg = f'PDL-004 · физика/запись телеметрии: {exc}'
            self._abort_pdl(msg)
            self._on_mode_changed(2)
            self._alarm(msg)
        return elapsed,current_integrals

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
        simulation=not (real_read_only or live_sync)
        if not simulation:
            self._feedback=self._feedback_tick(r)
            if self._mock_telemetry:
                self._feedback='MOCK · '+self._feedback
        elif not r.r1c4_estop:
            self._update_status_panels(r)

        speed = self.gen_ovr_slider.value()/100
        # 20 мс таймер → scale = 20/80 = 0.25; инкремент = 0.06 * speed * 4 * 0.25 = 0.06 * speed
        self.sim_t += 0.06 * speed * 4 * 0.25
        t = self.sim_t

        pdl_batch = bool(simulation and motion_enabled and self._traj_mode and self._pdl_vm is not None)
        if real_read_only or live_sync:
            pass
        elif not motion_enabled:
            pass
        elif self._traj_mode and not pdl_batch:
            self._advance(r)
            motion_enabled = not self._hold_active

        if self._jog:
            if self._jog[0].isDown() and motion_enabled and self._jog_ready(r):
                self._step_jog(r)
            else:
                self._jog=None
        if simulation:
            self._update_jog_rates(r)
        else:
            for i,lbl in enumerate(self.jog_labels):
                lbl.setText(f'J{i+1} · только чтение')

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

        # PDL: 20 one-millisecond physics frames per GUI batch. Other modes
        # retain their original single 20 ms physics batch.
        pdl_elapsed, pdl_integrated_currents = 0., None
        if not simulation:
            pass
        elif pdl_batch:
            pdl_elapsed,pdl_integrated_currents = self._run_pdl_physics(r)
        elif motion_enabled and self._physics_enabled and self.physics.available and self.physics.connected:
            target_rad = [
                (j.get('target', j['angle']) / 1000.0 if j['kind'] == 'lin'
                 else math.radians(j.get('target', j['angle'])))
                for j in r.joints
            ]
            if self._manual_mode:
                for i,rate in enumerate(manual_rates(r.joints[1]['angle'],self.gen_ovr_slider.value())):
                    step = SIM_DT*(rate/1000 if i==2 else math.radians(rate))
                    current = self.physics.data.ctrl[i]
                    target_rad[i] = min(current+step,max(current-step,target_rad[i]))
            self.physics.set_target_positions(target_rad)
            positions, velocities = self.physics.step(self.physics.PHYSICS_SUBSTEPS)
            self._apply_physics_feedback(r,positions,velocities)
        else:
            self._current_feedback.reset()
            powered=bool(self.drive.isChecked() and r.r1c4_estop)
            for i,(j,axis) in enumerate(zip(r.joints,r.r1c4_axes)):
                j['load']=0.
                axis.update(pos=j['angle'],speed=0.,curr=IDLE_A if powered else 0.,curr_signed=0.,effort=0.)
                if i==2 and powered and self.physics.available and self.physics.connected:
                    # No new physical step in HOLD: static support estimate at
                    # the last modeled pose, not claimed as a new sensor frame.
                    effort=float(self.physics.data.qfrc_gravcomp[self.physics.joint_dof_addrs[i]])
                    cur=estimate_j3_hold_current(effort,self.physics.MOTOR_FORCES[i],MOTORS[i][1])
                    axis.update(curr=cur.heating_a,curr_signed=cur.signed_a,effort=effort)
                    j['load']=100*cur.effort_ratio
        if simulation:
            if not pdl_batch:
                update_motor_temperatures(
                    r.joints, r.r1c4_axes, simulation=True,
                    powered=bool(self.drive.isChecked() and r.r1c4_estop),dt_s=SIM_DT)
            r.current_a=sum(axis['curr'] for axis in r.r1c4_axes)
            r.vacuum=4.8 if self.drive.isChecked() and r.r1c4_io['GRIPPER_CLOSED'] else 0.

        # 3. Прямая кинематика TCP по фактическим углам j['angle']
        a1 = math.radians(r.joints[0]['angle'])
        a2 = math.radians(r.joints[1]['angle'])
        r.tcp['x'] = L1 * math.cos(a1) + L2 * math.cos(a1 + a2)
        r.tcp['y'] = L1 * math.sin(a1) + L2 * math.sin(a1 + a2)
        r.tcp['z'] = r.joints[2]['angle'] if len(r.joints) > 2 else 0


        if simulation and not pdl_batch and self._traj_mode and (self._plan or self._pdl_vm is not None) and not self._hold_active:
            xy=(r.tcp['x'],r.tcp['y'])
            try:
                check_segment(self._run_bounds,self._previous_xy,xy,r.joints[1]['angle'],0,0,'Фактический TCP')
            except ValueError as exc:
                self._pendant_hold()
                self._abort_pdl(str(exc))
                self._plan=[]
                self._alarm(str(exc))
            self._previous_xy=xy

        # Энергия интегрируется независимо от того, открыта ли вкладка.
        if not (real_read_only or live_sync):
            self._update_energy_monitor(r,pdl_elapsed if pdl_batch else SIM_DT,integrated_currents=pdl_integrated_currents)


        # Статус R1C-4
        crit = any(j['load'] >= 88 for j in r.joints)
        warn = any(j['load'] >= 70 or j['temp'] > 40 for j in r.joints)

        if not simulation:
            r.status=('LiveSync · команды заблокированы' if live_sync else 'ReadOnly')+' · '+self._feedback
            r.r1c4_prog_status='Только чтение'
            col=self.colors['accent' if self._fresh else 'warn']
        elif not r.r1c4_estop:
            r.status = 'E-STOP АКТИВЕН'
            r.r1c4_prog_status = 'STOPPED'
            col = self.colors['err']
        else:
            r.status = 'Перегрузка!' if crit else r.r1c4_mode+' · '+r.r1c4_prog_status
            col = self.colors['err'] if crit else (self.colors['warn'] if warn else self.colors['ok'])

        if self.ov_controls.isVisible():
            self._sync_overview_controls()
        self.ov_status.setText(f'● {r.status}')
        self.ov_status.setStyleSheet(f'color: {col.name()}; font-weight: bold;')
        if hasattr(self, 'st_status'):
            self.st_status.setText(('E-STOP' if not r.r1c4_estop else 'MuJoCo') if simulation else ('ROS 2' if self._fresh else 'Нет свежих данных'))
            self.st_batt.setVisible(simulation)
            self.st_status.setStyleSheet(f'color: {col.name()}; font-weight: bold; font-size: 11px; padding: 0 10px;')
            self.st_batt.setText(f'🔋 {r.battery:.0f} %')

        # Обновление UI R1C-4

        self.r1c4_prog_lbl.setText(f'Программа: {r.r1c4_prog_status}')
        self.r1c4_prog_lbl.setStyleSheet(f'font-weight: bold; font-size: 13px; color: {self.colors["accent"].name()};')


        # Таблица осей
        self.axis_table.setRowCount(len(r.r1c4_axes))
        for i, ax in enumerate(r.r1c4_axes):
            self.axis_table.setItem(i, 0, QTableWidgetItem(ax['name']))
            self.axis_table.setItem(i, 1, QTableWidgetItem(f"{ax['pos']:+.3f}"))
            self.axis_table.setItem(i, 2, QTableWidgetItem(f"{ax['speed']:.3f}"))
            self.axis_table.setItem(i, 3, QTableWidgetItem(f"{ax.get('curr_signed',0.):+.3f}"))
            self.axis_table.setItem(i, 4, QTableWidgetItem(f"{ax['temp']:.3f}"))
            if not simulation:
                for column in (3,4):
                    self.axis_table.item(i,column).setText('—')
                if not self._fresh:
                    self.axis_table.item(i,1).setText('—')
                if not self._fresh or not ax.get('has_velocity'):
                    self.axis_table.item(i,2).setText('—')

        # Таблица суставов (обзор)
        self.joint_table.setRowCount(len(r.joints))
        for i, j in enumerate(r.joints):
            vals = [j['name'], f"{j['angle']:+.3f}", f"{j['min']:.3f}", f"{j['max']:.3f}", f"{j['temp']:.3f}", f"{j['load']:.3f}"]
            if not simulation:
                vals[4:]=['—','—']
                if not self._fresh:
                    vals[1]='—'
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
        if simulation:
            r.uptime_h += .02/3600
        for key,label in self.stat_vals.items():
            value = getattr(r,key)
            label.setText(f'{value:.2f} с' if key=='cycle_time_avg' else
                          f'{value:.3f} ч' if key=='uptime_h' else str(value))

        self._build_alarm_strip(r)
        self._log_tick+=1
        if self._log_tick%25==0 and (self._hold_active or self._manual_mode) and simulation:
            self._refresh_path()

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
                    if not simulation and not self._fresh:
                        self.pendant_jog_edits[j['name']].setText('—')
                    else:
                        self._update_jog_label(j['name'], j['angle'])
                    # Обновить внутреннее jog_values для синхронизации
                    if hasattr(self, 'pendant_jog_values'):
                        ratio = (j['angle'] - j['min']) / (j['max'] - j['min']) if j['max'] != j['min'] else 0.5
                        self.pendant_jog_values[j['name']] = int(ratio * 20000 - 10000)

        self.scada_schema.sample(r)
        if self.scada_schema.isVisible() and self._log_tick % 3 == 0:
            self.scada_schema.update()

        # Обновить ARM_POS / ARM_JNTP на пульте (по образцу TP5 Motion Page) — всегда,
        # потому что пульт должен показывать live данные даже когда не активен
        if hasattr(self, 'arm_pos_labels'):
            self.arm_pos_labels['X'].setText(f'{r.tcp["x"]:.3f}')
            self.arm_pos_labels['Y'].setText(f'{r.tcp["y"]:.3f}')
            self.arm_pos_labels['Z'].setText(f'{r.tcp["z"]:.3f}')
            a1 = math.radians(r.joints[0]['angle'])
            a2 = math.radians(r.joints[1]['angle'])
            # Euler angles (упрощённо для SCARA: A=J1+J2, E=0, R=0)
            self.arm_pos_labels['A'].setText(f'{r.joints[0]["angle"] + r.joints[1]["angle"]:.3f}°')
            self.arm_pos_labels['E'].setText('0.000°')
            self.arm_pos_labels['R'].setText('0.000°')
            for i, jn in enumerate(['J1', 'J2', 'J3', 'J4']):
                if i < len(r.joints):
                    unit = 'мм' if r.joints[i]['kind'] == 'lin' else '°'
                    self.arm_pos_labels[jn].setText(f'{r.joints[i]["angle"]:.3f}{unit}')
        if not simulation and not self._fresh:
            for label in self.arm_pos_labels.values():
                label.setText('—')

    def closeEvent(self,event):
        self.sim_timer.stop()
        self._abort_pdl('закрытие приложения')
        self.ros_state_worker.stop()
        for handler in list(self.logger.handlers):
            self.logger.removeHandler(handler)
            handler.close()
        super().closeEvent(event)

    def _init_log(self):
        self.log_dir=Path(QStandardPaths.writableLocation(QStandardPaths.AppLocalDataLocation))/'RebelS6'/'logs'
        self.logger=logging.Logger('RebelS6')
        try:
            self.log_dir.mkdir(parents=True,exist_ok=True)
            handler=RotatingFileHandler(self.log_dir/'rebel.log',maxBytes=2000000,backupCount=4,encoding='utf-8')
            handler.setFormatter(logging.Formatter('%(asctime)s %(levelname)s: %(message)s'))
            self.logger.addHandler(handler)
        except OSError:
            self.log_dir=None

    def _event(self,msg,level='INFO'):
        r=self.get_current_robot()
        if not r:
            return
        self.logger.log(getattr(logging,level),msg)
        r.logs.append(f'[{datetime.now():%H:%M:%S}] {level}: {msg}')
        r.logs=r.logs[-5000:]
        self._render_logs()
        if self.mode_combo.currentIndex()==2:
            cursor=self.pdl2_console.textCursor()
            cursor.movePosition(cursor.End)
            cursor.insertText(f'\n{level} · {msg}')
            self.pdl2_console.setTextCursor(cursor)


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
                    item.setText(f"{j['angle']:+.3f}")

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
        self.rules_list.blockSignals(True)
        self.rules_list.clear()
        for rule in r.rules:
            item=QListWidgetItem(rule['label']+(' · '+rule['value'] if rule['type']=='safe_zone_poly' else ''))
            item.setToolTip(HELP.get(rule['type'],''))
            item.setFlags(item.flags() | Qt.ItemIsUserCheckable)
            item.setCheckState(Qt.Checked if rule['enabled'] else Qt.Unchecked)
            item.setData(Qt.UserRole, id(rule))
            self.rules_list.addItem(item)
        self.rules_list.blockSignals(False)
        self._rules_changed()

    def _sync_rules_checks(self):
        r = self.get_current_robot()
        for i in range(self.rules_list.count()):
            item = self.rules_list.item(i)
            if i < len(r.rules):
                r.rules[i]['enabled'] = item.checkState() == Qt.Checked

    def _edit_rule(self,item):
        rule=self.get_current_robot().rules[self.rules_list.row(item)]
        title=next((key for key,definition in RULE_TYPES.items() if definition[0]==rule['type']),None)
        if not title or rule['type'] in ('joint_limits','singularity'):
            return
        value,ok=QInputDialog.getText(self,title,HELP[rule['type']],text=rule['value'])
        if ok:
            rule.update(value=value.strip(),label=title if rule['type']=='safe_zone_poly' else title+' · '+value)
            self._load_rules_list()

    def add_rule(self):
        r = self.get_current_robot()
        label = self.rule_type_combo.currentText()
        key, hint, default = RULE_TYPES[label]
        value,ok=('',True) if key in ('joint_limits','singularity') else QInputDialog.getText(
            self,label,HELP[key]+'\n'+hint,text=default)
        if not ok: return
        text = label if key=='safe_zone_poly' else label+' · '+value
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
        self._rules_changed()
        self._event(self.zone_validation_lbl.text(),'WARN' if self._path_invalid else 'INFO')

    def _render_logs(self):
        r = self.get_current_robot()
        if r is None: return
        flt = self.log_filter.currentText()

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
                f.write('\n'.join(r.logs))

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
