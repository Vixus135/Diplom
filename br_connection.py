"""Background PLC monitor for the COMAU twin. No control datagrams or drive commands."""
from __future__ import annotations
import ipaddress
import json
import os
from pathlib import Path
import queue
import re
import socket
import subprocess
import sys
import threading
import time

from comau_telemetry import TelemetryGate, UDPReceiver, PORT

ROOT = Path(__file__).resolve().parent
MODES = {1: "read_only", 2: "live_sync"}


def settings():
    path = ROOT / "br_connection.json"
    cfg = json.loads(path.read_text(encoding="utf-8-sig")) if path.exists() else {}
    if not isinstance(cfg, dict):
        raise ValueError("Проверь br_connection.json")
    return cfg


def plc_address(cfg):
    value = str(cfg.get("plc_ip") or os.getenv("COMAU_PLC_IP", ""))
    if not value:
        raise ValueError("Укажи plc_ip в br_connection.json или COMAU_PLC_IP")
    ip = ipaddress.IPv4Address(value)
    if ip.is_multicast or ip.is_unspecified or ip.is_loopback or ip.is_reserved:
        raise ValueError("Нужен IPv4-адрес ПЛК")
    return str(ip)


def local_address(cfg, plc):
    if cfg.get("bind_ip"):
        local = str(ipaddress.IPv4Address(cfg["bind_ip"]))
    else:
        # Route lookup only. UDP connect here transmits no payload.
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.connect((plc, PORT))
            local = sock.getsockname()[0]
    if local == plc:
        raise ValueError("Адрес ПЛК совпадает с адресом ПК")
    return local


def ping(plc):
    win = os.name == "nt"
    cmd = ["ping", "-n", "1", "-w", "900", plc] if win else ["ping", "-c", "1", plc]
    try:
        result = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                timeout=2, creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
        # Windows may return 0 for an ICMP 'destination unreachable' response.
        return "OK" if result.returncode == 0 and (not win or re.search(rb"TTL\s*=",result.stdout,re.I)) else "нет ответа"
    except subprocess.TimeoutExpired:
        return "тайм-аут"
    except OSError:
        return "недоступен"


def filtered(status, mode):
    if mode not in MODES:
        raise ValueError("unsupported source")
    result = dict(status, mode=MODES[mode], commands_enabled=False)
    if status.get("pdo") is not None:
        images = status["pdo"]
        result["pdo"] = {"comau_to_plc": images["comau_to_plc"]}
        if mode == 2:
            result["pdo"]["plc_to_comau"] = images["plc_to_comau"]
    return result


class Publisher:
    def __init__(self):
        import rclpy
        from rclpy.context import Context
        from rclpy.qos import qos_profile_sensor_data
        from std_msgs.msg import String
        self.message = String
        self.context = Context()
        self.node = None
        self.context.init(args=[])
        try:
            self.node = rclpy.create_node("comau_background_monitor", context=self.context)
            self.status = self.node.create_publisher(String, "/comau/telemetry_status", 10)
            self.pdo = self.node.create_publisher(String, "/comau/pdo_snapshot", qos_profile_sensor_data)
        except Exception:
            self.close()
            raise

    def send(self, data, fresh, report):
        msg = self.message()
        msg.data = json.dumps(data, allow_nan=False)
        if fresh:
            self.pdo.publish(msg)
        if report:
            self.status.publish(msg)

    def close(self):
        if self.node is not None:
            self.node.destroy_node()
        if self.context.ok():
            self.context.shutdown()


def monitor(mode, stop, emit, cfg):
    plc = plc_address(cfg)
    emit(f"B&R {plc} · ping…", None)
    answer = ping(plc)
    if stop.is_set():
        return
    local = local_address(cfg, plc)
    prefix = f"B&R {plc} · ping {answer} · UDP {local}:{PORT}"
    emit(prefix + " · ожидание", None)
    gate = TelemetryGate(mock=False, expected_ip=plc)
    reader = UDPReceiver(local, PORT, gate)
    publisher = None
    ros = "ROS 2"
    try:
        try:
            publisher = Publisher()
        except Exception as exc:
            ros = "Без ROS 2 · " + str(exc)[:100]
        last_key = None
        last_report = -100.
        last_state = None
        while not stop.is_set():
            reader.poll()
            now = time.monotonic()
            data = filtered(gate.status(now), mode)
            key = data["session"], data["sequence"]
            fresh = data["state"] == "PDO_DIAGNOSTIC" and key != last_key
            report = now-last_report >= .25 or data["state"] != last_state
            if stop.is_set():
                break
            if fresh:
                last_key = key
            if publisher is not None and (fresh or report):
                publisher.send(data, fresh, report)
            if report:
                last_report, last_state = now, data["state"]
                states = {"WAITING":"нет пакетов", "DISCONNECTED":"потеря UDP",
                          "STALE":"данные устарели", "PDO_DIAGNOSTIC":"приём PDO",
                          "SESSION_CHANGED":"новая сессия · переподключись"}
                state = states.get(last_state, last_state)
                message = f"{prefix} · {state} · {ros}"
                if last_state == "PDO_DIAGNOSTIC":
                    def bit(k):
                        return {True:"OK", False:"FALSE", None:"?"}[data[k]]
                    count = sum(len(v) for v in data["pdo"].values())
                    message += f" · Link {bit('link_ok')} · Module {bit('module_ok')} · {count} полей"
                emit(message, data)
            stop.wait(.02)
    finally:
        reader.close()
        if publisher is not None:
            publisher.close()


class Connection:
    """One reader at a time, including rapid real/simulation/real transitions."""
    def __init__(self):
        self.lock = threading.Lock()
        self.cancel = threading.Event()
        self.updates = queue.Queue(maxsize=1)

    def select(self, mode, mock=False):
        self.cancel.set()
        self.cancel = threading.Event()
        self.updates = queue.Queue(maxsize=1)
        if mode not in MODES or mock:
            return
        stop, updates = self.cancel, self.updates

        def emit(message, data):
            try:
                updates.get_nowait()
            except queue.Empty:
                pass
            updates.put_nowait((message, data))

        def run():
            with self.lock:
                if stop.is_set():
                    return
                try:
                    monitor(mode, stop, emit, settings())
                except Exception as exc:
                    emit(f"B&R · {exc}", None)
        threading.Thread(target=run, daemon=True, name="br-monitor").start()


def install(window):
    from PyQt5.QtCore import QTimer, Qt
    from PyQt5.QtWidgets import (QApplication, QDialog, QVBoxLayout, QLabel,
                                 QPushButton, QPlainTextEdit, QHBoxLayout, QWidget)
    if hasattr(window, "_br_monitor"):
        return
    connection = window._br_monitor = Connection()
    bar = QWidget(window)
    row = QHBoxLayout(bar)
    row.setContentsMargins(0,0,0,0)
    label = QLabel("B&R")
    label.setTextFormat(Qt.PlainText)
    label.setWordWrap(True)
    row.addWidget(label, 1)
    retry = QPushButton("Повторить")
    details = QPushButton("Поля PDO")
    row.addWidget(retry)
    row.addWidget(details)
    layout = window.runtime_mode_combo.parentWidget().layout()
    if layout is None or not hasattr(layout, "insertWidget"):
        window.statusBar().addPermanentWidget(bar, 1)
    else:
        layout.insertWidget(1, bar)
    dialog = QDialog(window)
    dialog.setWindowTitle("POWERLINK · исходные значения · только чтение")
    dialog.resize(640, 580)
    view = QPlainTextEdit(dialog)
    view.setReadOnly(True)
    QVBoxLayout(dialog).addWidget(view)
    details.clicked.connect(dialog.show)
    timer = QTimer(window)
    studio_opened = False

    def switch(*_):
        nonlocal studio_opened
        idx = window.runtime_mode_combo.currentIndex()
        enabled = idx in MODES and not window._mock_telemetry
        connection.select(idx, window._mock_telemetry)
        bar.setVisible(enabled)
        view.clear()
        dialog.hide()
        label.setText("B&R · проверка сети…")
        if not enabled:
            timer.stop()
            return
        timer.start(200)
        try:
            cfg = settings()
            if cfg.get("open_studio") is True and not studio_opened:
                path = Path(cfg.get("project_path","")).expanduser()
                if not path.is_absolute():
                    path = ROOT / path
                if os.name != "nt" or path.suffix.lower() != ".apj" or not path.is_file():
                    raise ValueError("Укажи существующий .apj для Windows")
                os.startfile(str(path.resolve()))
                studio_opened = True
        except Exception as exc:
            window.statusBar().showMessage(f"Automation Studio · {exc}", 12000)

    def refresh():
        try:
            message, data = connection.updates.get_nowait()
        except queue.Empty:
            return
        label.setText(message)
        view.setPlainText(json.dumps(data, ensure_ascii=False, indent=2) if data else message)

    timer.timeout.connect(refresh)
    retry.clicked.connect(switch)
    window.runtime_mode_combo.currentIndexChanged.connect(switch)
    QApplication.instance().aboutToQuit.connect(lambda: connection.select(0))
    switch()


def main():
    from pril import RobotTwinApp, QApplication
    app = QApplication(sys.argv)
    app.setStyle("Fusion")
    window = RobotTwinApp()
    install(window)
    window.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
