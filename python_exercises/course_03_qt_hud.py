"""Course 3: cross-binding PyQt6/PySide6 robot HUD demo.

Install either:
    python -m pip install PySide6
or:
    python -m pip install PyQt6

Select a binding:
    QT_API=pyside6 python python_exercises/course_03_qt_hud.py
    QT_API=pyqt6 python python_exercises/course_03_qt_hud.py

This application simulates telemetry locally. It does not connect to or control a robot.
"""

from __future__ import annotations

import math
import os
import random
import sys
from dataclasses import dataclass


def clamp_percent(value: float) -> int:
    """Clamp a numeric progress value to the inclusive range 0..100."""
    if not math.isfinite(value):
        raise ValueError("progress must be finite")
    return max(0, min(100, round(value)))


def format_metric(value: float, unit: str, decimals: int = 1) -> str:
    """Format a finite metric for display."""
    if not math.isfinite(value):
        return "--"
    if decimals < 0 or decimals > 6:
        raise ValueError("decimals must be between 0 and 6")
    return f"{value:.{decimals}f} {unit}".strip()


@dataclass
class SimulatedTelemetry:
    tcp_speed_m_s: float = 0.0
    painting_progress: int = 0
    joint_positions_deg: list[float] | None = None
    running: bool = False
    paused: bool = False

    def __post_init__(self) -> None:
        if self.joint_positions_deg is None:
            self.joint_positions_deg = [0.0] * 7


def load_qt():
    """Load the requested Qt binding and return its public widget classes."""
    requested = os.environ.get("QT_API", "").strip().lower()
    candidates = (
        ["pyside6", "pyqt6"] if not requested
        else [requested]
    )
    errors = []
    for binding in candidates:
        try:
            if binding == "pyside6":
                from PySide6.QtCore import Qt, QTimer
                from PySide6.QtWidgets import (
                    QApplication, QFrame, QGridLayout, QHBoxLayout, QLabel,
                    QMainWindow, QProgressBar, QPushButton, QVBoxLayout,
                    QWidget,
                )
                return {
                    "name": "PySide6", "Qt": Qt, "QTimer": QTimer,
                    "QApplication": QApplication, "QFrame": QFrame,
                    "QGridLayout": QGridLayout, "QHBoxLayout": QHBoxLayout,
                    "QLabel": QLabel, "QMainWindow": QMainWindow,
                    "QProgressBar": QProgressBar, "QPushButton": QPushButton,
                    "QVBoxLayout": QVBoxLayout, "QWidget": QWidget,
                }
            if binding == "pyqt6":
                from PyQt6.QtCore import Qt, QTimer
                from PyQt6.QtWidgets import (
                    QApplication, QFrame, QGridLayout, QHBoxLayout, QLabel,
                    QMainWindow, QProgressBar, QPushButton, QVBoxLayout,
                    QWidget,
                )
                return {
                    "name": "PyQt6", "Qt": Qt, "QTimer": QTimer,
                    "QApplication": QApplication, "QFrame": QFrame,
                    "QGridLayout": QGridLayout, "QHBoxLayout": QHBoxLayout,
                    "QLabel": QLabel, "QMainWindow": QMainWindow,
                    "QProgressBar": QProgressBar, "QPushButton": QPushButton,
                    "QVBoxLayout": QVBoxLayout, "QWidget": QWidget,
                }
            raise ValueError("QT_API must be 'pyside6' or 'pyqt6'")
        except ImportError as exc:
            errors.append(f"{binding}: {exc}")
    details = "\n".join(errors) if errors else "No Qt binding selected."
    raise RuntimeError(
        "Install PySide6 or PyQt6. To select one explicitly, set QT_API.\n"
        + details
    )


QT = load_qt()
Qt = QT["Qt"]
QTimer = QT["QTimer"]
QApplication = QT["QApplication"]
QFrame = QT["QFrame"]
QGridLayout = QT["QGridLayout"]
QHBoxLayout = QT["QHBoxLayout"]
QLabel = QT["QLabel"]
QMainWindow = QT["QMainWindow"]
QProgressBar = QT["QProgressBar"]
QPushButton = QT["QPushButton"]
QVBoxLayout = QT["QVBoxLayout"]
QWidget = QT["QWidget"]


class MetricCard(QFrame):
    def __init__(self, title: str, value: str, parent=None):
        super().__init__(parent)
        self.setObjectName("metricCard")
        layout = QVBoxLayout(self)
        self.title_label = QLabel(title.upper())
        self.title_label.setObjectName("metricTitle")
        self.value_label = QLabel(value)
        self.value_label.setObjectName("metricValue")
        layout.addWidget(self.title_label)
        layout.addWidget(self.value_label)

    def set_value(self, value: str) -> None:
        self.value_label.setText(value)


class RobotHud(QMainWindow):
    def __init__(self):
        super().__init__()
        self.telemetry = SimulatedTelemetry()
        self.tick = 0
        self.setWindowTitle(f"ROBOT CONTROL HUD — {QT['name']}")
        self.resize(1280, 820)
        self.setMinimumSize(980, 680)
        self._build_ui()
        self._apply_theme()

        self.timer = QTimer(self)
        self.timer.setInterval(100)
        self.timer.timeout.connect(self._update_simulation)
        self.timer.start()

    def _build_ui(self) -> None:
        root = QWidget()
        self.setCentralWidget(root)
        outer = QHBoxLayout(root)
        outer.setContentsMargins(16, 16, 16, 16)
        outer.setSpacing(16)

        sidebar = QFrame()
        sidebar.setObjectName("sidebar")
        sidebar.setFixedWidth(190)
        side_layout = QVBoxLayout(sidebar)
        brand = QLabel("OPENARMX")
        brand.setObjectName("brand")
        side_layout.addWidget(brand)
        side_layout.addWidget(QLabel("CONTROL STATION"))
        side_layout.addSpacing(24)
        for name in ("OVERVIEW", "ROBOT STATUS", "TRAJECTORY", "EVENT LOG"):
            nav = QPushButton(name)
            nav.setObjectName("navButton")
            nav.setEnabled(name == "OVERVIEW")
            side_layout.addWidget(nav)
        side_layout.addStretch()
        side_layout.addWidget(QLabel("TRAINING DEMO • SIMULATION ONLY"))
        outer.addWidget(sidebar)

        content = QVBoxLayout()
        content.setSpacing(14)
        outer.addLayout(content, 1)

        header = QHBoxLayout()
        heading = QVBoxLayout()
        title = QLabel("ROBOT CELL OVERVIEW")
        title.setObjectName("pageTitle")
        subtitle = QLabel("Live interface exercise • generated telemetry")
        subtitle.setObjectName("muted")
        heading.addWidget(title)
        heading.addWidget(subtitle)
        header.addLayout(heading)
        header.addStretch()
        self.connection_label = QLabel("● SIMULATED DATA")
        self.connection_label.setObjectName("statusPill")
        header.addWidget(self.connection_label)
        content.addLayout(header)

        cards = QGridLayout()
        cards.setSpacing(12)
        self.speed_card = MetricCard("TCP speed", "0.0 mm/s")
        self.progress_card = MetricCard("Trajectory progress", "0 %")
        self.mode_card = MetricCard("Robot mode", "IDLE")
        self.source_card = MetricCard("Data source", "LOCAL SIM")
        for index, card in enumerate((
            self.speed_card, self.progress_card,
            self.mode_card, self.source_card,
        )):
            cards.addWidget(card, 0, index)
        content.addLayout(cards)

        middle = QHBoxLayout()
        middle.setSpacing(12)
        joint_panel = QFrame()
        joint_panel.setObjectName("panel")
        joint_layout = QVBoxLayout(joint_panel)
        joint_title = QLabel("JOINT POSITIONS")
        joint_title.setObjectName("sectionTitle")
        joint_layout.addWidget(joint_title)
        self.joint_bars = []
        for index in range(7):
            row = QHBoxLayout()
            label = QLabel(f"J{index + 1}")
            label.setFixedWidth(34)
            bar = QProgressBar()
            bar.setRange(0, 1000)
            bar.setTextVisible(False)
            value = QLabel("0.0°")
            value.setObjectName("jointValue")
            value.setFixedWidth(62)
            row.addWidget(label)
            row.addWidget(bar, 1)
            row.addWidget(value)
            joint_layout.addLayout(row)
            self.joint_bars.append((bar, value))
        middle.addWidget(joint_panel, 3)

        status_panel = QFrame()
        status_panel.setObjectName("panel")
        status_layout = QVBoxLayout(status_panel)
        status_title = QLabel("PROCESS STATUS")
        status_title.setObjectName("sectionTitle")
        status_layout.addWidget(status_title)
        self.process_label = QLabel("Simulation stopped")
        self.process_label.setObjectName("processStatus")
        status_layout.addWidget(self.process_label)
        status_layout.addWidget(QLabel("Trajectory completion"))
        self.progress_bar = QProgressBar()
        self.progress_bar.setRange(0, 100)
        status_layout.addWidget(self.progress_bar)
        status_layout.addStretch()
        controls = QGridLayout()
        self.start_button = QPushButton("START")
        self.pause_button = QPushButton("PAUSE")
        self.stop_button = QPushButton("STOP")
        self.start_button.setObjectName("primaryButton")
        self.stop_button.setObjectName("dangerButton")
        self.pause_button.setEnabled(False)
        self.stop_button.setEnabled(False)
        controls.addWidget(self.start_button, 0, 0, 1, 2)
        controls.addWidget(self.pause_button, 1, 0)
        controls.addWidget(self.stop_button, 1, 1)
        status_layout.addLayout(controls)
        middle.addWidget(status_panel, 2)
        content.addLayout(middle, 1)

        footer = QLabel(
            "TRAINING SIMULATION ONLY — No ROS 2 connection or robot commands."
        )
        footer.setObjectName("footer")
        content.addWidget(footer)

        self.start_button.clicked.connect(self.start_simulation)
        self.pause_button.clicked.connect(self.toggle_pause)
        self.stop_button.clicked.connect(self.stop_simulation)

    def _apply_theme(self) -> None:
        self.setStyleSheet("""
            QMainWindow, QWidget {
                background: #10151d;
                color: #e6edf3;
                font-family: "DejaVu Sans";
                font-size: 12px;
            }
            #sidebar {
                background: #151e29;
                border: 1px solid #293746;
                border-radius: 10px;
            }
            #brand {
                color: #6ee7bd;
                font-size: 23px;
                font-weight: 800;
            }
            #pageTitle { font-size: 23px; font-weight: 700; }
            #muted, #footer { color: #8d9baa; }
            #statusPill {
                color: #6ee7bd;
                background: #19352f;
                border: 1px solid #2e6658;
                border-radius: 12px;
                padding: 8px 12px;
                font-weight: 700;
            }
            #metricCard, #panel {
                background: #19232f;
                border: 1px solid #2c3b4b;
                border-radius: 9px;
            }
            #metricTitle { color: #91a2b4; font-size: 10px; }
            #metricValue { color: #6ee7bd; font-size: 24px; font-weight: 700; }
            #sectionTitle { font-size: 15px; font-weight: 700; }
            #jointValue { color: #b8c5d1; }
            #processStatus { color: #6ee7bd; font-size: 17px; font-weight: 700; }
            QPushButton {
                background: #26384a;
                border: 1px solid #40566d;
                border-radius: 6px;
                padding: 9px 12px;
            }
            QPushButton:hover { background: #344d65; }
            QPushButton:disabled { color: #687584; background: #202832; }
            #navButton { text-align: left; padding: 11px; }
            #primaryButton { background: #176b56; border-color: #25876c; }
            #dangerButton { background: #713a42; border-color: #9b4b57; }
            QProgressBar {
                background: #101820;
                border: 1px solid #354656;
                border-radius: 5px;
                min-height: 12px;
                text-align: center;
            }
            QProgressBar::chunk { background: #39b98e; border-radius: 4px; }
        """)

    def start_simulation(self) -> None:
        self.telemetry.running = True
        self.telemetry.paused = False
        self.process_label.setText("Simulation running")
        self.mode_card.set_value("RUNNING")
        self.start_button.setEnabled(False)
        self.pause_button.setEnabled(True)
        self.pause_button.setText("PAUSE")
        self.stop_button.setEnabled(True)

    def toggle_pause(self) -> None:
        if not self.telemetry.running:
            return
        self.telemetry.paused = not self.telemetry.paused
        if self.telemetry.paused:
            self.process_label.setText("Simulation paused")
            self.mode_card.set_value("PAUSED")
            self.pause_button.setText("RESUME")
        else:
            self.process_label.setText("Simulation running")
            self.mode_card.set_value("RUNNING")
            self.pause_button.setText("PAUSE")

    def stop_simulation(self) -> None:
        self.telemetry.running = False
        self.telemetry.paused = False
        self.telemetry.tcp_speed_m_s = 0.0
        self.telemetry.painting_progress = 0
        self.process_label.setText("Simulation stopped")
        self.mode_card.set_value("IDLE")
        self.progress_bar.setValue(0)
        self.progress_card.set_value("0 %")
        self.speed_card.set_value("0.0 mm/s")
        self.start_button.setEnabled(True)
        self.pause_button.setEnabled(False)
        self.pause_button.setText("PAUSE")
        self.stop_button.setEnabled(False)

    def _update_simulation(self) -> None:
        if not self.telemetry.running or self.telemetry.paused:
            return
        self.tick += 1
        self.telemetry.painting_progress = min(
            100, self.telemetry.painting_progress + 1
        )
        self.telemetry.tcp_speed_m_s = (
            0.035 + 0.005 * math.sin(self.tick / 8.0)
        )
        self.telemetry.joint_positions_deg = [
            35.0 * math.sin(self.tick / 12.0 + index * 0.7)
            for index in range(7)
        ]

        speed_mm_s = self.telemetry.tcp_speed_m_s * 1000.0
        self.speed_card.set_value(format_metric(speed_mm_s, "mm/s"))
        self.progress_card.set_value(
            f"{self.telemetry.painting_progress} %"
        )
        self.progress_bar.setValue(
            clamp_percent(self.telemetry.painting_progress)
        )
        for (bar, value_label), angle in zip(
            self.joint_bars, self.telemetry.joint_positions_deg
        ):
            bar.setValue(round((angle + 180.0) / 360.0 * 1000))
            value_label.setText(f"{angle:+.1f}°")

        if self.telemetry.painting_progress >= 100:
            self.telemetry.running = False
            self.process_label.setText("Simulation complete")
            self.mode_card.set_value("COMPLETE")
            self.start_button.setEnabled(True)
            self.pause_button.setEnabled(False)
            self.stop_button.setEnabled(False)


def main() -> int:
    app = QApplication(sys.argv)
    window = RobotHud()
    window.show()
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
