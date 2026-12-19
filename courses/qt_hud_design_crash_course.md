# Course 3: PyQt6 and PySide6 Crash Course for Robotics HUD Design

## Learning objectives

By the end of this course, you should be able to:

- Explain the relationship between Qt, PyQt6, and PySide6.
- Build a desktop HUD (Heads-Up Display) using Python widgets and layouts.
- Design a dark operator interface with panels, status indicators, tables, and progress bars.
- Apply Qt Style Sheets (QSS) for consistent visual design.
- Connect buttons and other controls with signals and slots.
- Use QTimer for lightweight periodic UI updates.
- Keep long-running work out of the GUI thread using worker objects and QThread.
- Load a Qt Designer form and connect it to Python application logic.
- Separate presentation, application state, and robot communication.
- Build a simulation-only robot status dashboard without issuing hardware commands.

## 1. What are Qt, PyQt6, and PySide6?

**Qt** is a cross-platform application framework for desktop interfaces. It provides windows, widgets, layouts, event handling, graphics, timers, and many other facilities.

**PyQt6** and **PySide6** are Python bindings for Qt 6:

- PyQt6 is developed by Riverbank Computing.
- PySide6 is the official Qt for Python binding, developed by Qt.
- Both provide access to Qt 6 widgets, layouts, signals, slots, and event APIs.
- Their APIs are very similar, but packaging, licensing, and a few binding-specific details differ.

For this course, examples use the shared Qt 6 widget API. The main Python lab automatically tries PySide6 first and then PyQt6. You can force a binding with the `QT_API` environment variable.

**Licensing matters:** PyQt6 is distributed under GPL/commercial terms; PySide6 is available under LGPL/commercial terms. Review the current license terms for your application and distribution model before choosing a binding.

## 2. Install the toolkit

Install one binding, not both unless you are deliberately comparing them.

### PySide6

```bash
python -m pip install PySide6
```

### PyQt6

```bash
python -m pip install PyQt6
```

Run the example:

```bash
python python_exercises/course_03_qt_hud.py
```

Force PySide6 or PyQt6:

```bash
QT_API=pyside6 python python_exercises/course_03_qt_hud.py
QT_API=pyqt6 python python_exercises/course_03_qt_hud.py
```

On a headless Linux machine, a Qt platform plugin/display server may be required. For a basic offscreen launch test, try:

```bash
QT_QPA_PLATFORM=offscreen python python_exercises/course_03_qt_hud.py
```

Offscreen mode is for automated testing, not normal operator use.

## 3. The structure of a Qt application

A typical Qt application has:

1. A `QApplication` object that owns the application event loop.
2. A top-level window, often `QMainWindow`.
3. Widgets such as `QLabel`, `QPushButton`, `QProgressBar`, and `QTableWidget`.
4. Layouts that arrange widgets without hard-coded pixel positions.
5. Signals and slots that connect user actions to application logic.
6. An event loop that dispatches input, paint, timer, and window events.

Minimal example:

```python
import sys
from PySide6.QtWidgets import QApplication, QLabel, QMainWindow

app = QApplication(sys.argv)
window = QMainWindow()
window.setWindowTitle("Robot Control HUD")
window.setCentralWidget(QLabel("System ready"))
window.resize(900, 600)
window.show()
sys.exit(app.exec())
```

For PyQt6, the widget imports and application structure are the same. The application event-loop call is also `app.exec()`.

## 4. Layouts: build a resizable HUD

Use layouts rather than positioning every widget with fixed X/Y coordinates.

- `QVBoxLayout`: arrange widgets vertically.
- `QHBoxLayout`: arrange widgets horizontally.
- `QGridLayout`: arrange widgets in rows and columns.
- `QFormLayout`: arrange labels and input controls as form rows.
- `QSplitter`: let the operator resize adjacent panels.

Example:

```python
from PySide6.QtWidgets import (
    QWidget, QHBoxLayout, QVBoxLayout, QLabel, QPushButton
)

central = QWidget()
root = QHBoxLayout(central)

sidebar = QVBoxLayout()
sidebar.addWidget(QLabel("ROBOT CELL"))
sidebar.addWidget(QPushButton("Overview"))
sidebar.addWidget(QPushButton("Trajectory"))

content = QVBoxLayout()
content.addWidget(QLabel("SYSTEM STATUS"))
content.addWidget(QLabel("Robot 1: READY"))

root.addLayout(sidebar, 1)
root.addLayout(content, 4)
```

The layout stretch factors above give the content area more space than the sidebar. The window can resize while maintaining the overall arrangement.

## 5. Create reusable HUD panels

A dashboard is easier to maintain when repeated visual elements are implemented as small reusable widgets.

```python
from PySide6.QtWidgets import QFrame, QLabel, QVBoxLayout

class MetricCard(QFrame):
    def __init__(self, title, initial_value, parent=None):
        super().__init__(parent)
        self.setObjectName("metricCard")
        layout = QVBoxLayout(self)
        self.title_label = QLabel(title)
        self.value_label = QLabel(initial_value)
        self.value_label.setObjectName("metricValue")
        layout.addWidget(self.title_label)
        layout.addWidget(self.value_label)

    def set_value(self, value):
        self.value_label.setText(str(value))
```

Use object names to target individual widgets from Qt Style Sheets.

## 6. Signals and slots

A signal announces that an event occurred. A slot is a function that responds to it.

```python
from PySide6.QtWidgets import QPushButton

start_button = QPushButton("START SIMULATION")
start_button.clicked.connect(start_simulation)

def start_simulation():
    print("Simulation started")
```

Common signals include:

- `QPushButton.clicked`
- `QCheckBox.toggled`
- `QComboBox.currentTextChanged`
- `QSlider.valueChanged)
- `QLineEdit.textChanged)

Do not connect an operator-facing START button directly to an unvalidated hardware command. Route requests through a controlled application layer with state checks, preflight validation, authorization, and an explicit hardware-safety design.

## 7. Qt Style Sheets (QSS): design a dark HUD

Qt Style Sheets use a CSS-like syntax. They are useful for consistent colors, borders, spacing, and typography.

```python
app.setStyleSheet("""
QMainWindow, QWidget {
    background-color: #10151d;
    color: #e6edf3;
    font-family: "DejaVu Sans";
    font-size: 13px;
}
QFrame#metricCard {
    background-color: #1a2430;
    border: 1px solid #344252;
    border-radius: 8px;
}
QLabel#metricValue {
    color: #65d6ad;
    font-size: 25px;
    font-weight: 700;
}
QPushButton {
    background-color: #26384a;
    border: 1px solid #40566d;
    border-radius: 6px;
    padding: 9px 14px;
}
QPushButton:hover {
    background-color: #344d65;
}
QPushButton:disabled {
    color: #77818c;
    background-color: #202832;
}
""")
```

Prefer a small design system with a limited palette, spacing scale, and typography hierarchy. Avoid styling every widget with unrelated one-off values.

## 8. Status indicators and progress bars

A robot HUD commonly shows:

- Connection state.
- Robot mode and readiness.
- Current task and process state.
- TCP speed or process speed.
- Joint positions.
- Trajectory progress.
- Fault and warning messages.

A `QProgressBar` is appropriate for a percentage or bounded progress value. Use a separate label for text such as READY, RUNNING, PAUSED, or FAULT. Never communicate safety state by color alone; include clear text and follow the site's human-factors requirements.

## 9. QTimer: periodic display updates

Use `QTimer` for short, non-blocking UI refresh work:

```python
from PySide6.QtCore import QTimer

timer = QTimer()
timer.setInterval(100)  # 10 Hz display update
timer.timeout.connect(refresh_hud)
timer.start()
```

A timer callback must remain short. Do not perform a large point-cloud registration, blocking network request, or motion-planning computation inside the GUI thread. A blocked GUI cannot repaint or respond to the operator.

The course Python example uses a timer to update simulated values only. It does not connect to a robot.

## 10. Worker threads: keep the UI responsive

For longer tasks, move work out of the GUI thread. A common Qt pattern is a worker object moved to a `QThread`; the worker emits signals when progress or results are available.

Conceptual PySide6 example:

```python
from PySide6.QtCore import QObject, QThread, Signal, Slot

class AnalysisWorker(QObject):
    progress = Signal(int)
    finished = Signal(str)
    failed = Signal(str)

    @Slot()
    def run(self):
        try:
            for step in range(1, 6):
                # Replace with a short unit of non-UI analysis work.
                self.progress.emit(step * 20)
            self.finished.emit("Analysis complete")
        except Exception as exc:
            self.failed.emit(str(exc))

thread = QThread()
worker = AnalysisWorker()
worker.moveToThread(thread)
thread.started.connect(worker.run)
worker.finished.connect(thread.quit)
worker.finished.connect(worker.deleteLater)
thread.finished.connect(thread.deleteLater)
thread.start()
```

In a complete application, retain references to the thread and worker for their required lifetime, handle cancellation and shutdown, and connect progress/results back to UI slots. Do not update widgets directly from a worker thread. Use signals to deliver data to the GUI thread.

For sustained high-rate data, use bounded queues or latest-value buffers so the UI does not accumulate an unbounded backlog. Display refresh rate and robot-control loop rate should be designed independently.

## 11. Qt Designer: visual form design

Qt Designer lets students arrange widgets visually and save the form as a `.ui` XML file. It is useful for larger screens where visual iteration is faster than writing every layout by hand.

Typical workflow:

1. Open Qt Designer from the installed Qt for Python tools.
2. Create a Main Window form.
3. Add layouts before adding many widgets.
4. Set stable object names such as `startButton`, `robotStatusLabel`, and `trajectoryProgress`.
5. Save the form as `robot_hud.ui`.
6. Load the form in Python and connect its signals.

PySide6 loader example:

```python
from PySide6.QtUiTools import QUiLoader
from PySide6.QtCore import QFile, QIODevice
from PySide6.QtWidgets import QPushButton

ui_file = QFile("robot_hud.ui")
if not ui_file.open(QIODevice.OpenModeFlag.ReadOnly):
    raise RuntimeError(ui_file.errorString())

window = QUiLoader().load(ui_file)
ui_file.close()
if window is None:
    raise RuntimeError("Could not load robot_hud.ui")

window.findChild(QPushButton, "startButton").clicked.connect(
    start_simulation
)
```

PyQt6 commonly uses `uic.loadUi`:

```python
from PyQt6 import uic

window = uic.loadUi("robot_hud.ui")
window.startButton.clicked.connect(start_simulation)
```

The form's object names are part of the interface between the visual file and Python code. Keep them stable and document them.

## 12. Optional plotting with PyQtGraph

[PyQtGraph](https://www.pyqtgraph.org/) provides fast interactive plotting widgets for Qt applications. It can be useful for live trends such as TCP speed, joint positions, temperatures, or process measurements.

Install it with:

```bash
python -m pip install pyqtgraph
```

Use a bounded history buffer and update plot data at a deliberate display rate. Do not redraw an unlimited number of samples on every incoming sensor message.

## 13. HUD architecture for a robot-control application

A maintainable architecture separates responsibilities:

- **Presentation layer:** Qt widgets, layouts, styles, and plots.
- **Application/controller layer:** UI state, user actions, validation, and workflows.
- **Data/model layer:** typed status snapshots, configuration, and telemetry history.
- **Integration layer:** ROS 2 nodes, services/actions, device APIs, or other data sources.
- **Robot controller and safety system:** remain independent of the visual display.

The GUI should display the latest known state, not become the source of truth for robot safety. A missing heartbeat, stale timestamp, disconnected source, or unknown state must be shown explicitly. Do not infer READY from the absence of an error message.

For low-spec operator PCs:
- Keep the HUD update rate independent from the robot control loop.
- Avoid expensive work in paint events and timer callbacks.
- Update only widgets whose values changed.
- Limit plot history and log-table rows.
- Avoid unnecessary image processing in the UI process.
- Use worker threads for blocking I/O and CPU-heavy tasks where appropriate; for CPU-bound Python work, consider multiprocessing or native libraries.
- Measure CPU, memory, update latency, and dropped updates under realistic workloads.

## 14. Practical Python HUD lab

Run the cross-binding dashboard:

```bash
python python_exercises/course_03_qt_hud.py
```

Run the helper tests:

```bash
python -m unittest discover -s python_exercises -p 'test_course_03_qt_hud.py' -v
```

The helper-function tests do not require a Qt installation. The GUI itself requires one of the two Qt bindings.

The app demonstrates:
- A dark operator HUD with a sidebar and top status area.
- Reusable metric cards.
- Robot connection and process-state labels.
- Seven simulated joint-position bars.
- A trajectory progress bar.
- Start, pause, and stop controls for a local simulation.
- A QTimer-driven telemetry simulation.
- PySide6-first / PyQt6-fallback binding selection.

The values are generated locally for UI practice. No robot connection, ROS 2 publisher, motor command, or hardware action is present.

## 15. Exercises

1. Change the dashboard title, sidebar labels, and metric-card names.
2. Add a card for robot temperature using a simulated value.
3. Add a combo box for selecting Robot 1, Robot 2, or Robot 3.
4. Add a checkbox that toggles the visibility of joint bars.
5. Add a warning banner that displays both a warning icon/text and a timestamp.
6. Add a table showing the last ten simulated events.
7. Change the timer interval and measure how the displayed update rate changes.
8. Add a bounded line plot using PyQtGraph.
9. Create the same dashboard layout in Qt Designer and load it from a `.ui` file.
10. Run the application once with PySide6 and once with PyQt6. Record any differences you observe.
11. Move a simulated analysis task into a QThread worker and keep the UI responsive.
12. Design a stale-telemetry indicator that distinguishes READY, DISCONNECTED, and UNKNOWN states.

## Key takeaways

- PyQt6 and PySide6 are two Qt 6 Python bindings with similar widget APIs but different licensing and packaging.
- Layouts make HUDs resizable and maintainable.
- Signals and slots connect user actions to application logic.
- QTimer is for short periodic UI work, not heavy processing.
- Worker threads keep blocking work out of the GUI thread.
- A HUD is a presentation and supervisory interface, not a safety controller.
