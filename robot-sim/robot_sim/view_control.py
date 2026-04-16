from __future__ import annotations

from typing import TYPE_CHECKING, override

from PySide6.QtCore import Qt, QTimer
from PySide6.QtWidgets import (
    QGroupBox,
    QLabel,
    QLayout,
    QMainWindow,
    QPushButton,
    QSlider,
    QVBoxLayout,
    QWidget,
)

from robot_sim import anchors, robot

if TYPE_CHECKING:
    from collections.abc import Callable

    from PySide6.QtGui import QKeyEvent

    from .events import Signals

UPDATE_PATH_INTERVAL = 1000  # ms
UPDATE_INTERVAL = 50  # ms
SPEED = 0.5  # m per sec

class ControlWindow(QMainWindow):
    """Control panel window for differential drive keyboard control."""

    def __init__(self, signals: Signals) -> None:
        super().__init__()
        self._signals = signals
        self.setWindowTitle("Robot Control")
        self.resize(420, 280)
        self._speed = SPEED
        self._left_direction = 0
        self._right_direction = 0
        self._key_states: dict[int, bool] = {
            Qt.Key.Key_W: False,
            Qt.Key.Key_S: False,
            Qt.Key.Key_E: False,
            Qt.Key.Key_D: False,
        }

        self._timers: list[QTimer] = []
        self.position_changed = False

        # Timer für periodische Pfad-Updates
        self.path_update_timer = QTimer(self)
        self.path_update_timer.setInterval(UPDATE_PATH_INTERVAL)
        self.path_update_timer.timeout.connect(self._update_path)

        self.drive_timer = QTimer(self)
        self.drive_timer.setInterval(UPDATE_INTERVAL)
        self.drive_timer.timeout.connect(self._drive_tick)

        self._build_ui()
        self.setFocusPolicy(Qt.FocusPolicy.StrongFocus)
        self.drive_timer.start()

    def _build_ui(self) -> None:
        root = QWidget(self)
        self.setCentralWidget(root)
        main_layout = QVBoxLayout(root)

        movement_group = QGroupBox("Steuerung")
        movement_layout = QVBoxLayout(movement_group)

        self.speed_label = QLabel()
        self.speed_slider = QSlider(Qt.Orientation.Horizontal)
        self.speed_slider.setRange(0, 200)
        self.speed_slider.valueChanged.connect(self._on_speed_changed)
        self.speed_slider.setValue(int(self._speed * 100))

        movement_layout.addWidget(self.speed_label)
        movement_layout.addWidget(self.speed_slider)

        algo_group = QGroupBox("Algorithmus-Signale")
        algo_layout = QVBoxLayout(algo_group)

        self._add_button(algo_layout, "Tag-Anker Messungen", self.tag_anchor)
        self._add_button(algo_layout, "Anker-Anker Messungen", self.anchor_anchor)

        main_layout.addWidget(movement_group)
        main_layout.addWidget(algo_group)

    def tag_anchor(self) -> None:
        distances: dict[int, dict[int, float]] = {}
        for anchor in anchors:
            distances[anchor.id] = {}
            for tag in robot.tags:
                distances[anchor.id][tag.id] = tag.twr(anchor)
        self._signals.tag_anchor.emit(distances)

    def anchor_anchor(self) -> None:
        distances: dict[frozenset[int], float] = {}
        for anchor1 in anchors[:-1]:
            for anchor2 in anchors[anchor1.id+1:]:
                distances[frozenset([anchor1.id, anchor2.id])] = anchor1.twr(anchor2)
        self._signals.inter_anchor.emit(distances)

    def _drive_tick(self) -> None:
        if self._left_direction == 0 and self._right_direction == 0:
            return

        if not self.path_update_timer.isActive():
            self._signals.update_path.emit()
            self.path_update_timer.start()

        wheel_step = self._speed * UPDATE_INTERVAL / 1000
        left = self._left_direction * wheel_step
        right = self._right_direction * wheel_step

        robot.move(left, right)
        self.position_changed = True

        self._signals.move.emit()

    def _on_speed_changed(self, value: int) -> None:
        self._speed = value / 100
        self.speed_label.setText(f"Geschwindigkeit: {self._speed:.2f} m/s")

    def _update_wheel_directions(self) -> None:
        self._left_direction = self._resolve_wheel_direction(Qt.Key.Key_W, Qt.Key.Key_S)
        self._right_direction = self._resolve_wheel_direction(Qt.Key.Key_E, Qt.Key.Key_D)

    def _resolve_wheel_direction(self, forward_key: int, backward_key: int) -> int:
        forward_pressed = self._key_states[forward_key]
        backward_pressed = self._key_states[backward_key]
        if forward_pressed and not backward_pressed:
            return 1
        if backward_pressed and not forward_pressed:
            return -1
        return 0

    @override
    def keyPressEvent(self, event: QKeyEvent) -> None:
        if event.isAutoRepeat():
            super().keyPressEvent(event)
            return

        key = event.key()
        if key in self._key_states:
            self._key_states[key] = True
            self._update_wheel_directions()
            event.accept()
            return

        super().keyPressEvent(event)

    @override
    def keyReleaseEvent(self, event: QKeyEvent) -> None:
        if event.isAutoRepeat():
            super().keyReleaseEvent(event)
            return

        key = event.key()
        if key in self._key_states:
            self._key_states[key] = False
            self._update_wheel_directions()
            event.accept()
            return

        super().keyReleaseEvent(event)

    def _add_button(self, layout: QLayout, text: str, on_click: Callable[[], None]) -> None:
        button = QPushButton(text)
        button.clicked.connect(on_click)
        layout.addWidget(button)

    def _update_path(self) -> None:
        """Emittiert update_path Signal nur wenn sich die Pose geändert hat."""
        if self.position_changed:
            self.tag_anchor()
            # self.anchor_anchor()
            self._signals.update_path.emit()
            self.position_changed = False
