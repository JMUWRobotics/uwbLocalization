from __future__ import annotations

from typing import TYPE_CHECKING, Any

import numpy as np
import pyqtgraph as _pg
from PySide6.QtWidgets import QMainWindow

if TYPE_CHECKING:
    from robot_sim.events import Signals
    from robot_sim.providers.provider import Provider

HEADING_LENGTH = 0.35

pg: Any = _pg
pg.setConfigOptions(antialias=True)


class GraphWindow(QMainWindow):
    """Window that overlays world and algorithm scenes in one pyqtgraph plot."""

    def __init__(self, signals: Signals) -> None:
        super().__init__()
        self.setWindowTitle("Robot Simulation")
        self.resize(860, 620)

        self._plot = pg.PlotWidget(background="#f7f7f2")
        self._plot.showGrid(x=True, y=True, alpha=0.3)
        self._plot.setAspectLocked(True)
        self._plot.setLabel("left", "y [m]")
        self._plot.setLabel("bottom", "x [m]")
        self.setCentralWidget(self._plot)

        self._scene_items: dict[str, dict[str, Any]] = {}

        signals.draw_scene.connect(self.update_scene)

    def update_scene(self, provider: Provider) -> None:
        items = self._scene_items.get(provider.name)
        if items is None:
            items = self._create_items(provider)

        if len(provider.anchors) > 0 and provider.show_anchors:
            items["anchors"].setData(provider.anchors[:, 0], provider.anchors[:, 1])

        if len(provider.path) > 0:
            path = np.array(provider.path)
            items["path"].setData(path[:, 0], path[:, 1])

        if provider.show_rotation and provider.show_pose:
            hx, hy = provider.pose.apply(HEADING_LENGTH, 0)
            items["heading"].setData([provider.pose.x, hx], [provider.pose.y, hy])
        else:
            items["heading"].setData([], [])

        if provider.show_pose:
            items["robot"].setData([provider.pose.x], [provider.pose.y])
        else:
            items["heading"].setData([], [])

    def _create_items(self, provider: Provider) -> dict[str, Any]:
        pen = pg.mkPen(provider.color, width=2)
        path_item = self._plot.plot(
            [], [], pen=pen, name=f"{provider.name}-path", symbol="o", symbolSize=3,
            symbolBrush=pg.mkBrush(provider.color), symbolPen=pg.mkPen(provider.color),
        )
        anchors_item = self._plot.plot(
            [], [], pen=None, symbol=provider.anchor_symbol, symbolSize=10,
            symbolBrush=pg.mkBrush(provider.color), symbolPen=pg.mkPen(provider.color),
            name=f"{provider.name}-anchors",
        )
        robot_item = self._plot.plot(
            [], [], pen=None, symbol="o", symbolSize=12, symbolBrush=pg.mkBrush(provider.color),
            symbolPen=pg.mkPen("#ffffff", width=1), name=f"{provider.name}-robot",
        )
        heading_item = self._plot.plot([], [], pen=pg.mkPen(provider.color, width=3), name=f"{provider.name}-heading")

        items = {
            "path": path_item,
            "anchors": anchors_item,
            "robot": robot_item,
            "heading": heading_item,
        }
        self._scene_items[provider.name] = items
        return items
