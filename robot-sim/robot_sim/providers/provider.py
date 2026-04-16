

from abc import ABCMeta
from typing import TYPE_CHECKING

import numpy as np

import robot_sim

if TYPE_CHECKING:
    from robot_sim.events import Signals
    from robot_sim.pose import Pose


_registry: list[Provider] = []


class PostInitMeta(ABCMeta):
    def __call__(cls, *args: object, **kwargs: object):
        instance = super().__call__(*args, **kwargs)
        if hasattr(instance, "post_init"):
            instance.post_init()
        return instance


class Provider(metaclass=PostInitMeta):
    def __init__(
        self, signals: Signals, name: str, color: str, anchor_symbol: str, pose: Pose, anchors: np.ndarray | None = None,
        *, show_rotation: bool = True, show_pose: bool = True, track_path: bool = True,
    ) -> None:
        self.signals = signals
        self.path: list[tuple[float, float]] = []
        self.name = name
        self.color = color
        self.anchor_symbol = anchor_symbol
        self.pose = pose
        self.show_anchors: bool = anchors is not None
        self.show_rotation: bool = show_rotation
        self.show_pose: bool = show_pose
        self.track_path = track_path
        if anchors is None:
            anchors = np.zeros((len(robot_sim.anchors), 2))
        self.anchors = anchors
        _registry.append(self)

    def post_init(self) -> None:
        self.signals.update_path.connect(self.extend_path)
        self.signals.draw_scene.emit(self)

    def extend_path(self) -> None:
        if self.track_path:
            self.path.append((self.pose.x, self.pose.y))
            self.signals.draw_scene.emit(self)
