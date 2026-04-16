from typing import TYPE_CHECKING, override

import numpy as np

from robot_sim import robot
from robot_sim.providers.provider import Provider

if TYPE_CHECKING:
    from robot_sim.events import Signals


class Odometry(Provider):
    def __init__(self, signals: Signals) -> None:
        super().__init__(
            signals=signals, name="odometry", color="#0077b6", anchor_symbol="o",
            pose=robot.odometry, anchors=np.array([]),
        )
        self.show_anchors = False

    @override
    def post_init(self) -> None:
        self.signals.move.connect(self.update_scene)
        super().post_init()

    def update_scene(self) -> None:
        self.signals.draw_scene.emit(self)
