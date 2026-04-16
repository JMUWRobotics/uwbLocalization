from typing import TYPE_CHECKING, override

import numpy as np

from robot_sim import anchors, robot
from robot_sim.providers.provider import Provider

if TYPE_CHECKING:
    from robot_sim.events import Signals


class Reality(Provider):
    def __init__(self, signals: Signals) -> None:
        super().__init__(
            signals=signals, name="reality", color="#1a1a1a", anchor_symbol="t",
            pose=robot.pose, anchors=np.array([[a.x, a.y] for a in anchors]),
        )

    @override
    def post_init(self) -> None:
        self.signals.move.connect(self.update_scene)
        super().post_init()

    def update_scene(self) -> None:
        self.signals.draw_scene.emit(self)
