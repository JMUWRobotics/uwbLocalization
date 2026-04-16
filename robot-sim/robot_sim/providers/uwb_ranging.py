

from typing import TYPE_CHECKING, override

from robot_sim import robot
from robot_sim.providers.provider import Provider
from robot_sim.uwb_state import UwbState

if TYPE_CHECKING:
    from robot_sim.events import Signals


class UWBRanging(Provider):
    def __init__(self, signals: Signals) -> None:
        super().__init__(
            signals=signals, name="uwb-ranging", color="#b62a00", anchor_symbol="s", pose=robot.pose.copy(),
            show_rotation=False, track_path=False,
        )
        self.uwb_state = UwbState()

    @override
    def post_init(self) -> None:
        self.signals.move.connect(self.uwb_state.moved)
        self.signals.tag_anchor.connect(self.process_tag_anchor)
        self.signals.inter_anchor.connect(self.inter_anchor_ranging)
        super().post_init()

    def process_tag_anchor(self, distances: dict[int, dict[int, float]]) -> None:
        self.uwb_state.add_tag_anchor(distances)
        if robot.moved:
            pos = self.uwb_state.locate_robot(self.pose.position)
            if pos is not None:
                self.pose.set(*pos)
        else:
            anchors_pos = self.uwb_state.locate_anchors()
            if anchors_pos is not None:
                self.anchors = anchors_pos
                self.show_anchors = True
                self.track_path = True
        self.signals.draw_scene.emit(self)

    def inter_anchor_ranging(self, distances: dict[frozenset[int], float]) -> None:
        self.uwb_state.add_anchor_anchor(distances)
        anchors = self.uwb_state.locate_anchors()
        if anchors is not None:
            self.anchors = anchors
            self.show_anchors = True
            self.track_path = True
            self.signals.draw_scene.emit(self)
