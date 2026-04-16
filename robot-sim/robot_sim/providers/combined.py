

from typing import TYPE_CHECKING, override

import numpy as np

from robot_sim import robot, trajectory_fusion, utils
from robot_sim.providers.provider import Provider
from robot_sim.uwb_state import UwbState

if TYPE_CHECKING:
    from robot_sim.events import Signals

FIXED_PREFIX = 2
OPTIMIZE_POINT_COUNT = 15



# TODO: Idee: Für jeden Tag einen separaten Pfad verfolgen, wobei es für jeden Zeitpunkt einen zusätzlichen Distanz-Constraint für die Tag-Positionen gibt

class Combined(Provider):
    def __init__(self, signals: Signals) -> None:
        super().__init__(
            signals=signals, name="combined", color="#1da10c", anchor_symbol="star",
            pose=robot.pose.copy(), show_rotation=False, track_path=False,
        )
        self.raw_anchors = self.anchors.copy()
        self.raw_path: np.ndarray = np.zeros((1, 2))
        self.uwb_path: np.ndarray = np.zeros((1, 2))
        self.odometry_path: np.ndarray = np.zeros((1, 2))
        self.uwb_state = UwbState()

        self.rotation = np.eye(2)
        self.translation = np.zeros(2)

    @override
    def post_init(self) -> None:
        self.signals.move.connect(self.uwb_state.moved)
        self.signals.tag_anchor.connect(self.process_tag_anchor)
        self.signals.inter_anchor.connect(self.inter_anchor_ranging)
        super().post_init()

    def process_tag_anchor(self, distances: dict[int, dict[int, float]]) -> None:
        self.uwb_state.add_tag_anchor(distances)
        if robot.moved:
            self.locate_robot()
        else:
            anchors = self.uwb_state.locate_anchors()
            if anchors is not None:
                self.set_anchors(anchors)
        self.signals.draw_scene.emit(self)

    def inter_anchor_ranging(self, distances: dict[frozenset[int], float]) -> None:
        self.uwb_state.add_anchor_anchor(distances)
        anchors = self.uwb_state.locate_anchors()
        if anchors is not None:
            self.set_anchors(anchors)
            self.signals.draw_scene.emit(self)

    def set_anchors(self, anchors: np.ndarray) -> None:
        self.raw_anchors = anchors.copy()
        self.anchors = (anchors - self.translation) @ self.rotation.T
        self.show_anchors = True
        self.track_path = True

    def locate_robot(self) -> None:
        uwb_pos = self.uwb_state.locate_robot(self.pose.position)
        if uwb_pos is None:
            return

        self.raw_path = np.vstack([self.raw_path, [uwb_pos]])
        self.uwb_path = np.vstack([self.uwb_path, [uwb_pos]])
        self.odometry_path = np.vstack([self.odometry_path, [robot.odometry.position]])

        fixed = 0
        start_idx = 0
        if len(self.raw_path) > OPTIMIZE_POINT_COUNT:
            fixed = min(len(self.raw_path) - OPTIMIZE_POINT_COUNT, FIXED_PREFIX)
            start_idx = len(self.raw_path) - OPTIMIZE_POINT_COUNT - fixed
        optimized = trajectory_fusion.solve(self.odometry_path[start_idx:], self.uwb_path[start_idx:], self.raw_path[start_idx:], fixed)
        self.raw_path[start_idx:] = optimized

        path = self.raw_path
        if len(self.raw_path) >= 2:
            self.translation = self.raw_path[0]
            rotation = utils.calc_rotation(self.odometry_path[:2]) - utils.calc_rotation(self.raw_path[:2])
            self.rotation = utils.rotation_matrix(rotation)
            self.set_anchors(self.raw_anchors)
            path = (path - self.translation) @ self.rotation.T

        self.pose.set(path[-1, 0], path[-1, 1])
        self.path = [(x, y) for x, y in path[:-1]]
