

import math
from typing import TYPE_CHECKING, override

import numpy as np
from scipy.optimize import minimize

from robot_sim import anchors, robot, utils
from robot_sim.models import TAG_DISTANCE, Node
from robot_sim.providers.provider import Provider

if TYPE_CHECKING:
    from robot_sim.events import Signals


REFERENCE_POSE = robot.pose  # robot.pose or robot.odometry


class PDOP(Provider):
    def __init__(self, signals: Signals) -> None:
        super().__init__(
            signals=signals, name="pdop", color="#b004c7", anchor_symbol="x", pose=REFERENCE_POSE.copy(),
            track_path=False, show_rotation=False, show_pose=False, anchors=np.empty((0, 2)),
        )
        self.distances: dict[int, list[float]] = {a.id: [] for a in anchors}
        self.init_anchors: dict[int, tuple[float, float]] = {}
        self.init_path: list[tuple[float, float]] = []

    @override
    def post_init(self) -> None:
        self.signals.tag_anchor.connect(self.process_tag_anchor)
        super().post_init()

    def process_tag_anchor(self, distances: dict[int, dict[int, float]]) -> None:
        if not self.track_path:
            self.init_path.append((REFERENCE_POSE.x, REFERENCE_POSE.y))
            for anchor, tags in distances.items():
                tag_distances = np.array(list(tags.values()))
                mean_distance = math.sqrt((np.sum(tag_distances ** 2) - TAG_DISTANCE ** 2) / 3)
                self.distances[anchor].append(mean_distance)
            self.check_pdop()
            self.signals.draw_scene.emit(self)

        if self.track_path:
            self.trilaterate_robot(distances)

    def check_pdop(self) -> None:
        path = np.array(self.init_path)
        for anchor in anchors:
            if anchor.id in self.init_anchors:
                continue
            distances = np.array(self.distances[anchor.id])
            closest_idx = int(np.argmin(distances))
            closest_point = path[closest_idx]
            g = np.empty((len(distances), 2), dtype=float)
            for i, (distance, point) in enumerate(zip(distances, path, strict=True)):
                g[i] = (point - closest_point) / distance
            gtg = g.T @ g
            if np.isclose(np.linalg.det(gtg), 0):
                continue
            pdop = np.sqrt(np.trace(np.linalg.inv(gtg)))
            if pdop < 0.8:
                self.init_anchor(anchor, distances, path, closest_idx)

    def init_anchor(self, anchor: Node, distances: np.ndarray, path: np.ndarray, idx: int) -> None:
        a = np.empty((len(distances) - 1, 3), dtype=float)
        b = np.empty(len(distances) - 1, dtype=float)

        j = 0
        for i, (distance, point) in enumerate(zip(distances, path, strict=True)):
            if i == idx:
                continue
            a[j][:2] = path[idx] - point
            a[j][2] = distance - distances[idx]
            b[j] = 0.5 * (distance ** 2 - distances[idx] ** 2 + path[idx] @ path[idx] - point @ point)
            j += 1

        x, *_ = np.linalg.lstsq(a, b)
        self.refine_solution(anchor, distances, path, x)

    def refine_solution(self, anchor: Node, distances: np.ndarray, path: np.ndarray, theta: np.ndarray) -> None:
        def adaptive_loss(r: np.ndarray, alpha: float, c: float = 1.0) -> float:
            eps = 1e-8
            abs_term = np.abs(alpha - 2.0) + eps
            base = (r / c) ** 2 / abs_term + 1.0

            return (abs_term / (alpha + eps)) * (base ** (alpha / 2.0) - 1.0)

        def cost(params: np.ndarray) -> float:
            x = params[:2]
            gamma = params[2]
            alpha = np.clip(params[3], -5, 2)

            r = np.linalg.norm(path - x, axis=1) + gamma - distances
            return np.sum(adaptive_loss(r, alpha, c=1.0))

        x0 = np.hstack([theta, 2.0])

        result = minimize(cost, x0, method="L-BFGS-B")

        self.init_anchors[anchor.id] = (result.x[0], result.x[1])
        self.anchors = np.array(list(self.init_anchors.values()))

        if len(self.init_anchors) == len(anchors):
            self.show_pose = True
            self.track_path = True
            self.anchors = np.empty((len(anchors), 2))
            for a_id, pos in self.init_anchors.items():
                self.anchors[a_id] = pos

    def trilaterate_robot(self, distances: dict[int, dict[int, float]]) -> None:
        mean_distances = np.empty(len(anchors), dtype=float)
        for anchor, tags in distances.items():
            tag_distances = np.array(list(tags.values()))
            mean_distances[anchor] = math.sqrt((np.sum(tag_distances ** 2) - TAG_DISTANCE ** 2) / 3)
        x, y = utils.trilaterate(self.anchors, mean_distances, self.pose.position)
        self.pose.set(x, y)
