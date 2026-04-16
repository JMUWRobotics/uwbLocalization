import math
from collections import defaultdict

import numpy as np
from scipy.stats import trim_mean

from robot_sim import anchors, mds, robot, utils
from robot_sim.models import TAG_DISTANCE, TAG_POSITIONS


class UwbState:
    def __init__(self) -> None:
        self.used = False
        self.anchor_anchor: dict[frozenset[int], list[float]] = defaultdict(list)
        self.tag_anchor: list[dict[int, dict[int, list[float]]]] = []
        self.robot_anchor: list[dict[int, float]] = []
        self.anchors = np.zeros((len(anchors), 2))
        self.anchors_initialized = False
        self._append_empty()

    def _append_empty(self) -> None:
        distances: dict[int, dict[int, list[float]]] = {}
        for anchor in anchors:
            distances[anchor.id] = {}
            for tag in robot.tags:
                distances[anchor.id][tag.id] = []
        self.tag_anchor.append(distances)
        self.robot_anchor.append({})

    def moved(self) -> None:
        if self.used:
            self.used = False
            self._append_empty()

    def add_anchor_anchor(self, distances: dict[frozenset[int], float]) -> None:
        for key, distance in distances.items():
            self.anchor_anchor[key].append(distance)

    def add_tag_anchor(self, distances: dict[int, dict[int, float]]) -> None:
        self.used = True
        for anchor, tags in distances.items():
            mean_distances = np.empty(3)
            for tag, distance in tags.items():
                self.tag_anchor[-1][anchor][tag].append(distance)
                mean_distances[tag] = trim_mean(self.tag_anchor[-1][anchor][tag], 0.1)

            mean_distance =  math.sqrt((np.sum(mean_distances ** 2) - TAG_DISTANCE ** 2) / 3)
            self.robot_anchor[-1][anchor] = mean_distance

    def init_anchors(self) -> None:
        if not self.robot_anchor[0]:
            return

        for anchor, tags in self.tag_anchor[0].items():
            mean_distances = np.empty(len(tags))
            for tag, distances in tags.items():
                mean_distances[tag] = np.mean(distances)
            x, y = utils.trilaterate(TAG_POSITIONS, mean_distances)
            self.anchors[anchor] = [x, y]
        self.anchors_initialized = True

    def locate_anchors(self) -> np.ndarray | None:
        self.init_anchors()
        if not self.anchors_initialized:
            return None
        nodes = np.vstack([[0, 0], self.anchors])
        mean_distances: dict[frozenset[int], float] = {}
        for (a1, a2), distances in self.anchor_anchor.items():
            mean_distances[frozenset([a1 + 1, a2 + 1])] = trim_mean(distances, 0.1)
        for anchor, distance in self.robot_anchor[0].items():
            mean_distances[(frozenset([0, anchor + 1]))] = distance

        relevant = {anchor.id + 1 for anchor in anchors}
        nodes = mds.solve(nodes, mean_distances, relevant)
        new_anchors = nodes[1:]

        h = self.anchors.T @ new_anchors
        u, _, vt = np.linalg.svd(h)
        r = vt.T @ u.T
        self.anchors[:] = new_anchors @ r

        return self.anchors

    def locate_robot(self, guess: np.ndarray) -> tuple[float, float] | None:
        if not self.anchors_initialized:
            return None
        distances = np.empty(len(anchors))
        for anchor, distance in self.robot_anchor[-1].items():
            distances[anchor] = distance
        return utils.trilaterate(self.anchors, distances, guess)
