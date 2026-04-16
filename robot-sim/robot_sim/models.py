

import math
import random
from typing import Final, override

import numpy as np

from robot_sim.pose import Pose

DISTANCE_STD_DEV: Final = 0.07

WHEEL_DISTANCE: Final = 0.44
TAG_DISTANCE: Final = 0.5
CENTER_EDGE_DIST: Final = math.sqrt(3) * TAG_DISTANCE / 6
CENTER_CORNER_DIST: Final = TAG_DISTANCE / math.sqrt(3)
TAG_POSITIONS: Final = np.array([
    [CENTER_EDGE_DIST, TAG_DISTANCE / 2],
    [CENTER_EDGE_DIST, -TAG_DISTANCE / 2],
    [-CENTER_CORNER_DIST, 0],
])


class Node:
    def __init__(
        self, id_: int, x: float, y: float, *, is_anchor: bool = True,
    ) -> None:
        self.id = id_
        self.x = x
        self.y = y
        self.is_anchor = is_anchor

    @override
    def __repr__(self) -> str:
        return f"Node(id={self.id}, x={self.x:.2f}, y={self.y:.2f})"

    def twr(self, other: Node) -> float:
        dx = self.x - other.x
        dy = self.y - other.y
        distance = math.sqrt(dx ** 2 + dy ** 2)
        return distance + random.gauss(0, DISTANCE_STD_DEV)


class Robot:
    def __init__(self) -> None:
        self.moved = False
        self.pose = Pose()
        self.odometry = Pose()
        self.__tags = [Node(i, float(x), float(y), is_anchor=False) for i, (x, y) in enumerate(TAG_POSITIONS)]

    @override
    def __repr__(self) -> str:
        return f"Robot(x={self.pose.x:.2f}, y={self.pose.y:.2f}, rotation={self.pose.yaw * 180 / math.pi % 360:.2f}°)"

    def move(self, left: float, right: float) -> None:
        self.moved = True
        distance = (right + left) / 2
        angle = (right - left) / WHEEL_DISTANCE
        self.pose.move(distance, angle)

        left *= 1.01
        odom_distance = (right + left) / 2
        odom_angle = (right - left) / WHEEL_DISTANCE
        self.odometry.move(odom_distance, odom_angle)

    @property
    def tags(self) -> list[Node]:
        positions = self.pose.apply(TAG_POSITIONS)
        for tag in self.__tags:
            x, y = positions[tag.id]
            tag.x, tag.y = float(x), float(y)
        return self.__tags
