

import math
from dataclasses import dataclass
from typing import Self, overload

import numpy as np

type PointArray = np.ndarray | list[list[float]] | list[tuple[float, float]] | list[float] | tuple[float, float]

@dataclass
class PoseDiff:
    dx: float
    dy: float
    delta_yaw: float

class Pose:
    def __init__(self) -> None:
        self.__x: float = 0
        self.__y: float = 0
        self.__yaw: float = 0
        self.__mat_r = np.eye(2)
        self.__mat_t = np.zeros(2)

    @property
    def x(self) -> float:
        return self.__x

    @property
    def y(self) -> float:
        return self.__y

    @property
    def yaw(self) -> float:
        return self.__yaw

    @property
    def position(self) -> np.ndarray:
        return self.__mat_t

    def set(self, x: float | None = None, y: float | None = None, yaw: float | None = None) -> None:
        if x is not None:
            self.__x = x
        if y is not None:
            self.__y = y
        if yaw is not None:
            self.__yaw = yaw

        sin = math.sin(self.__yaw)
        cos = math.cos(self.__yaw)
        self.__mat_r = np.array([[cos, -sin], [sin, cos]])
        self.__mat_t = np.array([self.__x, self.__y])

    def move(self, distance: float, angle: float) -> None:
        x, y = self.apply(distance, 0)
        self.set(x, y, self.yaw + angle)

    @overload
    def apply(self, points: PointArray, /) -> np.ndarray: ...
    @overload
    def apply(self, x: float, y: float, /) -> tuple[float, float]: ...

    def apply(self, arg1: PointArray | float, arg2: float | None = None) -> np.ndarray | tuple[float, float]:
        if isinstance(arg1, (float, int)):
            if isinstance(arg2, (float, int)):
                res = ([arg1, arg2] @ self.__mat_r.T) + self.__mat_t
                return float(res[0]), float(res[1])
        else:
            return (arg1 @ self.__mat_r.T) + self.__mat_t
        raise ValueError

    def copy(self) -> Self:
        cls = self.__class__
        instance = cls.__new__(cls)
        instance.__dict__.update(self.__dict__)
        return instance

    def __sub__(self, other: Pose) -> PoseDiff:
        dx = self.__x - other.__x
        dy = self.__y - other.__y
        yaw = self.__yaw - other.__yaw
        yaw = (yaw + math.pi) % (2 * math.pi) - math.pi
        return PoseDiff(dx, dy, yaw)
