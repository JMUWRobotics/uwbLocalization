import math
import time

import numpy as np
from PySide6.QtWidgets import QApplication
from scipy.optimize import least_squares


def rotation_matrix(rotation: float) -> np.ndarray:
    cos = math.cos(rotation)
    sin = math.sin(rotation)
    return np.array([[cos, -sin], [sin, cos]])

def trilaterate(points: np.ndarray, distances: np.ndarray, guess: np.ndarray | None = None) -> tuple[float, float]:
    def residuals(x: np.ndarray) -> np.ndarray:
        return np.linalg.norm(points - x, axis=1) - distances

    if guess is None:
        guess = np.mean(points, axis=0) + np.array([distances.mean(), 0])

    result = least_squares(residuals, guess)

    return float(result.x[0]), float(result.x[1])

def sleep(seconds: float) -> None:
    end = time.time() + seconds
    while time.time() < end:
        time.sleep(min(0.0001, seconds))
        QApplication.processEvents()


def calc_rotation(line: np.ndarray) -> float:
    dx = line[1, 0] - line[0, 0]
    dy = line[1, 1] - line[0, 1]
    return math.atan2(dy, dx)
