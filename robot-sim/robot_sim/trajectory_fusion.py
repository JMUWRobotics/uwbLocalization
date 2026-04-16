

import matplotlib.pyplot as plt
import numpy as np
from scipy.optimize import least_squares


def distances(points: np.ndarray) -> np.ndarray:
    diffs = points[:-1] - points[1:]
    return np.linalg.norm(diffs, axis=1)


def angles(points: np.ndarray) -> np.ndarray:
    v_prev = points[1:-1] - points[:-2]
    v_next = points[2:]   - points[1:-1]
    cross = v_prev[:,0] * v_next[:,1] - v_prev[:,1] * v_next[:,0]
    dot = np.sum(v_prev * v_next, axis=1)
    return np.arctan2(cross, dot)


def angles_diff(array1: np.ndarray, array2: np.ndarray) -> np.ndarray:
    diff = array1 - array2
    return (diff + np.pi) % (2 * np.pi) - np.pi


def solve(
    odometry_path: np.ndarray, uwb_path: np.ndarray, guess: np.ndarray | None = None, fixed_prefix: int = 0,
) -> np.ndarray:
    if odometry_path.shape != uwb_path.shape or (guess is not None and guess.shape != uwb_path.shape):
        raise ValueError("all arrays must have the same shape")

    if guess is None:
        guess = uwb_path

    if fixed_prefix < 0 or fixed_prefix > len(guess):
        raise ValueError("fixed_prefix must be between 0 and len(guess)")

    if fixed_prefix == len(guess):
        return guess.copy()

    fixed_points = guess[:fixed_prefix]
    free_guess = guess[fixed_prefix:]

    odometry_distances = distances(odometry_path)
    odometry_angles = angles(odometry_path)

    def residuals(points_flattened: np.ndarray) -> np.ndarray:
        free_points = points_flattened.reshape(free_guess.shape)
        points = np.concatenate((fixed_points, free_points)) if fixed_prefix else free_points
        distance_residuals = distances(points) - odometry_distances
        angle_residuals = angles_diff(angles(points), odometry_angles)
        uwb_residuals = (points - uwb_path).flatten()
        return np.concatenate((distance_residuals, angle_residuals, uwb_residuals / 4))

    res = least_squares(residuals, free_guess.flatten(), loss="cauchy")

    solved_free_points = res.x.reshape(free_guess.shape)
    if fixed_prefix:
        return np.concatenate((fixed_points, solved_free_points))
    return solved_free_points


def main() -> None:
    odometry = np.array([[1, 1], [1, 2], [1, 3], [2, 3], [4, 3]], dtype=float)
    uwb = np.array([[1, 1], [1, 2], [1, 3], [2, 3], [4, 3]], dtype=float)

    theta = np.radians(45)
    c, s = np.cos(theta), np.sin(theta)
    R = np.array(((c, -s), (s, c)))
    uwb = uwb @ R.T
    uwb_noise = uwb + np.random.normal(0, 0.4, uwb.shape)

    result = solve(odometry, uwb_noise)

    plt.figure(figsize=(8, 6))
    plt.plot(odometry[:, 0], odometry[:, 1], marker="o", label="odometry")
    plt.plot(uwb[:, 0], uwb[:, 1], marker="o", label="uwb")
    plt.plot(uwb_noise[:, 0], uwb_noise[:, 1], marker="o", label="uwb_noise")
    plt.plot(result[:, 0], result[:, 1], marker="o", label="result")
    plt.xlabel("x")
    plt.ylabel("y")
    plt.title("Odometry, UWB and SLAM Result")
    plt.axis("equal")
    plt.grid(True)
    plt.legend()
    plt.show()


if __name__ == "__main__":
    main()
