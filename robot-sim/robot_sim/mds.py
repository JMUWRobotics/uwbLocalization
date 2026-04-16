
import numpy as np
from scipy.optimize import least_squares


def solve(nodes: np.ndarray, distances: dict[frozenset[int], float], relevant: set[int]) -> np.ndarray:
    if not relevant:
        return nodes.copy()

    relevant_indices = np.array(sorted(relevant), dtype=int)
    guess = nodes[relevant_indices]
    index_in_solution = {node: i for i, node in enumerate(relevant_indices)}

    constraints: list[tuple[int, int, float]] = []
    for dist_nodes, distance in distances.items():
        if dist_nodes & relevant:
            node1, node2 = dist_nodes
            constraints.append((node1, node2, float(distance)))

    if not constraints:
        return nodes.copy()

    def residuals(points_flat: np.ndarray) -> np.ndarray:
        points = points_flat.reshape(guess.shape)
        result = np.empty(len(constraints), dtype=float)

        for i, (node1, node2, target_distance) in enumerate(constraints):
            idx1 = index_in_solution.get(node1)
            idx2 = index_in_solution.get(node2)
            node1_pos = nodes[node1] if idx1 is None else points[idx1]
            node2_pos = nodes[node2] if idx2 is None else points[idx2]
            result[i] = np.linalg.norm(node1_pos - node2_pos) - target_distance

        return result

    res = least_squares(residuals, guess.ravel(), loss="soft_l1")

    res_nodes = nodes.copy()
    res_nodes[relevant_indices] = res.x.reshape(guess.shape)

    return res_nodes
