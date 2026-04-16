

import math
from typing import TYPE_CHECKING, override

import numpy as np

from robot_sim import anchors, robot, utils
from robot_sim.models import TAG_POSITIONS, WHEEL_DISTANCE
from robot_sim.providers.provider import Provider

if TYPE_CHECKING:
    from robot_sim.events import Signals


class EKF(Provider):
    def __init__(self, signals: Signals) -> None:
        super().__init__(
            signals=signals, name="ekf", color="#c77204", anchor_symbol="x",
            pose=robot.pose.copy(), anchors=np.zeros((len(anchors), 2), dtype=float),
        )
        self.odom_prev = np.zeros(3, dtype=float)
        self.n_state = 3 + len(anchors) * 2
        self.state: np.ndarray = np.zeros(self.n_state, dtype=float)
        self.state[3:] = [-2, 7, -5, -3, 6, -8, 4, 5]
        self.state_cov: np.ndarray = np.eye(self.n_state, dtype=float) * 0.1
        self.state_cov[:3] *= 0.1

        self.meas_anchor: np.ndarray | None = None
        self.meas_inter: np.ndarray | None = None

    @override
    def post_init(self) -> None:
        self.signals.tag_anchor.connect(self.process_tag_anchor)
        self.signals.inter_anchor.connect(self.process_inter_anchor)
        super().post_init()

    def process_tag_anchor(self, dists_tag_anchor: dict[int, dict[int, float]]) -> None:
        self.meas_anchor = np.empty(2 * len(anchors))
        for anchor_id, tag_dists in dists_tag_anchor.items():
            tag_dist_vec = np.empty(len(tag_dists))
            for tag_id, dist in tag_dists.items():
                tag_dist_vec[tag_id] = dist
            anchor_x, anchor_y = utils.trilaterate(TAG_POSITIONS, tag_dist_vec)
            self.meas_anchor[2 * anchor_id] = anchor_x
            self.meas_anchor[2 * anchor_id + 1] = anchor_y

    def process_inter_anchor(self, dists_inter_anchor: dict[frozenset[int], float]) -> None:
        self.meas_inter = np.empty(math.comb(len(anchors), 2))
        idx = 0
        for anchor_node in anchors[:-1]:
            for other_anchor in anchors[anchor_node.id+1:]:
                self.meas_inter[idx] = dists_inter_anchor[frozenset([anchor_node.id, other_anchor.id])]
                idx += 1

    def predict(self, dist: float, d_yaw: float) -> np.ndarray:
        state_pred = self.state.copy()
        state_pred[2] += d_yaw
        state_pred[0] += dist * math.cos(state_pred[2])
        state_pred[1] += dist * math.sin(state_pred[2])
        return state_pred

    def measurements(self) -> tuple[np.ndarray, np.ndarray]:
        n_anchor = 2 * len(anchors)
        n_inter = math.comb(len(anchors), 2)
        meas_vec = np.zeros(n_anchor + n_inter)
        meas_mask = np.zeros(n_anchor + n_inter)

        if self.meas_anchor is not None:
            meas_vec[:n_anchor] = self.meas_anchor
            meas_mask[:n_anchor] = 1
            self.meas_anchor = None
        if self.meas_inter is not None:
            meas_mask[n_anchor:] = 1
            meas_vec[n_anchor:] = self.meas_inter
            self.meas_inter = None

        meas_sel = np.diag(meas_mask)

        return meas_vec, meas_sel[np.any(meas_sel != 0, axis=1)]

    def estimate_robot(self) -> None:
        odom = np.array([*robot.odometry.position, robot.odometry.yaw])
        d_odom = odom - self.odom_prev
        self.odom_prev = odom
        dist = float(np.linalg.norm(d_odom[:2]))
        d_yaw = float(d_odom[2])

        state_pred = self.predict(dist, d_yaw)
        yaw_pred = state_pred[2]
        jac_state = np.eye(self.n_state)
        jac_state[2, 0] = -dist * math.sin(yaw_pred)
        jac_state[2, 1] = dist * math.cos(yaw_pred)

        jac_ctrl = np.zeros((self.n_state, 2), dtype=float)
        jac_ctrl[0, :] = math.cos(yaw_pred) / 2
        jac_ctrl[1, :] = math.sin(yaw_pred) / 2
        jac_ctrl[2, :] = 1 / WHEEL_DISTANCE

        wheel_diff = d_yaw * WHEEL_DISTANCE
        wheel_l = dist - wheel_diff / 2
        wheel_r = dist + wheel_diff / 2
        cov_ctrl = np.array([[0.01 * abs(wheel_r), 0], [0, 0.01 * abs(wheel_l)]])
        cov_pred = jac_state @ self.state_cov @ jac_state.T + jac_ctrl @ cov_ctrl @ jac_ctrl.T  # p_k hat

        n_meas = math.comb(len(anchors), 2) + len(anchors) * 2
        meas_pred = np.zeros(n_meas, dtype=float)
        for i in range(len(anchors)):
            meas_pred[2 * i] = math.cos(yaw_pred) * (state_pred[2 * i + 3] - state_pred[0]) + math.sin(yaw_pred) * (state_pred[2 * i + 4] - state_pred[1])
            meas_pred[2 * i + 1] = -math.sin(yaw_pred) * (state_pred[2 * i + 3] - state_pred[0]) + math.cos(yaw_pred) * (state_pred[2 * i + 4] - state_pred[1])

        jac_meas = np.zeros((n_meas, self.n_state), dtype=float)
        rot_block = np.array([[-math.cos(yaw_pred), -math.sin(yaw_pred)], [math.sin(yaw_pred), -math.cos(yaw_pred)]])
        for i in range(len(anchors)):
            jac_meas[i*2:i*2+2, 0:2] = rot_block
            jac_meas[i*2:i*2+2, 2*i+3:2*i+5] = -rot_block
            jac_meas[2*i, 2] = -math.sin(yaw_pred) * (state_pred[2 * i + 3] - state_pred[0]) + math.cos(yaw_pred) * (state_pred[2 * i + 4] - state_pred[1])
            jac_meas[2*i+1, 2] = -math.cos(yaw_pred) * (state_pred[2 * i + 3] - state_pred[0]) - math.sin(yaw_pred) * (state_pred[2 * i + 4] - state_pred[1])
        k = 2 * len(anchors)
        for i in range(len(anchors) - 1):
            for j in range(i + 1, len(anchors)):
                anchor_dist = np.linalg.norm(state_pred[2*i+3:2*i+5] - state_pred[2*j+3:2*j+5])
                meas_pred[k] = anchor_dist
                grad_x = (state_pred[2*i+3] - state_pred[2*j+3]) / anchor_dist
                grad_y = (state_pred[2*i+4] - state_pred[2*j+4]) / anchor_dist
                jac_meas[k, 2*i+3] = grad_x
                jac_meas[k, 2*i+4] = grad_y
                jac_meas[k, 2*j+3] = -grad_x
                jac_meas[k, 2*j+4] = -grad_y
                k += 1

        cov_meas = np.eye(n_meas, dtype=float)
        cov_meas[:2*len(anchors), :2*len(anchors)] *= 1
        cov_meas[2*len(anchors):, 2*len(anchors):] *= 0.005

        meas_vec, meas_sel = self.measurements()

        innov = meas_sel @ (meas_vec - meas_pred)
        jac_meas_sel = meas_sel @ jac_meas
        cov_innov = jac_meas_sel @ cov_pred @ jac_meas_sel.T + meas_sel @ cov_meas @ meas_sel.T
        gain_kal = cov_pred @ jac_meas_sel.T @ np.linalg.inv(cov_innov)

        self.state = state_pred + gain_kal @ innov
        self.state_cov = (np.eye(self.n_state) - gain_kal @ jac_meas_sel) @ cov_pred

        self.pose.set(self.state[0], self.state[1], self.state[2])
        self.anchors = self.state[3:].reshape((len(anchors), 2))

    @override
    def extend_path(self) -> None:
        self.estimate_robot()
        super().extend_path()
