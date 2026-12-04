#!/usr/bin/env python3
"""Planar root-state EKF for the X2 D5 controller (offline prototype).

The UWB pose message supplies a planar position only (`nav_msgs/Odometry`,
`x` and `y`; `position.z` is an unwrapped yaw in degrees, not a height).  The
torso IMU supplies specific force and angular rate at 500 Hz.  This filter
combines them into a smooth planar root state:

    x = [px, py, vx, vy, bax, bay, psi]

`psi` is the constant yaw offset between the attitude's world frame and the
`world_uwb` frame.  It is a state, so the frame relationship is estimated
instead of assumed.

This module is deliberately dependency-free (numpy only) and ROS-free, so it can
be tested against synthetic ground truth and against a recorded capture with the
same code path.

Not modelled here: attitude estimation, root height, and contact.  See
`docs/plan/ROOT-STATE-ESTIMATOR-DESIGN-NOTES-20261011.md`.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

G = 9.80665
STATE_NAMES = ("px", "py", "vx", "vy", "bax", "bay", "psi")
NSTATE = len(STATE_NAMES)
CHI2_2DOF_999 = 13.8155  # 99.9 percent, 2 degrees of freedom


def quat_to_matrix_wxyz(q: np.ndarray) -> np.ndarray:
    """Body-to-world rotation matrix from a (w, x, y, z) quaternion."""
    w, x, y, z = np.asarray(q, dtype=float) / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def rot_z(psi: float) -> np.ndarray:
    c, s = np.cos(psi), np.sin(psi)
    return np.array([[c, -s], [s, c]])


def horizontal_acceleration(f_body: np.ndarray, q_wxyz: np.ndarray) -> np.ndarray:
    """Horizontal specific force in the world frame, with gravity removed.

    Returns the two horizontal components in the attitude's own world frame.
    This is the preflight model check; the filter removes the sensor-frame bias
    before the rotation, so it does not call this helper.
    """
    world = quat_to_matrix_wxyz(q_wxyz) @ np.asarray(f_body, dtype=float)
    world = world + np.array([0.0, 0.0, -G])
    return world[:2]


@dataclass
class PlanarEkfParams:
    sigma_pos: float = 0.05          # UWB horizontal position noise, metres
    # Library/offline baseline, used by test_planar_ekf.py and validate_level1.py.  The node
    # runs 1.2 (its own --sigma-acc default, tuned 2026-10-13); keep this baseline distinct so
    # the synthetic test calibration stays valid.
    sigma_acc: float = 0.30          # unmodelled horizontal acceleration, m/s^2
    sigma_bias: float = 1e-4         # accelerometer bias random walk, m/s^2/sqrt(s)
    sigma_psi: float = 1e-6          # frame yaw offset random walk, rad/sqrt(s)
    sigma_psi0: float = 1.4          # initial frame offset uncertainty, rad
    sigma_v0: float = 0.5            # initial velocity uncertainty, m/s
    sigma_bias0: float = 0.05        # initial bias uncertainty, m/s^2
    gate_nis: float = CHI2_2DOF_999  # diagnostic disagreement marker; never rejects UWB
    # Retained for older offline callers. Residual rejection/inflation is disabled.
    gate_after_psi_sigma: float = 0.05
    max_reject_streak: int = 3
    reject_inflate: float = 25.0
    max_latency_s: float = 0.10      # drop samples that arrive later than this
    # Offset from the root (pelvis) to the UWB sensor, in the body frame, metres.
    # The sensor sits at the top of the chest, so the vertical term dominates and
    # projects horizontally as the robot tilts.
    lever_arm: tuple[float, float, float] = (0.0, 0.0, 0.0)
    # Rotate the lever arm with the chest attitude instead of the pelvis attitude.
    # In the recorded tennis capture the chest tilts up to 67 deg from the pelvis,
    # which is 0.45 * sin(67 deg) = 0.41 m of lever-arm error if the pelvis
    # attitude is used.
    lever_uses_chest_attitude: bool = True


@dataclass
class PlanarEkfResult:
    t: np.ndarray
    x: np.ndarray                    # (n, 7)
    p_diag: np.ndarray               # (n, 7) diagonal of the covariance
    nis: np.ndarray                  # accepted updates
    nis_rejected: np.ndarray
    accepted: np.ndarray             # timestamps of accepted UWB samples
    rejected_stale: int = 0
    rejected_late: int = 0
    escapes: int = 0
    residual_m: np.ndarray = field(default_factory=lambda: np.zeros(0))


class PlanarEkf:
    def __init__(self, params: PlanarEkfParams | None = None):
        self.p = params or PlanarEkfParams()
        self.x = np.zeros(NSTATE)
        self.P = np.diag([self.p.sigma_pos ** 2, self.p.sigma_pos ** 2,
                          self.p.sigma_v0 ** 2, self.p.sigma_v0 ** 2,
                          self.p.sigma_bias0 ** 2, self.p.sigma_bias0 ** 2,
                          self.p.sigma_psi0 ** 2])
        self.initialised = False
        self.last_stamp = -np.inf
        self.lever = np.asarray(self.p.lever_arm, dtype=float)
        self.last_q = np.array([1.0, 0.0, 0.0, 0.0])
        self.last_q_lever = self.last_q.copy()
        self.reject_streak = 0
        self.escapes = 0
        self.debug_stage = None  # optional timing probe; never affects filter decisions

    def _debug(self, stage):
        if self.debug_stage is not None:
            self.debug_stage(stage)

    # ------------------------------------------------------------------ predict
    def predict(self, dt: float, f_body: np.ndarray, q_wxyz: np.ndarray,
                q_lever: np.ndarray | None = None) -> None:
        """Advance the state by `dt` using one IMU sample.

        The accelerometer bias is modelled in the sensor frame, which is where a
        real bias lives: the bias is removed before the rotation, not after it.
        """
        if dt <= 0.0:
            return
        self._debug("predict_attitude_acceleration")
        R = quat_to_matrix_wxyz(q_wxyz)
        if not np.all(np.isfinite(R)) or not np.all(np.isfinite(f_body)):
            return
        self.last_q = np.asarray(q_wxyz, dtype=float)
        if q_lever is not None:
            self.last_q_lever = np.asarray(q_lever, dtype=float)
        f_corrected = np.asarray(f_body, dtype=float) - np.array([self.x[4], self.x[5], 0.0])
        world = R @ f_corrected + np.array([0.0, 0.0, -G])
        h = world[:2]                                        # attitude world frame
        psi = self.x[6]
        c, s = np.cos(psi), np.sin(psi)
        # a = Rz(psi) h, with the sensor-frame bias already removed above
        a_x = c * h[0] - s * h[1]
        a_y = s * h[0] + c * h[1]
        # d a / d psi
        da_x_dpsi = -s * h[0] - c * h[1]
        da_y_dpsi = c * h[0] - s * h[1]
        # d a / d bias, through the sensor-frame removal
        db = -R[:2, :2]
        da_dbx = np.array([c * db[0, 0] - s * db[1, 0], s * db[0, 0] + c * db[1, 0]])
        da_dby = np.array([c * db[0, 1] - s * db[1, 1], s * db[0, 1] + c * db[1, 1]])

        self._debug("predict_state_jacobian")
        px, py, vx, vy = self.x[:4]
        self.x[0] = px + vx * dt + 0.5 * a_x * dt * dt
        self.x[1] = py + vy * dt + 0.5 * a_y * dt * dt
        self.x[2] = vx + a_x * dt
        self.x[3] = vy + a_y * dt

        F = np.eye(NSTATE)
        F[0, 2] = dt
        F[1, 3] = dt
        F[0, 4] = 0.5 * dt * dt * da_dbx[0]
        F[0, 5] = 0.5 * dt * dt * da_dby[0]
        F[1, 4] = 0.5 * dt * dt * da_dbx[1]
        F[1, 5] = 0.5 * dt * dt * da_dby[1]
        F[0, 6] = 0.5 * dt * dt * da_x_dpsi
        F[1, 6] = 0.5 * dt * dt * da_y_dpsi
        F[2, 4] = dt * da_dbx[0]
        F[2, 5] = dt * da_dby[0]
        F[3, 4] = dt * da_dbx[1]
        F[3, 5] = dt * da_dby[1]
        F[2, 6] = dt * da_x_dpsi
        F[3, 6] = dt * da_y_dpsi

        self._debug("predict_process_noise")
        dt2 = dt * dt
        dt3 = dt2 * dt
        q = self.p.sigma_acc ** 2 * np.array([
            [0.25 * dt2 * dt2, 0, 0.5 * dt3, 0],
            [0, 0.25 * dt2 * dt2, 0, 0.5 * dt3],
            [0.5 * dt3, 0, dt2, 0],
            [0, 0.5 * dt3, 0, dt2],
        ])
        Q = np.zeros((NSTATE, NSTATE))
        Q[np.ix_([0, 1, 2, 3], [0, 1, 2, 3])] = q
        Q[4, 4] = Q[5, 5] = self.p.sigma_bias ** 2 * dt
        Q[6, 6] = self.p.sigma_psi ** 2 * dt
        self._debug("predict_covariance_matmul")
        self.P = F @ self.P @ F.T + Q
        self._debug("predict_covariance_symmetry")
        self.P = 0.5 * (self.P + self.P.T)

    # ------------------------------------------------------------------- update
    def initialise_position(self, p_meas: np.ndarray) -> None:
        """Set the root position from the first sensor measurement.

        The state is the root, so the lever arm is removed here too.
        """
        measurement = np.asarray(p_meas, dtype=float)
        if measurement.shape != (2,) or not np.all(np.isfinite(measurement)):
            raise ValueError("UWB position must contain two finite values")
        offset = self.sensor_offset_world()
        self.x[0], self.x[1] = float(measurement[0] - offset[0]), float(measurement[1] - offset[1])
        self.initialised = True

    def _lever_offset(self) -> tuple[np.ndarray, np.ndarray]:
        """Lever-arm offset in the UWB frame, and its derivative with respect to psi."""
        q = self.last_q_lever if self.p.lever_uses_chest_attitude else self.last_q
        att = quat_to_matrix_wxyz(q) @ self.lever
        psi = self.x[6]
        c, s = np.cos(psi), np.sin(psi)
        offset = np.array([c * att[0] - s * att[1], s * att[0] + c * att[1]])
        doffset_dpsi = np.array([-s * att[0] - c * att[1], c * att[0] - s * att[1]])
        return offset, doffset_dpsi

    def gating_enabled(self) -> bool:
        """Compatibility query: fresh finite UWB is authoritative, so never gate it."""
        return False

    def sensor_offset_world(self) -> np.ndarray:
        """Horizontal world offset from the root to the UWB sensor.

        The lever arm is held rigid in the body frame and rotated by the latest
        attitude, then by the frame offset.  Waist motion is ignored: the waist
        travel is small, and the resulting error is below the measurement noise.
        """
        return self._lever_offset()[0]

    def update_position(self, p_meas: np.ndarray) -> tuple[float, float]:
        """Apply one horizontal position measurement of the UWB sensor.

        Returns (nis, residual_m) before correction. These are diagnostics only.
        Every fresh finite UWB measurement corrects the filter, regardless of residual.
        Position is then anchored to UWB minus the current rotated sensor offset.
        Velocity, accelerometer bias, and frame offset remain estimated quantities.
        """
        measurement = np.asarray(p_meas, dtype=float)
        if measurement.shape != (2,) or not np.all(np.isfinite(measurement)):
            raise ValueError("UWB position must contain two finite values")
        offset, doffset_dpsi = self._lever_offset()
        H = np.zeros((2, NSTATE))
        H[0, 0] = H[1, 1] = 1.0
        H[0, 6] = doffset_dpsi[0]
        H[1, 6] = doffset_dpsi[1]
        y = measurement - (self.x[:2] + offset)
        S = H @ self.P @ H.T + np.eye(2) * self.p.sigma_pos ** 2
        self._debug("uwb_innovation_inverse")
        S_inv = np.linalg.inv(S)
        nis = float(y @ S_inv @ y)
        residual = float(np.linalg.norm(y))
        # Do not discard the position reference because the IMU prediction disagrees.
        # No rejection streak or whole-state covariance inflation occurs on this path.
        self.reject_streak = 0
        self._debug("uwb_gain_correction")
        K = self.P @ H.T @ S_inv
        self.x = self.x + K @ y
        covariance_map = np.eye(NSTATE) - K @ H
        self._debug("uwb_joseph_covariance")
        self.P = (covariance_map @ self.P @ covariance_map.T
                  + K @ (np.eye(2) * self.p.sigma_pos ** 2) @ K.T)
        # Use the corrected frame offset, not the pre-update offset, when anchoring.
        corrected_offset, corrected_derivative = self._lever_offset()
        self.x[:2] = measurement - corrected_offset
        # Anchored root position still has UWB and lever/frame uncertainty. Never
        # label it zero-variance ground truth or retain the old prediction covariance.
        anchor_map = np.eye(NSTATE)
        anchor_map[:2, :] = 0.0
        anchor_map[:2, 6] = -corrected_derivative
        self._debug("uwb_anchor_covariance")
        self.P = anchor_map @ self.P @ anchor_map.T
        self.P[:2, :2] += np.eye(2) * self.p.sigma_pos ** 2
        self.P = 0.5 * (self.P + self.P.T)
        return nis, residual

    def accept_stamp(self, stamp: float, arrival: float) -> bool:
        """Staleness and latency rules for one incoming UWB sample."""
        if (not np.isfinite(stamp) or not np.isfinite(arrival)
                or stamp > arrival or arrival - stamp > self.p.max_latency_s):
            return False
        if stamp <= self.last_stamp:
            return False
        self.last_stamp = stamp
        return True


def run_filter(t_imu: np.ndarray, f_imu: np.ndarray, q_imu: np.ndarray,
               t_uwb: np.ndarray, stamp_uwb: np.ndarray, p_uwb: np.ndarray,
               params: PlanarEkfParams | None = None,
               output_mask: np.ndarray | None = None,
               q_lever: np.ndarray | None = None) -> PlanarEkfResult:
    """Run the filter over both streams in time order.

    `output_mask` (optional, same length as `t_imu`) marks the samples whose
    state should be recorded; every sample is still propagated.
    """
    ekf = PlanarEkf(params)
    n = len(t_imu)
    keep = np.ones(n, dtype=bool) if output_mask is None else output_mask
    idx = np.flatnonzero(keep)
    out_t = t_imu[idx].copy()
    out_x = np.zeros((idx.size, NSTATE))
    out_p = np.zeros((idx.size, NSTATE))
    nis_list, rej_list, acc_list, res_list = [], [], [], []
    stale = late = 0
    slot = 0
    j = 0
    for i in range(n):
        while j < len(t_uwb) and t_uwb[j] <= t_imu[i]:
            if ekf.accept_stamp(float(stamp_uwb[j]), float(t_uwb[j])):
                if not ekf.initialised:
                    ekf.initialise_position(p_uwb[j])
                    acc_list.append(t_uwb[j])
                else:
                    nis, res = ekf.update_position(p_uwb[j])
                    nis_list.append(nis)
                    res_list.append(res)
                    acc_list.append(t_uwb[j])
            else:
                if ekf.initialised and float(stamp_uwb[j]) <= ekf.last_stamp:
                    stale += 1
                else:
                    late += 1
            j += 1
        if keep[i]:
            out_x[slot] = ekf.x
            out_p[slot] = np.diag(ekf.P)
            slot += 1
        if i + 1 < n:
            ql = None if q_lever is None else q_lever[i]
            ekf.predict(float(t_imu[i + 1] - t_imu[i]), f_imu[i], q_imu[i], ql)
    return PlanarEkfResult(out_t, out_x, out_p, np.array(nis_list),
                           np.array(rej_list), np.array(acc_list), stale, late,
                           ekf.escapes, np.array(res_list))
