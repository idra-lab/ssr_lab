"""Kalman filter math (no ROS): linear KF and unicycle EKF.

Notation: x state, P its covariance, z measurement, H measurement matrix,
R measurement covariance, F state Jacobian, G input Jacobian, Q process noise.
In the LaTeX formulas, superscripts - and + denote prior and posterior estimates.
"""

import numpy as np


def wrap(angle):
    """Wrap an angle to [-pi, pi): 3.13 and -3.13 rad are almost the same direction."""
    # $\operatorname{wrap}(\theta) = ((\theta + \pi) \bmod 2\pi) - \pi$
    return (angle + np.pi) % (2 * np.pi) - np.pi


def correct(x, P, z, H, R, angle_index=None):
    """Kalman correction step, shared by KF and EKF.

    Returns the corrected state and covariance.
    angle_index identifies the angular component of z.
    """
    # Innovation: measured minus expected measurement.
    # $\nu = z - H x^-$
    innovation = z - H @ x
    if angle_index is not None:
        # Heading difference must stay in [-pi, pi).
        # $\nu_i \leftarrow \operatorname{wrap}(\nu_i)$
        innovation[angle_index] = wrap(innovation[angle_index])
    # Innovation covariance: prediction uncertainty + sensor noise.
    # $S = H P^- H^\top + R$
    S = H @ P @ H.T + R
    # Kalman gain.
    # $K = P^- H^\top S^{-1}$
    K = P @ H.T @ np.linalg.inv(S)
    # Move the estimate towards the measurement.
    # $x^+ = x^- + K\nu$
    x = x + K @ innovation
    # Covariance update
    # $A = I - KH$, $P^+ = A P^- A^\top + K R K^\top$
    A = np.eye(len(x)) - K @ H
    P = A @ P @ A.T + K @ R @ K.T
    return x, P


class LinearKF:
    """State [x, y, vx, vy]. Linear model, with or without the wheel encoders.

    heading=None: constant velocity + random acceleration (GPS only).
    heading=theta0: the encoder speed v is an input along the known direction theta0.
    """

    def __init__(
        self, measurement, acceleration_std=2.0, heading=None, position_std=0.02
    ):
        # Position from the first measurement, velocity unknown (zero).
        self.x = np.array([measurement[0], measurement[1], 0.0, 0.0])
        # Initial uncertainty: position 1 unit^2, velocity 4 (units/s)^2.
        self.P = np.diag([1.0, 1.0, 4.0, 4.0])
        # Std of the random acceleration (model without encoders).
        self.acceleration_std = acceleration_std
        # Unit vector of the direction of motion (None = encoders not used).
        if heading is None:
            self.d = None
        else:
            # $d = (\cos\theta_0, \sin\theta_0)^\top$
            self.d = np.array([np.cos(heading), np.sin(heading)])
        # Additive noise on the position (model with encoders).
        self.position_std = position_std

    def predict(self, dt, velocity=None, velocity_cov=None):
        if self.d is None:
            self.predict_constant_velocity(dt)
        else:
            # velocity = [v, omega]: only the forward speed v is used.
            self.predict_with_encoders(dt, velocity[0], velocity_cov[0, 0])

    def predict_constant_velocity(self, dt):
        # position += velocity * dt, velocity unchanged.
        # F = [ 1  0  dt   0 ]
        #     [ 0  1   0  dt ]
        #     [ 0  0   1   0 ]
        #     [ 0  0   0   1 ]
        F = np.array(
            [
                [1.0, 0.0, dt, 0.0],
                [0.0, 1.0, 0.0, dt],
                [0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ]
        )
        # Effect of an acceleration a over dt: position += a dt^2/2, velocity += a dt.
        # B = [ dt²/2      0 ]
        #     [     0  dt²/2 ]
        #     [    dt      0 ]
        #     [     0     dt ]
        B = np.array([[dt**2 / 2, 0.0], [0.0, dt**2 / 2], [dt, 0.0], [0.0, dt]])
        # $x_k^- = F x_{k-1}^+$
        self.x = F @ self.x
        # Process noise from random acceleration.
        # $Q = \sigma_a^2 B B^\top$
        Q = self.acceleration_std**2 * B @ B.T
        # $P_k^- = F P_{k-1}^+ F^\top + Q$
        self.P = F @ self.P @ F.T + Q

    def predict_with_encoders(self, dt, v, v_var):
        # position += d v dt, velocity = d v (previous velocity forgotten).
        # F = [ 1  0  0  0 ]
        #     [ 0  1  0  0 ]
        #     [ 0  0  0  0 ]
        #     [ 0  0  0  0 ]
        F = np.diag([1.0, 1.0, 0.0, 0.0])
        # G = [ dt · d_x ]
        #     [ dt · d_y ]
        #     [      d_x ]
        #     [      d_y ]
        G = np.array([self.d[0] * dt, self.d[1] * dt, self.d[0], self.d[1]])
        # $x_k^- = F x_{k-1}^+ + Gv$
        self.x = F @ self.x + G * v
        # Q = encoder noise through G + small additive noise on the position.
        # $Q = \sigma_v^2 GG^\top + \sigma_p^2 \Delta t\, F$
        Q = (
            v_var * np.outer(G, G)
            + np.diag([1.0, 1.0, 0.0, 0.0]) * self.position_std**2 * dt
        )
        # $P_k^- = F P_{k-1}^+ F^\top + Q$
        self.P = F @ self.P @ F.T + Q

    def update(self, measurement, covariance):
        # The GPS measures x and y: H picks the first two states. GPS heading not used.
        # H = [ 1  0  0  0 ]
        #     [ 0  1  0  0 ]
        H = np.array([[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0]])
        self.x, self.P = correct(self.x, self.P, measurement[:2], H, covariance[:2, :2])


class UnicycleEKF:
    """State [x, y, theta], input [v, omega] from the wheel encoders.

    Calling only predict() gives dead reckoning (used by the sensors node).
    """

    def __init__(self, measurement, process_std=0.02):
        # Initial state [x, y, theta].
        self.x = np.array(measurement, dtype=float)
        # Initial uncertainty (the estimator overwrites it).
        self.P = np.diag([1.0, 1.0, 0.1])
        # Additive noise for effects the model does not capture.
        self.process_std = process_std

    def predict(self, dt, velocity, velocity_cov):
        v, omega = velocity
        c = np.cos(self.x[2])
        s = np.sin(self.x[2])
        # Jacobian of the motion w.r.t. the state.
        # F = [ 1  0  -v · sin(θ) · dt ]
        #     [ 0  1   v · cos(θ) · dt ]
        #     [ 0  0                 1 ]
        F = np.array([[1.0, 0.0, -v * s * dt], [0.0, 1.0, v * c * dt], [0.0, 0.0, 1.0]])
        # Jacobian of the motion w.r.t. the input (v, omega).
        # G = [ cos(θ) · dt   0 ]
        #     [ sin(θ) · dt   0 ]
        #     [           0  dt ]
        G = np.array([[c * dt, 0.0], [s * dt, 0.0], [0.0, dt]])
        # Unicycle motion (forward Euler).
        # $x_k^- = f(x_{k-1}^+,u) = x_{k-1}^+ +
        # \Delta t\,(v\cos\theta, v\sin\theta, \omega)^\top$, with $\theta = \theta_{k-1}^+$.
        self.x = self.x + np.array([v * c * dt, v * s * dt, omega * dt])
        self.x[2] = wrap(self.x[2])
        # Old uncertainty moved by the motion + encoder noise + additive noise.
        # $Q = \sigma_{\mathrm{proc}}^2\,\Delta t\, I_3$
        # $P_k^- = F P_{k-1}^+ F^\top + G\Sigma_u G^\top + Q$, where $\Sigma_u$ is velocity_cov.
        Q = np.eye(3) * self.process_std**2 * dt
        self.P = F @ self.P @ F.T + G @ velocity_cov @ G.T + Q

    def update(self, measurement, covariance, *, lateral_only=False):
        if lateral_only:
            # A side wall directly measures y and heading. Heading is now index 1.
            H = np.eye(3)[1:, :]
            self.x, self.P = correct(
                self.x, self.P, measurement[1:], H, covariance[1:, 1:], angle_index=1
            )
        else:
            # The simulated pose measures the whole state. Heading is index 2.
            self.x, self.P = correct(
                self.x, self.P, measurement, np.eye(3), covariance, angle_index=2
            )
        self.x[2] = wrap(self.x[2])
