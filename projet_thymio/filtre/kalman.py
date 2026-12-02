"""Kalman filter for the Thymio pose (x, y, theta).

Pure math module: it knows nothing about the camera, tdmclient or the
dataclasses of interfaces.py. It only handles numpy arrays.

Model:
    x_{k+1} = x_k + B(theta_k) u_k + w_k      u = [v, omega], w ~ N(0, Q)
    z_k     = H x_k + v_k,  H = I             v ~ N(0, R)

The motion model is nonlinear in theta (the displacement along x and y depends
on cos(theta) and sin(theta)). With use_jacobian=True the covariance is
propagated with the Jacobian F (EKF). With use_jacobian=False, A = I is used
(linear KF), which is only exact for pure translations or rotations on the spot.
The measurement model is linear (H = I), so the correction step is the same
in both cases.
"""
import numpy as np
from .angles import wrap


class KalmanFilter:
    """Prediction / correction on the state x = [x, y, theta] with covariance P (3x3)."""

    def __init__(self, z0, R, sigma_v, sigma_w, q_floor, use_jacobian=False):
        """
        z0           : first camera measurement [x, y, theta] (mm, mm, rad), used as initial state
        R            : camera measurement covariance (3x3)
        sigma_v      : standard deviation of the measured linear speed (mm/s)
        sigma_w      : standard deviation of the measured angular speed (rad/s)
        q_floor      : unexplained model noise (3x3, diagonal)
        use_jacobian : True -> EKF (P = F P F^T + Q), False -> linear KF (P = P + Q)
        """
        self.x = np.array(z0, dtype=float)
        self.x[2] = wrap(self.x[2])
        self.P = np.array(R, dtype=float).copy()   # P0 = R: initial uncertainty = camera uncertainty
        self.R = np.array(R, dtype=float)
        self.Su = np.diag([sigma_v ** 2, sigma_w ** 2])   # covariance of the input u = [v, omega]
        self.Qf = np.array(q_floor, dtype=float)
        self.H = np.eye(3)                                # the camera measures the full pose
        self.use_jacobian = use_jacobian

    def predict(self, v, w, dt):
        """Prediction step with the input (v, w) applied during dt. P grows.

        v  : linear speed (mm/s)
        w  : angular speed (rad/s, + = counterclockwise)
        dt : time since the last prediction (s)
        """
        th = self.x[2]
        B = np.array([[np.cos(th) * dt, 0.0],   # v moves x, w does not
                      [np.sin(th) * dt, 0.0],   # v moves y, w does not
                      [0.0,             dt]])   # w changes theta, v does not
        self.x = self.x + B @ np.array([v, w])     # x_new = x_old + B u (A = I for the mean)
        self.x[2] = wrap(self.x[2])
        Q = B @ self.Su @ B.T + self.Qf            # input noise propagated to the state + model noise
        if self.use_jacobian:
            # EKF: Jacobian of the motion model with respect to the state
            F = np.array([[1.0, 0.0, -v * dt * np.sin(th)],
                          [0.0, 1.0,  v * dt * np.cos(th)],
                          [0.0, 0.0,  1.0]])
            self.P = F @ self.P @ F.T + Q
        else:
            self.P = self.P + Q                     # A P A^T + Q with A = I

    def update(self, z):
        """Correction step with a camera measurement z = [x, y, theta]. P shrinks.

        Returns (innovation, S, NIS).
        """
        innov = np.asarray(z, dtype=float) - self.H @ self.x
        innov[2] = wrap(innov[2])                  # angle innovation brought back to [-pi, pi]
        S = self.H @ self.P @ self.H.T + self.R    # innovation covariance
        S_inv = np.linalg.inv(S)
        K = self.P @ self.H.T @ S_inv              # Kalman gain
        self.x = self.x + K @ innov
        self.x[2] = wrap(self.x[2])
        IKH = np.eye(3) - K @ self.H               # Joseph form: keeps P symmetric positive definite
        self.P = IKH @ self.P @ IKH.T + K @ self.R @ K.T
        nis = float(innov @ S_inv @ innov)         # normalised innovation squared
        return innov, S, nis

    def innovation(self, z):
        """Innovation, S and NIS of a measurement, without modifying the filter.

        Used to decide whether to accept a measurement before applying it.
        """
        innov = np.asarray(z, dtype=float) - self.H @ self.x
        innov[2] = wrap(innov[2])                  # angle innovation brought back to [-pi, pi]
        S = self.H @ self.P @ self.H.T + self.R
        nis = float(innov @ np.linalg.solve(S, innov))
        return innov, S, nis