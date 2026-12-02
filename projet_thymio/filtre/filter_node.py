"""Time loop of the filter: the only file that uses the structures of interfaces.py.

Inputs arrive asynchronously (on_control, on_measurement) and are only stored.
The computation is done in step(), called every Ts.
Order at each step: prediction first, then correction.
"""
import numpy as np
from interfaces import PoseMeasurement, ControlInput, PoseEstimate
from .kalman import KalmanFilter
from . import params


class FilterNode:
    """Pose estimator (x, y, theta) of the Thymio: EKF fusing odometry and camera.

    Usage, at every time step Ts:
        node.on_control(ControlInput)          # measured wheel speeds
        node.on_measurement(PoseMeasurement)   # camera, visible=False if the marker is hidden
        est = node.step(t_now)                 # PoseEstimate, or None before the 1st visible measurement

    Also handles outlier rejection (NIS test) and camera delay compensation
    (the measurement is applied at its capture time, then the predictions are replayed).
    """

    def __init__(self, R=None, sigma_v=None, sigma_w=None, q_floor=None, use_jacobian=True, compensate=True):
        """Default parameters come from params.py; they can be overridden
        (useful to test a badly tuned filter in simulation).

        use_jacobian : True -> EKF, False -> linear KF (for comparison)
        compensate   : True -> camera delay compensation by replaying the history
        """
        self.R = params.R if R is None else R
        self.sigma_v = params.SIGMA_V if sigma_v is None else sigma_v
        self.sigma_w = params.SIGMA_W if sigma_w is None else sigma_w
        self.q_floor = params.Q_FLOOR if q_floor is None else q_floor
        self.kf = None                                   # created at the 1st visible measurement
        self.last_nis = None                             # NIS of the last corrected step
        self.last_u = ControlInput(t=0.0, v=0.0, omega=0.0)
        self.last_t = None
        self.pending_z = None
        self.nis_gate = params.NIS_GATE
        self.use_jacobian = use_jacobian
        self.compensate = compensate
        self.hist = []                                   # [t, x, P, v, omega] for each step

    # --- inputs (called by the other modules) ---
    def on_control(self, u: ControlInput):
        """Stores the last measured wheel speeds (used at the next prediction)."""
        self.last_u = u

    def on_measurement(self, m: PoseMeasurement):
        """Stores the last camera measurement (used at the next step).

        Each image must be given only once, otherwise it is counted several times
        and the filter becomes overconfident.
        """
        self.pending_z = m

    # --- one filter step ---
    def step(self, t_now: float):
        """Runs one filter step at time t_now (s) and returns a PoseEstimate.

        Predicts with the last input, then corrects if a visible measurement has
        arrived since the last step. Returns None until the first visible measurement.
        """
        # 1. initialisation on the first visible measurement
        if self.kf is None:
            m = self.pending_z
            if m is None or not m.visible:
                return None
            self.kf = KalmanFilter([m.x, m.y, m.theta], self.R,
                                   self.sigma_v, self.sigma_w, self.q_floor, use_jacobian=self.use_jacobian)
            self.last_t, self.pending_z = t_now, None
            return self._publish(t_now, used=True)

        # 2. prediction with the last input received
        dt = t_now - self.last_t
        self.kf.predict(self.last_u.v, self.last_u.omega, dt)
        self.last_t = t_now

        self.hist.append([t_now, self.kf.x.copy(), self.kf.P.copy(),
                        self.last_u.v, self.last_u.omega])
        while len(self.hist) > 2 and self.hist[0][0] < t_now - 2.0:
            self.hist.pop(0)                             # keep 2 s of history

        # 3. correction if a visible measurement has arrived (otherwise: prediction only)
        used = False
        self.last_nis = None
        m, self.pending_z = self.pending_z, None
        if m is not None and m.visible:
            z = np.array([m.x, m.y, m.theta])
            nis, ok = self._correct(z, m.t)
            self.last_nis = nis
            if ok:
                used = True
        if self.hist:
            self.hist[-1][1], self.hist[-1][2] = self.kf.x.copy(), self.kf.P.copy()
        return self._publish(t_now, used)

    def _index_at(self, t):
        """Index of the history entry closest to time t, or None if t is too old."""
        if not self.hist:
            return None
        i = min(range(len(self.hist)), key=lambda j: abs(self.hist[j][0] - t))
        return i if abs(self.hist[i][0] - t) <= params.TS else None

    def _correct(self, z, t_meas):
        """Applies the measurement z captured at t_meas (with replay if needed).

        Returns (nis, accepted). The measurement is rejected if NIS > nis_gate.
        """
        i = self._index_at(t_meas) if self.compensate else None
        if i is None or i == len(self.hist) - 1:
            # no delay to compensate: normal correction on the current state
            _, _, nis = self.kf.innovation(z)
            if nis <= self.nis_gate:
                self.kf.update(z)
                return nis, True
            return nis, False
        # delayed measurement: go back to the state at capture time
        x_now, P_now = self.kf.x.copy(), self.kf.P.copy()
        self.kf.x, self.kf.P = self.hist[i][1].copy(), self.hist[i][2].copy()
        _, _, nis = self.kf.innovation(z)           # NIS at capture time
        if nis > self.nis_gate:
            self.kf.x, self.kf.P = x_now, P_now     # rejected: restore the current state
            return nis, False
        self.kf.update(z)
        self.hist[i][1], self.hist[i][2] = self.kf.x.copy(), self.kf.P.copy()
        for j in range(i + 1, len(self.hist)):      # replay the predictions up to now
            t, _, _, v, w = self.hist[j]
            self.kf.predict(v, w, t - self.hist[j - 1][0])
            self.hist[j][1], self.hist[j][2] = self.kf.x.copy(), self.kf.P.copy()
        return nis, True

    def _publish(self, t, used, kidnapped=False):
        """Builds the PoseEstimate sent to the other modules.

        kidnapped is always False here: lifting is detected by the ground
        sensors in the control module, not by the filter.
        """
        x, y, th = self.kf.x
        return PoseEstimate(t=t, x=float(x), y=float(y), theta=float(th),
                            P=self.kf.P.copy(), measurement_used=used, kidnapped=kidnapped)