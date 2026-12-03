"""Filter parameters = calibration log of the filtering module.

Each value is given with its measurement method and date.
"""
import numpy as np

TS = 0.1                                   # s      [measured on the Thymio: 101 to 105 ms per step, 19/11/2026]

# Camera noise: standard deviation with the robot standing still (~200 images)
SIGMA_CAM = np.array([ 0.092057, 0.092102, 0.000440])   # mm, mm, rad  [camera index 1, 200 images, 30/11/2026]
R = np.diag(SIGMA_CAM ** 2)

# Noise on the measured wheel speeds (sigma of one wheel ~5 mm/s, at 227 Thymio units)
SIGMA_V = 3.6                              # mm/s   [SIGMA_V = SIGMA_WHEEL / sqrt(2), straight line and rotation, 19/11/2026]
SIGMA_W = 0.075                            # rad/s  [SIGMA_W = SIGMA_WHEEL * sqrt(2) / L, with L = 96.5 mm, 19/11/2026]

# Unexplained model noise (wheel slip, mechanical backlash)
# Tuned on real recordings with evaluation/replay_nis.py: base diag(0.1, 0.1, 1e-4) x f,
# best factor f = 1.75 (average NIS closest to 3)
Q_FLOOR = np.diag([0.175, 0.175, 1.75e-4])  # mm^2, mm^2, rad^2 per step

# NIS threshold (chi2, 3 degrees of freedom, 99 %) to reject an outlier measurement
NIS_GATE = 11.34