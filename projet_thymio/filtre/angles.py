import numpy as np


def wrap(a):
    """Brings an angle (rad) back into [-pi, pi]."""
    return (a + np.pi) % (2 * np.pi) - np.pi