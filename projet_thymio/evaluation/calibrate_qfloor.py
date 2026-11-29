import json, sys
import numpy as np
from filtre.angles import wrap
from filtre.kalman import KalmanFilter
from filtre import params

def horizon_errors(rec, H, ts=params.TS):
    rec = np.array(rec)                       # colonnes : t, v, omega, x, y, theta
    errs = []
    for k in range(len(rec) - H):
        z0, zH = rec[k, 3:], rec[k + H, 3:]
        if np.isnan(z0).any() or np.isnan(zH).any():
            continue
        kf = KalmanFilter(z0, params.R, 0.0, 0.0, np.zeros((3, 3)))   # aucun bruit : prédiction pure
        for j in range(k + 1, k + H + 1):
            kf.predict(rec[j, 1], rec[j, 2], ts)
        e = zH - kf.x
        e[2] = wrap(e[2])
        errs.append(e)
    return np.array(errs)

if __name__ == "__main__":
    recs = [json.load(open(f)) for f in sys.argv[1:]]
    Rcam = np.diag(params.R)
    Qcmd = np.array([(params.SIGMA_V * params.TS) ** 2, 0.0, (params.SIGMA_W * params.TS) ** 2])
    for H in (5, 10, 20, 30):
        e = np.vstack([horizon_errors(r, H) for r in recs])
        var = e.var(axis=0) - 2 * Rcam                  # on retire le bruit caméra (2 mesures)
        print(f"H={H:2d}  biais={e.mean(axis=0).round(3)}  var/H={(var / H).round(4)}")