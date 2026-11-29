"""Etape C de la calibration de Q_floor : rejeu d'enregistrements reels dans FilterNode.

    python -m evaluation.replay_nis data/reel/qfloor_1.json data/reel/qfloor_2.json
    python -m evaluation.replay_nis data/reel/qfloor_*.json --factors 0.1 1 10 100 1000

Chaque fichier est une liste de lignes [t, v, omega, x_cam, y_cam, theta_cam]
(null/None quand il n'y a pas de nouvelle image visible), enregistree par
`controle.main --reel --record ...`.

Pour chaque facteur f, on rejoue tout avec q_floor = Q_FLOOR * f et on affiche :
    NIS moyen / median  (attendu ~3 si le filtre est coherent)
    taux de rejet       (NIS > NIS_GATE, attendu ~1 %)
    kidnappings declenches (attendu : 0, les runs n'en contiennent pas)
On garde le f dont le NIS moyen est le plus proche de 3, sans kidnapping.

Remarque : t = instant du pas (pas l'instant de capture de l'image), donc la
compensation du retard n'a rien a rejouer ici : la mesure est supposee sans retard.
"""
import argparse
import json

import numpy as np

from filtre import params
from filtre.filter_node import FilterNode
from interfaces import ControlInput, PoseMeasurement


def replay(rec, q_floor):
    """Rejoue un enregistrement. Retourne (liste des NIS, nombre de kidnappings)."""
    rec = np.array(rec, dtype=float)          # les null deviennent nan
    node = FilterNode(q_floor=q_floor)
    nis_list, n_kidnap = [], 0
    for t, v, w, x, y, th in rec:
        node.on_control(ControlInput(t=t, v=v, omega=w))
        if np.isnan(x):
            node.on_measurement(PoseMeasurement(t=t, visible=False))
        else:
            node.on_measurement(PoseMeasurement(t=t, visible=True, x=x, y=y, theta=th))
        est = node.step(t)
        if est is None:
            continue
        if node.last_nis is not None:
            nis_list.append(node.last_nis)
        n_kidnap += int(est.kidnapped)
    return nis_list, n_kidnap


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("files", nargs="+")
    ap.add_argument("--factors", nargs="+", type=float, default=[0.1, 1, 10, 100])
    args = ap.parse_args()

    recs = {f: json.load(open(f)) for f in args.files}
    print(f"{'f':>7s} {'NIS moy':>8s} {'NIS med':>8s} {'rejets':>8s} {'kidnap':>7s} {'n mesures':>10s}")
    best = None
    for f in args.factors:
        all_nis, kid = [], 0
        for rec in recs.values():
            nis, k = replay(rec, params.Q_FLOOR * f)
            all_nis += nis
            kid += k
        if not all_nis:
            print(f"{f:7g}  aucune mesure utilisable")
            continue
        nis = np.array(all_nis)
        mean, med = nis.mean(), np.median(nis)
        rej = np.mean(nis > params.NIS_GATE)
        print(f"{f:7g} {mean:8.2f} {med:8.2f} {100 * rej:7.1f}% {kid:7d} {len(nis):10d}")
        if kid == 0 and (best is None or abs(mean - 3) < abs(best[1] - 3)):
            best = (f, mean)
    if best:
        print(f"\nMeilleur facteur : f = {best[0]:g}  ->  Q_FLOOR = {np.diag(params.Q_FLOOR * best[0])}")
        print("(NIS median ~2,4 pour un chi2 a 3 ddl ; si meme f = 1000 donne NIS >> 3, "
              "le probleme vient de R ou d'une erreur systematique, pas de Q_floor)")


if __name__ == "__main__":
    main()
