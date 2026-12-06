"""Tests de coherence statistique du filtre en simulation (Monte Carlo)."""
import numpy as np
from simulation.simulator import simulate_and_filter, square_trajectory
from evaluation.metrics import summarize
from filtre.filter_node import FilterNode
from filtre import params

N = 20
CMDS = square_trajectory()


def mc(**kw):
    return [summarize(simulate_and_filter(CMDS, seed=s, **kw)) for s in range(N)]


def test_nominal_is_consistent():
    res = mc()
    assert 2.5 < np.mean([r["mean_nees"] for r in res]) < 3.6
    assert 2.5 < np.mean([r["mean_nis"] for r in res]) < 3.6
    assert np.mean([np.mean(r["coverage_3sigma"]) for r in res]) > 0.98


def test_filter_beats_odometry_alone():
    # La camera mesuree (~0,09 mm de repetabilite) est plus precise qu'un pas de
    # prediction (Q_FLOOR + bruit de commande) : le filtre ne peut pas faire mieux
    # que la mesure brute. Ce qu'on verifie, c'est que la fusion apporte beaucoup
    # par rapport a l'odometrie seule (camera cachee pendant tout le trajet).
    fused = np.mean([r["rmse_pos_mm"] for r in mc()])
    odo_only = np.mean([r["rmse_pos_mm"] for r in mc(hidden=[(0.0, 1e9)])])
    assert fused < 0.05 * odo_only


def test_short_dropout_stays_consistent():
    res = mc(hidden=[(10.0, 12.0)])
    assert np.mean([r["mean_nees"] for r in res]) < 4.0


def test_detects_underestimated_noise():
    # un Q 100x trop petit doit etre revele par un NEES tres superieur a 3
    bad = lambda: FilterNode(sigma_v=params.SIGMA_V * 0.1,
                             sigma_w=params.SIGMA_W * 0.1,
                             q_floor=params.Q_FLOOR * 0.01)
    res = [summarize(simulate_and_filter(CMDS, seed=s, node=bad())) for s in range(N)]
    assert np.mean([r["mean_nees"] for r in res]) > 20


def test_runs_are_reproducible():
    a = simulate_and_filter(CMDS, seed=3)
    b = simulate_and_filter(CMDS, seed=3)
    assert np.allclose(a["est"], b["est"])

def test_camera_outliers_do_not_trigger_kidnapping():
    run = simulate_and_filter(CMDS, seed=0, teleport=(10.0, (300.0, 50.0, 2.0)))
    assert not run["kidnapped"].any()

def test_no_false_kidnapping_nominal():
    for s in range(N):
        assert not simulate_and_filter(CMDS, seed=s)["kidnapped"].any()

def test_dropout_is_not_kidnapping():
    run = simulate_and_filter(CMDS, seed=0, hidden=[(10.0, 15.0)])
    assert not run["kidnapped"].any()

def test_latency_compensation_helps():
    cmds = square_trajectory(speed=80.0)
    def rmse(comp):
        return np.mean([summarize(simulate_and_filter(
            cmds, seed=s, delay_steps=2,
            node=FilterNode(use_jacobian=True, compensate=comp)))["rmse_pos_mm"]
            for s in range(10)])
    assert rmse(True) < 0.7 * rmse(False)

def test_compensation_neutral_without_delay():
    cmds = square_trajectory()
    a = simulate_and_filter(cmds, seed=1, node=FilterNode(compensate=False))
    b = simulate_and_filter(cmds, seed=1, node=FilterNode(compensate=True))
    assert np.allclose(a["est"], b["est"], atol=1e-6)