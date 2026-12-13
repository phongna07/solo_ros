"""Regression for docs/audit_2026-12-12.md section 3.1: the 1 m separation can be violated
although the solver reports success (neighbour constraint on the nominal branch X only, not on
the stop branch Xb).

Solver level, as in the audit: swarm_setpoint, one neighbour in range, 8 steps x 0.2 s, own UAV
at rest at the origin, target (1, 0), square corridor +-2 m, w_search=1, leader=0, no slot; the
neighbour flies along X towards the origin at an assumed 0.7 m/s. Minimum XY distance over the
8 future steps of each branch against that same neighbour prediction.

    test_reproduces_audit       pins today's numbers (audit table, +-0.05 m)
    test_both_branches_keep_1m  the safety property: xfail(strict) while the issue is open; when
                                the controller is fixed it XPASSes and fails -> drop the marker
                                and the reproduction test.

Run in the solo image (bash sim/tests/run.sh); solo_mpc_hardware is used read-only.
"""
from pathlib import Path

import numpy as np
import pytest

from solo_mpc_hardware.core.mpc_rust import make_mpc_problem
from solo_mpc_hardware.settings import load_settings

CONFIG = Path("/ros2_ws/src/solo_mpc_hardware/config")
MIN_DISTANCE = 1.0
NEIGHBOUR_SPEED = 0.7
# initial distance, nominal-branch min, stop-branch min (audit 3.1 table)
CASES = [(1.20, 0.782, 0.180), (1.50, 1.000, 0.475), (1.70, 1.000, 0.651)]


def solve(distance):
    _, _, cfg = load_settings(str(CONFIG / "swarm_field.yaml"), str(CONFIG / "swarm_setpoint.yaml"))
    H, dt = int(cfg["HORIZON_LENGTH"]), float(cfg["TIMESTEP"])
    assert (H, dt) == (8, 0.2) and cfg["CONTINGENCY"]
    solver = make_mpc_problem(1, int(cfg["CORRIDOR_MAX_FACES"]), cfg, backend="rust-native")
    x0 = np.zeros(6)
    A = np.array([[1.0, 0.0], [-1.0, 0.0], [0.0, 1.0], [0.0, -1.0]])
    b = np.full(4, 2.0)
    goal = np.array([1.0, 0.0])
    k = np.arange(H + 1)
    neighbour = np.c_[distance - NEIGHBOUR_SPEED * dt * k, np.zeros(H + 1)]
    ok, X, _ = solver.solve(
        x0=x0, A_hard=A, b_hard=b, A_cost=A, b_cost=b, use_corr_cost=True,
        others=[neighbour], nb_flags=[1.0], tgt=np.tile(goal, (H + 1, 1)), w_search=1.0,
        slot=np.zeros(2), w_slot=0.0, leader=0.0, ref=np.zeros(2), trk_goal=goal, s_ref=0.0,
        X_init=np.tile(x0, (H + 1, 1)), U_init=np.zeros((H, 2)), w_tra=float(cfg["W_tra"]))
    status = solver.opti.stats().get("return_status")
    assert ok and solver.last_backup is not None, status
    Xb = np.asarray(solver.last_backup[0])
    steps = slice(1, H + 1)
    nominal = np.linalg.norm(X[steps, :2] - neighbour[steps], axis=1).min()
    stop = np.linalg.norm(Xb[steps, :2] - neighbour[steps], axis=1).min()
    return status, nominal, stop


@pytest.mark.parametrize("distance,nominal,stop", CASES)
def test_reproduces_audit(distance, nominal, stop):
    status, got_nominal, got_stop = solve(distance)
    print(f"d0={distance:.2f} nominal={got_nominal:.3f} stop={got_stop:.3f} {status}")
    assert got_nominal == pytest.approx(nominal, abs=0.05)
    assert got_stop == pytest.approx(stop, abs=0.05)


@pytest.mark.xfail(strict=True, reason="audit 3.1 open: stop branch not separated from neighbours")
@pytest.mark.parametrize("distance", [c[0] for c in CASES])
def test_both_branches_keep_1m(distance):
    _, nominal, stop = solve(distance)
    assert min(nominal, stop) >= MIN_DISTANCE - 1e-3
