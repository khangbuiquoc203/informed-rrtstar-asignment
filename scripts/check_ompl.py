"""Fairness check of the OMPL baseline's check counting (run where OMPL is installed: Linux/WSL).

For 4 instances x 3 OMPL planners x 2 seeds it runs OMPLPlanner and verifies the claims of
reports/ompl/theory.md:

  P1 n_state_checks = state-callback checks + checks inside motion checks, where the checks of
     each motion are recounted independently: a separate checker scans the motion's points
     p_i = (1 - i/k) a + (i/k) b, i = 1..k, one at a time and stops at the first invalid one
  P2 n_motion_checks = motion checks requested by OMPL
  P3 every state-callback state other than start/goal is either the first state of the next
     motion check (RRT-Connect's goal tree: isValid(new) && checkMotion(new, near)) or invalid
  P4 every exact solution is valid for a fresh checker and ends exactly at start / goal
  P5 RRT-Connect: the same seed gives the same path and the same counts (one process)
  P6 an obstacle-blind motion check is detected by P4 (negative control)
  P7 an infeasible instance (closed wall) is reported as a failure

It also counts RRT-Connect with OMPL's default motion validator (end state first, then
bisection) on the same seeds: both validators accept and reject the same motions, so the trees
are identical and only the number of checks differs.

Writes reports/ompl/tables/fairness_claims.csv and count_bias.csv; exits 1 if a claim fails.

    PYTHONPATH=src python scripts/check_ompl.py
"""

from __future__ import annotations

import csv
import sys
from collections import defaultdict

import numpy as np

from sbp.baselines.ompl_planners import OMPLPlanner
from sbp.config import part_dirs
from sbp.core.types import Box, Problem
from sbp.env import generators as gen
from sbp.env.collision import CollisionChecker

PLANNERS = ("RRTConnect", "RRTstar", "InformedRRTstar")
PREFIXES = ("C1_gap0.03", "C2_w1_", "C3_d3", "C3_d4")
SEEDS = (1, 2)
BUDGET = 1.0
CLAIMS = {
    "P1": "n_state_checks = state-callback checks + checks inside motion checks",
    "P2": "n_motion_checks = motion checks requested by OMPL",
    "P3": "state-callback states are new states of the next motion check, or invalid",
    "P4": "exact solutions valid for a fresh checker, exact start and goal",
    "P5": "RRT-Connect: same seed, same path and counts (one process)",
    "P6": "negative control: obstacle-blind motion check detected",
    "P7": "infeasible instance reported as failure",
}


def _delta(p):
    return gen._load_config()["delta"][p.meta["cls"]]


def _valid(p, path):
    c = CollisionChecker(p, _delta(p))
    return (len(path) >= 2 and np.array_equal(path[0], p.start) and np.array_equal(path[-1], p.goal)
            and all(c.is_motion_valid(path[i], path[i + 1]) for i in range(len(path) - 1)))


def sequential_checks(ref: CollisionChecker, a, b) -> int:
    """Checks a sequential scan of the motion a -> b spends (first invalid index, or k)."""
    a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
    k = ref.n_points(a, b)
    for i in range(1, k + 1):
        t = i / k
        if not ref.is_state_valid((1.0 - t) * a + t * b):
            return i
    return k


def instrumented_run(p, name, seed, blind=False):
    chk = CollisionChecker(p, _delta(p))
    ref = CollisionChecker(p, _delta(p))          # independent recount, its counters unused
    events, tally = [], {"motion_checks": 0}
    state_fn, motion_fn = chk.is_state_valid, chk.is_motion_valid

    def state(x):
        ok = state_fn(x)
        events.append(("S", np.array(x), ok))
        return ok

    def motion(a, b):
        ok = True if blind else motion_fn(a, b)
        if not blind:
            tally["motion_checks"] += sequential_checks(ref, a, b)
        events.append(("M", np.array(a), ok))
        return ok

    chk.is_state_valid, chk.is_motion_valid = state, motion
    res = OMPLPlanner(p, chk, np.random.default_rng(seed), name=name).solve(time_budget=BUDGET)
    return res, events, tally


def default_validator_checks(p, seed):
    """RRT-Connect with OMPL's own motion validator (same resolution); returns (checks, path)."""
    from ompl import base as ob, geometric as og, util as ou
    chk = CollisionChecker(p, _delta(p))
    d = p.dim
    vec = lambda s: np.array([s[i] for i in range(d)])          # noqa: E731
    ou.setLogLevel(ou.LogLevel.LOG_NONE)
    ou.RNG.setSeed(int(np.random.default_rng(seed).integers(1, 2**31)))
    space = ob.RealVectorStateSpace(d)
    bounds = ob.RealVectorBounds(d)
    for i in range(d):
        bounds.setLow(i, float(p.lo[i]))
        bounds.setHigh(i, float(p.hi[i]))
    space.setBounds(bounds)
    ss = og.SimpleSetup(space)
    ss.setStateValidityChecker(lambda s: chk.is_state_valid(vec(s)))
    si = ss.getSpaceInformation()
    si.setStateValidityCheckingResolution(chk.delta / space.getMaximumExtent())
    a, g = space.allocState(), space.allocState()
    for i in range(d):
        a[i], g[i] = float(p.start[i]), float(p.goal[i])
    ss.setStartAndGoalStates(a, g)
    ss.setPlanner(og.RRTConnect(si))
    ss.solve(BUDGET)
    sol = ss.getSolutionPath()
    path = np.array([vec(sol.getState(j)) for j in range(sol.getStateCount())])
    return chk.n_state_checks, path


def main() -> int:
    passed, runs = defaultdict(int), defaultdict(int)

    def record(claim, ok):
        runs[claim] += 1
        passed[claim] += bool(ok)

    bias = []
    for prefix in PREFIXES:
        name_p = next(n for n in gen.list_problems("report") if n.startswith(prefix))
        p = gen.get_problem(name_p)
        for planner in PLANNERS:
            for seed in SEEDS:
                res, events, tally = instrumented_run(p, planner, seed)
                n_state_cb = sum(e[0] == "S" for e in events)
                record("P1", res.n_state_checks == n_state_cb + tally["motion_checks"])
                record("P2", res.n_motion_checks == sum(e[0] == "M" for e in events))
                ok3 = True
                for j, e in enumerate(events):
                    if e[0] != "S" or np.allclose(e[1], p.start) or np.allclose(e[1], p.goal):
                        continue
                    nxt = events[j + 1] if j + 1 < len(events) else None
                    if not ((nxt is not None and nxt[0] == "M" and np.array_equal(nxt[1], e[1]))
                            or not e[2]):
                        ok3 = False
                record("P3", ok3)
                if res.success:
                    record("P4", _valid(p, res.path))
        a = OMPLPlanner(p, CollisionChecker(p, _delta(p)), np.random.default_rng(11),
                        name="RRTConnect").solve(time_budget=BUDGET)
        b = OMPLPlanner(p, CollisionChecker(p, _delta(p)), np.random.default_rng(11),
                        name="RRTConnect").solve(time_budget=BUDGET)
        record("P5", np.array_equal(a.path, b.path) and a.n_state_checks == b.n_state_checks)
        blind, _, _ = instrumented_run(p, "RRTConnect", 1, blind=True)
        record("P6", not (blind.success and _valid(p, blind.path)))
        for seed in SEEDS:
            shared = OMPLPlanner(p, CollisionChecker(p, _delta(p)), np.random.default_rng(seed),
                                 name="RRTConnect").solve(time_budget=BUDGET)
            n_default, path_default = default_validator_checks(p, seed)
            same_tree = shared.success and np.array_equal(shared.path, path_default)
            bias.append({"problem": p.name, "planner": "RRTConnect", "seed": seed,
                         "checks_shared": shared.n_state_checks, "checks_default": n_default,
                         "ratio": f"{shared.n_state_checks / n_default:.3f}",
                         "same_path": same_tree})
    p0 = gen.get_problem("C1_gap0.05_s100")
    closed = Problem(name="closed_wall", dim=2, lo=p0.lo, hi=p0.hi, start=p0.start, goal=p0.goal,
                     goal_radius=p0.goal_radius, seed=0, meta={"cls": "C1"},
                     obstacles=(Box(np.array([45.0, 0.0]), np.array([55.0, 100.0])),))
    res = OMPLPlanner(closed, CollisionChecker(closed, 0.5), np.random.default_rng(1)).solve(time_budget=0.5)
    record("P7", not res.success)

    tables, _ = part_dirs("ompl")
    with open(tables / "fairness_claims.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["claim", "description", "runs", "passed"])
        for c, text in CLAIMS.items():
            w.writerow([c, text, runs[c], passed[c]])
    with open(tables / "count_bias.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(bias[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(bias)
    failed = [c for c in CLAIMS if passed[c] != runs[c] or runs[c] == 0]
    for c in CLAIMS:
        print(f"{c}: {passed[c]}/{runs[c]}  {CLAIMS[c]}")
    print("reproduce: PYTHONPATH=src python scripts/check_ompl.py")
    print("all claims hold" if not failed else f"FAILED: {failed}")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
