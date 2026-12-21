"""Tables and figures of Section 5 on synthetic runner rows with known answers."""

import math

import numpy as np

from sbp.analysis import plots
from sbp.analysis import tables as T
from sbp.env.generators import get_problem


def _row(label, run, cost, trace, inst="C2_w2_s100", ok=True):
    return {"label": label, "instance": inst, "cls": inst[:2], "run": run, "seed": run,
            "success": ok, "timeout": False, "error": None, "violations": [], "path_valid": ok,
            "t_first": trace[0][0] if ok else None, "checks_first": trace[0][2] if ok else -1,
            "cost": cost if ok else None, "ref_cost": 40.0, "ref_kind": "cstar",
            "path": [[-20.0, 0.0], [-20.0, 30.0], [20.0, 30.0], [20.0, 0.0]] if ok else [],
            "trace": trace if ok else [], "n_state_checks": 100, "n_motion_checks": 10,
            "n_nodes": 50, "n_samples": 60, "time_total": 1.0, "peak_mem_mb": 2.0}


def _raw():
    rows = []
    for k in range(5):
        rows.append(_row("A", k, 44.0 + k, [(0.1, 10, 50, 50.0), (0.5, 40, 90, 44.0 + k)]))
        rows.append(_row("B", k, 48.0 + k, [(0.2, 20, 60, 52.0), (0.9, 55, 99, 48.0 + k)]))
    rows.append(_row("B", 5, math.inf, [], ok=False))
    rows.append(_row("A", 5, 49.0, [(0.3, 30, 70, 49.0)]))
    return rows


def test_run_rows_metrics_and_targets():
    runs = T.run_rows(_raw(), targets=(1.25, 1.1))
    a0 = next(r for r in runs if r["label"] == "A" and r["run"] == 0)
    assert a0["ratio"] == 44.0 / 40.0 and a0["samples_first"] == 10 and a0["checks_first"] == 50
    assert a0["t_target_250"] == 0.1 and a0["s_target_250"] == 10        # 50 <= 1.25 * 40
    assert a0["t_target_100"] == 0.5                                     # 44 <= 44
    fail = next(r for r in runs if r["label"] == "B" and r["run"] == 5)
    assert fail["success"] == 0 and math.isinf(fail["ratio"]) and math.isinf(fail["t_target_100"])
    # path around the block [-w/2, w/2] x [-10, 10] at x = +-20 and y = 30: nearest at x = -20
    w = get_problem("C2_w2_s100").meta["block_w"]
    assert math.isclose(a0["clearance"], min(20.0 - w / 2, 20.0))
    assert math.isclose(a0["smoothness"], math.pi)


def test_summary_and_compare():
    runs = T.run_rows(_raw())
    s = {r["label"]: r for r in T.summary_rows(runs)}
    assert s["A"]["success"] == 6 and s["B"]["success"] == 5 and s["B"]["runs"] == 6
    assert s["A"]["ratio_med"] == np.median([44, 45, 46, 47, 48, 49]) / 40
    assert math.isinf(s["B"]["ratio_q3"]) is False and s["B"]["ratio_med"] == 50.5 / 40
    (c,) = T.compare_rows(runs, "ratio", "B")
    assert c["label"] == "A" and c["A"] > 0.5 and c["p_holm"] == c["p"]


def test_curves_and_files(tmp_path):
    raw = _raw()
    cur = T.curve_rows(raw, [0.05, 0.15, 1.0], axis=0)
    a = {r["x"]: r for r in cur if r["label"] == "A"}
    assert a[0.05]["solved"] == 0 and math.isinf(a[0.05]["median"])
    assert a[1.0]["solved"] == 1 and a[1.0]["median"] == np.median([44, 45, 46, 47, 48, 49]) / 40
    runs = T.run_rows(raw)
    T.write_csv(tmp_path / "r.csv", runs)
    back = T.read_csv(tmp_path / "r.csv")
    assert back[0]["ratio"] == runs[0]["ratio"] and math.isinf(
        next(r for r in back if not r["success"])["ratio"])
    T.latex_table(tmp_path / "t.tex", ["a", "b_c"], [["1", "∞"]], caption="x", label="tab:x")
    tex = (tmp_path / "t.tex").read_text()
    assert r"$\infty$" in tex and r"b\_c" in tex and r"\label{tab:x}" in tex
    assert T.num(math.inf) == "∞" and T.num(1.23456, ".3f") == "1.235" and T.num(7) == "7"


def test_figures_are_written(tmp_path):
    raw = _raw()
    runs = T.run_rows(raw, targets=(1.1,))
    cur = T.curve_rows(raw, [0.05, 0.15, 1.0], axis=0)
    plots.cost_curves(cur, ["C2_w2_s100"], ["A", "B"], tmp_path / "c.pdf", xlabel="t",
                      ylabel={})
    plots.success_curves(cur, ["C2_w2_s100"], ["A", "B"], tmp_path / "s.pdf", xlabel="t")
    plots.boxplots(runs, ["C2_w2_s100"], ["A", "B"], tmp_path / "b.pdf", ylabel={})
    summ = T.summary_rows(runs, extra=["t_target_100"])
    plots.target_curves(summ, {"C2_w2_s100": 2.0}, ["A", "B"], "t_target_100",
                        tmp_path / "g.pdf", xlabel="w", ylabel="t")
    assert all((tmp_path / f).stat().st_size > 1000 for f in ("c.pdf", "s.pdf", "b.pdf", "g.pdf"))
