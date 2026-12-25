"""Tables and figures of Section 5 on synthetic runner rows with known answers."""

import math

import numpy as np
import pytest

from sbp.analysis import plots
from sbp.analysis import tables as T
from sbp.config import REPORTS_DIR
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


def test_summary_has_quartiles_of_every_quantity():
    """The caption of the table on path quality refers to main_summary.csv for all of them."""
    cols = ("n_state_checks", "n_nodes", "time_total", "peak_mem_mb", "clearance", "smoothness")
    runs = T.run_rows(_raw())
    for r in runs:
        if r["success"]:
            r.update({c: 10.0 * (r["run"] + 1) for c in cols})
    s = {r["label"]: r for r in T.summary_rows(runs)}
    for c in cols:                                                   # A: 10, 20, ..., 60
        assert [s["A"][f"{c}_{q}"] for q in ("q1", "med", "q3")] == [22.5, 35.0, 47.5]
    # B: 10, ..., 50 and one failed run, which has no path and is left out
    assert [s["B"][f"clearance_{q}"] for q in ("q1", "med", "q3")] == [20.0, 30.0, 40.0]


def test_committed_main_summary_is_computed_from_the_committed_runs():
    tables = REPORTS_DIR / "experiments" / "tables"
    new = T.summary_rows(T.read_csv(tables / "main_runs.csv"))
    old = T.read_csv(tables / "main_summary.csv")
    assert len(new) == len(old) and list(new[0]) == list(old[0])
    for a, b in zip(new, old):
        for k, v in a.items():
            assert v == b[k] if isinstance(v, str) else v == pytest.approx(b[k], rel=1e-9, nan_ok=True), k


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


def test_latex_table_groups_rows_by_the_first_cell(tmp_path):
    rows = [["A", "1"], ["A", "2"], ["B", "3"]]
    body = {}
    for group in ("", "blank", "rule"):
        T.latex_table(tmp_path / "t.tex", ["x", "y"], rows, caption="c", label="tab:c", group=group)
        text = (tmp_path / "t.tex").read_text(encoding="utf-8")
        body[group] = text.split(r"y \\")[1].split(r"\end{tabular}")[0].split()
    assert body[""] == r"\hline A & 1 \\ A & 2 \\ B & 3 \\ \hline".split()
    assert body["blank"] == r"\hline A & 1 \\ & 2 \\ B & 3 \\ \hline".split()
    assert body["rule"] == r"\hline A & 1 \\ & 2 \\ \hline B & 3 \\ \hline".split()


def test_vn_writes_numbers_for_vietnamese_latex_text():
    """Decimal comma, a·10^b, and thin spaces between thousands from five digits on: a
    four-digit count stays together (5000), as everywhere in the report."""
    assert T.vn(1.23456, ".3f") == "1{,}235" and T.vn(7) == "7"
    assert T.vn(5000) == "5000" and T.vn(9999.0, ".0f") == "9999"
    assert T.vn(16384) == r"16\,384" and T.vn(3283294.0, ".0f") == r"3\,283\,294"
    assert T.vn(-12345.5, ".1f") == r"-12\,345{,}5"
    assert T.vn(1.5e-10, ".2g") == r"$1{,}5 \cdot 10^{-10}$" and T.vn(1e-9, ".2g") == "$10^{-9}$"
    assert T.vn(math.inf) == r"$\infty$" and T.vn(math.nan) == "–"


def test_tex_instance_labels_and_cell_escaping(tmp_path):
    """One label per instance in every table; a cell may already contain LaTeX."""
    assert T.tex_instance("C1_gap0.03_s100") == r"C1, khe 3\%"
    assert T.tex_instance("C2_w4_s100") == r"C2, $\rho = 4$"
    assert T.tex_instance("C3_d3_s100") == "C3, $d = 3$"
    with pytest.raises(ValueError):
        T.tex_instance("maze_2d_s100")
    T.latex_table(tmp_path / "t.tex", ["x", "y"], [[r"C1, khe 3\%", "a_b 5%"]], caption="c", label="t")
    assert r"C1, khe 3\% & a\_b 5\% \\" in (tmp_path / "t.tex").read_text(encoding="utf-8")


def test_figures_are_written(tmp_path):
    raw = _raw()
    runs = T.run_rows(raw, targets=(1.1,))
    cur = T.curve_rows(raw, [0.05, 0.15, 1.0], axis=0)
    plots.cost_curves(cur, ["C2_w2_s100"], ["A", "B"], tmp_path / "c.pdf", xlabel="t",
                      ref_kind={})
    plots.success_curves(cur, ["C2_w2_s100"], ["A", "B"], tmp_path / "s.pdf", xlabel="t")
    plots.boxplots(runs, ["C2_w2_s100"], ["A", "B"], tmp_path / "b.pdf", ref_kind={})
    summ = T.summary_rows(runs, extra=["t_target_100"])
    plots.target_curves(summ, {"C2_w2_s100": 2.0}, ["A", "B"], "t_target_100",
                        tmp_path / "g.pdf", xlabel="w", ylabel="t")
    assert all((tmp_path / f).stat().st_size > 1000 for f in ("c.pdf", "s.pdf", "b.pdf", "g.pdf"))


def test_pval_keeps_two_significant_digits():
    assert T.pval(0.3) == "0{,}30" and T.pval(0.0371) == "0{,}037"
    assert T.pval(3e-15) == r"$3{,}0 \cdot 10^{-15}$"
    assert T.pval(1.0) == "1"                      # a Holm-capped p-value, not 1{,}0
