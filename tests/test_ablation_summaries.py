"""Tests for scripts/build_ablation_sampling_summary.py and scripts/build_profiling_summary.py."""

from __future__ import annotations

import sys

import numpy as np
import pytest

from sbp.config import ROOT

sys.path.insert(0, str(ROOT / "scripts"))
import build_ablation_sampling_summary as A  # noqa: E402
import build_fcit_lite_summary as FC  # noqa: E402
import build_profiling_summary as PR  # noqa: E402


def _runs(shift: dict[str, float], n: int = 30) -> list[dict]:
    """Synthetic runs.csv: per seed one base cost, each mode adds its shift plus seed noise."""
    rng = np.random.default_rng(0)
    out = []
    for name in A.S.INSTANCES:
        base = 50 + rng.random(n)
        for mode in A.S.MODES:
            noise = rng.normal(0, 1e-3, n)
            for run in range(n):
                out.append({"instance": name, "mode": mode, "run": str(run),
                            A.FINAL: repr(float(base[run] + shift.get(mode, 0.0) + noise[run]))})
    return out


def test_g1_does_not_reject_identical_modes():
    rows = A.g1_tests(_runs({}))
    assert len(rows) == 2 * len(A.S.INSTANCES)
    assert all(r["p_holm"] >= r["p"] for r in rows)
    assert min(r["p_holm"] for r in rows) > 0.05


def test_g1_rejects_a_shifted_mode_with_the_right_sign():
    rows = A.g1_tests(_runs({"auto": 0.1}))
    auto = [r for r in rows if r["mode"] == "auto"]
    assert all(r["p_holm"] < 1e-3 and abs(r["median_diff"] - 0.1) < 0.01 for r in auto)
    assert all(r["p_holm"] > 0.05 for r in rows if r["mode"] == "rejection")


def test_g1_pairs_by_run_not_by_file_order():
    runs = _runs({"auto": 0.1})
    shuffled = [runs[i] for i in np.random.default_rng(1).permutation(len(runs))]
    assert [r["p"] for r in A.g1_tests(runs)] == [r["p"] for r in A.g1_tests(shuffled)]


def _summary(ratio: dict[str, str], draws: dict[str, str]) -> list[dict]:
    return [{"instance": n, "mode": m, "runs": "50", "success": "50", "ratio_median": ratio[m],
             "ratio_q1": "0.900000", "ratio_q3": "1.200000",
             "draws_per_informed_sample": draws.get(m, ""), "time_median_s": "1.000",
             "p_holm_vs_uniform": "" if m == "uniform" else "1e-09"}
            for n in A.S.INSTANCES for m in A.S.MODES]


def test_improvement_and_macros():
    s = _summary({"uniform": "1.100000", "direct": "1.012000", "rejection": "1.012000",
                  "auto": "1.012000"}, {"direct": "20.5", "rejection": "1.25", "auto": "1.25"})
    assert abs(A.improvement(s, A.S.INSTANCES[0], "direct") - 0.08) < 1e-12
    text = A.macros(s, [{"p_holm": 0.7}, {"p_holm": 0.4}], _runs({}))
    assert r"\newcommand{\AThreeImpWSix}{8{,}0\%}" in text
    assert r"\newcommand{\AThreeGOnePMin}{0{,}40}" in text
    assert r"\newcommand{\AThreeDrawsDirectDFour}{20{,}50}" in text
    assert r"\newcommand{\AThreeAcceptDThree}{80\%}" in text            # 1 / 1.25
    assert r"\newcommand{\AThreeImpRejectionDThree}{8{,}0\%}" in text
    assert r"\newcommand{\AThreePAutoDFour}{$1{,}0 \cdot 10^{-9}$}" in text
    # text of the report: decimal comma and a·10^b, never "0.4" or "2.1e-14"
    values = [line.split("}{", 1)[1] for line in text.splitlines() if line.startswith(r"\newcommand")]
    assert not any("." in v or "e-" in v for v in values)
    names = [line.split("}")[0] for line in text.splitlines() if line.startswith(r"\newcommand")]
    assert len(names) == len(set(names))
    assert all(n.split("\\")[-1].isalpha() for n in names)              # letters only in LaTeX


def test_failed_pairs_are_ties_and_identical_runs_are_counted():
    runs = _runs({})
    name = A.S.INSTANCES[-1]
    for r in runs:                     # seed 0 fails in every mode, seed 1 only in direct
        if r["instance"] == name and (r["run"] == "0" or (r["run"] == "1" and r["mode"] == "direct")):
            r[A.FINAL] = "inf"
    for r in runs:                     # rejection repeats uniform bit for bit
        if r["instance"] == name and r["mode"] == "rejection":
            r[A.FINAL] = next(u[A.FINAL] for u in runs if u["instance"] == name
                              and u["mode"] == "uniform" and u["run"] == r["run"])
    rows = [r for r in A.g1_tests(runs) if r["instance"] == name]
    assert all(np.isfinite(r["median_diff"]) for r in rows)
    assert A.identical_to_uniform(runs, name, "rejection") == 30
    assert A.identical_to_uniform(runs, name, "auto") == 1             # only the failed seed 0


def test_tex_table_escapes_and_fills_empty_cells():
    s = _summary({m: "1.000000" for m in A.S.MODES}, {"direct": "2.0", "rejection": "1.5",
                                                      "auto": "1.5"})
    tex = A.tex_table(s)
    assert r"C2, $\rho = 2$" in tex and "_s100" not in tex
    assert tex.count(r"\\") == len(s) + 1                           # header + one row per line
    uniform = [line for line in tex.splitlines() if r"\texttt{uniform}" in line and "&" in line]
    assert all(line.count("--") == 2 for line in uniform)            # no draws, no p-value
    direct = [line for line in tex.splitlines() if r"\texttt{direct}" in line][0]
    assert r"& 1{,}0000 [0{,}9000; 1{,}2000] & 2{,}000 & 1{,}000 & $1{,}0 \cdot 10^{-9}$ \\" in direct
    cells = [c for line in tex.splitlines() if "&" in line for c in line.split("&")[2:]]
    assert not any("." in c or "e-" in c for c in cells)            # decimal comma, as the text


@pytest.mark.parametrize("part, table, summarise", [
    (A.P, "summary.csv", A.S.summarise), (FC.P, "anytime.csv", FC.S.anytime)],
    ids=["ablation_sampling", "fcit_lite"])
def test_committed_summaries_are_computed_from_the_committed_runs(part, table, summarise):
    new = summarise(part.read("runs.csv"))
    assert [{k: str(v) for k, v in r.items()} for r in new] == part.read(table)


def test_median_and_quartiles_share_one_definition():
    """The median of 50 runs is the mean of the two middle values, as in every other table."""
    runs = [r for r in A.P.read("runs.csv") if (r["instance"], r["mode"]) == ("C3_d3_s100", "rejection")]
    middle = sorted(float(r[A.FINAL]) for r in runs)[24:26]
    ref = A.S.get_problem("C3_d3_s100").c_min
    row = A.get(A.P.read("summary.csv"), "C3_d3_s100", "rejection")
    assert float(row["ratio_median"]) == pytest.approx(sum(middle) / 2 / ref, abs=1e-6)
    assert float(row["ratio_q1"]) < float(row["ratio_median"]) < float(row["ratio_q3"])


def _profile_rows() -> list[dict]:
    rows = []
    for label, coll in (("RRTstar", (0.30, 0.45)), ("FCITLite", (0.80, 0.87))):
        for name, c in zip(PR.S.INSTANCES, np.linspace(*coll, len(PR.S.INSTANCES))):
            rows.append({"planner": label, "instance": name, "n_samples": "5000",
                         "n_state_checks": "123456", "wall_s": "1.0", "profiled_s": "2.0",
                         "share_collision": f"{c:.4f}", "share_neighbours": "0.3000",
                         "share_tree": "0.0500", "share_sampling": "0.0000",
                         "share_other": f"{0.65 - c:.4f}"})
    return rows


def test_profile_ranges_and_macros():
    rows = _profile_rows()
    assert PR.share_range(rows, "RRTstar", "collision") == (0.30, 0.45)
    text = PR.macros(rows)
    assert r"\newcommand{\ProfRRTCollisionMin}{30{,}0\%}" in text
    assert r"\newcommand{\ProfFcitCollisionMax}{87{,}0\%}" in text
    values = [line.split("}{", 1)[1] for line in text.splitlines() if line.startswith(r"\newcommand")]
    assert not any("." in v for v in values)
    assert r"\ProfInf" not in text                                  # planner without rows: no macro


def test_profile_tex_table():
    tex = PR.tex_table(_profile_rows())
    assert r"123\,456" in tex and r"C1, khe 3\%" in tex
    assert r"& 30{,}0\% & 30{,}0\% & 5{,}0\% & 0{,}0\% & 35{,}0\% \\" in tex
    cells = [c for line in tex.splitlines() if "&" in line for c in line.split("&")[2:]]
    assert not any("." in c for c in cells)                         # decimal comma, as the text
    assert tex.count(r"\\") == len(_profile_rows()) + 1
