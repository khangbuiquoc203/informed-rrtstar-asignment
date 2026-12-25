"""From runner rows (JSONL) to the tables of Section 5: per-run metrics, group summaries,
paired comparisons, cost curves, and their CSV / Markdown / LaTeX forms.

Every number of the report comes from a function here applied to the runner's rows, and is
written to ``reports/<part>/tables/*.csv`` before any figure or text uses it.

Conventions
- ``ratio = cost / ref_cost`` where ``ref_cost`` is c* (2-D maps, exact, sbp.analysis.optimal)
  or c_min (C3, a lower bound, so the ratio there over-states the gap). A ratio slightly below
  1 is possible on 2-D maps: the discretised checker lets a path cut a box corner by at most
  delta/2 (reports/core_env/theory.md, Proposition 8), while c* is computed for the exact boxes.
- Failed runs keep ``cost = inf``; they enter medians and rank tests as the worst value.
- ``samples_first`` = n_samples of the first trace row (inf for a failed run, nan when unknown,
  i.e. OMPL's RRT-Connect, whose medians are then reported as unknown).
- Time-to-target: first trace row with best_cost <= target · ref_cost; inf if never reached.
"""

from __future__ import annotations

import csv
import math
import re
from collections import defaultdict
from collections.abc import Iterable, Sequence
from functools import lru_cache
from pathlib import Path

import numpy as np

from sbp.analysis.metrics import clearance, cost_at, smoothness, success_rate
from sbp.analysis.stats import holm, mann_whitney, median_ci, median_iqr
from sbp.env.generators import get_problem


@lru_cache(maxsize=None)
def _problem(name: str):
    return get_problem(name)


def _target_key(target: float) -> str:
    return f"{round((target - 1.0) * 1000):d}"           # 1.02 -> "20" (per mille)


def run_rows(rows: Iterable[dict], targets: Sequence[float] = ()) -> list[dict]:
    """One flat dict per run with the derived metrics (no path, no trace)."""
    out = []
    for r in rows:
        ok = bool(r.get("success")) and not r.get("timeout") and not r.get("error")
        trace = r.get("trace") or []
        ref = float(r["ref_cost"]) if r.get("ref_cost") is not None else math.nan
        cost = float(r["cost"]) if ok else math.inf
        row = {"label": r["label"], "instance": r["instance"], "cls": r["cls"], "run": r["run"],
               "seed": r["seed"], "success": int(ok), "timeout": int(bool(r.get("timeout"))),
               "error": int(bool(r.get("error"))), "violations": len(r.get("violations") or []),
               "path_valid": "" if r.get("path_valid") is None else int(bool(r["path_valid"])),
               "t_first": float(r["t_first"]) if ok else math.inf,
               "checks_first": int(r["checks_first"]) if ok else -1,
               "samples_first": (math.nan if trace[0][1] == -1 else int(trace[0][1]))
                                if ok and trace else math.inf,
               "cost": cost, "ref_cost": ref, "ref_kind": r.get("ref_kind", ""),
               "ratio": cost / ref if ok else math.inf,
               "n_state_checks": r.get("n_state_checks", -1),
               "n_motion_checks": r.get("n_motion_checks", -1),
               "n_nodes": r.get("n_nodes", -1), "n_samples": r.get("n_samples", -1),
               "time_total": float(r.get("time_total", math.nan)),
               "peak_mem_mb": r.get("peak_mem_mb") if r.get("peak_mem_mb") is not None else math.nan}
        if ok:
            p = _problem(r["instance"])
            path = np.asarray(r["path"], dtype=float)
            row["clearance"] = clearance(path, p)
            row["smoothness"] = smoothness(path)
        else:
            row["clearance"] = row["smoothness"] = math.nan
        for tg in targets:
            key = _target_key(tg)
            hit = next((x for x in trace if x[3] <= tg * ref), None) if ok else None
            row[f"t_target_{key}"] = hit[0] if hit else math.inf
            row[f"s_target_{key}"] = hit[1] if hit else math.inf
        out.append(row)
    return sorted(out, key=lambda x: (x["instance"], x["label"], x["run"]))


def group(rows: Iterable[dict], keys: Sequence[str]) -> dict[tuple, list[dict]]:
    g: dict[tuple, list[dict]] = defaultdict(list)
    for r in rows:
        g[tuple(r[k] for k in keys)].append(r)
    return dict(g)


def summary_rows(runs: Sequence[dict], extra: Sequence[str] = ()) -> list[dict]:
    """Per (instance, label): success with Wilson CI, medians [Q1, Q3] of t_first,
    checks_first, ratio (with exact 95 % CI), time_total, checks, nodes, memory, clearance and
    smoothness; ``extra`` names more columns summarised by median, quartiles and CI (e.g.
    ``t_target_20``)."""
    out = []
    for (inst, label), rs in group(runs, ("instance", "label")).items():
        rate, lo, hi = success_rate([r["success"] for r in rs])
        row = {"instance": inst, "label": label, "cls": rs[0]["cls"], "runs": len(rs),
               "success": sum(r["success"] for r in rs), "rate": rate, "rate_lo": lo,
               "rate_hi": hi, "invalid": sum(r["violations"] > 0 or r["path_valid"] == 0
                                             for r in rs),
               "ref_cost": rs[0]["ref_cost"], "ref_kind": rs[0]["ref_kind"]}
        for col in ("t_first", "checks_first", "samples_first", "ratio", "time_total"):
            vals = [math.inf if (r[col] in (-1, math.inf)) else r[col] for r in rs]
            if any(isinstance(v, float) and math.isnan(v) for v in vals):
                row.update({f"{col}_med": math.nan, f"{col}_q1": math.nan, f"{col}_q3": math.nan})
                continue
            m, q1, q3 = median_iqr(vals)
            row.update({f"{col}_med": m, f"{col}_q1": q1, f"{col}_q3": q3})
        c_lo, c_hi = median_ci([r["ratio"] for r in rs])
        row.update(ratio_ci_lo=c_lo, ratio_ci_hi=c_hi)
        for col in ("n_state_checks", "n_nodes", "peak_mem_mb", "clearance", "smoothness"):
            vals = [r[col] for r in rs if not (isinstance(r[col], float) and math.isnan(r[col]))]
            m, q1, q3 = median_iqr(vals) if vals else (math.nan,) * 3
            row.update({f"{col}_med": m, f"{col}_q1": q1, f"{col}_q3": q3})
        for col in extra:
            vals = [r[col] for r in rs]
            m, q1, q3 = median_iqr(vals)
            lo_, hi_ = median_ci(vals)
            row.update({f"{col}_med": m, f"{col}_q1": q1, f"{col}_q3": q3,
                        f"{col}_ci_lo": lo_, f"{col}_ci_hi": hi_,
                        f"{col}_reached": sum(math.isfinite(v) for v in vals)})
        out.append(row)
    return sorted(out, key=lambda x: (x["instance"], x["label"]))


def compare_rows(runs: Sequence[dict], metric: str, reference: str,
                 labels: Sequence[str] | None = None) -> list[dict]:
    """Every label against ``reference`` on ``metric`` within each instance: two-sided
    Mann–Whitney p, Holm-adjusted over the rows returned (one metric and one reference are
    one family), and A = P(label < reference). p values are rounded to 12 significant digits:
    their last bits depend on the platform's math library, and the CSVs are committed."""
    out = []
    for inst, rs in group(runs, ("instance",)).items():
        by = {lab: [r[metric] for r in g] for (lab,), g in group(rs, ("label",)).items()}
        by = {k: [math.inf if v in (-1,) else v for v in vals] for k, vals in by.items()}
        if reference not in by:
            continue
        for lab in labels or sorted(by):
            if lab == reference or lab not in by:
                continue
            p, A = mann_whitney(by[lab], by[reference])
            m_lab, m_ref = median_iqr(by[lab])[0], median_iqr(by[reference])[0]
            out.append({"instance": inst[0], "label": lab, "reference": reference,
                        "metric": metric, "median": m_lab, "median_ref": m_ref, "p": p, "A": A})
    for row, pa in zip(out, holm([r["p"] for r in out])):
        row["p"], row["p_holm"] = float(f"{row['p']:.12g}"), float(f"{pa:.12g}")
    return out


def curve_rows(raw: Sequence[dict], grid: Sequence[float], axis: int) -> list[dict]:
    """Median and IQR of cost / ref at each grid point of time (axis 0) or samples (axis 1),
    with the fraction of runs that have a solution there; per (instance, label)."""
    out = []
    for (inst, label), rs in group(raw, ("instance", "label")).items():
        for x in grid:
            vals = []
            for r in rs:
                ok = r.get("success") and not r.get("error") and not r.get("timeout")
                c = cost_at(r.get("trace") or [], x, axis=axis) if ok else math.inf
                if axis == 1 and ok and r["trace"] and r["trace"][0][1] == -1:
                    c = math.nan                          # samples unknown (RRT-Connect)
                vals.append(c / float(r["ref_cost"]) if math.isfinite(c) else c)
            if any(math.isnan(v) for v in vals):
                continue
            m, q1, q3 = median_iqr(vals)
            out.append({"instance": inst, "label": label, "x": x, "median": m, "q1": q1,
                        "q3": q3, "solved": float(np.mean([math.isfinite(v) for v in vals]))})
    return out


# ---------------------------------------------------------------------------------------------
# files
# ---------------------------------------------------------------------------------------------

def _fmt(v) -> str:
    if isinstance(v, float):
        if math.isinf(v):
            return "inf" if v > 0 else "-inf"
        if math.isnan(v):
            return ""
        return repr(v)
    return str(v)


def write_csv(path: Path, rows: Sequence[dict]) -> None:
    if not rows:
        raise ValueError(f"no rows for {path}")
    path.parent.mkdir(parents=True, exist_ok=True)
    keys = list(rows[0])
    for r in rows[1:]:
        keys += [k for k in r if k not in keys]
    with open(path, "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=keys, lineterminator="\n")
        w.writeheader()
        for r in rows:
            w.writerow({k: _fmt(r.get(k, "")) for k in keys})


def read_csv(path: Path) -> list[dict]:
    """Rows with numbers converted back (int, float, inf); empty cells become nan."""
    def conv(v: str):
        if v == "":
            return math.nan
        for f in (int, float):
            try:
                return f(v)
            except ValueError:
                pass
        return v
    with open(path, encoding="utf-8") as fh:
        return [{k: conv(v) for k, v in r.items()} for r in csv.DictReader(fh)]


def num(v, spec: str = ".3g") -> str:
    """Text of a number for tables: ``format(v, spec)``; inf -> '∞', nan -> '–'."""
    if isinstance(v, (int, np.integer)) and not isinstance(v, bool):
        return str(int(v))
    v = float(v)
    if math.isnan(v):
        return "–"
    if math.isinf(v):
        return "∞" if v > 0 else "−∞"
    return format(v, spec)


def latex_table(path: Path, header: Sequence[str], rows: Sequence[Sequence[str]], *,
                caption: str, label: str, colspec: str | None = None, note: str = "",
                resize: bool = False, size: str = "small", tabcolsep: str | None = None,
                group: str = "",
                source: str = "scripts/build_experiments_summary.py") -> None:
    """Write a self-contained LaTeX table (booktabs-free, works with plain \\hline);
    ``resize`` scales it to the text width (only for tables that would not fit), ``tabcolsep``
    narrows the space between columns. Rows with the same first cell form a group: ``group``
    "blank" prints that cell once per group, "rule" also draws a line between groups.
    ``source`` names the generating script."""
    colspec = colspec or "l" * len(header)
    esc = lambda s: re.sub(r"(?<!\\)([%_])", r"\\\1", str(s).replace("−", "-")) \
        .replace("∞", r"$\infty$").replace("±", r"$\pm$")                 # noqa: E731
    lines = [r"\begin{table}[tbp]", r"  \centering", f"  \\{size}",
             *([f"  \\setlength{{\\tabcolsep}}{{{tabcolsep}}}"] if tabcolsep else []),
             f"  \\caption{{{caption}}}", f"  \\label{{{label}}}",
             r"  \resizebox{\linewidth}{!}{%" if resize else "  {%",
             f"  \\begin{{tabular}}{{{colspec}}}", r"    \hline",
             "    " + " & ".join(esc(h) for h in header) + r" \\", r"    \hline"]
    for i, row in enumerate(rows):
        same = bool(group) and i > 0 and row[0] == rows[i - 1][0]
        if group == "rule" and i > 0 and not same:
            lines.append(r"    \hline")
        cells = ["", *row[1:]] if same else row
        lines.append("    " + " & ".join(esc(c) for c in cells) + r" \\")
    lines += [r"    \hline", r"  \end{tabular}}"]
    if note:
        lines.append(f"  \\par\\smallskip\\footnotesize {note}")
    lines.append(r"\end{table}")
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(f"% Generated by {source}; do not edit.\n"
                    + "\n".join(lines) + "\n", encoding="utf-8", newline="\n")


def write_macros(path: Path, values: dict[str, str], source: str) -> None:
    """Write LaTeX macros ``\\newcommand{\\Name}{value}`` so that numbers quoted in the report
    text come from the same CSVs as the tables (``source`` names the script and CSVs)."""
    lines = [f"% Generated by {source}; do not edit."]
    for k, v in values.items():
        if not k.isalpha():
            raise ValueError(f"macro name {k!r} must be letters only")
        lines.append(f"\\newcommand{{\\{k}}}{{{v}}}")
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")


def tex_instance(name: str) -> str:
    """Label of an instance in the report: C1_gap0.03_s100 -> ``C1, khe 3\\%``, C2_w4_s100 ->
    ``C2, $\\rho = 4$``, C3_d3_s100 -> ``C3, $d = 3$``. The seed is left out: every reported
    instance uses seed 100."""
    cls, par, _seed = name.split("_")
    if cls == "C1":
        return f"C1, khe {vn(100 * float(par.removeprefix('gap')), 'g')}\\%"
    if cls == "C2":
        return f"C2, $\\rho = {vn(float(par.removeprefix('w')), 'g')}$"
    if cls == "C3":
        return f"C3, $d = {int(par.removeprefix('d'))}$"
    raise ValueError(f"no label for instance {name!r}")


def pval(p) -> str:
    """A p-value for the LaTeX text: two significant digits (0{,}30, not 0{,}3), and 1 for 1."""
    text = vn(p, "#.2g")
    return "1" if text == "1{,}0" else text


def vn(v, spec: str = ".3g") -> str:
    """Number for Vietnamese LaTeX text: decimal comma ``{,}``, ``a·10^{b}`` instead of
    ``aeb``, ``$\\infty$`` for inf (``num`` otherwise). Integer parts of five digits or more
    are split into thousands with thin spaces (16\\,384); four digits stay together (5000)."""
    t = num(v, spec)
    if "e" in t and t not in ("∞", "−∞"):
        mant, exp = t.split("e")
        mant = mant.replace(".", "{,}")
        return f"${mant} \\cdot 10^{{{int(exp)}}}$" if mant != "1" else f"$10^{{{int(exp)}}}$"
    whole, dot, frac = t.partition(".")
    if len(whole.lstrip("-")) >= 5 and whole.lstrip("-").isdigit():
        whole = f"{int(whole):,}".replace(",", r"\,")
    return (whole + dot.replace(".", "{,}") + frac).replace("∞", r"$\infty$")
