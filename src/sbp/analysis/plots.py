"""Figures of Section 5, drawn only from the aggregated CSVs of sbp.analysis.tables.

- ``cost_curves``: median cost / reference against time or samples, IQR as a band, one panel
  per instance (Figure 2). A run without a solution counts as inf, so the median appears only
  once more than half of the runs have one; the band's upper edge stays open while more than a
  quarter have none.
- ``success_curves``: fraction of runs with a solution against time (Figure 3).
- ``boxplots``: final cost / reference per planner, one panel per instance (failures left out
  and counted in the title).
- ``target_curves``: median time (or samples) to reach the target cost against a map
  parameter, with the exact 95 % CI of the median as error bars (Figures 6 and 7).

Planner colours and line styles are fixed in ``STYLE`` so every figure uses the same ones.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

STYLE = {
    "RRTstar": ("tab:blue", "-"), "InformedRRTstar": ("tab:red", "-"),
    "OMPL-RRTConnect": ("tab:gray", ":"), "OMPL-RRTstar": ("tab:cyan", "--"),
    "OMPL-InformedRRTstar": ("tab:orange", "--"), "RRT": ("tab:green", "-."),
    "FCITLite": ("tab:purple", "-"),
}


def style(label: str) -> tuple[str, str]:
    base = label.removesuffix("-tol")
    return STYLE.get(base, ("black", "-"))


def _finite(a: Sequence[float]) -> np.ndarray:
    return np.array([np.nan if (isinstance(v, float) and math.isinf(v)) else v for v in a],
                    dtype=float)


def _save(fig, path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, metadata={"CreationDate": None} if path.suffix == ".pdf" else None,
                bbox_inches="tight")
    plt.close(fig)


def _panels(n: int, width: float = 3.3, height: float = 2.8):
    cols = min(n, 4)
    rows = math.ceil(n / cols)
    fig, axes = plt.subplots(rows, cols, figsize=(width * cols, height * rows), squeeze=False)
    for ax in axes.flat[n:]:
        ax.axis("off")
    return fig, list(axes.flat[:n])


def cost_curves(curves: Sequence[dict], instances: Sequence[str], labels: Sequence[str],
                path: Path, *, xlabel: str, ylabel: dict[str, str], logx: bool = True,
                note: str = "") -> None:
    fig, axes = _panels(len(instances))
    for ax, inst in zip(axes, instances):
        for lab in labels:
            rs = sorted((r for r in curves if r["instance"] == inst and r["label"] == lab),
                        key=lambda r: r["x"])
            if not rs:
                continue
            x = np.array([r["x"] for r in rs], dtype=float)
            col, ls = style(lab)
            ax.plot(x, _finite([r["median"] for r in rs]), ls, color=col, label=lab, lw=1.4)
            ax.fill_between(x, _finite([r["q1"] for r in rs]), _finite([r["q3"] for r in rs]),
                            color=col, alpha=0.15, lw=0)
        ax.set_title(inst, fontsize=9)
        ax.set_xlabel(xlabel)
        ax.set_ylabel(ylabel.get(inst, "cost / ref"))
        if logx:
            ax.set_xscale("log")
        ax.grid(True, alpha=0.3)
    axes[0].legend(fontsize=7)
    if note:
        fig.text(0.5, -0.01, note, ha="center", fontsize=7)
    fig.tight_layout()
    _save(fig, path)


def success_curves(curves: Sequence[dict], instances: Sequence[str], labels: Sequence[str],
                   path: Path, *, xlabel: str, note: str = "") -> None:
    fig, axes = _panels(len(instances), height=2.5)
    for ax, inst in zip(axes, instances):
        for lab in labels:
            rs = sorted((r for r in curves if r["instance"] == inst and r["label"] == lab),
                        key=lambda r: r["x"])
            if rs:
                col, ls = style(lab)
                ax.plot([r["x"] for r in rs], [r["solved"] for r in rs], ls, color=col,
                        label=lab, lw=1.4)
        ax.set_title(inst, fontsize=9)
        ax.set_xscale("log")
        ax.set_ylim(-0.03, 1.03)
        ax.set_xlabel(xlabel)
        ax.set_ylabel("fraction solved")
        ax.grid(True, alpha=0.3)
    axes[0].legend(fontsize=7)
    if note:
        fig.text(0.5, -0.01, note, ha="center", fontsize=7)
    fig.tight_layout()
    _save(fig, path)


def boxplots(runs: Sequence[dict], instances: Sequence[str], labels: Sequence[str], path: Path,
             *, ylabel: dict[str, str], note: str = "") -> None:
    fig, axes = _panels(len(instances), height=3.0)
    for ax, inst in zip(axes, instances):
        data, names, failed = [], [], 0
        for lab in labels:
            vals = [r["ratio"] for r in runs if r["instance"] == inst and r["label"] == lab]
            if not vals:
                continue
            ok = [v for v in vals if math.isfinite(v)]
            failed += len(vals) - len(ok)
            data.append(ok if ok else [np.nan])
            names.append(lab.replace("OMPL-", "O-").replace("InformedRRTstar", "Inf-RRT*")
                         .replace("RRTstar", "RRT*").replace("RRTConnect", "RRT-C"))
        bp = ax.boxplot(data, showfliers=True, widths=0.6, flierprops={"markersize": 2})
        for patch, lab in zip(bp["boxes"], [lab for lab in labels if any(
                r["instance"] == inst and r["label"] == lab for r in runs)]):
            patch.set_color(style(lab)[0])
        ax.set_xticks(range(1, len(names) + 1), names, rotation=35, fontsize=7)
        ax.set_title(inst + (f" ({failed} failed runs not shown)" if failed else ""), fontsize=8)
        ax.set_ylabel(ylabel.get(inst, "cost / ref"))
        ax.grid(True, axis="y", alpha=0.3)
    if note:
        fig.text(0.5, -0.01, note, ha="center", fontsize=7)
    fig.tight_layout()
    _save(fig, path)


def target_curves(summary: Sequence[dict], x_of: dict[str, float], labels: Sequence[str],
                  column: str, path: Path, *, xlabel: str, ylabel: str, cap: float | None = None,
                  note: str = "") -> None:
    fig, ax = plt.subplots(figsize=(4.6, 3.3))
    for k, lab in enumerate(labels):
        rs = sorted((r for r in summary if r["label"] == lab and r["instance"] in x_of),
                    key=lambda r: x_of[r["instance"]])
        if not rs:
            continue
        x = np.array([x_of[r["instance"]] for r in rs]) * (1 + 0.012 * (k - 0.5))
        med = _finite([r[f"{column}_med"] for r in rs])
        lo = _finite([r[f"{column}_ci_lo"] for r in rs])
        hi = np.array([r[f"{column}_ci_hi"] for r in rs], dtype=float)
        vals = np.concatenate([med, lo, hi[np.isfinite(hi)]])
        vals = vals[np.isfinite(vals)]
        top = (float(vals.max()) * 1.5 if len(vals) else 1.0) if cap is None else cap
        hi_plot = np.where(np.isfinite(hi), hi, top)
        col, ls = style(lab)
        ax.errorbar(x, med, yerr=[med - lo, hi_plot - med], fmt="o" + ls, color=col, capsize=3,
                    ms=4, lw=1.3, label=lab)
        for xi, m, h in zip(x, med, hi):
            if not math.isfinite(h):
                ax.annotate("↑", (xi, top), ha="center", va="bottom", color=col, fontsize=9)
            if np.isnan(m):
                ax.plot([xi], [top], "x", color=col, ms=6)
    if cap is not None:
        ax.axhline(cap, color="black", lw=0.6, ls=":")
    ax.set_yscale("log")
    ax.set_xlabel(xlabel)
    ax.set_ylabel(ylabel)
    ax.grid(True, alpha=0.3, which="both")
    ax.legend(fontsize=7)
    if note:
        fig.text(0.5, -0.02, note, ha="center", fontsize=7)
    fig.tight_layout()
    _save(fig, path)
