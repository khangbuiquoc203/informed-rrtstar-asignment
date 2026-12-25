"""Figures of Section 5, drawn only from the aggregated CSVs of sbp.analysis.tables.

- ``cost_curves``: median cost / reference against time or samples, IQR as a band, one panel
  per instance (Figures 7 and 12). A run without a solution counts as inf, so the median appears
  only once more than half of the runs have one; the band's upper edge stays open while more than
  a quarter have none.
- ``success_curves``: fraction of runs with a solution against time (Figure 8).
- ``boxplots``: final cost / reference per planner, one panel per instance (Figure 13; failures
  left out and counted in the title).
- ``target_curves``: median time (or samples) to reach the target cost against a map
  parameter, with the exact 95 % CI of the median as error bars (Figures 9 and 10).

Size, fonts, colours and line styles come from ``figstyle``. What a caption must say (number of
runs, meaning of the band and of the arrows) is in the caption, not in the figure.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from pathlib import Path

import numpy as np

from sbp.analysis import figstyle as F


def _finite(a: Sequence[float]) -> np.ndarray:
    return np.array([np.nan if (isinstance(v, float) and math.isinf(v)) else v for v in a],
                    dtype=float)


def _panels(n: int, height: float, **kw):
    """n panels in rows of two (one row for a single panel); ``height`` is per row."""
    cols = min(n, 2)
    rows = math.ceil(n / cols)
    fig, axes = F.figure(rows, cols, height=0.35 + height * rows, **kw)
    for ax in axes.flat[n:]:
        ax.axis("off")
    return fig, axes, list(axes.flat[:n])


def cost_curves(curves: Sequence[dict], instances: Sequence[str], labels: Sequence[str],
                path: Path, *, xlabel: str, ref_kind: dict[str, str], logx: bool = True) -> None:
    fig, grid, axes = _panels(len(instances), 2.0, sharex=True)
    for ax, inst in zip(axes, instances):
        for lab in labels:
            rs = sorted((r for r in curves if r["instance"] == inst and r["label"] == lab),
                        key=lambda r: r["x"])
            if not rs:
                continue
            x = np.array([r["x"] for r in rs], dtype=float)
            name, col, ls = F.planner(lab)
            ax.plot(x, _finite([r["median"] for r in rs]), ls, color=col, label=name)
            ax.fill_between(x, _finite([r["q1"] for r in rs]), _finite([r["q3"] for r in rs]),
                            color=col, alpha=0.18 if ls == "-" else 0.09, lw=0)
        ax.set_title(F.title(inst))
        ax.set_ylabel(F.cost_label(ref_kind.get(inst, "cstar")))
        if logx:
            ax.set_xscale("log")
        F.comma(ax)
    for ax in grid[-1]:
        ax.set_xlabel(xlabel)
    F.legend_above(fig, axes[0], ncol=3 if len(labels) > 4 else len(labels))
    F.save(fig, path)
    F.close(fig)


def success_curves(curves: Sequence[dict], instances: Sequence[str], labels: Sequence[str],
                   path: Path, *, xlabel: str) -> None:
    fig, grid, axes = _panels(len(instances), 1.55, sharex=True, sharey=True)
    for ax, inst in zip(axes, instances):
        for lab in labels:
            rs = sorted((r for r in curves if r["instance"] == inst and r["label"] == lab),
                        key=lambda r: r["x"])
            if rs:
                name, col, ls = F.planner(lab)
                ax.plot([r["x"] for r in rs], [r["solved"] for r in rs], ls, color=col, label=name)
        ax.set_title(F.title(inst))
        ax.set_xscale("log")
        ax.set_ylim(-0.03, 1.03)
        F.comma(ax)
    for ax in grid[-1]:
        ax.set_xlabel(xlabel)
    for ax in grid[:, 0]:
        ax.set_ylabel("tỷ lệ đã có lời giải")
    F.legend_above(fig, axes[0], ncol=3 if len(labels) > 4 else len(labels))
    F.save(fig, path)
    F.close(fig)


def boxplots(runs: Sequence[dict], instances: Sequence[str], labels: Sequence[str], path: Path,
             *, ref_kind: dict[str, str]) -> None:
    fig, _, axes = _panels(len(instances), 1.75, sharey=True)
    names = [F.planner(lab)[0] for lab in labels]
    for ax, inst in zip(axes, instances):
        failed = 0
        for y, lab in enumerate(labels):
            vals = [r["ratio"] for r in runs if r["instance"] == inst and r["label"] == lab]
            ok = [v for v in vals if math.isfinite(v)]
            failed += len(vals) - len(ok)
            if not ok:
                continue
            _, col, _ = F.planner(lab)
            ax.boxplot([ok], positions=[y], orientation="horizontal", widths=0.55,
                       patch_artist=True, manage_ticks=False,
                       boxprops={"facecolor": col, "alpha": 0.35, "edgecolor": col, "lw": 0.8},
                       medianprops={"color": F.INK, "lw": 1.1},
                       whiskerprops={"color": F.MUTED, "lw": 0.7}, capprops={"color": F.MUTED, "lw": 0.7},
                       flierprops={"marker": "o", "markersize": 2, "markerfacecolor": "none",
                                   "markeredgecolor": F.MUTED, "markeredgewidth": 0.6})
        ax.set_yticks(range(len(labels)), names)
        ax.set_ylim(len(labels) - 0.5, -0.5)
        ax.grid(False, axis="y")
        ax.set_title(F.title(inst) + (f" ({failed} lần chạy thất bại)" if failed else ""))
        ax.set_xlabel(F.cost_label(ref_kind.get(inst, "cstar")))
        F.comma(ax, "x")
    F.save(fig, path)
    F.close(fig)


def target_curves(summary: Sequence[dict], x_of: dict[str, float], labels: Sequence[str],
                  column: str, path: Path, *, xlabel: str, ylabel: str,
                  width: float = 0.49) -> None:
    fig, axes = F.figure(height=2.55, width=width)
    ax = axes[0, 0]
    markers = ("o", "s", "^", "D")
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
        top = float(vals.max()) * 1.5 if len(vals) else 1.0
        hi_plot = np.where(np.isfinite(hi), hi, top)
        name, col, ls = F.planner(lab)
        ax.errorbar(x, med, yerr=[med - lo, hi_plot - med], fmt=markers[k % 4] + ls, color=col,
                    capsize=2.5, elinewidth=0.9, label=name)
        for xi, m, h in zip(x, med, hi):
            if not math.isfinite(h):
                ax.annotate("", xy=(xi, top * 1.35), xytext=(xi, top),
                            arrowprops={"arrowstyle": "->", "color": col, "lw": 0.9})
            if np.isnan(m):
                ax.plot([xi], [top], "x", color=col, ms=5, mew=1.2)
    ax.set_yscale("log")
    F.log_ticks(ax.yaxis)
    F.fixed_ticks(ax.xaxis, sorted(set(x_of.values())))
    ax.set_xlabel(xlabel)
    ax.set_ylabel(ylabel)
    F.legend_above(fig, ax, ncol=2)
    F.save(fig, path)
    F.close(fig)
