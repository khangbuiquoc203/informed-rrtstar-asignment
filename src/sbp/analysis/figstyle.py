"""One print style for every figure of the report.

- **Drawn at printed size.** The text block of the report is 160 mm = 6.3 in wide. A figure is
  created with the width it has on the page (``figure(width=...)`` in units of the text width),
  so LaTeX includes it at scale 1 and an 8 pt label is 8 pt on paper.
- **Same defaults on every machine.** ``matplotlib.rcdefaults()`` first, then ``RC``: a local
  matplotlibrc (font, colours) cannot change a figure.
- **Colour follows the entity.** Where the series are planners, the hue names the algorithm and
  the line style the implementation (solid: this project, dashed: OMPL). Where the series are
  instances, ``INSTANCE`` gives other hues and one marker each. Both sets were checked for
  colour-blind readers (all pairs); line styles and markers keep the series apart in greyscale.
- **Vietnamese numbers.** Tick labels use the decimal comma, like the text.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.ticker import FuncFormatter, LogLocator, NullFormatter, ScalarFormatter  # noqa: E402

from sbp.analysis.tables import tex_instance  # noqa: E402

TEXT_WIDTH = 6.3                                   # inches: a4paper, left 30 mm, right 20 mm
INK, MUTED, GRID = "#191919", "#666666", "#e2e2e2"
BLUE, ORANGE, AQUA = "#257de0", "#f47230", "#00b894"
VIOLET, GREEN, GOLD, PINK = "#6a4ce2", "#008a17", "#f2a600", "#ee7fac"
#: light -> dark steps of the blue hue, for ordered settings of one parameter
BLUES = ("#84b9f3", "#519ced", "#257de0", "#1b64be", "#154d94", "#0b2c5a")

RC = {
    "font.family": "DejaVu Sans", "mathtext.fontset": "dejavusans", "font.size": 8,
    "axes.titlesize": 8, "axes.labelsize": 8, "xtick.labelsize": 7, "ytick.labelsize": 7,
    "legend.fontsize": 7, "legend.frameon": False, "legend.handlelength": 2.2,
    "text.color": INK, "axes.labelcolor": INK, "axes.titlecolor": INK,
    "axes.edgecolor": MUTED, "xtick.color": MUTED, "ytick.color": MUTED,
    "xtick.labelcolor": INK, "ytick.labelcolor": INK, "axes.linewidth": 0.6,
    "axes.spines.top": False, "axes.spines.right": False,
    "axes.grid": True, "axes.axisbelow": True, "grid.color": GRID, "grid.linewidth": 0.5,
    "lines.linewidth": 1.3, "lines.markersize": 4, "lines.solid_capstyle": "round",
    "figure.constrained_layout.use": True, "pdf.fonttype": 42,
}
matplotlib.rcdefaults()
plt.rcParams.update(RC)

#: planner label of the runner -> (name in the report, colour, line style), in legend order
PLANNERS = {
    "RRTstar": ("RRT*", BLUE, "-"),
    "InformedRRTstar": ("Informed RRT*", ORANGE, "-"),
    "OMPL-RRTstar": ("OMPL RRT*", BLUE, "--"),
    "OMPL-InformedRRTstar": ("OMPL Informed RRT*", ORANGE, "--"),
    "OMPL-RRTConnect": ("OMPL RRT-Connect", AQUA, "--"),
}

#: instance prefix -> (colour, marker) for figures whose series are instances
INSTANCE = {"C1": (VIOLET, "o"), "C2": (GREEN, "s"), "C3_d3": (GOLD, "^"), "C3_d4": (PINK, "D")}


def planner(label: str) -> tuple[str, str, str]:
    """(name, colour, line style); a label that is not a planner is shown as it is."""
    return PLANNERS.get(label.removesuffix("-tol"), (label, INK, "-"))


def instance(name: str) -> tuple[str, str]:
    """(colour, marker) of an instance drawn as a series."""
    return next(v for k, v in INSTANCE.items() if name.startswith(k))


def title(instance: str) -> str:
    """Panel title: the label of the instance in the tables (``tables.tex_instance``)."""
    return tex_instance(instance).replace(r"\%", "%")


def cost_label(ref_kind: str) -> str:
    """Axis label of cost / reference: ``"cstar"`` or ``"c_min"``."""
    return r"$c \,/\, c^*$" if ref_kind == "cstar" else r"$c \,/\, c_{\min}$"


def figure(rows: int = 1, cols: int = 1, *, height: float, width: float = 1.0, **kw):
    """(fig, 2-D array of axes) with ``width`` in units of the text width, ``height`` in inches."""
    fig, axes = plt.subplots(rows, cols, figsize=(TEXT_WIDTH * width, height), squeeze=False, **kw)
    return fig, axes


def vn(v: float, spec: str = "g") -> str:
    """Number as in the text: decimal comma, thin space between thousands from 10 000 on."""
    if v >= 10_000 and float(v).is_integer():
        return f"{int(v):,}".replace(",", "\u2009")
    return format(v, spec).replace(".", ",")


class CommaFormatter(ScalarFormatter):
    """Default tick labels with a decimal comma."""

    def __call__(self, x, pos=None):
        return super().__call__(x, pos).replace(".", ",")


def comma(ax, axis: str = "both") -> None:
    """Decimal comma on the linear axes named by ``axis`` ("x", "y" or "both")."""
    for name in ("x", "y") if axis == "both" else (axis,):
        ax_ = getattr(ax, f"{name}axis")
        if ax_.get_scale() == "linear":
            ax_.set_major_formatter(CommaFormatter(useOffset=False))


def log_ticks(axis) -> None:
    """Plain numbers on a log axis that spans about two decades or less (set its limits first).

    Matplotlib labels the minor ticks of such an axis and the labels overlap. Labelled here:
    1, 2, 5 x 10^k, and also 1.5, 3, 7 x 10^k when the axis spans less than 1.4 decades.
    """
    lo, hi = axis.get_view_interval()
    short = math.log10(hi / lo) < 1.4
    axis.set_major_locator(LogLocator(subs=(1, 1.5, 2, 3, 5, 7) if short else (1, 2, 5)))
    axis.set_major_formatter(FuncFormatter(lambda v, _: vn(v)))
    axis.set_minor_formatter(NullFormatter())


def fixed_ticks(axis, values: Sequence[float]) -> None:
    """Ticks only at the measured settings ``values``."""
    axis.set_ticks(list(values), [vn(v) for v in values])
    axis.set_minor_formatter(NullFormatter())


def legend_above(fig, ax, ncol: int) -> None:
    """One legend for all panels, above them; entries are read from ``ax``. Planners come in the
    order of ``PLANNERS`` (columns are filled first), other series in drawing order."""
    order = [name for name, _, _ in PLANNERS.values()]
    pairs = sorted(zip(*ax.get_legend_handles_labels()),
                   key=lambda e: order.index(e[1]) if e[1] in order else len(order))
    fig.legend([h for h, _ in pairs], [t for _, t in pairs], ncol=ncol, loc="outside upper center")


def save(fig, path: Path) -> None:
    """Write without a creation date, so the same data give the same bytes."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    meta = {"CreationDate": None} if path.suffix == ".pdf" else {"Software": None}
    fig.savefig(path, metadata=meta, **({} if path.suffix == ".pdf" else {"dpi": 150}))


def close(fig) -> None:
    plt.close(fig)
