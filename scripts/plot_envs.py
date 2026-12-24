"""Figure 1: the three environment classes.

Panels: C1 (gap 3 %), C2 (map ratio 3) and C3 in d = 3 (projection on (x1, x2), boxes shaded
by their x3 extent). Black dot: start; green circle: goal region of radius goal_radius. Dashed:
the optimal path of C1 and C2 (closed form, sbp.env.cstar); for C3 the path of the feasibility
certificate, whose length is an upper bound on c*.

Writes reports/envs/figures/envs.{pdf,png} (deterministic: no creation date in the files).

    python scripts/plot_envs.py
"""

from __future__ import annotations

from matplotlib.patches import Circle, Rectangle

from sbp.analysis import figstyle as F
from sbp.config import part_dirs
from sbp.env.certificate import certify
from sbp.env.cstar import closed_form_cstar, witness_path
from sbp.env.generators import get_problem

PANELS = ("C1_gap0.03_s100", "C2_w3_s100", "C3_d3_s100")


def _panel(ax, p, path) -> None:
    ax.plot(path[:, 0], path[:, 1], "--", color=F.BLUE, zorder=4, label="đường tham chiếu")
    ax.plot(*p.start[:2], "o", color=F.INK, ms=4, zorder=5, ls="none",
            label=r"điểm đầu $x_{\mathrm{start}}$")
    ax.add_patch(Circle(p.goal[:2], p.goal_radius, facecolor=F.GREEN, alpha=0.25, lw=0, zorder=3))
    ax.add_patch(Circle(p.goal[:2], p.goal_radius, fill=False, color=F.GREEN, lw=1, zorder=5))
    ax.plot(*p.goal[:2], "o", color=F.GREEN, ms=2.5, zorder=5, ls="none",
            label=r"đích $x_{\mathrm{goal}}$ và vùng đích")
    ax.set(xlim=(p.lo[0], p.hi[0]), ylim=(p.lo[1], p.hi[1]), xlabel="$x_1$", aspect="equal")
    ax.set_xticks([p.lo[0], (p.lo[0] + p.hi[0]) / 2, p.hi[0]])
    ax.set_yticks([p.lo[1], (p.lo[1] + p.hi[1]) / 2, p.hi[1]])
    for side in ("top", "right"):
        ax.spines[side].set_visible(True)
    ax.grid(False)


def main() -> None:
    fig, axes = F.figure(1, 3, height=2.65)
    axes = axes[0]
    for ax, name in zip(axes, PANELS[:2]):
        p = get_problem(name)
        for b in p.obstacles:
            ax.add_patch(Rectangle(b.lo, *(b.hi - b.lo), color="#777777", lw=0))
        _panel(ax, p, witness_path(p))
        ax.set_title(F.title(name) + f"\n$c^* = " + F.vn(closed_form_cstar(p), ".2f").replace(",", "{,}") + "$")
    ax, p = axes[2], get_problem(PANELS[2])
    for b in sorted(p.obstacles, key=lambda b: float(b.hi[2] - b.lo[2])):
        depth = float(b.hi[2] - b.lo[2]) / 100.0
        ax.add_patch(Rectangle(b.lo[:2], *(b.hi[:2] - b.lo[:2]), color="#444444",
                               alpha=0.15 + 0.35 * depth, lw=0))
    cert = certify(p)
    _panel(ax, p, cert.path)
    ax.set_title(F.title(PANELS[2]) + r" (chiếu lên $x_1, x_2$)" + "\n$c^* \\leq "
                 + F.vn(cert.length, ".2f").replace(",", "{,}") + "$")
    axes[0].set_ylabel("$x_2$")
    F.legend_above(fig, axes[0], ncol=3)
    _, figures = part_dirs("envs")
    F.save(fig, figures / "envs.pdf")
    F.save(fig, figures / "envs.png")
    F.close(fig)
    print(f"wrote {figures / 'envs.pdf'}")


if __name__ == "__main__":
    main()
