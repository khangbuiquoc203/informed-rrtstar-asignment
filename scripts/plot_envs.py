"""Figure 1: the three environment classes.

Panels: C1 (gap 3 %), C2 (map ratio 3) and C3 in d = 3 (projection on (x1, x2), boxes shaded
by their x3 extent). Start = black dot, goal = red circle of radius goal_radius. Dashed: the
optimal path of C1 and C2 (closed form, sbp.env.cstar); for C3 the feasibility certificate's
path, whose length is an upper bound on c*.

Writes reports/envs/figures/envs.pdf (deterministic: no creation date in the file).

    python scripts/plot_envs.py
"""

from __future__ import annotations

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Circle, Rectangle  # noqa: E402

from sbp.config import part_dirs  # noqa: E402
from sbp.env.certificate import certify  # noqa: E402
from sbp.env.cstar import closed_form_cstar, witness_path  # noqa: E402
from sbp.env.generators import get_problem  # noqa: E402

PANELS = ("C1_gap0.03_s100", "C2_w3_s100", "C3_d3_s100")


def _draw_common(ax, p):
    ax.add_patch(Rectangle(p.lo[:2], *(p.hi[:2] - p.lo[:2]), fill=False, lw=1.0, color="black"))
    ax.plot(*p.start[:2], "ko", ms=5, zorder=5)
    ax.add_patch(Circle(p.goal[:2], p.goal_radius, fill=False, color="red", lw=1.2, zorder=5))
    ax.plot(*p.goal[:2], "r.", ms=4, zorder=5)
    ax.set_xlim(p.lo[0], p.hi[0])
    ax.set_ylim(p.lo[1], p.hi[1])
    ax.set_aspect("equal")
    ax.set_xlabel("$x_1$")
    ax.set_ylabel("$x_2$")


def main() -> None:
    fig, axes = plt.subplots(1, 3, figsize=(13, 4.4))
    for ax, name in zip(axes, PANELS[:2]):
        p = get_problem(name)
        for b in p.obstacles:
            ax.add_patch(Rectangle(b.lo, *(b.hi - b.lo), color="0.35"))
        path = witness_path(p)
        ax.plot(path[:, 0], path[:, 1], "--", color="tab:blue", lw=1.3,
                label=f"optimal path, $c^*$ = {closed_form_cstar(p):.2f}")
        _draw_common(ax, p)
        ax.legend(loc="lower left", fontsize=8)
    axes[0].set_title("C1: wall with a gap (gap 3 %)")
    axes[1].set_title("C2: central block (map ratio 3)")

    ax = axes[2]
    p = get_problem(PANELS[2])
    for b in sorted(p.obstacles, key=lambda b: float(b.hi[2] - b.lo[2])):
        depth = float(b.hi[2] - b.lo[2]) / 100.0
        ax.add_patch(Rectangle(b.lo[:2], *(b.hi[:2] - b.lo[:2]), color="0.3",
                               alpha=0.15 + 0.35 * depth, lw=0))
    cert = certify(p)
    ax.plot(cert.path[:, 0], cert.path[:, 1], "--", color="tab:blue", lw=1.3,
            label=f"certificate path, $c^* \\leq$ {cert.length:.2f}")
    _draw_common(ax, p)
    ax.legend(loc="lower right", fontsize=8)
    ax.set_title("C3, d = 3: random boxes, projection on $(x_1, x_2)$\n"
                 "(darker = box thicker along $x_3$)", fontsize=10)
    fig.tight_layout()
    _, figures = part_dirs("envs")
    fig.savefig(figures / "envs.pdf", metadata={"CreationDate": None})
    fig.savefig(figures / "envs.png", dpi=110, metadata={"Software": None})
    plt.close(fig)
    print(f"wrote {figures / 'envs.pdf'}")


if __name__ == "__main__":
    main()
