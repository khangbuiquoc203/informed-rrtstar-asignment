"""Animation of RRT* and Informed RRT* growing on C1, side by side, for the video.

Both planners run with the same seed, so their trees are identical until the first solution;
afterwards Informed RRT* samples only inside the ellipse E(c_best) (drawn in red) and its tree
concentrates around the optimal path, while RRT* keeps sampling the whole map. A frame is
recorded every ``--every`` samples through the planners' ``on_iteration`` hook (a copy of the
vertices, the parent array and the best path).

    python scripts/animate_tree.py [--instance C1_gap0.03_s100] [--samples 3000] [--every 30]
    python scripts/animate_tree.py --still      # only the picture of the last frame

Outputs reports/animation/figures/tree_<instance>.mp4 (if ffmpeg is installed), .gif and, for
the report, the last frame in the print style of the other figures (.png, .pdf).
"""

from __future__ import annotations

import argparse
import math
import shutil

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.animation import FFMpegWriter, FuncAnimation, PillowWriter  # noqa: E402
from matplotlib.collections import LineCollection  # noqa: E402
from matplotlib.patches import Ellipse, Rectangle  # noqa: E402

from sbp.bench.runner import run_seed  # noqa: E402
from sbp.config import part_dirs  # noqa: E402
from sbp.env.collision import CollisionChecker  # noqa: E402
from sbp.env.generators import get_problem  # noqa: E402
from sbp.planners.informed_rrt_star import InformedRRTStar  # noqa: E402
from sbp.planners.rrt_star import RRTStar  # noqa: E402


def record(cls, problem, seed: int, samples: int, every: int, **kw) -> list[dict]:
    frames: list[dict] = []

    def hook(pl) -> None:
        if pl.n_samples % every == 0 or pl.n_samples == samples:
            t = pl.tree
            frames.append({"n": pl.n_samples, "points": t.points.copy(), "parent": t.parent.copy(),
                           "cost": pl.best_cost,
                           "path": pl._path() if math.isfinite(pl.best_cost) else None})

    cls(problem, CollisionChecker(problem, 0.5), np.random.default_rng(seed), on_iteration=hook,
        **kw).solve(max_samples=samples)
    return frames


def draw_static(ax, p) -> None:
    for o in p.obstacles:
        ax.add_patch(Rectangle(o.lo, *(o.hi - o.lo), color="0.25"))
    ax.plot(*p.start, "o", color="tab:green", ms=7, zorder=5)
    ax.plot(*p.goal, "*", color="tab:orange", ms=11, zorder=5)
    ax.add_patch(plt.Circle(p.goal, p.goal_radius, fill=False, ls=":", color="tab:orange"))
    ax.set_xlim(p.lo[0], p.hi[0])
    ax.set_ylim(p.lo[1], p.hi[1])
    ax.set_aspect("equal")
    ax.set_xticks([])
    ax.set_yticks([])


def ellipse(p, c: float) -> Ellipse | None:
    if not math.isfinite(c) or c <= p.c_min:
        return None
    a, b = c / 2, math.sqrt(c * c - p.c_min ** 2) / 2
    centre = (p.start + p.goal) / 2
    ang = math.degrees(math.atan2(*(p.goal - p.start)[::-1]))
    return Ellipse(centre, 2 * a, 2 * b, angle=ang, fill=False, color="tab:red", lw=1.2)


def still(p, runs: dict[str, list[dict]], stem: str) -> None:
    """The last frame of both planners at printed size."""
    from sbp.analysis import figstyle as F  # here: the print style must not reach the animation

    fig, axes = F.figure(1, 2, height=3.47, layout="none")
    fig.subplots_adjust(left=0.005, right=0.995, bottom=0.005, top=0.89, wspace=0.03)
    for ax, (label, frames) in zip(axes[0], runs.items()):
        f = frames[-1]
        P, par, col = f["points"], f["parent"], F.ORANGE if label.startswith("Informed") else F.BLUE
        for o in p.obstacles:
            ax.add_patch(Rectangle(o.lo, *(o.hi - o.lo), color="#777777", lw=0))
        ax.add_collection(LineCollection(np.stack([P[par[1:]], P[1:]], axis=1), colors=col,
                                         linewidths=0.35, alpha=0.8))
        ax.plot(f["path"][:, 0], f["path"][:, 1], "-", color=F.INK, lw=1.6, zorder=4)
        ax.plot(*p.start, "o", color=F.INK, ms=4.5, zorder=5)
        ax.add_patch(plt.Circle(p.goal, p.goal_radius, fill=False, color=F.GREEN, lw=1.2, zorder=5))
        ax.plot(*p.goal, "o", color=F.GREEN, ms=3, zorder=5)
        if label.startswith("Informed"):
            e = ellipse(p, f["cost"])
            e.set(color="#d02020", linewidth=1.1, linestyle="--", zorder=6)
            ax.add_patch(e)
        ax.set(xlim=(p.lo[0], p.hi[0]), ylim=(p.lo[1], p.hi[1]), aspect="equal", xticks=[], yticks=[])
        for side in ("top", "right"):
            ax.spines[side].set_visible(True)
        cost = F.vn(f["cost"], ".2f").replace(",", "{,}")
        ax.set_title(f"{label}\n{f['n']} mẫu, {len(P)} đỉnh, $c_{{\\mathrm{{best}}}} = {cost}$")
    F.save(fig, f"{stem}.pdf")
    F.save(fig, f"{stem}.png")
    F.close(fig)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--instance", default="C1_gap0.03_s100")
    ap.add_argument("--samples", type=int, default=3000)
    ap.add_argument("--every", type=int, default=30)
    ap.add_argument("--run", type=int, default=0)
    ap.add_argument("--fps", type=int, default=12)
    ap.add_argument("--still", action="store_true", help="only write the last frame (.pdf, .png)")
    args = ap.parse_args()
    p = get_problem(args.instance)
    seed = run_seed(args.instance, args.run)
    runs = {"RRT*": record(RRTStar, p, seed, args.samples, args.every, eta=5.0),
            "Informed RRT*": record(InformedRRTStar, p, seed, args.samples, args.every, eta=5.0)}
    _, figures = part_dirs("animation")
    stem = figures / f"tree_{args.instance}"
    if not args.still:
        animate(args, p, seed, runs, stem)
    still(p, runs, stem)


def animate(args, p, seed: int, runs: dict[str, list[dict]], stem) -> None:
    n_frames = min(len(f) for f in runs.values())
    fig, axes = plt.subplots(1, 2, figsize=(9, 4.6))
    artists = {}
    for ax, (label, _) in zip(axes, runs.items()):
        draw_static(ax, p)
        lc = LineCollection([], colors="tab:blue", linewidths=0.5, alpha=0.7)
        ax.add_collection(lc)
        (path_line,) = ax.plot([], [], "-", color="tab:red", lw=2.2, zorder=4)
        title = ax.set_title(label, fontsize=10)
        artists[label] = {"lc": lc, "path": path_line, "title": title, "ell": None, "ax": ax}
    fig.suptitle(f"{args.instance}, seed {seed} (same for both planners)", fontsize=9)
    fig.tight_layout()

    def update(i: int):
        out = []
        for label, fr in runs.items():
            f, a = fr[i], artists[label]
            P, par = f["points"], f["parent"]
            segs = np.stack([P[par[1:]], P[1:]], axis=1) if len(P) > 1 else np.zeros((0, 2, 2))
            a["lc"].set_segments(segs)
            if f["path"] is not None:
                a["path"].set_data(f["path"][:, 0], f["path"][:, 1])
            if a["ell"] is not None:
                a["ell"].remove()
                a["ell"] = None
            if label.startswith("Informed"):
                e = ellipse(p, f["cost"])
                if e is not None:
                    a["ell"] = a["ax"].add_patch(e)
            cost = "–" if not math.isfinite(f["cost"]) else f"{f['cost']:.2f}"
            a["title"].set_text(f"{label}: n = {f['n']}, |V| = {len(P)}, c_best = {cost}")
            out += [a["lc"], a["path"], a["title"]]
        return out

    anim = FuncAnimation(fig, update, frames=n_frames, blit=False)
    if shutil.which("ffmpeg"):
        anim.save(f"{stem}.mp4", writer=FFMpegWriter(fps=args.fps, bitrate=1200))
        print(f"  wrote {stem}.mp4")
    fig.set_dpi(60)
    anim.save(f"{stem}.gif", writer=PillowWriter(fps=args.fps), dpi=60)
    print(f"  wrote {stem}.gif")
    plt.close(fig)


if __name__ == "__main__":
    main()
