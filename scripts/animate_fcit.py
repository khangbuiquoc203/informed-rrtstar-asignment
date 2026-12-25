"""Side-by-side 3D animation of Informed RRT* vs FCITLite on C3 (d = 3), synchronized by state checks.

Demonstrates the extension (FCITLite) on the benchmark class where it outperforms RRT* and
Informed RRT*: both planners run on C3_d3_s100 with the same seed and roughly the same
state-check budget (~165k-169k checks). The two top panels show the 3D tree / lazy complete
graph growing side by side; the bottom panel animates cost (c / c_min) versus state checks in
sync, highlighting that FCITLite checks only ~5.5% of complete-graph edges and finds a short
long-edge path without any nearest-neighbour structure.

    python scripts/animate_fcit.py [--instance C3_d3_s100] [--frames 120] [--fps 10]
    python scripts/animate_fcit.py --still    # only write the last frame (.pdf, .png)

Outputs reports/animation/figures/fcit_<instance>.mp4 (if ffmpeg is installed), .gif, .pdf, .png.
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
from matplotlib.gridspec import GridSpec  # noqa: E402
from matplotlib.ticker import FuncFormatter  # noqa: E402
from mpl_toolkits.mplot3d.art3d import Line3DCollection, Poly3DCollection  # noqa: E402

from sbp.bench.runner import run_seed  # noqa: E402
from sbp.config import part_dirs  # noqa: E402
from sbp.env.collision import CollisionChecker  # noqa: E402
from sbp.env.generators import get_problem  # noqa: E402
from sbp.extensions.fcit_lite import FCITLite  # noqa: E402
from sbp.planners.informed_rrt_star import InformedRRTStar  # noqa: E402

BLUE = "#1488D8"
NAVY = "#030391"
ORANGE = "#E66101"
TEAL = "#00897B"
CRIMSON = "#C62828"
GREEN = "#1B5E20"


def box_faces(lo: np.ndarray, hi: np.ndarray) -> list[list[tuple[float, float, float]]]:
    x0, y0, z0 = lo
    x1, y1, z1 = hi
    return [
        [(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0)],
        [(x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)],
        [(x0, y0, z0), (x1, y0, z0), (x1, y0, z1), (x0, y0, z1)],
        [(x0, y1, z0), (x1, y1, z0), (x1, y1, z1), (x0, y1, z1)],
        [(x0, y0, z0), (x0, y1, z0), (x0, y1, z1), (x0, y0, z1)],
        [(x1, y0, z0), (x1, y1, z0), (x1, y1, z1), (x1, y0, z1)],
    ]


def record_informed(problem, seed: int, max_samples: int = 10000,
                    check_step: int = 1400) -> list[dict]:
    chk = CollisionChecker(problem, 1.0)
    snaps: list[dict] = []
    last_chk = -check_step

    def hook(pl) -> None:
        nonlocal last_chk
        c = chk.n_state_checks
        if c - last_chk >= check_step or pl.n_samples == max_samples:
            last_chk = c
            t = pl.tree
            snaps.append({
                "checks": c,
                "samples": pl.n_samples,
                "points": t.points.copy(),
                "parent": t.parent.copy(),
                "cost": pl.best_cost,
                "path": pl._path() if math.isfinite(pl.best_cost) else None,
            })

    InformedRRTStar(problem, chk, np.random.default_rng(seed), eta=10.0,
                    on_iteration=hook).solve(max_samples=max_samples)
    return snaps


class _RecordingFCITLite(FCITLite):
    """Exact FCITLite subclass that captures state snapshots during lazy search and batches."""

    def __init__(self, *args, check_step: int = 1400, **kwargs) -> None:
        self._check_step = check_step
        self._last_snap_chk = -check_step
        self._batch_idx = 0
        self.snaps: list[dict] = []
        super().__init__(*args, **kwargs)

    def _capture(self, force: bool = False) -> None:
        c = self.checker.n_state_checks
        if not force and c - self._last_snap_chk < self._check_step:
            return
        self._last_snap_chk = c
        n = len(self.states)
        valid_pairs = [e for e, ok in self._edge_ok.items() if ok]
        segs = (np.stack([self.states[[u for u, _ in valid_pairs]],
                          self.states[[v for _, v in valid_pairs]]], axis=1)
                if valid_pairs else np.zeros((0, 2, 3)))
        self.snaps.append({
            "checks": c,
            "samples": self.n_samples,
            "batch": self._batch_idx,
            "points": self.states.copy(),
            "valid_segs": segs,
            "edges_checked": len(self._edge_ok),
            "edges_total": n * (n - 1) // 2,
            "cost": self.best_cost,
            "path": self.path.copy() if len(self.path) else None,
        })

    def _edge_valid(self, v: int, w: int) -> bool:
        res = super()._edge_valid(v, w)
        self._capture(force=False)
        return res

    def _search(self) -> bool:
        ok = super()._search()
        self._capture(force=True)
        return ok

    def _add_batch(self, max_samples: float) -> bool:
        ok = super()._add_batch(max_samples)
        if ok:
            self._batch_idx += 1
            self._capture(force=True)
        return ok


def record_fcit(problem, seed: int, max_samples: int = 1000,
                check_step: int = 1400) -> list[dict]:
    chk = CollisionChecker(problem, 1.0)
    pl = _RecordingFCITLite(problem, chk, np.random.default_rng(seed),
                            batch_size=100, check_step=check_step)
    pl.solve(max_samples=max_samples)
    pl._capture(force=True)
    return pl.snaps


def snap_at(snaps: list[dict], check_budget: float) -> dict:
    idx = 0
    for i, s in enumerate(snaps):
        if s["checks"] <= check_budget:
            idx = i
        else:
            break
    return snaps[idx]


def setup_3d(ax, p) -> None:
    faces = [f for o in p.obstacles for f in box_faces(o.lo, o.hi)]
    poly = Poly3DCollection(faces, facecolors="#88929b", edgecolors="#5c6670",
                            linewidths=0.25, alpha=0.13)
    ax.add_collection3d(poly)
    ax.scatter(*p.start, color=GREEN, s=55, depthshade=False, zorder=10)
    ax.scatter(*p.goal, color=CRIMSON, marker="*", s=110, depthshade=False, zorder=10)
    ax.set_xlim(p.lo[0], p.hi[0])
    ax.set_ylim(p.lo[1], p.hi[1])
    ax.set_zlim(p.lo[2], p.hi[2])
    ax.set_box_aspect((1, 1, 1))
    ax.set_xticks([])
    ax.set_yticks([])
    ax.set_zticks([])
    for axis in (ax.xaxis, ax.yaxis, ax.zaxis):
        axis.pane.fill = False
        axis.pane.set_edgecolor("#d0d7de")


def fmt_vn(val: float, spec: str = ".4f") -> str:
    return format(val, spec).replace(".", ",")


def build_figure(p, inf_snaps: list[dict], fcit_snaps: list[dict]):
    fig = plt.figure(figsize=(11.5, 6.8), dpi=130)
    fig.patch.set_facecolor("white")
    gs = GridSpec(2, 2, height_ratios=[2.45, 1.0], hspace=0.22, wspace=0.03,
                  left=0.07, right=0.98, top=0.84, bottom=0.09)
    ax_inf = fig.add_subplot(gs[0, 0], projection="3d")
    ax_fcit = fig.add_subplot(gs[0, 1], projection="3d")
    ax_c = fig.add_subplot(gs[1, :])

    setup_3d(ax_inf, p)
    setup_3d(ax_fcit, p)

    dummy = np.array([[p.start, p.start]])
    inf_lc = Line3DCollection(dummy, colors=ORANGE, linewidths=0.35, alpha=0.28)
    ax_inf.add_collection3d(inf_lc)
    (inf_path,) = ax_inf.plot([], [], [], "-", color=CRIMSON, lw=2.6, zorder=12)
    (inf_path_pts,) = ax_inf.plot([], [], [], "o", color=CRIMSON, ms=2.8, zorder=13)

    fcit_lc = Line3DCollection(dummy, colors=TEAL, linewidths=0.55, alpha=0.45)
    ax_fcit.add_collection3d(fcit_lc)
    (fcit_pts,) = ax_fcit.plot([], [], [], ".", color=BLUE, ms=2.2, alpha=0.45)
    (fcit_path,) = ax_fcit.plot([], [], [], "-", color=NAVY, lw=2.8, zorder=12)
    (fcit_path_pts,) = ax_fcit.plot([], [], [], "o", color=NAVY, ms=4.5, zorder=13)

    max_chk = max(inf_snaps[-1]["checks"], fcit_snaps[-1]["checks"])
    # Pre-extract full cost curves
    inf_x = np.array([s["checks"] for s in inf_snaps], dtype=float)
    inf_y = np.array([s["cost"] / p.c_min if math.isfinite(s["cost"]) else np.nan for s in inf_snaps])
    fcit_x = np.array([s["checks"] for s in fcit_snaps], dtype=float)
    fcit_y = np.array([s["cost"] / p.c_min if math.isfinite(s["cost"]) else np.nan for s in fcit_snaps])

    ax_c.set_xlim(0, max_chk * 1.03)
    ax_c.set_ylim(1.00, 1.68)
    ax_c.xaxis.set_major_formatter(FuncFormatter(lambda x, _: f'{int(round(x)):,}'.replace(',', ' ')))
    ax_c.yaxis.set_major_formatter(FuncFormatter(lambda y, _: f'{y:.1f}'.replace('.', ',')))
    ax_c.axhline(1.0, color="#999999", ls=":", lw=0.9)
    ax_c.grid(True, alpha=0.28)
    ax_c.set_xlabel("Số lần kiểm tra va chạm (state checks)", fontsize=9.5)
    ax_c.set_ylabel(r"$c_{\mathrm{best}}\,/\,c_{\min}$", fontsize=10)
    (line_inf,) = ax_c.plot([], [], "-", color=ORANGE, lw=2.1, label="Informed RRT* (η = 10)")
    (line_fcit,) = ax_c.plot([], [], "-", color=NAVY, lw=2.3, drawstyle="steps-post",
                             label="FCITLite (đồ thị đầy đủ + kiểm tra lười)")
    cursor = ax_c.axvline(0, color="#444444", ls="--", lw=1.0, alpha=0.7)
    ax_c.legend(loc="upper right", fontsize=8.8, frameon=True, framealpha=0.92)
    ax_c.spines["top"].set_visible(False)
    ax_c.spines["right"].set_visible(False)

    t_inf = ax_inf.set_title("", fontsize=10, pad=2)
    t_fcit = ax_fcit.set_title("", fontsize=10, pad=2)
    suptitle = fig.suptitle("", fontsize=11.5, fontweight="bold", color=NAVY, y=0.965)

    state = {
        "fig": fig, "ax_inf": ax_inf, "ax_fcit": ax_fcit, "ax_c": ax_c,
        "inf_lc": inf_lc, "inf_path": inf_path, "inf_path_pts": inf_path_pts,
        "fcit_lc": fcit_lc, "fcit_pts": fcit_pts, "fcit_path": fcit_path,
        "fcit_path_pts": fcit_path_pts, "line_inf": line_inf, "line_fcit": line_fcit,
        "cursor": cursor, "t_inf": t_inf, "t_fcit": t_fcit, "suptitle": suptitle,
        "inf_x": inf_x, "inf_y": inf_y, "fcit_x": fcit_x, "fcit_y": fcit_y,
        "max_chk": max_chk,
    }
    return state


def render_frame(st: dict, p, inf_snaps: list[dict], fcit_snaps: list[dict],
                 chk_budget: float, azim: float) -> None:
    s_i = snap_at(inf_snaps, chk_budget)
    s_f = snap_at(fcit_snaps, chk_budget)

    st["ax_inf"].view_init(elev=22, azim=azim)
    st["ax_fcit"].view_init(elev=22, azim=azim)

    # Informed RRT*
    P, par = s_i["points"], s_i["parent"]
    segs_i = np.stack([P[par[1:]], P[1:]], axis=1) if len(P) > 1 else np.array([[p.start, p.start]])
    st["inf_lc"].set_segments(segs_i)
    if s_i["path"] is not None:
        pa = s_i["path"]
        st["inf_path"].set_data_3d(pa[:, 0], pa[:, 1], pa[:, 2])
        st["inf_path_pts"].set_data_3d(pa[:, 0], pa[:, 1], pa[:, 2])
        n_seg_i = len(pa) - 1
    else:
        st["inf_path"].set_data_3d([], [], [])
        st["inf_path_pts"].set_data_3d([], [], [])
        n_seg_i = 0

    # FCITLite
    st["fcit_lc"].set_segments(s_f["valid_segs"] if len(s_f["valid_segs"]) else np.array([[p.start, p.start]]))
    Qf = s_f["points"]
    st["fcit_pts"].set_data_3d(Qf[2:, 0], Qf[2:, 1], Qf[2:, 2])
    if s_f["path"] is not None:
        pf = s_f["path"]
        st["fcit_path"].set_data_3d(pf[:, 0], pf[:, 1], pf[:, 2])
        st["fcit_path_pts"].set_data_3d(pf[:, 0], pf[:, 1], pf[:, 2])
        n_seg_f = len(pf) - 1
    else:
        st["fcit_path"].set_data_3d([], [], [])
        st["fcit_path_pts"].set_data_3d([], [], [])
        n_seg_f = 0

    # Curves up to chk_budget
    mi = st["inf_x"] <= chk_budget
    mf = st["fcit_x"] <= chk_budget
    st["line_inf"].set_data(st["inf_x"][mi], st["inf_y"][mi])
    st["line_fcit"].set_data(st["fcit_x"][mf], st["fcit_y"][mf])
    st["cursor"].set_xdata([chk_budget, chk_budget])

    ci = "–" if not math.isfinite(s_i["cost"]) else fmt_vn(s_i["cost"] / p.c_min)
    cf = "–" if not math.isfinite(s_f["cost"]) else fmt_vn(s_f["cost"] / p.c_min)
    pct = (100.0 * s_f["edges_checked"] / s_f["edges_total"]) if s_f["edges_total"] else 0.0

    st["t_inf"].set_text(
        f"Informed RRT*  |  {s_i['samples']} mẫu, {len(P)} đỉnh, {n_seg_i} đoạn\n"
        f"$c / c_{{\\min}} = {ci}$"
    )
    st["t_fcit"].set_text(
        f"FCITLite (batch {s_f['batch']})  |  {len(Qf)} đỉnh, kiểm {fmt_vn(pct, '.1f')}% cạnh, {n_seg_f} đoạn\n"
        f"$c / c_{{\\min}} = {cf}$"
    )
    chk_str = f"{int(chk_budget):,}".replace(",", " ")
    st["suptitle"].set_text(
        f"Demo Mở rộng FCITLite trên C3 (d = 3, seed 100) — Ngân sách: {chk_str} state checks"
    )


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--instance", default="C3_d3_s100")
    ap.add_argument("--run", type=int, default=0)
    ap.add_argument("--frames", type=int, default=120)
    ap.add_argument("--hold", type=int, default=30)
    ap.add_argument("--fps", type=int, default=10)
    ap.add_argument("--still", action="store_true", help="only write the final frame (.pdf, .png)")
    args = ap.parse_args()

    p = get_problem(args.instance)
    seed = run_seed(args.instance, args.run)
    inf_snaps = record_informed(p, seed)
    fcit_snaps = record_fcit(p, seed)

    _, figures = part_dirs("animation")
    stem = figures / f"fcit_{args.instance}"
    st = build_figure(p, inf_snaps, fcit_snaps)

    if not args.still:
        budgets = np.concatenate([
            np.linspace(0, st["max_chk"], args.frames),
            np.full(args.hold, st["max_chk"]),
        ])
        azims = np.concatenate([
            np.linspace(-65.0, -25.0, args.frames),
            np.full(args.hold, -25.0),
        ])

        def update(i: int):
            render_frame(st, p, inf_snaps, fcit_snaps, float(budgets[i]), float(azims[i]))
            return []

        anim = FuncAnimation(st["fig"], update, frames=len(budgets), blit=False)
        if shutil.which("ffmpeg"):
            anim.save(f"{stem}.mp4", writer=FFMpegWriter(fps=args.fps, bitrate=2200))
            print(f"  wrote {stem}.mp4")
        anim.save(f"{stem}.gif", writer=PillowWriter(fps=args.fps), dpi=75)
        print(f"  wrote {stem}.gif")

    render_frame(st, p, inf_snaps, fcit_snaps, float(st["max_chk"]), -45.0)
    st["fig"].savefig(f"{stem}.pdf", dpi=180)
    st["fig"].savefig(f"{stem}.png", dpi=180)
    print(f"  wrote {stem}.pdf and {stem}.png")
    plt.close(st["fig"])


if __name__ == "__main__":
    main()
