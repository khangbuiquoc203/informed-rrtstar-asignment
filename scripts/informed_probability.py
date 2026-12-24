"""Probability that a uniform sample of the map lands in the informed set, against Eq. 3.

Eq. 3 of Gammell et al. (2014): for a uniform sample x of the map X and current cost c,

    P(x in E(c)) = lambda(E(c) ∩ X) / lambda(X)
                 <= c * (c^2 - c_min^2)^((d-1)/2) * zeta_d / (2^d * lambda(X)),

with equality iff E(c) lies inside X (up to measure zero). Three settings, d = 2..8 and
c / c_min in RATIOS:

- S1: X is the tight bounding box of E(c) -> P = zeta_d / 2^d for every c (Table 3, compared
  with the paper's remark, about 8% at d = 6);
- S2: X is the bounding box of E(1.5 c_min), which contains every E(c) -> Eq. 3 is exact and
  P falls with c and d (Figure 5a);
- S3: the real map [0, 100]^d with start 5*1 and goal 95*1 -> E(c) sticks out of the map and
  Eq. 3 is only an upper bound, above 1 for larger c (Figure 5b).

Criterion (S1, S2): two-sided exact binomial test of H0: p = p_Eq3 in every cell, Bonferroni
over the 21 cells of a setting with family level ALPHA_FAMILY. S3: one-sided test that the
Monte Carlo estimate does not exceed the bound (trivially passed when the bound is >= 1).
The Monte Carlo estimate never uses InformedSampler.sample: points are uniform in X and the
test is f(x) <= c with no tolerance, so the sampler is not used to check itself.

The second table compares the measured number of draws per accepted sample of the direct,
rejection and auto modes of InformedSampler with vol(E)/vol(E∩X) and vol(X)/vol(E∩X).

Writes reports/informed_probability/tables/{informed_probability,sampler_draws}.csv and
reports/informed_probability/figures/fig5_informed_probability.{pdf,png}. Exit code 0 iff every
cell passes and every draw count is within DRAW_TOLERANCE of its prediction.

    python scripts/informed_probability.py            # full run, N = 10^6 per cell
    python scripts/informed_probability.py --quick    # N = 2*10^4, writes to a temporary folder
    python scripts/informed_probability.py --plot     # only redraws the figure from the CSV
"""

from __future__ import annotations

import argparse
import csv
import math
import sys
import tempfile
from pathlib import Path

import numpy as np
from scipy import stats

from sbp.analysis import figstyle as F
from sbp.analysis.tables import read_csv
from sbp.config import SEED, part_dirs
from sbp.sampling.informed import InformedSampler, in_informed_set

PART = "informed_probability"
SETTINGS = ("S1", "S2", "S3")
SETTING_ID = {"S1": 1, "S2": 2, "S3": 3}
DIMS = tuple(range(2, 9))
RATIOS = (1.05, 1.2, 1.5)
N = 10**6
QUICK_N = 2 * 10**4
CHUNK = 250_000
ALPHA_FAMILY = 0.0013          # ~ two-sided 3.2 sigma for the whole family of 21 cells
LOW_HITS = 100                 # cells with fewer expected hits are marked in the figure

DRAW_DIMS = (2, 3, 4)
DRAW_RATIOS = (1.02, 1.2, 1.6)
DRAW_MODES = ("direct", "rejection", "auto")
DRAW_K = 4000                  # accepted samples per row
DRAW_VOL_N = 10**6             # points for the Monte Carlo estimate of vol(E ∩ X)
DRAW_TOLERANCE = 0.10

PROB_COLUMNS = ["setting", "d", "ratio", "n", "hits", "p_eq3", "p_mc", "ci_lo", "ci_hi", "rel_err",
                "pvalue", "alpha_cell", "passed", "expected_hits", "e_inside_x"]
DRAW_COLUMNS = ["d", "ratio", "mode", "k", "draws_measured", "vol_ratio_E_X", "p_in_E",
                "draws_predicted", "rel_dev"]

# c/c_min -> (colour, line style, marker): darker = larger
STYLE = {1.05: (F.BLUES[0], ":", "o"), 1.2: (F.BLUES[2], "--", "s"), 1.5: (F.BLUES[5], "-", "^")}


def zeta(d: int) -> float:
    """Volume of the unit d-ball."""
    return math.pi ** (d / 2) / math.gamma(d / 2 + 1)


def eq3(c: float, c_min: float, d: int, vol_x: float) -> float:
    """Right-hand side of Eq. 3: c (c^2 - c_min^2)^((d-1)/2) zeta_d / (2^d lambda(X))."""
    return c * max(c * c - c_min * c_min, 0.0) ** ((d - 1) / 2) * zeta(d) / (2 ** d * vol_x)


def _key(ratio: float) -> int:
    return int(round(ratio * 1000))


def setting_geometry(setting: str, d: int, ratio: float):
    """(start, goal, lo, hi, c) of one cell; S1/S2 use c_min = 1 with foci on the x1 axis."""
    if setting in ("S1", "S2"):
        start, goal = np.zeros(d), np.zeros(d)
        start[0], goal[0] = -0.5, 0.5
        r_box = ratio if setting == "S1" else max(RATIOS)
        hi = np.array([r_box / 2] + [math.sqrt(r_box * r_box - 1.0) / 2] * (d - 1))
        return start, goal, -hi, hi, float(ratio)
    if setting == "S3":
        start, goal = np.full(d, 5.0), np.full(d, 95.0)
        return start, goal, np.zeros(d), np.full(d, 100.0), float(ratio * np.linalg.norm(goal - start))
    raise ValueError(f"unknown setting {setting!r}")


def e_inside_x(start: np.ndarray, goal: np.ndarray, c: float, lo: np.ndarray, hi: np.ndarray) -> bool:
    """E(c) ⊂ X, via the exact axis-aligned bounding box of E(c).

    E = {centre + C L u : |u| <= 1}; the support function along e_i is |L C^T e_i|, so the
    half-width along axis i is sqrt(sum_j C_ij^2 r_j^2) with r = (a, b, ..., b).
    """
    smp = InformedSampler(start, goal, lo, hi)
    a, b = smp.radii(c)
    half = np.sqrt((smp.C ** 2) @ (np.array([a] + [b] * (smp.d - 1)) ** 2))
    tol = 1e-12 * max(float(np.max(np.abs(hi))), float(np.max(np.abs(lo))), 1.0)
    return bool(np.all(smp.centre - half >= lo - tol) and np.all(smp.centre + half <= hi + tol))


def alpha_cell() -> float:
    return ALPHA_FAMILY / (len(DIMS) * len(RATIOS))


def mc_hits(rng: np.random.Generator, start: np.ndarray, goal: np.ndarray, c: float,
            lo: np.ndarray, hi: np.ndarray, n: int, chunk: int = CHUNK) -> int:
    """Number of n uniform points of [lo, hi] with |x - start| + |x - goal| <= c (no tolerance)."""
    hits = 0
    for k in range(0, n, chunk):
        X = rng.uniform(lo, hi, size=(min(chunk, n - k), len(lo)))
        hits += int(np.count_nonzero(in_informed_set(X, start, goal, c, rtol=0.0)))
    return hits


def binom_check(hits: int, n: int, p: float, alpha: float, two_sided: bool = True):
    """(p-value, passed). A claimed p >= 1 is a trivial bound: (None, True)."""
    if p >= 1.0:
        return None, True
    alt = "two-sided" if two_sided else "greater"
    pv = float(stats.binomtest(hits, n, p, alternative=alt).pvalue)
    return pv, pv >= alpha


def clopper_pearson(hits: int, n: int, level: float = 0.95) -> tuple[float, float]:
    q = (1 - level) / 2
    lo = 0.0 if hits == 0 else float(stats.beta.ppf(q, hits, n - hits + 1))
    hi = 1.0 if hits == n else float(stats.beta.ppf(1 - q, hits + 1, n - hits))
    return lo, hi


def cell_row(setting: str, d: int, ratio: float, n: int = N) -> dict:
    start, goal, lo, hi, c = setting_geometry(setting, d, ratio)
    c_min = float(np.linalg.norm(goal - start))
    p = eq3(c, c_min, d, float(np.prod(hi - lo)))
    rng = np.random.default_rng([SEED, SETTING_ID[setting], d, _key(ratio)])
    hits = mc_hits(rng, start, goal, c, lo, hi, n)
    pv, passed = binom_check(hits, n, p, alpha_cell(), two_sided=(setting != "S3"))
    ci_lo, ci_hi = clopper_pearson(hits, n)
    p_mc = hits / n
    return {"setting": setting, "d": d, "ratio": ratio, "n": n, "hits": hits, "p_eq3": p,
            "p_mc": p_mc, "ci_lo": ci_lo, "ci_hi": ci_hi, "rel_err": (p_mc - p) / p,
            "pvalue": pv, "alpha_cell": alpha_cell(), "passed": bool(passed),
            "expected_hits": n * min(p, 1.0), "e_inside_x": e_inside_x(start, goal, c, lo, hi)}


def draws_row(d: int, ratio: float, mode: str, k: int = DRAW_K, vol_n: int = DRAW_VOL_N) -> dict:
    """Measured vs predicted draws per accepted sample on [0, 100]^d (start 5*1, goal 95*1).

    vol(E ∩ X)/vol(X) is exact (vol(E)/vol(X)) when E ⊂ X, else a Monte Carlo estimate.
    """
    start, goal, lo, hi, c = setting_geometry("S3", d, ratio)
    smp = InformedSampler(start, goal, lo, hi)
    if e_inside_x(start, goal, c, lo, hi):
        p_in = smp.volume(c) / smp.vol_X
    else:
        vrng = np.random.default_rng([SEED, 200, d, _key(ratio)])
        p_in = mc_hits(vrng, start, goal, c, lo, hi, vol_n) / vol_n
    pred = {"direct": smp.volume(c) / (smp.vol_X * p_in), "rejection": 1.0 / p_in}
    used = smp.resolve(c, mode)
    rng = np.random.default_rng([SEED, 100, d, _key(ratio), DRAW_MODES.index(mode)])
    for _ in range(k):
        smp.sample(rng, c, mode)
    measured = smp.draws / k
    predicted = pred[used]
    return {"d": d, "ratio": ratio, "mode": mode, "k": k, "draws_measured": measured,
            "vol_ratio_E_X": smp.volume(c) / smp.vol_X, "p_in_E": p_in,
            "draws_predicted": predicted, "rel_dev": measured / predicted - 1}


def _fmt(v) -> str:
    if v is None:
        return ""
    if isinstance(v, bool):
        return str(v)
    if isinstance(v, float):
        return f"{v:.10g}"
    return str(v)


def write_csv(path: Path, columns: list[str], rows: list[dict]) -> None:
    with path.open("w", encoding="utf-8", newline="") as fh:
        w = csv.writer(fh, lineterminator="\n")
        w.writerow(columns)
        for r in rows:
            w.writerow([_fmt(r[c]) for c in columns])


def plot(rows: list[dict], figures: Path) -> None:
    """Lines: Eq. 3; markers: Monte Carlo with its 95 % interval, open when a cell expects fewer
    than LOW_HITS hits; grey band: the bound exceeds 1 and says nothing."""
    fig, axes = F.figure(1, 2, height=2.9)
    ax_a, ax_b = axes[0]
    for ax, setting in ((ax_a, "S2"), (ax_b, "S3")):
        for r in RATIOS:
            sub = sorted((x for x in rows if x["setting"] == setting and x["ratio"] == r),
                         key=lambda x: x["d"])
            d = np.array([x["d"] for x in sub])
            col, ls, marker = STYLE[r]
            ax.plot(d, [x["p_eq3"] for x in sub], ls, color=col, marker=marker, markevery=[],
                    label=r"$c/c_{\min} = " + F.vn(r).replace(",", "{,}") + "$")
            p = np.array([x["p_mc"] for x in sub])
            err = np.array([[x["p_mc"] - x["ci_lo"] for x in sub], [x["ci_hi"] - x["p_mc"] for x in sub]])
            low = np.array([x["expected_hits"] < LOW_HITS for x in sub])
            for mask, face in ((~low, col), (low, "white")):
                if mask.any():
                    ax.errorbar(d[mask], p[mask], yerr=err[:, mask], fmt=marker, ms=4, color=col,
                                mfc=face, capsize=2, elinewidth=0.8)
        ax.set_yscale("log")
        ax.set_xlabel("số chiều $d$")
        ax.set_xticks(list(DIMS))
    ax_a.set_ylabel(r"xác suất mẫu đều rơi vào $E(c)$")
    ax_a.set_title(r"(a) $E(c) \subset \mathcal{X}$: công thức là đẳng thức")
    ax_b.set_title(r"(b) $E(c)$ tràn khỏi $\mathcal{X}$: chỉ là cận trên")
    top = max(x["p_eq3"] for x in rows if x["setting"] == "S3") * 1.5
    ax_b.axhspan(1.0, top, color="#ececec", zorder=0, lw=0)
    ax_b.set_ylim(top=top)
    ax_b.text(2.1, top / 1.6, "cận lớn hơn 1: không có thông tin", fontsize=7, color=F.MUTED, va="top")
    F.legend_above(fig, ax_a, ncol=3)
    F.save(fig, figures / "fig5_informed_probability.pdf")
    F.save(fig, figures / "fig5_informed_probability.png")
    F.close(fig)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--quick", action="store_true", help=f"n = {QUICK_N}, write to a temporary folder")
    ap.add_argument("--n", type=int, default=None, help="samples per cell")
    ap.add_argument("--plot", action="store_true", help="only redraw the figure from the CSV")
    args = ap.parse_args(argv)
    if args.plot:
        tables, figures = part_dirs(PART)
        plot(read_csv(tables / "informed_probability.csv"), figures)
        return 0
    n = args.n or (QUICK_N if args.quick else N)
    if args.quick or args.n:
        out = Path(tempfile.mkdtemp(prefix="informed_probability_"))
        tables, figures = out, out
    else:
        tables, figures = part_dirs(PART)

    rows = [cell_row(s, d, r, n) for s in SETTINGS for d in DIMS for r in RATIOS]
    draws = [draws_row(d, r, m) for d in DRAW_DIMS for r in DRAW_RATIOS for m in DRAW_MODES]
    write_csv(tables / "informed_probability.csv", PROB_COLUMNS, rows)
    write_csv(tables / "sampler_draws.csv", DRAW_COLUMNS, draws)
    plot(rows, figures)

    bad = [r for r in rows if not r["passed"]]
    off = [r for r in draws if abs(r["rel_dev"]) > DRAW_TOLERANCE]
    for s in SETTINGS:
        sub = [r for r in rows if r["setting"] == s]
        print(f"{s}: {sum(r['passed'] for r in sub)}/{len(sub)} cells pass; "
              f"min p-value {min((r['pvalue'] for r in sub if r['pvalue'] is not None), default=float('nan')):.3g}")
    print(f"sampler draws: max |rel_dev| = {max(abs(r['rel_dev']) for r in draws):.3f}")
    print(f"written to {tables}")
    for r in bad:
        print(f"FAIL cell {r['setting']} d={r['d']} ratio={r['ratio']}: p_mc {r['p_mc']:.4g}, "
              f"p_eq3 {r['p_eq3']:.4g}, p-value {r['pvalue']}")
    for r in off:
        print(f"FAIL draws d={r['d']} ratio={r['ratio']} mode={r['mode']}: rel_dev {r['rel_dev']:.3f}")
    return 1 if bad or off else 0


if __name__ == "__main__":
    sys.exit(main())
