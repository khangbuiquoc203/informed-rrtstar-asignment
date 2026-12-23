"""Experiment runner: a YAML config -> independent planner runs -> one JSON line per run.

Config (see ``configs/smoke.yaml``)::

    name: smoke                        # identifier; default output reports/<name>/raw/runs.jsonl
    runs: 3                            # runs per (instance, planner)
    budget: {max_samples: 1500, time_budget: 30}     # passed to Planner.solve
    timeout: 120                       # hard wall-clock limit of one run (seconds), > budget
    workers: 2
    instances: [C1_gap0.05_s100, maze2d]             # names, or
    # instances: {split: report, classes: [C1, C3]}  # every listed instance of those classes
    planners:
      - label: RRTstar                 # name in the output (unique)
        planner: RRTstar               # key of PLANNERS, or "module:Class"
        params: {eta: {C1: 5, C2: 5, C3: 10, maze2d: 5}}   # a dict keyed by class = per class
        budget: {time_budget: 5}       # optional, overrides the global budget for this planner
        instances: [maze2d]            # optional, restricts this planner to some instances

``params.stop_ratio: r`` is turned into ``stop_cost = r * reference`` for each instance, with
the reference of :func:`sbp.analysis.optimal.reference_cost` (c* in 2-D, c_min in C3): the
time-to-target protocol of the Informed RRT* paper (only for planners with ``stop_cost``).

Runs
- The seed of a run depends on (instance, run index) only: :func:`run_seed`. Every planner
  sees the same seed on the same instance and run, so runs are paired across planners, and the
  same config gives the same seeds on every machine.
- Each run is executed in its own child process (``fork`` where available, else ``spawn``) so
  a run that exceeds ``timeout`` can be killed and its peak memory measured alone. At most
  ``workers`` children run at once.
- The collision checker uses the class step ``delta`` of ``configs/envs.yaml`` unless the
  config sets ``delta`` (a number or a dict keyed by class).
- After ``solve`` (outside the measured time) the child checks the Result invariants with
  :func:`~sbp.core.types.check_result` and replays every path edge on a fresh checker
  (``path_valid``); violations are recorded, never silently dropped.

Output: ``<out>`` gets one JSON object per line: every Result field (Result.to_dict, so the
``seed`` field is overwritten by the run seed), plus ``label``, ``instance``, ``cls``, ``run``,
``delta``, ``params``, ``budget``, ``ref_cost`` and ``ref_kind`` (reference of the optimality
gap: ``"cstar"`` or ``"cmin"``), ``peak_mem_mb``, ``mem_method``, ``timeout`` (bool),
``error`` (str or null), ``violations`` (list) and ``path_valid``. ``<out>.meta.json`` holds the
machine (platform, CPU, Python and library versions), the git commit, the config and the
number of runs in parallel (``workers``). Lines are written as runs finish (order varies);
:func:`load_runs` returns them sorted.

Reproducibility: with a ``max_samples`` budget and no time limit reached, the planners of the
project are deterministic given the seed, so two executions of a config give the same rows
except for the time and memory fields (:data:`TIME_FIELDS`; tested).

Peak memory: on POSIX, ``ru_maxrss`` of the child at the end of the run minus its resident
size at the start (after fork the child starts with the parent's pages, so the difference is
what the run allocated, rounded to pages; ``mem_method = "rss"``). Elsewhere it is not
measured (``null``, ``mem_method = "none"``), because tracemalloc would slow the planners.
"""

from __future__ import annotations

import copy
import datetime as dt
import hashlib
import importlib
import json
import math
import multiprocessing as mp
import os
import platform
import subprocess
import sys
import time
import traceback
import zlib
from pathlib import Path
from typing import Any

import numpy as np
import yaml

from sbp import config as sbp_config
from sbp.analysis.optimal import reference_cost
from sbp.core.types import Result, check_result
from sbp.env.collision import CollisionChecker
from sbp.env.generators import get_problem, list_problems

# label -> (module:Class, fixed parameters). A config may also give "module:Class" directly.
PLANNERS: dict[str, tuple[str, dict]] = {
    "RRTstar": ("sbp.planners.rrt_star:RRTStar", {}),
    "RRT": ("sbp.planners.rrt_star:RRTStar", {"rewire": False}),
    "InformedRRTstar": ("sbp.planners.informed_rrt_star:InformedRRTStar", {}),
    "FCITLite": ("sbp.extensions.fcit_lite:FCITLite", {}),
    "OMPL-RRTConnect": ("sbp.baselines.ompl_planners:OMPLPlanner", {"name": "RRTConnect"}),
    "OMPL-RRTstar": ("sbp.baselines.ompl_planners:OMPLPlanner", {"name": "RRTstar"}),
    "OMPL-InformedRRTstar": ("sbp.baselines.ompl_planners:OMPLPlanner",
                             {"name": "InformedRRTstar"}),
}
CLASSES = ("C1", "C2", "C3", "maze2d")
TIME_FIELDS = ("t_first", "time_total", "trace", "peak_mem_mb")   # machine-dependent fields
_CHECKPOINT_KEYS = ("label", "instance", "run")


# ---------------------------------------------------------------------------------------------
# config
# ---------------------------------------------------------------------------------------------

def instance_class(name: str) -> str:
    """'C1', 'C2', 'C3' or 'maze2d' for an instance name."""
    return "maze2d" if name == "maze2d" else name.split("_")[0]


def run_seed(instance: str, run: int) -> int:
    """Seed of run ``run`` on ``instance``: the first word of SeedSequence([SEED, crc32(name),
    run]). Depends on nothing else (not on the planner, the config or the machine)."""
    words = np.random.SeedSequence([sbp_config.SEED, zlib.crc32(instance.encode()), int(run)])
    return int(words.generate_state(1, dtype=np.uint32)[0])


def per_class(value: Any, cls: str) -> Any:
    """``value[cls]`` if value is a dict whose keys are all class names, else ``value``."""
    if isinstance(value, dict) and value and set(value) <= set(CLASSES):
        if cls not in value:
            raise ValueError(f"per-class value {value} has no entry for class {cls}")
        return value[cls]
    return value


def resolve_instances(spec: Any) -> list[str]:
    """Instance names of a config: a list of names, or {split, classes[, dims]}."""
    if isinstance(spec, list):
        names = [str(n) for n in spec]
        for n in names:
            get_problem(n)                       # validate (raises on unknown names)
    elif isinstance(spec, dict):
        names = list_problems(spec["split"])
        classes = spec.get("classes")
        if classes:
            names = [n for n in names if instance_class(n) in classes]
        dims = spec.get("dims")
        if dims:
            names = [n for n in names if instance_class(n) != "C3" or int(n[4]) in dims]
    else:
        raise ValueError(f"instances must be a list or a dict, got {spec!r}")
    if len(set(names)) != len(names):
        raise ValueError("instances lists the same name twice")
    return names


def load_config(path: str | Path) -> dict:
    """Read and validate a run config; returns a normalised copy."""
    path = Path(path)
    with open(path, encoding="utf-8") as fh:
        cfg = yaml.safe_load(fh)
    cfg = copy.deepcopy(cfg)
    for key in ("name", "runs", "budget", "instances", "planners"):
        if key not in cfg:
            raise ValueError(f"{path}: missing key {key!r}")
    if not isinstance(cfg["runs"], int) or cfg["runs"] < 1:
        raise ValueError(f"{path}: runs must be an integer >= 1")
    labels = [p["label"] for p in cfg["planners"]]
    if len(set(labels)) != len(labels):
        raise ValueError(f"{path}: planner labels must be unique, got {labels}")
    for p in cfg["planners"]:
        _planner_target(p)                       # unknown planner -> error now, not in a child
        if p.get("instances") is not None:
            resolve_instances(p["instances"])
        b = {**cfg["budget"], **p.get("budget", {})}
        if b.get("max_samples") is None and b.get("time_budget") is None:
            raise ValueError(f"{path}: planner {p['label']} has no budget")
    cfg.setdefault("timeout", 600)
    cfg.setdefault("workers", max(1, (os.cpu_count() or 2) - 1))
    cfg.setdefault("out", f"reports/{cfg['name']}/raw/runs.jsonl")
    cfg["_instances"] = resolve_instances(cfg["instances"])
    cfg["_path"] = str(path)
    return cfg


def _planner_target(p: dict) -> tuple[str, dict]:
    key = p.get("planner", p["label"])
    if key in PLANNERS:
        target, fixed = PLANNERS[key]
        return target, dict(fixed)
    if ":" in key:
        return key, {}
    raise ValueError(f"unknown planner {key!r}; known: {sorted(PLANNERS)} or 'module:Class'")


def _import(target: str):
    module, cls = target.split(":")
    return getattr(importlib.import_module(module), cls)


def jobs(cfg: dict) -> list[dict]:
    """Every run of a config as a plain dict (instance-major order)."""
    deltas = yaml.safe_load((sbp_config.CONFIG_DIR / "envs.yaml").read_text(encoding="utf-8"))
    out = []
    for inst in cfg["_instances"]:
        cls = instance_class(inst)
        delta = float(per_class(cfg.get("delta", deltas["delta"]), cls))
        for p in cfg["planners"]:
            if p.get("instances") is not None and inst not in p["instances"]:
                continue
            target, fixed = _planner_target(p)
            params = {**fixed, **{k: per_class(v, cls) for k, v in (p.get("params") or {}).items()}}
            budget = {k: per_class(v, cls) for k, v in {**cfg["budget"], **p.get("budget", {})}.items()}
            for run in range(cfg["runs"]):
                out.append({"label": p["label"], "target": target, "instance": inst, "cls": cls,
                            "run": run, "seed": run_seed(inst, run), "delta": delta,
                            "params": params, "budget": budget})
    return out


# ---------------------------------------------------------------------------------------------
# one run (in a child process)
# ---------------------------------------------------------------------------------------------

def _rss_mb() -> float | None:
    """Current resident set size in MB (Linux /proc), else None."""
    try:
        with open("/proc/self/statm", encoding="ascii") as fh:
            pages = int(fh.read().split()[1])
        return pages * os.sysconf("SC_PAGE_SIZE") / 2**20
    except (OSError, ValueError, AttributeError):
        return None


def _maxrss_mb() -> float | None:
    try:
        import resource
    except ImportError:            # Windows
        return None
    v = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
    return v / 2**20 if sys.platform == "darwin" else v / 2**10   # bytes on macOS, KB on Linux


def execute(job: dict) -> dict:
    """Run one job in the current process and return its output row (never raises)."""
    rss0 = _rss_mb()
    row = {k: job[k] for k in ("label", "instance", "cls", "run", "delta", "params", "budget")}
    row.update(timeout=False, error=None, violations=[], path_valid=None)
    try:
        p = get_problem(job["instance"])
        ref, kind = reference_cost(p)
        row["ref_cost"], row["ref_kind"] = ref, kind
        params = dict(job["params"])
        if "stop_ratio" in params:
            params["stop_cost"] = float(params.pop("stop_ratio")) * ref
        chk = CollisionChecker(p, job["delta"])
        planner = _import(job["target"])(p, chk, np.random.default_rng(job["seed"]), **params)
        res = planner.solve(**{k: v for k, v in job["budget"].items() if v is not None})
        res.seed = job["seed"]
        row.update(res.to_dict())
        row["label"] = job["label"]
        row["violations"] = check_result(res, p)
        if res.success:
            fresh = CollisionChecker(p, job["delta"])
            row["path_valid"] = bool(all(fresh.is_motion_valid(a, b)
                                         for a, b in zip(res.path[:-1], res.path[1:])))
    except Exception:                                   # recorded in the row, run continues
        row["error"] = traceback.format_exc(limit=8)
        row["seed"] = job["seed"]
        row["success"] = False
    peak = _maxrss_mb()
    if peak is not None and rss0 is not None:
        row["peak_mem_mb"], row["mem_method"] = round(max(peak - rss0, 0.0), 3), "rss"
    else:
        row["peak_mem_mb"], row["mem_method"] = None, "none"
    return row


def _child(job: dict, conn) -> None:
    try:
        conn.send(execute(job))
    finally:
        conn.close()


def _timeout_row(job: dict, timeout: float) -> dict:
    row = {k: job[k] for k in ("label", "instance", "cls", "run", "delta", "params", "budget")}
    row.update(seed=job["seed"], success=False, timeout=True, peak_mem_mb=None, mem_method="none",
               error=f"killed after the hard timeout of {timeout} s", violations=[],
               path_valid=None)
    return row


# ---------------------------------------------------------------------------------------------
# machine info and the main loop
# ---------------------------------------------------------------------------------------------

def _git() -> dict:
    def run(*args: str) -> str:
        return subprocess.run(["git", *args], cwd=sbp_config.ROOT, capture_output=True,
                              text=True, check=True).stdout.strip()
    try:
        return {"commit": run("rev-parse", "HEAD"),
                "dirty": bool(run("status", "--porcelain", "--untracked-files=no"))}
    except (OSError, subprocess.CalledProcessError):
        return {"commit": None, "dirty": None}


def _cpu_model() -> str:
    try:
        with open("/proc/cpuinfo", encoding="utf-8") as fh:
            for line in fh:
                if line.startswith("model name"):
                    return line.split(":", 1)[1].strip()
    except OSError:
        pass
    return platform.processor() or "unknown"


def machine_info() -> dict:
    """Hardware and software of this machine (written to <out>.meta.json)."""
    import scipy
    info = {"platform": platform.platform(), "machine": platform.machine(), "cpu": _cpu_model(),
            "cpu_count": os.cpu_count(), "python": platform.python_version(),
            "numpy": np.__version__, "scipy": scipy.__version__,
            "mem_total_gb": None}
    try:
        info["mem_total_gb"] = round(os.sysconf("SC_PAGE_SIZE") * os.sysconf("SC_PHYS_PAGES")
                                     / 2**30, 2)
    except (ValueError, AttributeError, OSError):
        pass
    try:
        import ompl  # noqa: F401
        from importlib.metadata import version
        info["ompl"] = version("ompl")
    except Exception:                                    # not installed (e.g. Windows)
        info["ompl"] = None
    return info


def run_config(cfg: dict, *, out: str | Path | None = None, workers: int | None = None,
               resume: bool = False, quiet: bool = False) -> Path:
    """Execute every job of ``cfg`` and append the rows to ``out`` (JSONL). Returns its path.

    ``resume=True`` keeps the rows already in ``out`` and runs only the missing
    (label, instance, run) keys; otherwise ``out`` is overwritten.
    """
    out = Path(out or cfg["out"])
    if not out.is_absolute():
        out = sbp_config.ROOT / out
    out.parent.mkdir(parents=True, exist_ok=True)
    workers = int(workers or cfg["workers"])
    todo = jobs(cfg)
    done: set[tuple] = set()
    if resume and out.exists():
        done = {tuple(r[k] for k in _CHECKPOINT_KEYS) for r in _read_jsonl(out)}
        todo = [j for j in todo if (j["label"], j["instance"], j["run"]) not in done]
    elif out.exists():
        out.unlink()
    # import the planner modules once in the parent: forked children inherit them
    for target in {j["target"] for j in todo}:
        try:
            _import(target)
        except ImportError:
            pass                                         # the child will record the error
    meta = {"config": {k: v for k, v in cfg.items() if not k.startswith("_")},
            "config_path": cfg["_path"], "instances": cfg["_instances"], "jobs": len(todo),
            "workers": workers,                  # the runs in parallel: --workers or the config
            "machine": machine_info(), "git": _git(),
            "start": dt.datetime.now().isoformat(timespec="seconds")}
    meta["config_sha1"] = hashlib.sha1(json.dumps(meta["config"], sort_keys=True).encode()).hexdigest()
    ctx = mp.get_context("fork" if "fork" in mp.get_all_start_methods() else "spawn")
    timeout = float(cfg["timeout"])
    running: list[tuple[Any, Any, dict, float]] = []
    queue = list(reversed(todo))
    n_done, t_start = 0, time.perf_counter()
    with open(out, "a", encoding="utf-8", newline="\n") as fh:
        while queue or running:
            while queue and len(running) < workers:
                job = queue.pop()
                recv, send = ctx.Pipe(duplex=False)
                proc = ctx.Process(target=_child, args=(job, send), daemon=True)
                proc.start()
                send.close()
                running.append((proc, recv, job, time.perf_counter()))
            still = []
            for proc, recv, job, t0 in running:
                row = None
                if recv.poll(0.01):
                    try:
                        row = recv.recv()
                    except EOFError:                     # child died without a row
                        row = {**_timeout_row(job, timeout), "timeout": False,
                               "error": f"child exited with code {proc.exitcode}"}
                    proc.join()
                elif not proc.is_alive():
                    proc.join()
                    row = {**_timeout_row(job, timeout), "timeout": False,
                           "error": f"child exited with code {proc.exitcode} without a result"}
                elif time.perf_counter() - t0 > timeout:
                    proc.kill()
                    proc.join()
                    row = _timeout_row(job, timeout)
                if row is None:
                    still.append((proc, recv, job, t0))
                    continue
                recv.close()
                fh.write(json.dumps(row, allow_nan=False) + "\n")
                fh.flush()
                n_done += 1
                if not quiet and (n_done % 25 == 0 or n_done == len(todo)):
                    el = time.perf_counter() - t_start
                    print(f"  {n_done}/{len(todo)} runs, {el:.0f} s", flush=True)
            running = still
    meta["end"] = dt.datetime.now().isoformat(timespec="seconds")
    meta["wall_s"] = round(time.perf_counter() - t_start, 1)
    meta["resumed_rows"] = len(done)
    Path(str(out) + ".meta.json").write_text(json.dumps(meta, indent=2, allow_nan=False) + "\n",
                                             encoding="utf-8")
    return out


# ---------------------------------------------------------------------------------------------
# reading results
# ---------------------------------------------------------------------------------------------

def _read_jsonl(path: Path) -> list[dict]:
    with open(path, encoding="utf-8") as fh:
        return [json.loads(line) for line in fh if line.strip()]


def load_runs(path: str | Path) -> list[dict]:
    """Rows of a JSONL output sorted by (label, instance, run); float fields restored
    (null -> inf for t_first and cost, as in Result.from_dict)."""
    rows = _read_jsonl(Path(path))
    for r in rows:
        for k in ("t_first", "cost"):
            if k in r:
                r[k] = math.inf if r[k] is None else float(r[k])
        if "trace" in r:
            r["trace"] = [(float(t), s, c, float(b)) for t, s, c, b in r["trace"]]
    return sorted(rows, key=lambda r: tuple(r[k] for k in _CHECKPOINT_KEYS))


def to_result(row: dict) -> Result:
    """Rebuild the Result of a successful-or-failed row (not of a killed run)."""
    return Result.from_dict({**row, "t_first": None if math.isinf(row["t_first"]) else row["t_first"],
                             "cost": None if math.isinf(row["cost"]) else row["cost"]})


def strip_time(row: dict) -> dict:
    """Copy of a row without the machine-dependent fields (for reproducibility checks)."""
    out = {k: v for k, v in row.items() if k not in TIME_FIELDS}
    if "trace" in row:
        out["trace_no_time"] = [tuple(x[1:]) for x in row["trace"]]
    return out


class SlowPlanner:
    """Planner that sleeps for ``seconds``; used only by the timeout test of the runner."""

    name = "Slow"

    def __init__(self, problem, checker, rng, *, seconds: float = 60.0) -> None:
        self.seconds = seconds

    def solve(self, time_budget=None, max_samples=None):
        time.sleep(self.seconds)
        raise RuntimeError("unreachable in the test: the runner kills this run first")
