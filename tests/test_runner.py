"""Runner: same config -> same numbers (except times), paired seeds, timeout, errors, resume."""

import json

import pytest
import yaml

from sbp.bench.runner import (load_config, load_runs, per_class, resolve_instances, run_config,
                              run_seed, strip_time)


def _cfg(tmp_path, **over):
    cfg = {"name": "t", "runs": 2, "budget": {"max_samples": 300}, "timeout": 60, "workers": 2,
           "instances": ["C2_w2_s100", "maze2d"],
           "planners": [{"label": "RRTstar", "params": {"eta": {"C2": 5.0, "maze2d": 5.0}}},
                        {"label": "RRT", "params": {"eta": 5.0}}]}
    cfg.update(over)
    path = tmp_path / "cfg.yaml"
    path.write_text(yaml.safe_dump(cfg), encoding="utf-8")
    return load_config(path)


def test_same_config_same_numbers(tmp_path):
    cfg = _cfg(tmp_path)
    a = load_runs(run_config(cfg, out=tmp_path / "a.jsonl", quiet=True))
    b = load_runs(run_config(cfg, out=tmp_path / "b.jsonl", workers=1, quiet=True))
    assert len(a) == len(b) == 2 * 2 * 2
    assert [strip_time(r) for r in a] == [strip_time(r) for r in b]
    assert all(r["violations"] == [] and r["error"] is None and not r["timeout"] for r in a)
    assert all(r["path_valid"] for r in a if r["success"])
    meta = json.loads((tmp_path / "a.jsonl.meta.json").read_text())
    assert meta["machine"]["cpu_count"] >= 1 and meta["jobs"] == 8 and "commit" in meta["git"]
    # the number of parallel runs actually used: the config's, or the override of run_config
    assert meta["workers"] == 2
    assert json.loads((tmp_path / "b.jsonl.meta.json").read_text())["workers"] == 1


def test_seeds_are_paired_across_planners(tmp_path):
    rows = load_runs(run_config(_cfg(tmp_path), out=tmp_path / "s.jsonl", quiet=True))
    by = {(r["instance"], r["run"]): set() for r in rows}
    for r in rows:
        by[(r["instance"], r["run"])].add(r["seed"])
        assert r["seed"] == run_seed(r["instance"], r["run"])
    assert all(len(s) == 1 for s in by.values())
    assert len({next(iter(s)) for s in by.values()}) == len(by)
    assert run_seed("maze2d", 0) == run_seed("maze2d", 0) != run_seed("maze2d", 1)


def test_timeout_kills_the_run(tmp_path):
    cfg = _cfg(tmp_path, runs=1, timeout=1, instances=["maze2d"],
               planners=[{"label": "slow", "planner": "sbp.bench.runner:SlowPlanner",
                          "params": {"seconds": 30}}])
    (row,) = load_runs(run_config(cfg, out=tmp_path / "t.jsonl", quiet=True))
    assert row["timeout"] and not row["success"] and "timeout" in row["error"]


def test_planner_error_is_recorded(tmp_path):
    cfg = _cfg(tmp_path, runs=1, instances=["maze2d"],
               planners=[{"label": "bad", "planner": "RRTstar", "params": {"eta": -1.0}}])
    (row,) = load_runs(run_config(cfg, out=tmp_path / "e.jsonl", quiet=True))
    assert not row["success"] and "eta must be finite" in row["error"]


def test_resume_runs_only_missing(tmp_path):
    out = tmp_path / "r.jsonl"
    cfg = _cfg(tmp_path, runs=1)
    run_config(cfg, out=out, quiet=True)
    first = out.read_text().splitlines()
    cfg2 = _cfg(tmp_path, runs=2)
    run_config(cfg2, out=out, resume=True, quiet=True)
    lines = out.read_text().splitlines()
    assert lines[: len(first)] == first and len(lines) == 2 * len(first)


def test_config_helpers(tmp_path):
    assert per_class({"C1": 1, "C3": 2}, "C3") == 2 and per_class(5, "C1") == 5
    assert per_class({"eta": 1}, "C1") == {"eta": 1}            # not a per-class dict
    with pytest.raises(ValueError):
        per_class({"C1": 1}, "C2")
    names = resolve_instances({"split": "report", "classes": ["C3"], "dims": [4]})
    assert names and all(n.startswith("C3_d4") for n in names)
    with pytest.raises(ValueError):
        resolve_instances(["nope"])
    with pytest.raises(ValueError):
        _cfg(tmp_path, planners=[{"label": "x", "planner": "Unknown"}])
    with pytest.raises(ValueError):
        _cfg(tmp_path, budget={})
