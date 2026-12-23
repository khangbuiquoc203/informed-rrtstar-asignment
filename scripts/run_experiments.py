"""Run the planners of a YAML config and write one JSON line per run.

    python scripts/run_experiments.py configs/smoke.yaml
    python scripts/run_experiments.py configs/main.yaml --workers 8 --resume

Output: reports/<name>/raw/runs.jsonl (not committed) and runs.jsonl.meta.json (machine, git
commit, config). The runner itself is sbp.bench.runner; this script only parses arguments.
"""

from __future__ import annotations

import argparse

from sbp.bench.runner import load_config, run_config


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("config", help="YAML config, e.g. configs/smoke.yaml")
    ap.add_argument("--workers", type=int, default=None, help="parallel runs (default: config)")
    ap.add_argument("--out", default=None, help="output JSONL (default: config 'out')")
    ap.add_argument("--resume", action="store_true", help="keep finished runs, run the rest")
    args = ap.parse_args()
    cfg = load_config(args.config)
    out = run_config(cfg, out=args.out, workers=args.workers, resume=args.resume)
    print(f"wrote {out}")


if __name__ == "__main__":
    main()
