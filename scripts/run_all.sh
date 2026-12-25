#!/usr/bin/env bash
# Regenerate every table, figure and summary of the report from scratch.
#
#   WORKERS=6 bash scripts/run_all.sh    # everything (47 minutes on a 6-core i7-8700)
#                                        # WORKERS: parallel runs, by default the number of CPUs
#   QUICK=1 bash scripts/run_all.sh      # only summaries, LaTeX tables and figures, from the CSVs
#
# Every step writes reports/<part>/{tables,figures} and rebuilds reports/<part>/summary.md;
# the LaTeX tables and macros go to report/tables/, and the figures the report uses are copied
# to report/figures/. Raw run logs (reports/*/raw/*.jsonl) are not committed. The main experiment
# needs OMPL (Linux/WSL): without it the script stops there; QUICK=1 does not need it.
set -euo pipefail
cd "$(dirname "$0")/.."
# this copy of sbp comes first, also in Git Bash and when another copy is installed
export PYTHONPATH="$PWD/src${PYTHONPATH:+:$PYTHONPATH}"
WORKERS="${WORKERS:-$(python -c 'import os; print(max(1, (os.cpu_count() or 2)))')}"
HAVE_OMPL=$(python -c 'import importlib.util as u; print(int(u.find_spec("ompl") is not None))')
step() { echo; echo "=== $*"; }

if [[ "${QUICK:-0}" != "1" ]]; then
  step "core types, collision checker, environments (Khang)"
  python scripts/check_core_env.py
  python scripts/certify_c3.py
  python scripts/check_envs_m2.py
  python scripts/ablation_nn.py
  python scripts/ablation_nn.py --depth
  if [[ "$HAVE_OMPL" == "1" ]]; then python scripts/check_ompl.py; fi

  step "informed set, FCITLite, profiling, ablation A3 (Trọng Anh)"
  python scripts/informed_probability.py
  python scripts/fcit_lite_study.py --workers "$WORKERS"
  python scripts/profile_collision.py
  python scripts/ablation_sampling.py --workers "$WORKERS"

  step "RRT*: scaling, ablation A2, animation (Hoàng Anh)"
  python scripts/scaling.py --workers "$WORKERS"
  python scripts/ablation_gamma.py --workers "$WORKERS"
  python scripts/animate_tree.py

  step "main experiment and paper reproduction (Kiều Ngân)"
  if [[ "$HAVE_OMPL" == "1" ]]; then
    python scripts/run_experiments.py configs/main.yaml --workers "$WORKERS"
  else
    echo "OMPL missing: configs/main.yaml needs it (run in Linux/WSL)"; exit 1
  fi
  python scripts/run_experiments.py configs/paper_repro.yaml --workers "$WORKERS"
  python scripts/ablation_delta.py --workers "$WORKERS"
fi

step "figures, from the CSVs (the summaries below draw the others)"
python scripts/plot_envs.py
python scripts/ablation_nn.py --plot
python scripts/ablation_sampling.py --plot
python scripts/informed_probability.py --plot
python scripts/fcit_lite_study.py --plot

step "summaries and LaTeX tables"
python scripts/build_core_env_summary.py
python scripts/build_envs_summary.py
python scripts/build_kdtree_summary.py
python scripts/build_ompl_summary.py
python scripts/build_informed_probability_summary.py
python scripts/build_fcit_lite_summary.py
python scripts/build_profiling_summary.py
python scripts/build_ablation_sampling_summary.py
python scripts/ablation_delta.py --summary
python scripts/scaling.py --summary
python scripts/ablation_gamma.py --summary
if [[ "${QUICK:-0}" == "1" ]]; then
  python scripts/build_experiments_summary.py --from-tables
else
  python scripts/build_experiments_summary.py
fi
python scripts/sync_report_figures.py
echo; echo "done"
