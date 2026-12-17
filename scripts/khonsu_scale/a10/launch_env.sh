# Environment for the junction harness on the A10 (source this, then run scripts/branch_any.sh).
# Mirrors what the atlas launcher inherits from the atlas login shell.
export MAIN=/mnt/khonsu/main
export WT=/mnt/khonsu/idfix_wt
export CARLA_ROOT=$HOME/carla-0.9.15
export CONDA_SH=$HOME/miniconda3/etc/profile.d/conda.sh
export CONDA_ENV=/mnt/khonsu/env
export LOCK=/mnt/khonsu/branch.lock
export PYTHONUSERBASE=/mnt/khonsu/userbase
export SCENARIO_RUNNER_ROOT=/mnt/khonsu/ecloudsim/scenario_runner
export PYTHONPATH=/mnt/khonsu/ecloudsim/scenario_runner
export TMPDIR=/mnt/khonsu/tmp
export PATH=/mnt/khonsu/bin:$PATH
