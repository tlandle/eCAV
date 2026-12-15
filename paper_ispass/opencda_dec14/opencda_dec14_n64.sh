#!/usr/bin/env bash
# A10 host, Dec 14: OpenCDA 0.1.3 with perception and the matched cameras (640 by 480, 70 degrees) at 64 vehicles for
# 300 ticks, the run length of the other points of the comparison (the Nov 29 run had 45 ticks). Same sweep script and
# bench as results/matched_full600_20261130. The 8-vehicle gate (60 ticks) is repeated first.
# Budget declared before the run: 7,200 s of wall-clock time for the 64-vehicle run (RUN_TIMEOUT).
# GPU and host memory are sampled every 60 s into mem.log.
cd "$HOME/competitors" || exit 1
export OPENCDA=$HOME/competitors/OpenCDA GEN=$HOME/scale_wt/scripts/ispass/gen_scale_town06.py OUT=$HOME/competitors/results/matched_n64_300_20261214
export PY=$HOME/miniconda3/envs/opencda_up_ml/bin/python LAYOUTS=dense PERCEPTION=on CAMERA="640 480 70"
mkdir -p "$OUT"
echo "$(date '+%F %T') chain start"
( while true; do
    echo "$(date '+%F %T') gpu $(nvidia-smi --query-gpu=memory.used,memory.total --format=csv,noheader | tr -d '\n') host $(free -g | awk '/Mem:/{print $3" of "$2" GiB"}')"
    sleep 60
  done ) > "$OUT/mem.log" 2>&1 &
MEMPID=$!
NS="8" TICKS=60 RUN_TIMEOUT=3600 "$HOME/scale_wt/scripts/ispass/opencda_scale_sweep.sh"
NS="64" TICKS=300 RUN_TIMEOUT=7200 "$HOME/scale_wt/scripts/ispass/opencda_scale_sweep.sh"
kill "$MEMPID"
nvidia-smi --query-gpu=memory.used,memory.total --format=csv,noheader
df -m / | tail -1
echo "$(date '+%F %T') opencda n64-300 end"
