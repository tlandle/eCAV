#!/usr/bin/env bash
# dense_iso_continue.sh: cetus, Dec 13. Waits for the gate repetition of tmp/dense_iso_cetus.sh, checks it
# (tmp/dense_iso_gatecheck.py) and, if every cell passes, runs repetitions 2 to 10 of both arms.
cd "$(dirname "$0")/.."
PY=$HOME/anaconda3/envs/opencda310/bin/python
until grep -q "dense isolated-timing arms end, repetitions: 1\|is missing\|no call_" logs/dense_iso_gate.log; do sleep 60; done
echo "$(date '+%F %T') gate ended, check:"
if $PY tmp/dense_iso_gatecheck.py experiment_results tmp; then
  echo "$(date '+%F %T') gate check passed, repetitions 2 to 10 start"
  bash tmp/dense_iso_cetus.sh runs "2 3 4 5 6 7 8 9 10" > logs/dense_iso_full.log 2>&1
  echo "$(date '+%F %T') full set ended"
else
  echo "$(date '+%F %T') gate check failed, nothing started"
fi
