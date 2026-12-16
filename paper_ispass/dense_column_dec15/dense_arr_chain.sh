#!/usr/bin/env bash
# dense_arr_chain.sh: cetus, Dec 15. Gate repetition of tmp/dense_arr_cetus.sh, its check (tmp/dense_arr_gatecheck.py)
# and, if every cell passes, repetitions 2 to 10 of both arms.
cd "$(dirname "$0")/.."
PY=$HOME/anaconda3/envs/opencda310/bin/python
bash tmp/dense_arr_cetus.sh "1" > logs/dense_arr_gate.log 2>&1
echo "$(date '+%F %T') gate ended, check:"
if $PY tmp/dense_arr_gatecheck.py experiment_results tmp; then
  echo "$(date '+%F %T') gate check passed, repetitions 2 to 10 start"
  bash tmp/dense_arr_cetus.sh "2 3 4 5 6 7 8 9 10" > logs/dense_arr_full.log 2>&1
  echo "$(date '+%F %T') full set ended"
else
  echo "$(date '+%F %T') gate check failed, nothing started"
fi
