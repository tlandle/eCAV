#!/bin/bash
# Round 2 of the alternative-policy replay on every trace under $ROOT/ext (the
# extra seeds and the two denser points on cetus). Runs from $ROOT/scripts_r2 so
# the round-1 chain's engine copy in $ROOT/scripts is left alone. If WAIT_PID is
# set, waits for that process to end first. CPU only.
ROOT=${ROOT:-$HOME/khonsu_metro}; PY=$ROOT/venv/bin/python; export PYTHONHASHSEED=0
EXT=$ROOT/ext; OUT=$ROOT/out_r2; NET=$EXT/athens_w3.net.xml; COSTS=$ROOT/costs.json; PAR=${PAR:-8}
[ -n "$WAIT_PID" ] && tail --pid="$WAIT_PID" -f /dev/null
mkdir -p "$OUT"; cd "$ROOT/scripts_r2" || exit 1
echo "[r2-seeds] $(date '+%F %T') host $(hostname) engine $(md5sum metro_replay_alt.py | cut -c1-8)"
run_one() { set -- $1; T=$1; O=$2; shift 2
  [ -f "$OUT/$O.json" ] && { echo "[skip] $O"; return; }
  /usr/bin/time -f "wall_s=%e maxrss_kB=%M" "$PY" metro_replay_alt.py --trace "$EXT/$T.fcd.xml" --net "$NET" --out "$OUT/$O.json" --costs "$COSTS" --charge marginal --cache_dir "$ROOT/out/cache" "$@" > "$OUT/$O.log" 2>&1
  echo "[done rc=$?] $(date '+%T') $O $(tail -1 "$OUT/$O.log")"
}
export -f run_one; export OUT EXT NET COSTS PY ROOT
A="warm,warmr,oneshot,oneshot:2,reactive,reactive:1,retaint:0.4,retaint:0.8,retaint:2,warmra,warmra:2,dselra,dsel,delta_state,delta_state:5,delta_state:10,delta_state:40,delta_state:80,retain:20,prox:5,prox:10,prox:20,proxv:1"
J=$OUT/_jobs.txt; : > "$J"
for F in $(ls -Sr "$EXT"/ext_L106_t*_s*.fcd.xml); do T=$(basename "$F" .fcd.xml)
  for rule in deployed single; do echo "$T r2_${T}_${rule} --admit_budget_ms 92 --admit_rule $rule --ready_model timed --arms $A" >> "$J"; done
  echo "$T r2_${T}_cs1.5 --admit_budget_ms 92 --admit_rule deployed --ready_model timed --cost_scale 1.5 --arms $A" >> "$J"
done
echo "[r2-seeds] $(wc -l < "$J") jobs, $PAR parallel"
xargs -P "$PAR" -I{} bash -c 'run_one "{}"' < "$J"
"$PY" alt_rows.py "$OUT/frozen2a_alt_r2_seed_rows.csv" "$OUT"/r2_*.json | tail -1
echo "[r2-seeds] DONE $(date '+%F %T')" | tee "$OUT/_done"
