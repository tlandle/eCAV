#!/bin/bash
# Parameter sweep for the compute-against-freshness frontier: every policy at
# several settings, under three admission rows, three cost scales, two base pass
# times and four inter-locale transfer times. Host-neutral ($ROOT as in
# alt_sweep_seeds.sh; engine from $ROOT/scripts_r2). Traces: $ROOT/ext for the
# densities in DENS and seeds in SEEDS; pNEUMA slots if $ROOT/pneuma/*.csv and
# $ROOT/pneuma/athens_pneuma_pad50.net.xml exist. CPU only.
ROOT=${ROOT:-$HOME/khonsu_metro}; PY=$ROOT/venv/bin/python; export PYTHONHASHSEED=0
EXT=$ROOT/ext; OUT=$ROOT/out_pareto; COSTS=$ROOT/costs.json; PAR=${PAR:-28}
DENS=${DENS:-"400 1600 3623"}; SEEDS=${SEEDS:-"1 2 3 4 5"}
mkdir -p "$OUT" "$ROOT/out/cache"; cd "$ROOT/scripts_r2" || exit 1
echo "[pareto] $(date '+%F %T') host $(hostname) engine $(md5sum metro_replay_alt.py | cut -c1-8) par $PAR"
run_one() { set -- $1; T=$1; N=$2; O=$3; shift 3
  [ -f "$OUT/$O.json" ] && { echo "[skip] $O"; return; }
  /usr/bin/time -f "wall_s=%e maxrss_kB=%M" "$PY" metro_replay_alt.py --trace "$T" --net "$N" --out "$OUT/$O.json" --costs "$COSTS" --charge marginal --ready_model timed --cache_dir "$ROOT/out/cache" "$@" > "$OUT/$O.log" 2>&1
  echo "[done rc=$?] $(date '+%T') $O $(tail -1 "$OUT/$O.log" | cut -c1-80)"
}
export -f run_one; export OUT COSTS PY ROOT
P1="warm:0.4,warm:0.6,warm:0.8,warm,warm:1.2,warm:1.5,warm:2,warmr:0.6,warmr,warmr:1.5,warmr:2"
P2="oneshot:0.6,oneshot,oneshot:1.5,oneshot:2,warmra:0.6,warmra,warmra:1.5,dselra,dselra:40,dselra:20:0.6,dselra:20:1.5"
P3="prox:2,prox:5,prox:8,prox:10,prox:12,prox:15,prox:20,prox:30,prox:40,prox:60,prox:80,proxv:0.5,proxv:1,proxv:1.5,proxv:2"
P4="dsel,dsel:10,dsel:40,dsel:20:0.6,dsel:20:1.5,retain:5,retain:10,retain:20,retain:40,retaint:0.4,retaint:0.6,retaint:0.8,retaint:1,reactive,reactive:1"
P5="delta_state:5,delta_state:10,delta_state,delta_state:40,delta_state:80,delta_ready:5,delta_ready:10,delta_ready,replall"
CFG=("deployed|--admit_budget_ms 92 --admit_rule deployed" "single|--admit_budget_ms 92 --admit_rule single" "pattern|--admit_budget_ms 92 --admit_rule pattern"
     "cs1.25|--admit_budget_ms 92 --admit_rule deployed --cost_scale 1.25" "cs1.5|--admit_budget_ms 92 --admit_rule deployed --cost_scale 1.5" "cs2|--admit_budget_ms 92 --admit_rule deployed --cost_scale 2"
     "pp50|--admit_budget_ms 92 --admit_rule deployed --pre_pred_ms 50" "pp60|--admit_budget_ms 92 --admit_rule deployed --pre_pred_ms 60"
     "xf3|--admit_budget_ms 92 --admit_rule deployed --xfer_ms 3" "xf10|--admit_budget_ms 92 --admit_rule deployed --xfer_ms 10" "xf25|--admit_budget_ms 92 --admit_rule deployed --xfer_ms 25" "xf100|--admit_budget_ms 92 --admit_rule deployed --xfer_ms 100")
J=$OUT/_jobs.txt; : > "$J"
add_trace() { local F=$1 N=$2 TAG=$3 c n G
  for c in "${CFG[@]}"; do n=1
    for G in "$P1" "$P2" "$P3" "$P4" "$P5"; do echo "$F $N par_${TAG}_${c%%|*}_p${n} ${c##*|} --arms $G" >> "$J"; n=$((n+1)); done
  done
  for m in 5 10; do for r in single cs1.5; do
    [ $r = single ] && X="--admit_budget_ms 92 --admit_rule single" || X="--admit_budget_ms 92 --admit_rule deployed --cost_scale 1.5"
    echo "$F $N par_${TAG}_${r}_gm${m}_p2 $X --grant_margin_ms $m --arms $P2" >> "$J"; done; done
}
for d in $DENS; do for s in $SEEDS; do F=$EXT/ext_L106_t${d}_s${s}.fcd.xml; [ -f "$F" ] && add_trace "$F" "$EXT/athens_w3.net.xml" "ext_t${d}_s${s}"; done; done
if [ -f "$ROOT/pneuma/athens_pneuma_pad50.net.xml" ]; then for F in "$ROOT"/pneuma/20181024_dX_*.csv; do S=$(basename "$F" .csv); add_trace "$F" "$ROOT/pneuma/athens_pneuma_pad50.net.xml" "pn_${S#20181024_dX_}"; done; fi
echo "[pareto] $(wc -l < "$J") jobs"
shuf --random-source=<(yes) "$J" -o "$J"
xargs -P "$PAR" -I{} bash -c 'run_one "{}"' < "$J"
"$PY" alt_rows.py "$OUT/frozen2a_alt_pareto_rows.csv" "$OUT"/par_*.json | tail -1
echo "[pareto] DONE $(date '+%F %T') failed $(grep -L '^written' "$OUT"/par_*.log 2>/dev/null | wc -l)" | tee "$OUT/_done"
