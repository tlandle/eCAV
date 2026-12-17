#!/bin/bash
# Alternative-policy replay on the pNEUMA drone trajectories (central Athens,
# 2018-10-24, five 30 min slots, 36 locales at 300 m) with the network rebuilt
# on 2026-12-16 from OpenStreetMap (evaluation_outputs/metro/pneuma_net; same
# node, edge, junction and road counts as the September network). CPU only.
# Refuses to run unless the identity gate on the 09:00 slot passed
# (evaluation_outputs/metro/alt/id_pneuma_0900_deployed.identity.txt), or
# ALLOW_NET_DIFF=1 is set after the differences were read.
MAIN=/home/atlas/TrafficSimulator_eCloud/ecloudsim_distributed_sandbox
OUT=$MAIN/evaluation_outputs/metro/alt; DATA=/home/atlas/datasets/pneuma/extract/pNEUMA_dataset
NET=$MAIN/evaluation_outputs/metro/pneuma_net/athens_pneuma_pad50.net.xml
COSTS=$MAIN/evaluation_outputs/metro_microbench/microbench_merged_v2.json
PY=/home/atlas/anaconda3/envs/metro_env/bin/python; export PYTHONHASHSEED=0
PAR=${1:-10}; cd "$MAIN/scripts/metro" || exit 1
if ! grep -q " 0 differ" "$OUT/id_pneuma_0900_deployed.identity.txt" && [ "$ALLOW_NET_DIFF" != 1 ]; then echo "[pneuma] identity gate not passed, stopping"; exit 2; fi
echo "[pneuma] $(date '+%F %T') engine $(md5sum metro_replay_alt.py | cut -c1-8)"
run_one() { set -- $1; T=$1; O=$2; shift 2
  [ -f "$OUT/$O.json" ] && { echo "[skip] $O"; return; }
  /usr/bin/time -f "wall_s=%e maxrss_kB=%M" "$PY" metro_replay_alt.py --trace "$DATA/20181024_dX_$T.csv" --net "$NET" --out "$OUT/$O.json" --costs "$COSTS" --charge marginal --cache_dir "$OUT/cache" "$@" > "$OUT/$O.log" 2>&1
  echo "[done rc=$?] $(date '+%T') $O $(tail -1 "$OUT/$O.log")"
}
export -f run_one; export OUT DATA NET COSTS PY
SLOTS="0900_0930 0830_0900 0930_1000 1000_1030 1030_1100"
G1="warm,warm:0.6,warm:1.5,warm:2,warm:3,warm:4,warmr,warmr:2,warmr:3,warmr:4"
G2="prox:5,prox:10,prox:15,prox:20,prox:30,prox:50,prox:75,prox:100,proxv:1,proxv:2,proxv:3"
G3="delta_state,delta_ready,replall,delta_ready:10,delta_ready:50,delta_state:50"
G4="dsel,dsel:50,dsel:20:2,retain:10,retain:20,retain:40,reactive"
J=$OUT/_jobs_pn_a.txt; : > "$J"; K=$OUT/_jobs_pn_b.txt; : > "$K"
for T in $SLOTS; do
  echo "$T pn_${T}_deployed_g1 --admit_budget_ms 92 --admit_rule deployed --ready_model timed --arms $G1" >> "$J"     # also writes the trace cache
  n=2; for G in "$G2" "$G3" "$G4"; do echo "$T pn_${T}_deployed_g${n} --admit_budget_ms 92 --admit_rule deployed --ready_model timed --arms $G" >> "$K"; n=$((n+1)); done
  n=1; for G in "$G1" "$G2" "$G3" "$G4"; do echo "$T pn_${T}_single_g${n} --admit_budget_ms 92 --admit_rule single --ready_model timed --arms $G" >> "$K"; n=$((n+1)); done
done
xargs -P 5 -I{} bash -c 'run_one "{}"' < "$J"
xargs -P "$PAR" -I{} bash -c 'run_one "{}"' < "$K"
"$PY" alt_rows.py "$OUT/frozen2a_alt_pneuma_rows.csv" "$OUT"/pn_*.json | tail -1
echo "[pneuma] DONE $(date '+%F %T')" | tee "$OUT/_done_pneuma"
