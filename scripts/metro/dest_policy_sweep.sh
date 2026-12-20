#!/bin/bash
# Destination selection by trace-computable policies (dest_policy_accuracy.py) on the
# five pNEUMA slots (tiles 150, 300, 600 m) and the SUMO Athens extension densities
# (tile 300 m, seed 1). CPU only; reads the trace caches of the alternative-policy
# replay. Output evaluation_outputs/metro/destpol/*.json.
MAIN=/home/atlas/TrafficSimulator_eCloud/ecloudsim_distributed_sandbox
OUT=$MAIN/evaluation_outputs/metro/destpol; CACHE=$MAIN/evaluation_outputs/metro/alt/cache
DATA=/home/atlas/datasets/pneuma/extract/pNEUMA_dataset
PNET=$MAIN/evaluation_outputs/metro/pneuma_net/athens_pneuma_pad50.net.xml
XNET=$MAIN/evaluation_outputs/metro/ext/athens_w3.net.xml
PY=/home/atlas/anaconda3/envs/metro_env/bin/python; export PYTHONHASHSEED=0
LEADS=0.4,0.6,1.0,1.4,1.6,2.0,2.4,2.6
PAR=${1:-6}; mkdir -p "$OUT"; cd "$MAIN/scripts/metro" || exit 1
J=$OUT/_jobs.txt; : > "$J"
for T in 0830_0900 0900_0930 0930_1000 1000_1030 1030_1100; do for tile in 150 300 600; do
  echo "$PNET $DATA/20181024_dX_$T.csv $tile pn_${T}_tile$tile" >> "$J"; done; done
for D in t200 t1600 t3200 t3623; do echo "$XNET $MAIN/evaluation_outputs/metro/ext/ext_L106_${D}_s1.fcd.xml 300 ext_${D}_s1_tile300" >> "$J"; done
run_one() { set -- $1
  "$PY" dest_policy_accuracy.py --net "$1" --trace "$2" --tile "$3" --cache_dir "$CACHE" --leads "$LEADS" --out "$OUT/$4.json" > "$OUT/$4.log" 2>&1
  echo "[done rc=$?] $(date '+%T') $4"; }
export -f run_one; export OUT CACHE PY LEADS
xargs -a "$J" -d '\n' -P "$PAR" -I{} bash -c 'run_one "{}"'
echo "[destpol] $(date '+%F %T') done: $(ls "$OUT"/*.json | wc -l) outputs"
