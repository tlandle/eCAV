#!/bin/bash
# Alternative-policy replay sweep on the landed 106-locale Athens extension traces
# (six densities, seed 1). CPU only.
#   stage 1  identity gate: the five landed arms under --ready_model landed, three
#            admission rows per trace, compared value by value with the landed JSONs.
#            Any difference stops the script.
#   stage 2  alternatives (timed readiness): Khonsu lead sweep with and without
#            revision, proximity trigger distance sweep, speed-scaled band,
#            replication bands, state replication with selective prediction,
#            source retention, history at crossing. Deployed and K=16 rows.
#   stage 3  contention: per-operation cost scale, base pass time, transfer time.
# Usage: alt_sweep.sh [PAR]   Log: evaluation_outputs/metro/alt/alt_sweep.log
MAIN=/home/atlas/TrafficSimulator_eCloud/ecloudsim_distributed_sandbox
EXT=$MAIN/evaluation_outputs/metro/ext; OUT=$MAIN/evaluation_outputs/metro/alt; mkdir -p "$OUT/cache"
COSTS=$MAIN/evaluation_outputs/metro_microbench/microbench_merged_v2.json; NET=$EXT/athens_w3.net.xml
PY=/home/atlas/anaconda3/envs/metro_env/bin/python
export PYTHONHASHSEED=0
PAR=${1:-20}
cd "$MAIN/scripts/metro" || exit 1
ENG=$(md5sum metro_replay_alt.py | cut -c1-8)
echo "[alt-sweep] $(date '+%F %T') engine $ENG par $PAR"
run_one() { set -- $1; T=$1; O=$2; shift 2
  [ -f "$OUT/$O.json" ] && { echo "[skip] $O"; return; }
  /usr/bin/time -f "wall_s=%e maxrss_kB=%M" "$PY" metro_replay_alt.py --trace "$EXT/$T.fcd.xml" --net "$NET" --out "$OUT/$O.json" --costs "$COSTS" --charge marginal --cache_dir "$OUT/cache" "$@" > "$OUT/$O.log" 2>&1
  echo "[done rc=$?] $(date '+%T') $O $(tail -1 "$OUT/$O.log")"
}
export -f run_one; export OUT EXT NET COSTS PY
TRACES="ext_L106_t200_s1 ext_L106_t400_s1 ext_L106_t800_s1 ext_L106_t1600_s1 ext_L106_t3200_s1 ext_L106_t3623_s1"
# ---- stage 1: identity (deployed first, it also writes the trace caches)
J=$OUT/_jobs_s1a.txt; : > "$J"
for T in $TRACES; do echo "$T id_${T}_deployed --admit_budget_ms 92 --admit_rule deployed --ready_model landed" >> "$J"; done
xargs -P 6 -I{} bash -c 'run_one "{}"' < "$J"
J=$OUT/_jobs_s1b.txt; : > "$J"
for T in $TRACES; do
  echo "$T id_${T}_single --admit_budget_ms 92 --admit_rule single --ready_model landed" >> "$J"
  echo "$T id_${T}_none --admit_budget_ms 0 --admit_rule single --ready_model landed" >> "$J"
done
xargs -P 12 -I{} bash -c 'run_one "{}"' < "$J"
FAIL=0
for T in $TRACES; do for r in deployed single none; do
  R=$("$PY" alt_identity.py "$EXT/replay_${T}_${r}.json" "$OUT/id_${T}_${r}.json" | head -3 | tr '\n' ' ')
  echo "[identity] $T $r: $R"; case "$R" in *" 0 differ"*) ;; *) FAIL=1;; esac
done; done
if [ $FAIL -ne 0 ]; then echo "[alt-sweep] IDENTITY FAILED, stopping $(date '+%F %T')"; exit 2; fi
echo "[alt-sweep] identity passed on 18 replays $(date '+%F %T')"
# ---- stage 2: alternatives
G1="warm,warm:0.6,warm:1.5,warm:2,warm:3,warm:4,warmr,warmr:2,warmr:3,warmr:4"
G2="prox:5,prox:10,prox:15,prox:20,prox:30,prox:50,prox:75,prox:100,proxv:1,proxv:2,proxv:3"
G3="delta_state,delta_ready,replall,delta_ready:10,delta_ready:50,delta_state:50"
G4="dsel,dsel:50,dsel:20:2,retain:10,retain:20,retain:40,reactive"
J=$OUT/_jobs_s2.txt; : > "$J"
for T in ext_L106_t3623_s1 ext_L106_t3200_s1 ext_L106_t1600_s1 ext_L106_t800_s1 ext_L106_t400_s1 ext_L106_t200_s1; do
  for rule in deployed single; do n=1
    for G in "$G1" "$G2" "$G3" "$G4"; do
      echo "$T alt_${T}_${rule}_g${n} --admit_budget_ms 92 --admit_rule $rule --ready_model timed --arms $G" >> "$J"; n=$((n+1))
    done
  done
done
xargs -P "$PAR" -I{} bash -c 'run_one "{}"' < "$J"
echo "[alt-sweep] stage 2 done $(date '+%F %T')"
# ---- stage 3: contention (deployed row)
GC="warm,warmr,prox:20,proxv:2,dsel,delta_state,delta_ready,retain:20,reactive"
J=$OUT/_jobs_s3.txt; : > "$J"
for T in ext_L106_t3623_s1 ext_L106_t3200_s1 ext_L106_t1600_s1 ext_L106_t800_s1 ext_L106_t400_s1 ext_L106_t200_s1; do
  for cs in 1.5 2 3 4; do echo "$T con_${T}_cs${cs} --admit_budget_ms 92 --admit_rule deployed --ready_model timed --cost_scale $cs --arms $GC" >> "$J"; done
  for pp in 60 80; do echo "$T con_${T}_pp${pp} --admit_budget_ms 92 --admit_rule deployed --ready_model timed --pre_pred_ms $pp --arms $GC" >> "$J"; done
  for xf in 100 200; do echo "$T con_${T}_xf${xf} --admit_budget_ms 92 --admit_rule deployed --ready_model timed --xfer_ms $xf --arms $GC" >> "$J"; done
done
xargs -P "$PAR" -I{} bash -c 'run_one "{}"' < "$J"
echo "[alt-sweep] stage 3 done $(date '+%F %T')"
"$PY" alt_rows.py "$OUT/frozen2a_alt_rows.csv" "$OUT"/alt_*.json "$OUT"/con_*.json | tail -3
echo "[alt-sweep] DONE $(date '+%F %T')" | tee "$OUT/_done"
