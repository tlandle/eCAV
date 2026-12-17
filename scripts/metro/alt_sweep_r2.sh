#!/bin/bash
# Round 2 of the alternative-policy replay (engine with one-shot preparation,
# immediate reactive inference, timed source retention with forwarded detections
# and capacity-aware activation). Six Athens-extension densities (seed 1) and the
# five pNEUMA slots. CPU only, niced. Stage 1 repeats the identity gate on the
# edited engine (deployed row, all six densities and the pNEUMA 09:00 slot).
MAIN=/home/atlas/TrafficSimulator_eCloud/ecloudsim_distributed_sandbox
EXT=$MAIN/evaluation_outputs/metro/ext; OUT=$MAIN/evaluation_outputs/metro/alt; DATA=/home/atlas/datasets/pneuma/extract/pNEUMA_dataset
COSTS=$MAIN/evaluation_outputs/metro_microbench/microbench_merged_v2.json
NETX=$EXT/athens_w3.net.xml; NETP=$MAIN/evaluation_outputs/metro/pneuma_net/athens_pneuma_pad50.net.xml
PY=/home/atlas/anaconda3/envs/metro_env/bin/python; export PYTHONHASHSEED=0
PAR=${1:-6}; cd "$MAIN/scripts/metro" || exit 1
echo "[r2] $(date '+%F %T') engine $(md5sum metro_replay_alt.py | cut -c1-8) par $PAR"
run_one() { set -- $1; T=$1; N=$2; O=$3; shift 3
  [ -f "$OUT/$O.json" ] && { echo "[skip] $O"; return; }
  /usr/bin/time -f "wall_s=%e maxrss_kB=%M" nice -n 19 "$PY" metro_replay_alt.py --trace "$T" --net "$N" --out "$OUT/$O.json" --costs "$COSTS" --charge marginal --cache_dir "$OUT/cache" "$@" > "$OUT/$O.log" 2>&1
  echo "[done rc=$?] $(date '+%T') $O $(tail -1 "$OUT/$O.log")"
}
export -f run_one; export OUT COSTS PY
TR="ext_L106_t3623_s1 ext_L106_t3200_s1 ext_L106_t1600_s1 ext_L106_t800_s1 ext_L106_t400_s1 ext_L106_t200_s1"
SLOTS="0900_0930 0830_0900 0930_1000 1000_1030 1030_1100"
J=$OUT/_jobs_r2_id.txt; : > "$J"
for T in $TR; do echo "$EXT/$T.fcd.xml $NETX id2_${T}_deployed --admit_budget_ms 92 --admit_rule deployed --ready_model landed" >> "$J"; done
echo "$DATA/20181024_dX_0900_0930.csv $NETP id2_pneuma_0900_deployed --admit_budget_ms 92 --admit_rule deployed --ready_model landed" >> "$J"
xargs -P "$PAR" -I{} bash -c 'run_one "{}"' < "$J"
FAIL=0
for T in $TR; do R=$("$PY" alt_identity.py "$EXT/replay_${T}_deployed.json" "$OUT/id2_${T}_deployed.json" | head -1); echo "[identity] $T: $R"; case "$R" in *" 0 differ"*) ;; *) FAIL=1;; esac; done
R=$("$PY" alt_identity.py "$MAIN/evaluation_outputs/metro/pneuma_0900_replay_deployed.json" "$OUT/id2_pneuma_0900_deployed.json" | head -1); echo "[identity] pneuma 0900: $R"; case "$R" in *" 0 differ"*) ;; *) FAIL=1;; esac
[ $FAIL -ne 0 ] && { echo "[r2] IDENTITY FAILED, stopping"; exit 2; }
A="warm,warmr,oneshot,oneshot:2,reactive,reactive:1,retaint:0.4,retaint:0.8,retaint:2,warmra,warmra:2,dselra,dsel,delta_state,delta_state:5,delta_state:10,delta_state:40,delta_state:80,retain:20"
H="retaint:2,retaint:5"
J=$OUT/_jobs_r2.txt; : > "$J"
for T in $TR; do F="$EXT/$T.fcd.xml $NETX"
  for rule in deployed single; do echo "$F r2_${T}_${rule} --admit_budget_ms 92 --admit_rule $rule --ready_model timed --arms $A" >> "$J"; done
  for cs in 1.5 2; do echo "$F r2_${T}_cs${cs} --admit_budget_ms 92 --admit_rule deployed --ready_model timed --cost_scale $cs --arms $A" >> "$J"; done
  for xf in 100 200; do echo "$F r2_${T}_xf${xf} --admit_budget_ms 92 --admit_rule deployed --ready_model timed --xfer_ms $xf --arms $A" >> "$J"; done
  echo "$F r2_${T}_hold --admit_budget_ms 92 --admit_rule deployed --ready_model timed --retaint_hold 1 --arms $H" >> "$J"
done
for S in $SLOTS; do F="$DATA/20181024_dX_$S.csv $NETP"
  for rule in deployed single; do echo "$F r2_pn_${S}_${rule} --admit_budget_ms 92 --admit_rule $rule --ready_model timed --arms $A" >> "$J"; done
  echo "$F r2_pn_${S}_hold --admit_budget_ms 92 --admit_rule deployed --ready_model timed --retaint_hold 1 --arms $H" >> "$J"
done
xargs -P "$PAR" -I{} bash -c 'run_one "{}"' < "$J"
"$PY" alt_rows.py "$OUT/frozen2a_alt_r2_rows.csv" "$OUT"/r2_*.json | tail -1
echo "[r2] DONE $(date '+%F %T')" | tee "$OUT/_done_r2"
