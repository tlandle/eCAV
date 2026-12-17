#!/bin/bash
# More seeds and two denser stress points of the Athens extension, then the
# alternative-policy replay on each new trace. Host-neutral: everything lives
# under $ROOT (scripts/, ext/ with the net, meta/ with the seed-1 meta files,
# costs.json, venv/, out/). CPU only.
#   stage 0  reproduce seed 1 of the 200-track trace and compare the sha256 of its body
#            (from <fcd-export on) with REF_SHA (the atlas file's body). A mismatch stops the script.
#   stage 1  traces: SEEDS x the six seed-1 periods, plus STRESS "label:period"
#            points for STRESS_SEEDS.
#   stage 2  replays (deployed row, timed readiness): four arm groups and two
#            cost scales per trace.
ROOT=${ROOT:-$HOME/khonsu_metro}; PY=$ROOT/venv/bin/python
export SUMO_HOME=$("$PY" -c "import sumo,os;print(os.path.dirname(sumo.__file__))"); export PATH=$ROOT/venv/bin:$SUMO_HOME/bin:$PATH
export PYTHONHASHSEED=0
SEEDS=${SEEDS:-"2 3 4 5"}; STRESS=${STRESS:-"5000:0.0963 6500:0.0740"}; STRESS_SEEDS=${STRESS_SEEDS:-"1 2 3"}
PARGEN=${PARGEN:-10}; PAR=${PAR:-8}
EXT=$ROOT/ext; OUT=$ROOT/out; NET=$EXT/athens_w3.net.xml; COSTS=$ROOT/costs.json
mkdir -p "$OUT/cache"; cd "$ROOT/scripts" || exit 1
echo "[seeds] $(date '+%F %T') host $(hostname) engine $(md5sum metro_replay_alt.py | cut -c1-8) sumo $("$PY" -m pip show eclipse-sumo 2>/dev/null | awk '/^Version/{print $2}')"
gen_one() { set -- $1; [ -f "$EXT/ext_L106_t$1_s$3.fcd.xml" ] && [ -f "$EXT/ext_L106_t$1_s$3.meta.json" ] && { echo "[have] t$1 s$3"; return; }
  "$PY" sumo_seeds.py --net "$NET" --out "$EXT" --label "$1" --period "$2" --seed "$3" 2>&1 | tail -1; }
export -f gen_one; export PY NET EXT
# ---- stage 0
if [ -n "$REF_SHA" ]; then
  P200=$("$PY" -c "import json;print(json.load(open('$ROOT/meta/ext_L106_t200_s1.meta.json'))['period_s'])")
  mkdir -p "$ROOT/repro"; "$PY" sumo_seeds.py --net "$NET" --out "$ROOT/repro" --label 200 --period "$P200" --seed 1 | tail -1
  # body only: SUMO's header comment carries the generation time and file paths
  SHA=$(sed -n '/<fcd-export/,$p' "$ROOT/repro/ext_L106_t200_s1.fcd.xml" | sha256sum | cut -c1-64)
  if [ "$SHA" != "$REF_SHA" ]; then echo "[seeds] REPRODUCTION FAILED: $SHA != $REF_SHA, stopping"; exit 2; fi
  echo "[seeds] seed-1 trace reproduced bit for bit ($SHA)"
fi
# ---- stage 1
J=$OUT/_gen_jobs.txt; : > "$J"
for m in "$ROOT"/meta/ext_L106_t*_s1.meta.json; do
  read -r T PER <<< "$("$PY" -c "import json,sys;j=json.load(open('$m'));print(int(j['target_active']), j['period_s'])")"
  for s in $SEEDS; do echo "$T $PER $s" >> "$J"; done
done
for sp in $STRESS; do for s in $STRESS_SEEDS; do echo "${sp%%:*} ${sp##*:} $s" >> "$J"; done; done
sort -k1,1nr -o "$J" "$J"
echo "[seeds] $(wc -l < "$J") traces to generate, $PARGEN parallel"
xargs -P "$PARGEN" -I{} bash -c 'gen_one "{}"' < "$J"
echo "[seeds] generation done $(date '+%F %T')"; ls "$EXT"/ext_L106_t*_s*.fcd.xml | wc -l
# ---- stage 2
run_one() { set -- $1; T=$1; O=$2; shift 2
  [ -f "$OUT/$O.json" ] && { echo "[skip] $O"; return; }
  /usr/bin/time -f "wall_s=%e maxrss_kB=%M" "$PY" metro_replay_alt.py --trace "$EXT/$T.fcd.xml" --net "$NET" --out "$OUT/$O.json" --costs "$COSTS" --charge marginal --cache_dir "$OUT/cache" "$@" > "$OUT/$O.log" 2>&1
  echo "[done rc=$?] $(date '+%T') $O $(tail -1 "$OUT/$O.log")"
}
export -f run_one; export OUT COSTS
G1="warm,warm:0.6,warm:1.5,warm:2,warm:3,warm:4,warmr,warmr:2,warmr:3,warmr:4"
G2="prox:5,prox:10,prox:15,prox:20,prox:30,prox:50,prox:75,prox:100,proxv:1,proxv:2,proxv:3"
G3="delta_state,delta_ready,replall,delta_ready:10,delta_ready:50,delta_state:50"
G4="dsel,dsel:50,dsel:20:2,retain:10,retain:20,retain:40,reactive"
GC="warm,warmr,prox:20,proxv:2,dsel,delta_state,delta_ready,retain:20,reactive"
J=$OUT/_replay_jobs.txt; : > "$J"
for F in $(ls -S "$EXT"/ext_L106_t*_s*.fcd.xml); do T=$(basename "$F" .fcd.xml)
  n=1; for G in "$G1" "$G2" "$G3" "$G4"; do echo "$T alt_${T}_deployed_g${n} --admit_budget_ms 92 --admit_rule deployed --ready_model timed --arms $G" >> "$J"; n=$((n+1)); done
  for cs in 2 4; do echo "$T con_${T}_cs${cs} --admit_budget_ms 92 --admit_rule deployed --ready_model timed --cost_scale $cs --arms $GC" >> "$J"; done
done
echo "[seeds] $(wc -l < "$J") replay jobs, $PAR parallel"
xargs -P "$PAR" -I{} bash -c 'run_one "{}"' < "$J"
"$PY" alt_rows.py "$OUT/frozen2a_alt_seed_rows.csv" "$OUT"/alt_*.json "$OUT"/con_*.json | tail -1
echo "[seeds] DONE $(date '+%F %T')" | tee "$OUT/_done"
