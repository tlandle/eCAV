#!/bin/bash
set +u
# BRANCHING-JUNCTION HARNESS, any host (MAIN, WT, SP, CARLA_ROOT, CONDA_SH, CONDA_ENV, LOCK from the
# environment; atlas values are the defaults), gates recorded in <outdir>/_gates.txt and not fatal.
# branch_any8.sh (2026-12-22): as branch_any7.sh with more arms and a check of the arm names.
#   prox<D>     proximity trigger: the record goes to the exit named by the constant-velocity projection
#               when the actor is within D metres of that exit's locale (TRIGGER_MODE=band BAND_W_M=D).
#   proxall<D>  the same trigger, the record goes to every candidate exit (REPLICATE_ALL=1).
#   retain      the khonsu arm with source retention after the crossing (RETAIN_PERIOD_S, default 0.2 s;
#               needs a variant whose runner has it, branching_jrsu_ret or later).
#   obsretain   the observe arm with source retention.
# An arm name that arm_env does not know stops the launcher before the lock is taken.
# BASE_OVERLAY_PATH: the overlay installed as edge_manager_pluggable_base.py (default
# code_overlay/pluggable_base_wired.py, the file every earlier launcher installs).
# branch_any7.sh (2026-12-21): as branch_any6.sh with one more arm, cold: the trigger of the cv arm
# fires and no record is transferred (MIGRATION_MODE=cold, which also has no handoff at the crossing),
# so the destination builds its track of the actor from its own perception after the crossing.
# branch_any6.sh (2026-12-21): as branch_any5.sh with one more arm, observe: the mtr trigger with a
# threshold no probability reaches (MTR_THETA=2), so the run hands off only at the crossing and the
# destination rows and the perceived kinematics are logged at every lead.
# branch_any5.sh (2026-12-20): as branch_any4.sh with AGENTSET_ISOLATE and ISOLATE_CAP taken from the
# environment (defaults cap and 1, the values branch_any4.sh fixes), for the diagnostic that gives every
# selected track its own model call.
# branch_any4.sh (2026-12-20): as branch_any3.sh with the per-run wall-clock limit taken from RUN_TIMEOUT_S
# (default 900 s). With the junction sensor and real perception a run that reaches the 1100-step cap takes
# about 1000 s on cetus (three-exit site, exit locale_branch_17: 5 of 6 arms of seed 3 ended at the 900 s
# limit near tick 1000 without a run row).
# branch_any3.sh (2026-12-19): as branch_any2.sh (EDGE_OVERLAY_PATH, the edge-manager overlay by path), and a run
# without RUNROW or READYROW is recorded in <outdir>/_failed.txt and does not stop the block.
# Sibling of atlas_branch_dec.sh; otherwise identical. (atlas_branch.sh lineage, 2026-12-16): overlay
# sources come from the repo's code_overlay/ (the September scratchpad is gone), the
# predictor overlay is chosen by path (PRED_OVERLAY_PATH, default code_overlay/
# mtr_edge_predictor_1m.py), and outputs go to idfix_wt/evaluation_outputs/${OUTTAG}_<site>.
# Sites k2/k3/k4 (scripts/branching/branching_sites.json), six placement arms,
# seed-major. Same central lock as the campaign runners (queues behind them).
# Env: SITES (default "k2 k3 k4"), SEEDS (1..10), ARMS, ONCOMING_SPEED (8 at EVERY site:
#      the degree sweep varies k only; 8 keeps the 2 s history window on the k4 straight),
#      SMOKE=1 -> k3, seed 1, arms "oracle khonsu replicate".
MAIN=${MAIN:-/home/atlas/TrafficSimulator_eCloud/ecloudsim_distributed_sandbox}
WT=${WT:-$MAIN/idfix_wt}
SP=${SP:-$MAIN/code_overlay}
PRED_OVERLAY_PATH=${PRED_OVERLAY_PATH:-$SP/mtr_edge_predictor_1m.py}
OUTTAG=${OUTTAG:-branch_2a}
BR=${BR:-$MAIN/scripts/branching}
CARLA_ROOT=${CARLA_ROOT:-/home/atlas/carla-0.9.15}
CONDA_SH=${CONDA_SH:-/home/atlas/anaconda3/etc/profile.d/conda.sh}
CONDA_ENV=${CONDA_ENV:-opencda310}
LOCK=${LOCK:-/tmp/atlas_1l_central.lock}
SITES=${SITES:-"k2 k3 k4"}
SEEDS=${SEEDS:-"1 2 3 4 5 6 7 8 9 10"}
ARMS=${ARMS:-"khonsu oracle cv top1 edgewarp replicate"}
if [ "${SMOKE:-0}" = "1" ]; then SITES=${SITES:-k3}; SITES="k3"; SEEDS="1"; ARMS="oracle khonsu replicate"; fi
for _a in $ARMS; do case "$_a" in
    khonsu|oracle|cv|top1|edgewarp|replicate|observe|cold|retain|obsretain|prox[0-9]*|proxall[0-9]*) ;;
    *) echo "[branch] ABORT unknown arm '$_a'"; exit 1 ;;
  esac; done
exec 9>"$LOCK"
flock -w 172800 9 || { echo "[branch] lock wait timed out"; exit 1; }
echo "[branch] predictor overlay $PRED_OVERLAY_PATH md5 $(md5sum "$PRED_OVERLAY_PATH" | cut -c1-8) outtag $OUTTAG"
echo "[branch] edge manager overlay ${EDGE_OVERLAY_PATH:-$SP/edge_manager_merged_1l_epoch.py} md5 $(md5sum "${EDGE_OVERLAY_PATH:-$SP/edge_manager_merged_1l_epoch.py}" | cut -c1-8) sites dir $BR"
echo "[branch] base overlay ${BASE_OVERLAY_PATH:-$SP/pluggable_base_wired.py} md5 $(md5sum "${BASE_OVERLAY_PATH:-$SP/pluggable_base_wired.py}" | cut -c1-8)"
echo "[branch] lock acquired $(date +%H:%M:%S) sites='$SITES' seeds='$SEEDS' arms='$ARMS' smoke=${SMOKE:-0}"
cd "$WT" || exit 1
pkill -9 -f "CarlaUE4" 2>/dev/null; sleep 3
source "$CONDA_SH" && conda activate "$CONDA_ENV"
export PYTHONPATH=$CARLA_ROOT/PythonAPI/carla:${PYTHONPATH:-}
[ "$(git rev-parse --short HEAD | cut -c1-8)" = "71c9f37e" ] || { echo "ABORT not freeze base"; exit 1; }
# campaign overlay (identical predictor/tracker/edge build as freeze-1p) + branching files
COMMON=(
  "ecav/core/application/edge/edge_manager/edge_manager_pluggable_base.py|${BASE_OVERLAY_PATH:-$SP/pluggable_base_wired.py}"
  "ecav/core/tracking/mamba3dmot/wrapper.py|$SP/wrapper_wired.py"
  "ecav/core/tracking/mamba3dmot/tracker.py|$SP/tracker_wired.py"
  "ecav/core/tracking/mamba3dmot/tracklet.py|$SP/tracklet_1l.py"
  "ecav/core/application/edge/migration/factories.py|$SP/factories_1l.py"
  "ecav/core/application/edge/migration/payload.py|$SP/payload_wired.py"
  "ecav/core/application/edge/migration/daemon.py|$BR/daemon_branch.py"
  "ecav/core/plan/behavior_agent.py|$SP/behavior_agent_1m.py"
  "ecav/core/application/edge/edge_manager/edge_manager_worldfusion_ab3dmot_linear_predictor.py|${EDGE_OVERLAY_PATH:-$SP/edge_manager_merged_1l_epoch.py}"
  "ecav/core/prediction/mtr_edge_predictor.py|$PRED_OVERLAY_PATH"
  "ecav/scenario_testing/utils/sim_api.py|$BR/sim_api_branch.py"
)
NEWF=(
  "ecav/scenario_testing/scenarios/scenario_1_branch.py|$BR/scenario_1_branch.py"
  "ecav/scenario_testing/scenarios/branching_sites.json|$BR/branching_sites.json"
)
for k in k2 k3 k4; do
  NEWF+=("ecav/scenario_testing/openscenario_1_branch_${k}.py|$BR/runner_branch.py")
  NEWF+=("ecav/scenario_testing/config_yaml/openscenario_1_branch_${k}.yaml|$BR/openscenario_1_branch_${k}.yaml")
  NEWF+=("ecav/scenario_testing/scenarios/scenario_1_branch_${k}.xml|$BR/scenario_1_branch_${k}.xml")
done
DESTS=()
_backup () { local i=0; for p in "${COMMON[@]}"; do d=${p%%|*}; cp "$d" "/tmp/br_${i}.bak"; DESTS+=("$d"); i=$((i+1)); done; }
restore () { local i=0; for p in "${COMMON[@]}"; do d=${p%%|*}; cp "/tmp/br_${i}.bak" "$d"; i=$((i+1)); done
  git checkout -q "${DESTS[@]}" 2>/dev/null
  for p in "${NEWF[@]}"; do rm -f "${p%%|*}"; done
  pkill -9 -f "CarlaUE4/Binaries" 2>/dev/null; }
trap restore EXIT
_backup
for p in "${COMMON[@]}" "${NEWF[@]}"; do d=${p%%|*}; s=${p##*|}; [ -f "$s" ] || { echo "ABORT missing overlay source $s"; exit 1; }; cp "$s" "$d"; done
grep -q "AGENTSET_ISOLATE" ecav/core/prediction/mtr_edge_predictor.py || { echo "ABORT cap predictor not applied"; exit 1; }
grep -q "member_vehicles" ecav/scenario_testing/utils/sim_api.py || { echo "ABORT sim_api overlay not applied"; exit 1; }
grep -q "payload_hash" ecav/core/application/edge/migration/daemon.py || { echo "ABORT daemon hash not applied"; exit 1; }
git fetch origin develop -q 2>/dev/null || true
git checkout origin/develop -- scripts/verify_models.sh scripts/models.manifest 2>/dev/null || true
bash scripts/verify_models.sh "$(pwd)" || { echo "ABORT: model artefacts differ from manifest"; exit 1; }
carla_restart () { pkill -9 -f "CarlaUE4/Binaries" 2>/dev/null; sleep 6; ( cd "$CARLA_ROOT" && setsid nohup ./CarlaUE4.sh -RenderOffScreen >/dev/null 2>&1 9>&- & ); sleep 55; }
_degenerate () { local lg="$1"
  grep -q "is not found in your CARLA repo\|has no attribute 'world'" "$lg" 2>/dev/null && return 0
  grep -q "\[HEROROW\]" "$lg" 2>/dev/null || return 0
  return 1; }
branches_of () { python3 -c "import json,sys; s=json.load(open('$BR/branching_sites.json'))['$1']; print(' '.join(l['id'] for l in s['locales'] if l['id'].startswith('locale_branch_')))"; }
run () { local site="$1" tag="$2"; shift 2; local R="$WT/evaluation_outputs/${OUTTAG}_${site}"; mkdir -p "$R"; local log="$R/${tag}.log"
  if [ -f "$log" ] && grep -q RUNROW "$log" 2>/dev/null && grep -q "\[READYROW\]" "$log" 2>/dev/null && ! _degenerate "$log"; then echo "[skip] $tag"; return; fi
  local attempt
  for attempt in 1 2; do
    carla_restart; echo "[$(date +%H:%M:%S)] $site $tag attempt $attempt : $@"
    echo "[LAUNCHENV] defaults(ONCOMING_SPEED=${ONCOMING_SPEED:-8} TRIGGER_DIST=300 AGENTSET_ISOLATE=${AGENTSET_ISOLATE:-cap} ISOLATE_CAP=${ISOLATE_CAP:-1}) then $@" > "$log"
    ( env ONCOMING_SPEED=${ONCOMING_SPEED:-8} TRIGGER_DIST=300 AGENTSET_ISOLATE=${AGENTSET_ISOLATE:-cap} ISOLATE_CAP=${ISOLATE_CAP:-1} \
          BRANCH_SITE=$site BRANCH_SITES_JSON=ecav/scenario_testing/scenarios/branching_sites.json "$@" \
          EVAL_TAG=${EVAL_TAG:-khonsu-eval-$OUTTAG} timeout -k 30 ${RUN_TIMEOUT_S:-900} python ecav.py -t openscenario_1_branch_${site} --apply_ml >> "$log" 2>&1 ) || true
    _degenerate "$log" || break
    echo "[retry] $tag degenerate (startup transient)"
  done
  # branch_any3.sh: a run without RUNROW or READYROW is recorded and the block continues
  # (a collision that wedges the actor keeps the scenario from ending until the 900 s limit;
  # stopping there left a host idle). The log stays; a relaunch retries the run.
  grep -q RUNROW "$log" 2>/dev/null || { echo "[NO RUNROW] $tag after $attempt attempts; recorded, continuing"
    echo "$tag no_runrow ticks=$(grep -c 'World tick completion' "$log") collision_warnings=$(grep -c 'WARNING - Collision' "$log") $(date '+%F %T')" >> "$R/_failed.txt"; return; }
  grep -q "\[READYROW\]" "$log" 2>/dev/null || { echo "[NO READYROW] $tag (actor never resolved); recorded, continuing"
    echo "$tag no_readyrow ticks=$(grep -c 'World tick completion' "$log") collision_warnings=$(grep -c 'WARNING - Collision' "$log") $(date '+%F %T')" >> "$R/_failed.txt"; return; }
  # mode-diversity + trigger-fire gates (paper side 2026-09-13): the MTR trigger cannot fire under mode collapse
  # gates recorded, not fatal (Dec 16): every khonsu/top1 run gets one line in _gates.txt
  case "$tag" in *_khonsu_*|*_top1_*|*_retain_*)
    local fired=no; grep -q "\[FIREROW\].*rule=\(theta\|top1\)" "$log" 2>/dev/null && fired=yes
    echo "$tag trigger_fired=$fired diversity=\"$(python3 "$MAIN/scripts/diag/check_mode_diversity.py" "$log" 2>&1 | tail -1)\"" >> "$R/_gates.txt" ;;
  esac; }
arm_env () { case "$1" in
    khonsu)    echo "MIGRATION_MODE=warm TRIGGER_MODE=mtr" ;;
    oracle)    echo "MIGRATION_MODE=warm TRIGGER_MODE=oracle" ;;
    cv)        echo "MIGRATION_MODE=warm TRIGGER_MODE=computed" ;;
    top1)      echo "MIGRATION_MODE=warm TRIGGER_MODE=mtr MTR_TOP1=1" ;;
    edgewarp)  echo "MIGRATION_MODE=edgewarp_full" ;;
    replicate) echo "MIGRATION_MODE=warm TRIGGER_MODE=computed REPLICATE_ALL=1" ;;
    observe)   echo "MIGRATION_MODE=warm TRIGGER_MODE=mtr MTR_THETA=2" ;;
    cold)      echo "MIGRATION_MODE=cold TRIGGER_MODE=computed" ;;
    proxall[0-9]*) echo "MIGRATION_MODE=warm TRIGGER_MODE=band BAND_W_M=${1#proxall} REPLICATE_ALL=1" ;;
    prox[0-9]*)    echo "MIGRATION_MODE=warm TRIGGER_MODE=band BAND_W_M=${1#prox}" ;;
    retain)    echo "MIGRATION_MODE=warm TRIGGER_MODE=mtr RETAIN_PERIOD_S=${RETAIN_ARM_PERIOD_S:-0.2}" ;;
    obsretain) echo "MIGRATION_MODE=warm TRIGGER_MODE=mtr MTR_THETA=2 RETAIN_PERIOD_S=${RETAIN_ARM_PERIOD_S:-0.2}" ;;
  esac; }
# seed-major across sites: seed s takes branch (s mod k) at every site, so an
# interrupted grid is a complete-but-coarse figure at every k.
for s in $SEEDS; do for site in $SITES; do
  read -ra BRS <<< "$(branches_of $site)"; k=${#BRS[@]}; taken=${BRS[$(( (s - 1) % k ))]}
  for md in $ARMS; do
    run "$site" "br_${site}_${md}_s${s}" $(arm_env $md) KHONSU_SEED=$s BRANCH_TAKEN=$taken
  done
done; done
pkill -9 -f "CarlaUE4/Binaries" 2>/dev/null
for site in $SITES; do echo "BRANCH sites='$SITES' seeds='$SEEDS' arms='$ARMS' $(date +%H:%M:%S)" > "$WT/evaluation_outputs/${OUTTAG}_${site}/_branch_done"; done
echo "[branch] DONE $(date +%H:%M:%S)"
