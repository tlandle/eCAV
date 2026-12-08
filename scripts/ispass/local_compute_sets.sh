#!/usr/bin/env bash
# Dec 7 night: local computation timing of a vehicle's perception (branch local-compute-timing).
# Open junction, one vehicle with camera and LiDAR, the settings of ispass_svs and ispass_svsh (Section VII-A):
# 56, 65 and 77 km/h, 640 by 480 (l) and 1280 by 960 with the 1280 detector input (h), 10 runs per cell.
#   local_compute_sets.sh measured ["l h"]   cells u (option unset: perception completes within its tick) and m (measured processing
#                          time of each detection call placed in simulated time)
#   local_compute_sets.sh fixed ["l h"]      cells u, f50, f100, f200 (configured delay in ms)
# The second argument limits the resolutions. A cell that exists under its stamp is not run again (resume of
# test_runner), so a second call on one host reuses the u cells of the first.
# Stamps ispass_lc<l|h>_<cell>_v<speed>. Order of the run:
#   1. check: ground truth in view at 56 km/h, option unset and 0 ms, one run each (ispass_lcchk_*). The vehicle's
#      trajectory with 0 ms must equal the trajectory with the option unset (within 0.01 m, same outcome, same tick
#      of the first predicted collision), otherwise the chain ends.
#   2. gate: one run per cell (ispass_lcg<l|h>_<cell>_v<speed>). The full set starts only when every run finished
#      without an exception and every timed run recorded its detection calls.
#   3. full: 10 runs per cell.
MODE=${1:?measured|fixed}; RES=${2:-l h}
cd "$(dirname "$0")/../.." || exit 1
PY="${PY:-$HOME/anaconda3/envs/opencda310/bin/python}"
if pgrep -f "^$PY test_runner.py" >/dev/null || pgrep -f "^$HOME/carla-0.9.15/CarlaUE4/Binaries/Linux/CarlaUE4-Linux-Shipping" >/dev/null; then echo "a runner or the simulator is active, abort"; exit 1; fi
case $MODE in measured) CELLS="u m"; SPEEDS="70 80 60" ;; fixed) CELLS="u f100 f200 f50"; SPEEDS="60 70 80" ;; *) echo "unknown mode"; exit 2 ;; esac
mkdir -p tmp
echo "$(date '+%F %T') lct $MODE ($RES) start, vehicle_manager $(md5sum ecav/core/common/vehicle_manager.py | cut -c1-12), local_compute $(md5sum ecav/core/common/local_compute.py | cut -c1-12)"
export BEHAVIOR_EXTRA="footprint_offset_m=1.5" ECAV_GT_SPEED_RETRIEVE=0
O="LIDAR_Z=2.4 REAR_CAM_X=-2.5 EGO_Y=-90 SYNC_LAUNCH=13.4 TTA=3.72 LEAD_JITTER=0.15 FOV=100 TRACE=1 COLUMN_TRACE=1"
R=experiment_results/scp_column
cell() {  # stage stamp speed resolution cell arm
  local x=()
  [ "$4" = h ] && x+=("CAM_RES=1280 960" "DET_SIZE=1280")
  case $5 in u) ;; m) x+=("LOCAL_COMPUTE=measured") ;; f*) x+=("LOCAL_COMPUTE=${5#f}") ;; esac
  env $O REPS=10 GATE_REPS=1 EXTRA_ENV="ECAV_GT_SPEED_RETRIEVE=0" STAMP=$2 SPEED=$3 NS="1" ARMS="$6" "${x[@]}" scripts/ispass/column_sweep.sh $1; }
# 1. check
cell gate ispass_lcchk_u 60 l u gt_vis
cell gate ispass_lcchk_f0 60 l f0 gt_vis
$PY scripts/ispass/local_compute_reduce.py --root $R ispass_lcchk_u_gt_vis_n1 ispass_lcchk_f0_gt_vis_n1 --ref ispass_lcchk_u_gt_vis_n1 --json tmp/lcchk_$MODE.json | cut -c1-260
ok=$($PY -c "
import json; d = json.load(open('tmp/lcchk_$MODE.json')); a = d['ispass_lcchk_u_gt_vis_n1']; b = d['ispass_lcchk_f0_gt_vis_n1']
print(int(len(a) == 1 and len(b) == 1 and not a[0]['error'] and not b[0]['error'] and (b[0].get('max_diff_to_ref_m') is not None) and b[0]['max_diff_to_ref_m'] <= 0.01 and a[0]['collided'] == b[0]['collided'] and a[0]['hazard_tick'] == b[0]['hazard_tick']))")
echo "$(date '+%F %T') check end, zero delay equals the unset option: $ok"
[ "$ok" = 1 ] || { echo "$(date '+%F %T') check failed, abort"; exit 1; }
# 2. gate
names=""
for s in $SPEEDS; do for r in $RES; do for c in $CELLS; do cell gate ispass_lcg${r}_${c}_v$s $s $r $c onboard; names="$names ispass_lcg${r}_${c}_v${s}_onboard_n1"; done; done; done
$PY scripts/ispass/local_compute_reduce.py --root $R $names --json tmp/lcg_${MODE}_${RES// /}.json | cut -c1-230
ok=$($PY -c "
import json; d = json.load(open('tmp/lcg_${MODE}_${RES// /}.json')); bad = 0
for k, v in d.items():
    timed = '_u_' not in k
    if len(v) != 1 or v[0]['error'] or (timed and not v[0]['calls']) or v[0]['launch'] is None: bad += 1
print(bad)")
echo "$(date '+%F %T') gate end, cells not valid: $ok"
[ "$ok" = 0 ] || { echo "$(date '+%F %T') gate not valid, abort"; exit 1; }
# 3. full
for s in $SPEEDS; do for r in $RES; do for c in $CELLS; do cell full ispass_lc${r}_${c}_v$s $s $r $c onboard; done; done
  echo "$(date '+%F %T') speed $s end"; done
echo "$(date '+%F %T') lct $MODE ($RES) end"
