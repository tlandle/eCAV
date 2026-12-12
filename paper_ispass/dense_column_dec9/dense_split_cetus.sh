#!/usr/bin/env bash
# dense_split_cetus.sh "<repetitions>": cetus, Dec 10. Two more sharing arms of the dense column study, with the
# launcher, code state and settings of the set that ended on Dec 9 on this host (tmp/dense_full_cell.sh). The timed
# sharing arm of that set (ispass_dnjt) applies measured execution time, service occupancy and the radio table
# together. These arms apply them apart:
#   ispass_dnjc  camera and LiDAR, sharing through the edge with measured execution time and service occupancy,
#                ideal radio (scenario files scp_densec_<N>ego.yaml, results under scp_densec)
#   ispass_dnjr  camera and LiDAR, sharing through the edge with the radio delay of the ns-3 table for uplink and
#                downlink, no execution time (scenario files scp_denser_<N>ego.yaml, results under scp_denser)
# Per repetition: 8 vehicles (cars for vehicles 0 and 7, 600 ticks), then 16 vehicles (cars for vehicles 0 and 12,
# 700 ticks). Completed runs are kept, so the first call with "1" is the gate and the second call continues.
cd "$(dirname "$0")/.."
PY=$HOME/anaconda3/envs/opencda310/bin/python
export BEHAVIOR_EXTRA="footprint_offset_m=1.5 destination_push=0" ECAV_GT_SPEED_RETRIEVE=0
col() { local targets=$1; shift; env LIDAR_Z=2.4 REAR_CAM_X=-2.5 EGO_Y=-30 SYNC_LAUNCH=13.4 TTA=3.72 LEAD_JITTER=0.15 FOV=100 TRACE=1 COLUMN_TRACE=1 FOLLOW_GAP=0.8 OCCLUDERS=1 \
        EXTRA_ENV="COLUMN_INITIAL_SPEED_MPS=15.6 COLUMN_SPEED_HOLD_TICKS=60 ECAV_GT_SPEED_RETRIEVE=0 CROSS_STREAM_TARGETS=$targets CROSS_STREAM_REMOVE_S=5 CROSS_STREAM_COLOR=137,0,0 CONTACT_LOG=1" \
        SCEN=scp_dense SPEED=60 DRIVE_DIST=2000 "$@" scripts/ispass/column_sweep.sh gate; }
reps=${1:?repetitions}
echo "$(date '+%F %T') dense split arms start, repetitions: $reps"
for r in $reps; do
  for cell in "8 0,7 600" "16 0,12 700"; do
    set -- $cell; n=$1; targets=$2; steps=$3
    col $targets GATE_REPS=$r NS=$n MAX_STEP=$steps STAMP=ispass_dnjc ARMS="onboard" LOSS=0 LATENCY=0 SCEN=scp_densec
    col $targets GATE_REPS=$r NS=$n MAX_STEP=$steps STAMP=ispass_dnjr ARMS="onboard" LOSS=0 LATENCY=0 SCEN=scp_denser
    echo "$(date '+%F %T') $n vehicles: repetition $r of both arms done"
    $PY scripts/ispass/dense_reduce.py --root experiment_results/scp_densec ispass_dnjc_onboard_n$n --json tmp/dnjc_n$n.json | cut -c1-330
    $PY scripts/ispass/dense_reduce.py --root experiment_results/scp_denser ispass_dnjr_onboard_n$n --json tmp/dnjr_n$n.json | cut -c1-330
  done
done
echo "$(date '+%F %T') dense split arms end, repetitions: $reps"
