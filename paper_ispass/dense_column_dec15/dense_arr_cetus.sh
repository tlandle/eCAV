#!/usr/bin/env bash
# dense_arr_cetus.sh "<repetitions>": cetus, Dec 15. The two timed sharing arms of the dense column study with the
# detector term charged to the sources (edge option detector_term=arrival in the scenario files, tmp/gen_dense_arr.py):
# a frame reaches the edge after the slowest source's detector call and the uplink, and the service is occupied for
# its tracker and predictor time only. Launcher, code state and settings are those of tmp/dense_iso_cetus.sh, whose
# detector durations (tmp/detector_alone_ms.json) the runs reuse.
#   ispass_dnjta  execution time, service occupancy and the radio tables (scp_denseta_<N>ego, results under scp_denseta)
#   ispass_dnjca  execution time and service occupancy, no radio delay   (scp_denseca_<N>ego, results under scp_denseca)
cd "$(dirname "$0")/.."
PY=$HOME/anaconda3/envs/opencda310/bin/python
export BEHAVIOR_EXTRA="footprint_offset_m=1.5 destination_push=0" ECAV_GT_SPEED_RETRIEVE=0
col() { local targets=$1; shift; env LIDAR_Z=2.4 REAR_CAM_X=-2.5 EGO_Y=-30 SYNC_LAUNCH=13.4 TTA=3.72 LEAD_JITTER=0.15 FOV=100 TRACE=1 COLUMN_TRACE=1 FOLLOW_GAP=0.8 OCCLUDERS=1 \
        EXTRA_ENV="COLUMN_INITIAL_SPEED_MPS=15.6 COLUMN_SPEED_HOLD_TICKS=60 ECAV_GT_SPEED_RETRIEVE=0 CROSS_STREAM_TARGETS=$targets CROSS_STREAM_REMOVE_S=5 CROSS_STREAM_COLOR=137,0,0 CONTACT_LOG=1" \
        SCEN=scp_dense SPEED=60 DRIVE_DIST=2000 "$@" scripts/ispass/column_sweep.sh gate; }
reps=${1:?repetitions}
[ -s tmp/detector_alone_ms.json ] || { echo "tmp/detector_alone_ms.json is missing"; exit 1; }
echo "$(date '+%F %T') dense arms with the detector term at the sources start, repetitions: $reps"
for r in $reps; do
  for cell in "8 0,7 600" "16 0,12 700"; do
    set -- $cell; n=$1; targets=$2; steps=$3
    col $targets GATE_REPS=$r NS=$n MAX_STEP=$steps STAMP=ispass_dnjta ARMS="onboard" LOSS=0 LATENCY=0 SCEN=scp_denseta
    col $targets GATE_REPS=$r NS=$n MAX_STEP=$steps STAMP=ispass_dnjca ARMS="onboard" LOSS=0 LATENCY=0 SCEN=scp_denseca
    echo "$(date '+%F %T') $n vehicles: repetition $r of both arms done"
    $PY scripts/ispass/dense_reduce.py --root experiment_results/scp_denseta ispass_dnjta_onboard_n$n --json tmp/dnjta_n$n.json | cut -c1-330
    $PY scripts/ispass/dense_reduce.py --root experiment_results/scp_denseca ispass_dnjca_onboard_n$n --json tmp/dnjca_n$n.json | cut -c1-330
  done
done
echo "$(date '+%F %T') dense arms with the detector term at the sources end, repetitions: $reps"
