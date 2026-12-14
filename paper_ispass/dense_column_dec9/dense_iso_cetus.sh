#!/usr/bin/env bash
# dense_iso_cetus.sh <step> [<repetitions>]: cetus, Dec 13. The two timed sharing arms of the dense column study with
# the detector term of the execution time taken from calls recorded with the detector alone on the GPU. Launcher,
# code state and settings are those of the earlier sets on this host (tmp/dense_split_cetus.sh), plus the edge option
# detector_ms_file in the scenario files (tmp/gen_dense_iso.py).
#   ispass_dnjti  execution time, service occupancy and the radio tables (scp_denseti_<N>ego, results under scp_denseti)
#   ispass_dnjci  execution time and service occupancy, no radio delay   (scp_denseci_<N>ego, results under scp_denseci)
# Steps:
#   dump   one run of 8 vehicles (300 ticks) that saves the input of every seventh detector call to tmp/detect_dump
#   bench  times the detector alone on those frames and writes tmp/detector_alone_ms.json
#   runs "<repetitions>"   both arms at 8 and 16 vehicles for the repetitions given (completed runs are kept)
#   all "<repetitions>"    dump, bench, then runs
cd "$(dirname "$0")/.."
PY=$HOME/anaconda3/envs/opencda310/bin/python
export BEHAVIOR_EXTRA="footprint_offset_m=1.5 destination_push=0" ECAV_GT_SPEED_RETRIEVE=0
col() { local targets=$1; shift; env LIDAR_Z=2.4 REAR_CAM_X=-2.5 EGO_Y=-30 SYNC_LAUNCH=13.4 TTA=3.72 LEAD_JITTER=0.15 FOV=100 TRACE=1 COLUMN_TRACE=1 FOLLOW_GAP=0.8 OCCLUDERS=1 \
        EXTRA_ENV="COLUMN_INITIAL_SPEED_MPS=15.6 COLUMN_SPEED_HOLD_TICKS=60 ECAV_GT_SPEED_RETRIEVE=0 CROSS_STREAM_TARGETS=$targets CROSS_STREAM_REMOVE_S=5 CROSS_STREAM_COLOR=137,0,0 CONTACT_LOG=1" \
        SCEN=scp_dense SPEED=60 DRIVE_DIST=2000 "$@" scripts/ispass/column_sweep.sh gate; }
step=${1:?step}; reps=${2:-}
dump() {
  echo "$(date '+%F %T') detector input dump: 8 vehicles, 300 ticks"
  mkdir -p tmp/detect_dump
  ECAV_DETECT_DUMP_DIR=$PWD/tmp/detect_dump ECAV_DETECT_DUMP_EVERY=7 col 0,7 GATE_REPS=1 NS=8 MAX_STEP=300 STAMP=ispass_dnjdump ARMS="onboard" LOSS=0 LATENCY=0 SCEN=scp_densec
  echo "$(date '+%F %T') dump done: $(ls tmp/detect_dump | wc -l) calls saved"
}
bench() {
  echo "$(date '+%F %T') detector alone"
  $PY scripts/ispass/detector_alone_bench.py tmp/detect_dump --out tmp/detector_alone_ms.json
}
runs() {
  [ -s tmp/detector_alone_ms.json ] || { echo "tmp/detector_alone_ms.json is missing"; exit 1; }
  echo "$(date '+%F %T') dense isolated-timing arms start, repetitions: $reps"
  for r in $reps; do
    for cell in "8 0,7 600" "16 0,12 700"; do
      set -- $cell; n=$1; targets=$2; steps=$3
      col $targets GATE_REPS=$r NS=$n MAX_STEP=$steps STAMP=ispass_dnjti ARMS="onboard" LOSS=0 LATENCY=0 SCEN=scp_denseti
      col $targets GATE_REPS=$r NS=$n MAX_STEP=$steps STAMP=ispass_dnjci ARMS="onboard" LOSS=0 LATENCY=0 SCEN=scp_denseci
      echo "$(date '+%F %T') $n vehicles: repetition $r of both arms done"
      $PY scripts/ispass/dense_reduce.py --root experiment_results/scp_denseti ispass_dnjti_onboard_n$n --json tmp/dnjti_n$n.json | cut -c1-330
      $PY scripts/ispass/dense_reduce.py --root experiment_results/scp_denseci ispass_dnjci_onboard_n$n --json tmp/dnjci_n$n.json | cut -c1-330
    done
  done
  echo "$(date '+%F %T') dense isolated-timing arms end, repetitions: $reps"
}
case "$step" in
  dump) dump ;;
  bench) bench ;;
  runs) runs ;;
  all) dump; bench; runs ;;
  *) echo "unknown step $step"; exit 1 ;;
esac
