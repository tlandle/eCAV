#!/usr/bin/env bash
# atlas, Dec 15: fixed-delay experiment, I2V object sharing and prediction sharing, conditions B (execution time) and
# D (execution time and the radio tables at 24 senders), rerun with service occupancy on and the detector term charged
# to the sources (ECAV_SERVICE_OCCUPANCY=on ECAV_DETECTOR_TERM=arrival). Checkout fidarr_wt: the code of the Nov 20
# set (5b4fd4b5) plus that option. Reference cell without the option, gate, check, then the full set (280 runs).
cd /home/atlas/TrafficSimulator_eCloud/ecloudsim_distributed_sandbox/fidarr_wt || exit 1
PY=$HOME/anaconda3/envs/opencda310/bin/python
common() { env GEOMS=scp LUT_NS=24 "$@"; }
echo "$(date '+%F %T') chain start, $(git rev-parse --short HEAD) with $(git status --short | grep -c '^ M') modified files"
common STAMP=ispass_fid13ref GATE_GEOMS=scp ARCHS="v2x2v" CONDS="B" GATE_N=24 GATE_REPS=1 LATS="0 1800" scripts/ispass/fidelity_ablation.sh gate > logs/fid13ref.log 2>&1
common ECAV_SERVICE_OCCUPANCY=on ECAV_DETECTOR_TERM=arrival STAMP=ispass_fid13gate GATE_GEOMS=scp ARCHS="i2v v2x2v" CONDS="B D" GATE_N=24 GATE_REPS=1 LATS="0 1800" scripts/ispass/fidelity_ablation.sh gate > logs/fid13gate.log 2>&1
echo "$(date '+%F %T') gate ended, check:"
if $PY /tmp/claude-1000/-home-atlas-TrafficSimulator-eCloud-ecloudsim-distributed-sandbox/7ad130a6-256c-4ce2-a544-1771cbf3af86/scratchpad/dec16/fid13/gatecheck.py experiment_results/scp_edge_late_fusion; then
  echo "$(date '+%F %T') gate check passed, full set starts"
  common ECAV_SERVICE_OCCUPANCY=on ECAV_DETECTOR_TERM=arrival STAMP=ispass_fid13 REPS=10 ARCHS="i2v v2x2v" CONDS="B D" LATS="0 800 1200 1500 1800 2100 2400" scripts/ispass/fidelity_ablation.sh full > logs/fid13.log 2>&1
  echo "$(date '+%F %T') full set ended"
else
  echo "$(date '+%F %T') gate check failed, nothing started"
fi
echo "$(date '+%F %T') chain end"
