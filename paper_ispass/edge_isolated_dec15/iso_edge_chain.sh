#!/usr/bin/env bash
# atlas, Dec 15: isolated edge-service benchmark on the A10 host. Each run is eCAV with perception on one host with the
# system-timing edge options of the Dec 8 series (radio=traces, compute_delay=measured, service_occupancy=on) and the
# edge option input_dump, which records the inputs of the tracker and the predictor per invocation. After each run,
# with the simulation stopped, scripts/ispass/edge_replay_bench.py replays the records through the same tracker and
# predictor on the same host. Gate at 8 vehicles, then 32 and 128 vehicles (300 ticks). The VM is deallocated at the end.
B=/home/atlas/TrafficSimulator_eCloud/ecloudsim_distributed_sandbox; W=$B/multiedge_wt; A=SCRATCHPAD/dec16/a10; ORCH=azureuser@A10_HOST
KV="latency_distribution=fixed radio=traces compute_delay=measured service_occupancy=on"
SSH="ssh -o BatchMode=yes -o ConnectTimeout=20"
export SCALE_FIRST_TICK_WAIT=2400
cd $W || exit 1
replay() { $SSH $ORCH "cd \$HOME/scale_wt && if [ -f \$HOME/miniconda3/etc/profile.d/conda.sh ]; then source \$HOME/miniconda3/etc/profile.d/conda.sh; conda activate opencda310; fi; [ -d \$HOME/scale_pydeps ] && export PYTHONPATH=\$HOME/scale_pydeps:\${PYTHONPATH:-}; ls /mnt/edge_dump/$1/edge0 | wc -l; python scripts/ispass/edge_replay_bench.py /mnt/edge_dump/$1 --reps 3 --skip $2 --out /mnt/edge_dump/$1_replay.json 2>&1 | grep '^edge' | cut -c1-400"; }
run() { local script=$1 tag=$2 n=$3 ticks=$4 tmo=$5
  echo "$(date '+%F %T') $tag start ($n vehicles, $ticks ticks)"
  EDGE_KV="$KV input_dump=/mnt/edge_dump/$tag" bash $A/$script $tag $n $ticks $tmo > $W/logs/$tag.log 2>&1
  echo "$(date '+%F %T') $tag: $(grep -h 'exit [0-9]' $W/logs/$tag.log | tail -1 | cut -c1-220)"; }
echo "$(date '+%F %T') chain start"
run ecav_onehost_kv.sh iso_gate_n8 8 60 1800
g=$(replay iso_gate_n8 5); echo "$g"
if ! echo "$g" | grep -q "^edge0: "; then echo "$(date '+%F %T') gate failed: no replay line"; else
  run ecav_onehost_kv.sh iso_n32 32 300 2400
  echo "$(date '+%F %T') replay iso_n32:"; replay iso_n32 20
  run ecav_onehost_warm_kv.sh iso_n128 128 300 6600
  echo "$(date '+%F %T') replay iso_n128:"; replay iso_n128 20
fi
mkdir -p $B/sec5_run/azure_mirror/a10/iso_edge_20261215
scp -q -o BatchMode=yes "$ORCH:/mnt/edge_dump/*_replay.json" $B/sec5_run/azure_mirror/a10/iso_edge_20261215/ 2>/dev/null
az vm deallocate -g CARLA-SERVER_GROUP -n edge-server -o none 2>&1 | tail -1; echo "$(date '+%F %T') edge-server deallocated"
echo "running: $(az vm list -d --query "[?powerState=='VM running'].name" -o tsv | paste -sd' ')"
echo "$(date '+%F %T') chain end"
