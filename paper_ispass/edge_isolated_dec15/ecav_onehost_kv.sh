#!/usr/bin/env bash
# Dec 15: sibling of ecav_onehost.sh that writes EDGE_KV into every edge block (gen_scale_town06.py --edge-kv).
# atlas, Nov 30: eCAV with perception on one host, the host of the OpenCDA runs (A10): simulator, orchestrator, edges,
# RSU clients, every vehicle client and one inference replica on that host and its one GPU.
#   ecav_onehost.sh <tag> <vehicles> <ticks> <timeout s> [extra client env, e.g. ECAV_SENSOR_SYNC=0 for no frame wait]
cd /home/atlas/TrafficSimulator_eCloud/ecloudsim_distributed_sandbox/multiedge_wt || exit 1
tag=${1:?tag}; n=${2:?vehicles}; steps=${3:?ticks}; tmo=${4:?timeout}; extra=${5:-}
ORCH=azureuser@A10_HOST
export SCALE_GEN_EXTRA="--edge-size 32${EDGE_KV:+ --edge-kv $EDGE_KV}" BATCH=${BATCH:-1} REPLICA_GPU_OFFSET=0 SCALE_CLIENT_ENV="ECAV_STAY_AT_DESTINATION=1${extra:+ $extra}"
R=experiment_results/ispass_scale
echo "$(date '+%F %T') $tag start: $n vehicles, $steps ticks, one host"
rm -rf "$R/$tag"
ssh -o BatchMode=yes $ORCH 'for p in $(pgrep -f "^$HOME/carla-0.9.15/CarlaUE4/Binaries/Linux/CarlaUE4-Linux-Shipping") $(pgrep -f "^/bin/sh $HOME/carla-0.9.15/CarlaUE4.sh"); do kill -9 $p; done; true'
eps=$(scripts/ispass/perception_replicas.sh start $ORCH 1) || { echo "$tag: replica did not start"; exit 1; }
( while true; do echo "$(date '+%F %T') $(ssh -o BatchMode=yes -o ConnectTimeout=15 $ORCH "nvidia-smi --query-gpu=memory.used,memory.total,utilization.gpu --format=csv,noheader | tr -d '\n'; echo -n ' load '; cut -d' ' -f1-3 /proc/loadavg | tr -d '\n'; free -g | awk '/Mem:/{print \" host \"\$3\" of \"\$2\" GiB\"}'" 2>&1 | tr '\n' ' ')"; sleep 60; done ) > logs/${tag}_mem.log 2>&1 &
mp=$!
timeout $tmo scripts/ispass/launch_scale.sh -n $n -r 2 -p shared -s $steps -o $ORCH -Y "$eps" -t $tag > /dev/null 2>&1
rc=$?
kill $mp
scripts/ispass/perception_replicas.sh collect $ORCH $R/$tag
scripts/ispass/perception_replicas.sh stop $ORCH
ssh -o BatchMode=yes $ORCH 'for p in $(pgrep -f "^$HOME/carla-0.9.15/CarlaUE4/Binaries/Linux/CarlaUE4-Linux-Shipping") $(pgrep -f "^/bin/sh $HOME/carla-0.9.15/CarlaUE4.sh"); do kill -9 $p; done; true'
echo "$(date '+%F %T') $tag exit $rc: $(grep -h SUMMARY $R/$tag/launch.log | tail -1)"
echo "$(date '+%F %T') ecav onehost $tag end"
