#!/usr/bin/env bash
# Dec 15: sibling of ecav_onehost_warm.sh that writes EDGE_KV into every edge block (gen_scale_town06.py --edge-kv).
# atlas, Dec 1: ecav_onehost.sh with a warm-up of the inference replica before the launch (128 vehicles on one host:
# without it the replica fails to allocate GPU memory at the first tick, after the 512 cameras have taken the memory).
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
# warm-up: the replica runs detection requests before the simulator spawns the cameras, so it holds its working GPU memory first
C=/home/atlas/TrafficSimulator_eCloud/ecloudsim_distributed_sandbox/sec5_run/tmp/chains_nov29
scp -q -o BatchMode=yes $C/yolo_warm.py $ORCH:/tmp/yolo_warm.py
ssh -o BatchMode=yes $ORCH 'cd $HOME/scale_wt && if [ -f $HOME/miniconda3/etc/profile.d/conda.sh ]; then source $HOME/miniconda3/etc/profile.d/conda.sh; conda activate opencda310; fi; [ -d $HOME/scale_pydeps ] && export PYTHONPATH=$HOME/scale_pydeps:${PYTHONPATH:-}; python /tmp/yolo_warm.py '"${eps%%,*}"'; nvidia-smi --query-compute-apps=pid,used_memory --format=csv,noheader' 2>&1 | sed "s/^/warm: /"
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
