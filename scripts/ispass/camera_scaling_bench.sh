#!/usr/bin/env bash
# cam_bench.sh <mode> [extra flags for the rendering server...]: frame delivery against the number of cameras.
#   single     one CARLA server renders and serves the cameras
#   multi <k>  a primary without rendering and k secondary servers on GPU 0 (the multi-GPU path of the scale runs)
# Extra words after the mode are appended to the command line of the rendering server(s).
cd "$(dirname "$0")" || exit 1     # run from a directory that holds this script, camera_scaling_bench.py and carla_secondary_fixed_step.py
CR=$HOME/carla-0.9.15; PY=$HOME/anaconda3/envs/opencda310/bin/python
export PYTHONPATH=$CR/PythonAPI/carla:${PYTHONPATH:-}
kill_carla() { for p in $(pgrep -f "^$CR/CarlaUE4/Binaries/Linux/CarlaUE4-Linux-Shipping") $(pgrep -f "^/bin/sh $CR/CarlaUE4.sh"); do kill -9 "$p" 2>/dev/null; done; sleep 3; }
mode=${1:?single|multi}; shift
kill_carla
if [ "$mode" = single ]; then
  label="single $*"
  (setsid nohup $CR/CarlaUE4.sh -RenderOffScreen -carla-port=2000 "$@" > /tmp/cam_bench_single.log 2>&1 < /dev/null &)
  timeout 180 bash -c 'until ss -ltn | grep -q ":2000 "; do sleep 2; done' || { echo "server did not start"; exit 1; }
  sleep 10
else
  k=${1:?secondaries}; shift
  label="multi$k $*"
  (setsid nohup $CR/CarlaUE4.sh -nullrhi -carla-port=2000 -carla-primary-port=2002 > /tmp/cam_bench_primary.log 2>&1 < /dev/null &)
  timeout 180 bash -c 'until ss -ltn | grep -q ":2000 " && ss -ltn | grep -q ":2002 "; do sleep 2; done' || { echo "primary did not start"; exit 1; }
  sleep 8
  for g in $(seq 0 $((k - 1))); do rp=$((3000 + 10 * g))
    (VK_ICD_FILENAMES=/usr/share/vulkan/icd.d/nvidia_icd.json setsid nohup $CR/CarlaUE4.sh -RenderOffScreen -carla-rpc-port=$rp -carla-primary-host=127.0.0.1 -carla-primary-port=2002 -ini:[/Script/Engine.Engine]:bUseFixedFrameRate=True -ini:[/Script/Engine.Engine]:FixedFrameRate=20.0 -ini:[/Script/Engine.RendererSettings]:r.GraphicsAdapter=0 "$@" > /tmp/cam_bench_secondary_$g.log 2>&1 < /dev/null &)
  done
  timeout 300 bash -c "for g in \$(seq 0 $((k - 1))); do until ss -ltn | grep -q \":\$((3000 + 10 * g)) \"; do sleep 2; done; done" || { echo "secondaries did not start"; exit 1; }
  sleep 10
  for g in $(seq 0 $((k - 1))); do $PY carla_secondary_fixed_step.py $((3000 + 10 * g)) 0.05 || echo "fixed step failed on secondary $g"; done
fi
$PY camera_scaling_bench.py --label "$label" --counts ${COUNTS:-4 8 16 32 64} --ticks ${TICKS:-20} --res ${RES:-640 480} 2>&1 | grep -v "^WARNING\|^INFO"
if [ "$mode" != single ]; then for g in $(seq 0 $((k - 1))); do $PY carla_secondary_fixed_step.py $((3000 + 10 * g)) 0.05 > /dev/null 2>&1; done; fi
kill_carla
