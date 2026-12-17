#!/bin/bash
# A10 root-disk guard for the junction harness.
# The freeze base (ecav/core/sensing/perception/worldfusion_perception_manager.py:262) saves every
# lidar frame to the hard-coded path /tmp/carla_lidar_{RSU,Vehicle}_<n>.npy, about 0.9 MB per file
# and about 1.1 GB for a 600-tick run. The A10 root disk has less than 1 GB free. This script
# pre-creates those names in /tmp as symlinks into /mnt, so the data lands on /mnt.
# Idempotent. Run it before every block: a reboot clears /tmp.
#   a10_prep_tmp.sh          create missing symlinks (existing regular files are left and counted)
#   a10_prep_tmp.sh remove   remove the symlinks again
D=${LIDAR_DIR:-/mnt/khonsu/tmp/lidar}; N=${N:-3000}
made=0; kept=0; blocked=0; removed=0
[ "${1:-}" = "remove" ] || mkdir -p "$D" || exit 1
for t in RSU Vehicle; do
  for ((i = 0; i < N; i++)); do
    f=/tmp/carla_lidar_${t}_${i}.npy
    if [ "${1:-}" = "remove" ]; then [ -L "$f" ] && { rm -f "$f"; removed=$((removed+1)); }; continue; fi
    if [ -L "$f" ]; then kept=$((kept+1))
    elif [ -e "$f" ]; then blocked=$((blocked+1))
    else ln -s "$D/carla_lidar_${t}_${i}.npy" "$f" && made=$((made+1)); fi
  done
done
echo "[prep_tmp] dir=$D made=$made already=$kept regular_files_not_redirected=$blocked removed=$removed root_free_mb=$(df --output=avail -m / | tail -1 | tr -d ' ')"
[ "$blocked" -eq 0 ]
