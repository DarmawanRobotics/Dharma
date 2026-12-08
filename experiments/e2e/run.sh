#!/usr/bin/env bash
# End-to-end runs on the real nodes: ./run.sh <workspace> [runs] (ROS sourced by the caller).
# Each run starts dharma_bringup sim.launch.py on robots/example, drives the route with drive_route.py, stops.
ws=${1:?usage: run.sh <workspace with the stack built> [runs]}
runs=${2:-5}
here=$(cd "$(dirname "$0")" && pwd)
logs=$(mktemp -d)
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}
# shellcheck disable=SC1091
source "$ws/install/setup.bash"
# sim.launch.py's default sites_dir: dharma_sim's scratch directory, named once there
sites=$(python3 -c 'from dharma_sim.utils.files import SITES_DIR; print(SITES_DIR)')
for run in $(seq "$runs"); do
  rm -rf "$sites/mall_loop" ~/.dharma/last_route
  ros2 launch dharma_bringup sim.launch.py config:="$here/../../robots/example" > "$logs/launch_$run.log" 2>&1 &
  launch=$!
  sleep 20
  timeout 270 python3 "$here/drive_route.py" --run "$run" > "$logs/drive_$run.log" 2>&1
  echo "run $run: exit $? ($(tail -1 "$logs/drive_$run.log" | cut -c1-200))"
  kill -TERM "$launch"  # background jobs of a script ignore SIGINT
  wait "$launch"
done
echo "logs in $logs"
