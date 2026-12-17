#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/../.."
out="maze_lab/console/jobs/$1"
exec >> "$out/run.log" 2>&1
mode="$2"
export TB4_WORLD=maze ROS_DOMAIN_ID=92 GZ_PARTITION="maze_lab_nav_console_$$" WAREHOUSE_HEADLESS=1
source environment.sh
export AMENT_PREFIX_PATH="$PWD/maze_lab/overlay:$AMENT_PREFIX_PATH"
export PYTHONPATH="$PWD:$PWD/maze_lab:$PYTHONPATH"
export WAREHOUSE_GZ_REAL="$(command -v gz)"
export PATH="$PWD/tools:$PATH"
if [[ "$mode" == mapping ]]; then
    options=(slam:=true localization:=false nav2:=false)
else
    mission=maze_lab/console/ui_mission.py
    params=maze_lab/patrol/nav.yaml
    if [[ -f "$out/docks.json" && "$(cat "$out/docks.json")" != '[]' ]]; then
        export AMENT_PREFIX_PATH="$PWD/maze_lab/docking/prefix:$AMENT_PREFIX_PATH"
        mission=maze_lab/docking/mission.py
        params=maze_lab/docking/nav.yaml
    fi
    options=(slam:=false localization:=true nav2:=true "map:=$3" "params_file:=$PWD/$params" "params:=$PWD/maze_lab/patrol/amcl.yaml")
fi
echo starting > "$out/stage"
setsid ros2 launch turtlebot4_gz_bringup turtlebot4_gz.launch.py world:=maze rviz:=false "${options[@]}" > "$out/gz.log" 2>&1 &
sim=$!
finish(){
    trap '' INT TERM
    echo closing > "$out/stage"
    kill -INT -- "-$sim" 2>/dev/null || true
    for i in {1..30}; do
        kill -0 -- "-$sim" 2>/dev/null || return 0
        sleep .25
    done
    kill -TERM -- "-$sim" 2>/dev/null || true
    sleep 1
    kill -KILL -- "-$sim" 2>/dev/null || true
}
trap finish EXIT
trap 'exit 130' INT TERM
bash maze_lab/docking/verify_world.sh "$out"
sleep 9
motion=$(ps -s "$sim" -o pid=,args= | awk '$2 == "/opt/ros/jazzy/lib/irobot_create_nodes/motion_control" {print $1}')
[[ "$motion" =~ ^[0-9]+$ ]]
kill -TERM "$motion"
if [[ "$mode" == mapping ]]; then
    echo mapping > "$out/stage"
    python3 -u maze_lab/console/ui_survey.py "$out" --ros-args -p use_sim_time:=true
    echo saving > "$out/stage"
    sleep 3
    timeout 30 ros2 run nav2_map_server map_saver_cli -f "$out/maze" --ros-args -p use_sim_time:=true -p save_map_timeout:=15.0
    test -s "$out/maze.pgm" && test -s "$out/maze.yaml"
else
    echo localization > "$out/stage"
    python3 -u "$mission" "$out" "$4" "$5" --ros-args -p use_sim_time:=true
    test -s "$out/result.json"
fi
