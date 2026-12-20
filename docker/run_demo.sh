#!/bin/bash
# Headless C2-Explorer demo: for each trial, launch the upstream map launch file (MARSIM simulator,
# N UAVs, C2-Explorer planners; no RViz) with the GPU (or CPU) LiDAR renderer, trigger exploration like the
# README's RViz "2D Nav Goal", run until every UAV reports no frontier left, then print exploration
# time, total path length, mean flight velocity and coverage, and compare with Table II of the paper.
#   MAP=open_plan_office DRONES=4 TRIALS=1 TIMEOUT=300 OUT_DIR=<dir> /opt/demo/run_demo.sh
source /opt/ros/noetic/setup.bash
source /catkin_ws/devel/setup.bash
export ROS_MASTER_URI=${ROS_MASTER_URI:-http://localhost:11330}
PORT=${ROS_MASTER_URI##*:}
MAP=${MAP:-open_plan_office}
DRONES=${DRONES:-4}
TRIALS=${TRIALS:-1}
TIMEOUT=${TIMEOUT:-300}
OUT=${OUT_DIR:-$(mktemp -d)}
mkdir -p "$OUT"
EM=$(rospack find exploration_manager)
RES=$(rospack find map_generator)/resource

# Paper Table II, C2-Explorer exploration time (s): mean of 10 trials. Pass limit = 1.5 x mean.
declare -A PAPER=( [cubicle_office_2]=73.1 [cubicle_office_3]=58.8 [cubicle_office_4]=50.9
                   [open_plan_office_2]=67.3 [open_plan_office_3]=53.8 [open_plan_office_4]=43.0
                   [octa_maze_2]=89.5 [octa_maze_3]=72.5 [octa_maze_4]=52.8 )
ref=${PAPER[${MAP}_${DRONES}]:-}
if [ -n "$ref" ]; then limit=$(python3 -c "print(1.5*$ref)"); else limit=1e9; fi
echo "[demo] map=$MAP drones=$DRONES trials=$TRIALS paper_time=${ref:--} s limit=$limit s out=$OUT"

# LiDAR renderer. gpu: the upstream launch unchanged (opengl_render_node, use_gpu default true)
# under Xvfb + VirtualGL/EGL on the NVIDIA driver (docker run --gpus all
# -e NVIDIA_DRIVER_CAPABILITIES=all). cpu: a copy of the upstream launch with use_gpu:=false
# (pcl_render_node) for every drone.
RENDER=${RENDER:-auto}
if [ "$RENDER" = auto ]; then
  if [ -e /usr/lib/x86_64-linux-gnu/libEGL_nvidia.so.0 ]; then RENDER=gpu; else RENDER=cpu; fi
fi
LAUNCHER=()
if [ "$RENDER" = gpu ]; then
  export DISPLAY=${DISPLAY:-:99}
  if ! xdpyinfo >/dev/null 2>&1; then
    Xvfb "$DISPLAY" -screen 0 1280x1024x24 +extension GLX > "$OUT/xvfb.log" 2>&1 &
    XVFB=$!
    sleep 2
  fi
  export VGL_DISPLAY=egl
  LAUNCHER=(/opt/VirtualGL/bin/vglrun)
  cp "$EM/launch/$MAP.launch" "$OUT/demo.launch"
else
  python3 - "$EM/launch/$MAP.launch" "$OUT/demo.launch" <<'PY'
import sys
src = open(sys.argv[1]).read()
tag = '<arg name="simulation" default="true"/>'
assert tag in src
open(sys.argv[2], "w").write(src.replace(tag, tag + '\n        <arg name="use_gpu" value="false"/>'))
PY
fi
echo "[demo] LiDAR renderer: $RENDER"

roscore -p "$PORT" > "$OUT/roscore.log" 2>&1 &
CORE=$!
for _ in $(seq 1 30); do rostopic list >/dev/null 2>&1 && break; sleep 1; done

pass=0
for t in $(seq 1 "$TRIALS"); do
  lab="${MAP}_${DRONES}uav_trial$t"
  rosparam delete / >/dev/null 2>&1
  stdbuf -oL "${LAUNCHER[@]}" roslaunch "$OUT/demo.launch" drone_num:="$DRONES" > "$OUT/$lab.launch.log" 2>&1 &
  LP=$!
  python3 /opt/demo/monitor.py _label:="$lab" _drones:="$DRONES" _timeout:="$TIMEOUT" \
      _pcd:="$RES/$MAP.pcd" _map_yaml:="$EM/config/maps/$MAP.yaml" _max_time:="$limit" \
      _traj_csv:="$OUT/$lab.traj.csv" _launch_log:="$OUT/$lab.launch.log" 2>&1 | grep -a --line-buffered '^\[trial\]\|^\[demo\]' | tee "$OUT/$lab.result"
  grep -q ' PASS: ' "$OUT/$lab.result" && pass=$((pass+1))
  kill -INT $LP; wait $LP 2>/dev/null
  sleep 3
done
kill -INT $CORE; wait $CORE 2>/dev/null
[ -n "${XVFB:-}" ] && kill "$XVFB" 2>/dev/null
if [ "$pass" -eq "$TRIALS" ]; then echo "[demo] RESULT: PASS ($pass/$TRIALS trials)"; exit 0
else echo "[demo] RESULT: FAIL ($pass/$TRIALS trials passed)"; exit 1; fi
