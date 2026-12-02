#!/usr/bin/env bash
set -eo pipefail

REPO_ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
MODE="${MODE:-legged}"   # legged (full_system + MPC + 12-DoF gait) | walk (SRB torque MPC + 1kHz servo)
WORLD="${WORLD:-unity_plant}"   # unity_plant = Unity 발전소 배치(원점 = Unity Spot 시작점) | corridor | factory
if [ "$WORLD" = "unity_plant" ]; then
  DASH_WORLD=unity
else
  DASH_WORLD="$WORLD"
  # Unity 미러는 /odom을 절대 좌표로 Unity 시작점에 놓는다 — corridor(-20,0)·factory(-10,0) 스폰은 Unity 맵 밖이 된다
  echo "경고: Unity 미러(Plant_GazeboMirror)는 WORLD=unity_plant에서만 맵이 맞습니다. WORLD=$WORLD는 Gazebo·대시보드 확인용." >&2
fi
SLOPE_DEG="${SLOPE_DEG:-0.0}"
# 경사로 통과 판정(⑤-2): unity_plant는 위층 순찰이라 기본으로 켠다 — 켜면 /elevation_map 값이 막힘 표시
if [ "$WORLD" = "unity_plant" ]; then TRAV="${TRAV:-true}"; else TRAV="${TRAV:-false}"; fi
RTF="${RTF:-0.5}"
SENSOR_PROFILE="${SENSOR_PROFILE:-balanced}"
V_MAX="${V_MAX:-0.8}"  # Stability first; override only after testing the terrain.
PLANNER="${PLANNER:-heading_scan}"
SPEED_SCHEDULE="${SPEED_SCHEDULE:-true}"
PATROL_REPEAT="${PATROL_REPEAT:-false}"
CLOCK_HZ="${CLOCK_HZ:-200}"
if [[ ! "$CLOCK_HZ" =~ ^[0-9]+$ ]] || (( CLOCK_HZ > 1000 )); then
  echo 'CLOCK_HZ must be an integer from 0 to 1000' >&2
  exit 2
fi
if [ "$MODE" = "walk" ]; then CLOCK_HZ=0; fi  # Torque control requires the original 1 kHz clock.
CLOCK_TOPIC=/clock
if (( CLOCK_HZ > 0 )); then CLOCK_TOPIC=/clock_raw; fi
# 점검 노드(옵트인): Unity가 계산한 가스·열화상을 ROS inspection_ros가 판정해 /inspection/status로 Unity HUD에 돌려준다
INSPECT="${INSPECT:-false}"
# 컨테이너(compose.yaml)는 0.0.0.0 — 호스트 노출은 compose의 127.0.0.1 포트 매핑이 막는다
BIND_HOST="${BIND_HOST:-127.0.0.1}"

CONDA_SH=/opt/homebrew/Caskroom/miniforge/base/etc/profile.d/conda.sh
if [ -f "$CONDA_SH" ]; then   # 맥 conda ros_env. Docker는 /opt/ros/jazzy가 이미 잡혀 있다
  export PATH="/opt/homebrew/Caskroom/miniforge/base/envs/ros_env/bin:$PATH"
  # shellcheck disable=SC1090
  source "$CONDA_SH"
  conda activate ros_env
fi
# macOS: prevent Gazebo Transport & FastDDS multicast failures
# conda activate 뒤에 둔다 — ros_env가 이미 켜진 셸에서 다시 activate하면 deactivate.d가 RMW_IMPLEMENTATION을 지워 기본 FastDDS로 떠 노드끼리 못 찾는다
export GZ_IP=127.0.0.1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
# Avoid excessive llvmpipe worker overhead when Docker renders Gazebo cameras on CPU.
export LP_NUM_THREADS="${LP_NUM_THREADS:-2}"
# shellcheck disable=SC1091
source "$REPO_ROOT/install/setup.bash"

if [ "$MODE" = "walk" ]; then
  echo "=== Starting Gazebo Headless + 12-DoF SRB Torque MPC (walk.launch.py world:=$WORLD slope_deg:=$SLOPE_DEG rtf:=$RTF) ==="
  # WALK_ARGS(옵트인): walk.launch 인자 추가, 예) WALK_ARGS="gait_mode:=auto gait_slope_dir:=down"
  # shellcheck disable=SC2086
  ros2 launch mpc_controller walk.launch.py gui:=false "world:=$WORLD" "slope_deg:=$SLOPE_DEG" "real_time_factor:=$RTF" ${WALK_ARGS:-} &
else
  echo "=== Starting Gazebo Headless + Full System 12-DoF Legged ($PLANNER, world=$WORLD) ==="
  ros2 launch simulation full_system.launch.py gui:=false locomotion:=legged inspection:=false gas_safety:=false "world:=$WORLD" "traversability:=$TRAV" \
    "sensor_profile:=$SENSOR_PROFILE" "v_max:=$V_MAX" "planner:=$PLANNER" "speed_schedule:=$SPEED_SCHEDULE" "clock_topic:=$CLOCK_TOPIC" "patrol_repeat:=$PATROL_REPEAT" &
fi
GZ_PID=$!

echo "=== Starting Native Gazebo <-> Unity <-> Three.js Bridge (:9090 WS, :8090 MJPEG) ==="
python3 "$REPO_ROOT/unity/tools/gazebo_unity_bridge.py" --host "$BIND_HOST" --ws-port 9090 --video-port 8090 --clock-hz "$CLOCK_HZ" &
BRIDGE_PID=$!

INSP_PID=""
if [ "$INSPECT" = "true" ]; then
  echo "=== Starting ROS inspection node (Unity gas·thermal -> /inspection/status) ==="
  INSPECTION_CONFIG="$REPO_ROOT/unity/config/inspection.json" python3 "$REPO_ROOT/unity/tools/inspection_ros.py" &
  INSP_PID=$!
fi

echo "=== Starting Three.js Monitoring Dashboard (:8080) ==="
(cd "$REPO_ROOT/monitoring/web" && exec python3 -m http.server 8080 --bind "$BIND_HOST") &
WEB_PID=$!

cleanup() {
  echo "Stopping Gazebo Mirror stack..."
  kill "$WEB_PID" "$BRIDGE_PID" "$GZ_PID" $INSP_PID 2>/dev/null || true
  pkill -f "gz sim" 2>/dev/null || true
  # ros2 launch가 SIGTERM에 legged 노드(elevation_map·gait·mpc·fall_recovery·patrol)를 남겨 고아가 된다
  pkill -f "walk_node|joint_servo|parameter_bridge|_node --ros-args|robot_state_publisher" 2>/dev/null || true
  wait "$WEB_PID" "$BRIDGE_PID" "$GZ_PID" $INSP_PID 2>/dev/null || true
}
trap cleanup EXIT INT TERM

echo ""
echo "Ready!"
echo "  1) Unity: Open Assets/Scenes/Plant_GazeboMirror.unity and press Play"
echo "  2) Three.js: http://127.0.0.1:8080/?world=$DASH_WORLD"
echo "  3) Walk command example:"
echo "     ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.35}, angular: {z: 0.0}}'"
echo ""
wait
