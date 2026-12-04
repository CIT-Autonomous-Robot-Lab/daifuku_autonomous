#!/usr/bin/env bash
# 偽ロボットの代わりに Gazebo (usim) で機体と LiDAR を動かして E2E を走らせる。
# run.sh より重い (Gazebo の起動だけで約 80 秒) ので、CI では夜間と手動実行だけで回す。
# 使い方: tests/e2e/gazebo.sh [--workspace <install>] [pytest の引数...]
# E2E_ROS_IMAGE を指定すると ROS 側をそのイメージのコンテナで動かす (CI)。
# 省略すると ROS 側をこのシェルで動かす (nix-shell の中から呼ぶ)。
# Gazebo 側は simulator/ の venv で動かす (uv が要る)。
set -eo pipefail

here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
root=$(cd "$here/../.." && pwd)
workspace="$root/install"
if [ "${1:-}" = "--workspace" ]; then
  workspace=$(cd "$2" && pwd)
  shift 2
fi
work=${E2E_WORK:-$(mktemp -d -t daifuku_e2e_gazebo.XXXXXX)}
mkdir -p "$work"
echo "work: $work"

# usim の Gazebo はホストのネットワークで UDP の DDS を使う。両側の設定を揃える。
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-78} ROS_LOCALHOST_ONLY=0 \
  RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTDDS_BUILTIN_TRANSPORTS=UDPv4 E2E_SIM=gazebo

if [ -n "${E2E_ROS_IMAGE:-}" ]; then
  ros_root=/opt/ros_ws ros_workspace=/opt/ros_ws/install ros_work=/e2e
else
  ros_root=$root ros_workspace=$workspace ros_work=$work
fi
ros() {
  if [ -n "${E2E_ROS_IMAGE:-}" ]; then
    docker run --rm --network host --user "$(id -u):$(id -g)" \
      -e HOME=/tmp -e ROS_HOME=/tmp/ros -e ROS_LOG_DIR=/e2e/ros_log \
      -e ROS_DOMAIN_ID -e ROS_LOCALHOST_ONLY -e RMW_IMPLEMENTATION -e FASTDDS_BUILTIN_TRANSPORTS \
      -e FASTRTPS_DEFAULT_PROFILES_FILE="$ros_root/docker/simulator/fastdds_udp.xml" \
      -e E2E_SIM -e E2E_GAZEBO_BARRIER -e E2E_GAZEBO_WORK="$ros_work" \
      -v "$root:/opt/ros_ws:ro" -v "$work:/e2e" -w /opt/ros_ws "$E2E_ROS_IMAGE" "$@"
  else
    FASTRTPS_DEFAULT_PROFILES_FILE="$root/docker/simulator/fastdds_udp.xml" \
      E2E_GAZEBO_WORK="$work" "$@"
  fi
}

ros "$ros_root/tests/e2e/prepare_gazebo.sh" "$ros_workspace" "$ros_work"
read -r x y yaw <"$work/start.txt"

# Nix の ROS 用 PYTHONPATH を simulator/ の venv に混ぜない。
(cd "$root" && exec env -u PYTHONPATH uv run --project simulator --locked \
  python tests/e2e/gazebo_session.py "$work" "$x" "$y" "$yaw") &
gazebo=$!
trap 'kill -TERM "$gazebo" 2>/dev/null; wait "$gazebo"' EXIT

# シミュレーション時刻が動く前に lifecycle manager を起動しない。
ros bash -ec '
  source "$1/setup.bash"
  timeout 180 ros2 topic echo --once /clock rosgraph_msgs/msg/Clock >/dev/null
  timeout 30 ros2 topic echo --once /odom nav_msgs/msg/Odometry >/dev/null
  timeout 30 ros2 topic echo --once /scan_raw sensor_msgs/msg/LaserScan >/dev/null
' _ "$ros_workspace"
ros "$ros_root/tests/e2e/run.sh" --workspace "$ros_workspace" "$@"
