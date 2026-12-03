#!/usr/bin/env bash
# ビルド済みワークスペースを source し、E2E を実機と隔離した DDS で走らせる。
# 使い方: tests/e2e/run.sh [--workspace <install>] [pytest の引数...]
set -eo pipefail

here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
root=$(cd "$here/../.." && pwd)
workspace="$root/install"
if [ "${1:-}" = "--workspace" ]; then
  workspace=$(cd "$2" && pwd)
  shift 2
fi
if [ ! -f "$workspace/setup.bash" ]; then
  echo "ビルド済みワークスペースがありません: $workspace" >&2
  echo "--workspace <install> で指定するか、先にワークスペースをビルドしてください。" >&2
  exit 2
fi

# colcon の setup は未定義変数を参照するので、source の後で -u にする。
# shellcheck disable=SC1091
source "$workspace/setup.bash"
set -u
# Gazebo は別コンテナと通信する。偽ロボット版はローカル通信のみにする。
tests=("$here")
if [ "${E2E_SIM:-}" = gazebo ]; then
  export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-78} ROS_LOCALHOST_ONLY=0
else
  export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77} ROS_LOCALHOST_ONLY=1
  tests+=("$root/src/daifuku_config/test/test_config_restart_e2e.py")
fi
export ROS_LOG_DIR="${ROS_LOG_DIR:-$(mktemp -d -t daifuku_e2e_log.XXXXXX)}"
echo "workspace: $workspace"
echo "ROS logs:  $ROS_LOG_DIR"
exec python3 -m pytest -p no:cacheprovider -q "${tests[@]}" "$@"
