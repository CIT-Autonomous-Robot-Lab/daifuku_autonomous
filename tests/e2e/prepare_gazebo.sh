#!/usr/bin/env bash
# Gazebo の E2E で使う地図・URDF・出発姿勢を作業ディレクトリへ書く。ROS の環境で動かす。
# 使い方: tests/e2e/prepare_gazebo.sh <install> <作業ディレクトリ>
set -eo pipefail

here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
# shellcheck disable=SC1091
source "$1/setup.bash"
set -u
work=$2
mkdir -p "$work"

cd "$here"
python3 -c '
import os
from pathlib import Path
import sys
from world import START, write_map
work = Path(sys.argv[1])
write_map(work, corridor=os.environ.get("E2E_GAZEBO_BARRIER") == "1")
(work / "start.txt").write_text(" ".join(map(str, START)) + "\n")
' "$work"

# 実機と同じ URDF。Gazebo 用のプラグインは usim が自分の写しで付け直す。
desc=$(ros2 pkg prefix raspicat_description)/share/raspicat_description
target=$work/robot/raspicat_description
mkdir -p "$target/urdf"
cp -L "$desc/package.xml" "$target/"
cp -rL "$desc/meshes" "$target/meshes"
xacro "$desc/urdf/raspicat.urdf.xacro" \
    gazebo_plugin:=false camera_gazebo_plugin:=false imu_gazebo_plugin:=false \
    lidar_frame:=lidar_link >"$target/urdf/raspicat_plain.urdf"
