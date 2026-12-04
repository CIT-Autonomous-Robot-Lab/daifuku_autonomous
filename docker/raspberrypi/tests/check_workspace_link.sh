#!/usr/bin/env bash
set -eo pipefail

# 実機用のクリーンビルドにはプランナーを含め、ROS 非依存の計測ツールは含めない。
test -x install/lib/vi_planner/vi_planner || { echo 'vi_planner が未インストールです' >&2; exit 1; }
test ! -e install/bin/bench_map || { echo '実機用ビルドに vi_bench が混入しました' >&2; exit 1; }

# ビルド入口と同じく、ワークスペースの install ではなく ROS の下位環境だけを読む。
source "/opt/ros/${ROS_DISTRO:-humble}/setup.bash"

# キャッシュにワークスペースの -L がない状態を、Cargo なしのリンクで再現する。
printf 'fn main() {}\n' | rustc --crate-name workspace_link_check \
  -l dylib=vi_costmap_msgs__rosidl_typesupport_c \
  -l dylib=vi_costmap_msgs__rosidl_generator_c \
  -o /tmp/workspace_link_check -
