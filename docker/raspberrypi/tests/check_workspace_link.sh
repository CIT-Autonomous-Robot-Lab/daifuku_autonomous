#!/usr/bin/env bash
set -eo pipefail

# ビルド入口と同じく、ワークスペースの install ではなく ROS の下位環境だけを読む。
source "/opt/ros/${ROS_DISTRO:-humble}/setup.bash"

# キャッシュにワークスペースの -L がない状態を、Cargo なしのリンクで再現する。
printf 'fn main() {}\n' | rustc --crate-name workspace_link_check \
  -l dylib=vi_costmap_msgs__rosidl_typesupport_c \
  -l dylib=vi_costmap_msgs__rosidl_generator_c \
  -o /tmp/workspace_link_check -
