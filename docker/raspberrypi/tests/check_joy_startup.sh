#!/usr/bin/env bash
set -euo pipefail

expected="${1:?Usage: check_joy_startup.sh EXPECTED_JOY_PREFIX}"
prefix="$(ros2 pkg prefix joy)"
if [[ "$prefix" != "$expected" ]]; then
  printf 'joy prefix: expected %s, got %s\n' "$expected" "$prefix" >&2
  exit 1
fi

tmp="$(mktemp -d)"
trap 'rm -rf -- "$tmp"' EXIT

# SDL の初期化を意図的に遅らせ、実際のノードが完了前にイベントを読まないことを検査する。
cc -std=c11 -Wall -Wextra -Werror -shared -fPIC -x c - -o "$tmp/check.so" <<'EOF'
#define _POSIX_C_SOURCE 200809L
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>

static atomic_bool initialized;

int SDL_Init(uint32_t flags)
{
    (void)flags;
    const struct timespec delay = {1, 0};
    if (nanosleep(&delay, NULL) != 0) {
        perror("nanosleep");
        _Exit(2);
    }
    atomic_store(&initialized, 1);
    return 0;
}

int SDL_WaitEventTimeout(void *event, int timeout)
{
    (void)event;
    (void)timeout;
    if (!atomic_load(&initialized)) {
        fputs("joy read SDL events before SDL_Init completed\n", stderr);
        _Exit(1);
    }
    _Exit(0);
}
EOF

ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1 \
  timeout --kill-after=2s 10s env LD_PRELOAD="$tmp/check.so" \
  "$prefix/lib/joy/game_controller_node"
