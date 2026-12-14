#!/usr/bin/env bash
# The stock interactive pxh shell spins on EOF in a CI job (gigabytes of logs).
# Match the pinned PX4 gz target, but use the supported noninteractive -d flag.
set -euo pipefail
[[ "${GITHUB_ACTIONS:-}" == true ]] || exit 2
: "${PX4_DIR:?}"
target="${1:?}"
world="${2:?}"
case "$target" in gz_x500|gz_x500_depth) ;; *) exit 2 ;; esac
cd -P "$PX4_DIR"
build="$PWD/build/px4_sitl_default"
cmake --build "$build" --target px4_gz_plugins --parallel 2
cd "$build/rootfs"
export PX4_SIM_MODEL="$target" PX4_GZ_WORLD="$world" GZ_IP=127.0.0.1
exec "$build/bin/px4" -d
