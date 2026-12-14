#!/usr/bin/env bash
# PX4's CMake submodule stamp names include the absolute checkout path.
# Keep the real dependency checkout short, while preserving .deps references.
set -euo pipefail
[[ "${GITHUB_ACTIONS:-}" == true && "${RUNNER_ENVIRONMENT:-}" == github-hosted ]] || {
  echo "Short dependency setup is only for disposable GitHub-hosted CI." >&2
  exit 2
}
: "${GITHUB_WORKSPACE:?}"
: "${GITHUB_ENV:?}"
cd "$GITHUB_WORKSPACE"
if [[ -e .deps || -L .deps ]]; then
  echo "Expected a fresh workspace without .deps" >&2
  exit 2
fi
deps="$(mktemp -d /tmp/rth-deps.XXXXXX)"
ln -s "$deps" .deps
{
  printf 'DEPS_DIR=%s\n' "$deps"
  printf 'PX4_DIR=%s/PX4-Autopilot\n' "$deps"
  printf 'PX4_MSGS_DIR=%s/px4_msgs\n' "$deps"
  printf 'AGENT_DIR=%s/Micro-XRCE-DDS-Agent\n' "$deps"
} >> "$GITHUB_ENV"
echo "PX4 will compile in $deps/PX4-Autopilot"
