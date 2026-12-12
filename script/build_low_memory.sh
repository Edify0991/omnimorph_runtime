#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

extra_args=(--jobs "${CMAKE_BUILD_PARALLEL_LEVEL:-1}")
if [[ "${OMNIMORPH_LOW_MEMORY_DISABLE_UNITREE_SDK2:-1}" == "0" ]]; then
  extra_args+=(--with-unitree-sdk2)
fi
if [[ "${OMNIMORPH_LOW_MEMORY_ENABLE_PINOCCHIO:-0}" == "1" ]]; then
  extra_args+=(--with-pinocchio)
fi
if [[ "$#" -gt 0 ]]; then
  extra_args+=("$@")
fi

exec "${SCRIPT_DIR}/build_edge.sh" "${extra_args[@]}"
