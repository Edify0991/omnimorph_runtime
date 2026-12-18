#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export IIWBC_TRAY_ONNX="${IIWBC_TRAY_ONNX:-$ROOT/artifacts/iiwbc_g1_tray/iiwbc_g1_tray_v41.onnx}"
export IIWBC_TRAY_URDF="${IIWBC_TRAY_URDF:-$ROOT/artifacts/iiwbc_g1_tray/g1_rubber_hands.urdf}"
exec "$ROOT/script/sim2real_runtime.sh" \
  --rl-cfg "$ROOT/src/omnimorph_rl_controller/rl_master/config/rl_cfg_unitree_g1_iiwbc_tray_real.yaml" \
  "$@"
