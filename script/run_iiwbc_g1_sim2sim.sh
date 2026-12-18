#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export IIWBC_TRAY_ONNX="${IIWBC_TRAY_ONNX:-$ROOT/artifacts/iiwbc_g1_tray/iiwbc_g1_tray_v41.onnx}"
export IIWBC_TRAY_URDF="${IIWBC_TRAY_URDF:-$ROOT/artifacts/iiwbc_g1_tray/g1_rubber_hands.urdf}"
MODEL_XML="${IIWBC_TRAY_SIM_XML:-$ROOT/artifacts/iiwbc_g1_tray/g1_tray_sim2sim.xml}"

if [[ -n "${G1_MESH_DIR:-}" ]]; then
  RESOLVED_XML="/tmp/iiwbc_g1_tray_resolved_$$.xml"
  python3 - "$MODEL_XML" "$RESOLVED_XML" "$G1_MESH_DIR" <<'PY'
import re, sys
src, dst, mdir = sys.argv[1], sys.argv[2], sys.argv[3]
txt = open(src, encoding="utf-8").read()
txt = re.sub(r'meshdir="[^"]*"', f'meshdir="{mdir}"', txt, count=1)
open(dst, "w", encoding="utf-8").write(txt)
PY
  MODEL_XML="$RESOLVED_XML"
fi

exec "$ROOT/script/sim2sim_runtime.sh" \
  --model-path "$MODEL_XML" \
  --rl-cfg "$ROOT/src/omnimorph_rl_controller/rl_master/config/rl_cfg_unitree_g1_iiwbc_tray.yaml" \
  --bridge-config "$ROOT/src/omnimorph_sim2sim/mujoco_sim2sim/config/unitree_g1_iiwbc_tray_sim2sim.yaml" \
  --control-hz 500.0 \
  --enable-fixed-base-zeroing true \
  --enable-fixed-base-hold-after-zeroing true \
  --enable-release-before-running true \
  --post-release-settle-ticks 50 \
  "$@"
