#!/usr/bin/env bash
set -euo pipefail

# Edge-safe, memory- and CPU-bounded builder for OmniMorph Runtime.
# Prevents Jetson/ARM64/low-RAM machines from freezing during compilation.

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

EDGE_ONLY=1
ENABLE_PINOCCHIO=0
ENABLE_UNITREE_SDK2=0
BUILD_TEST_TOOLS=0
BUILD_TESTING=OFF
JOBS=""
CPU_QUOTA=""
MEM_MAX=""
PACKAGES=()

usage() {
  cat <<'EOF'
Usage: ./script/build_edge.sh [options] [package ...]

Options:
  --full                 Build all packages (including mujoco_sim2sim & joint_motor_test)
  --edge-only            Build only runtime packages: SharedMemory rl_master (default)
  --with-pinocchio       Enable Pinocchio URDF named-body motion features (uses more RAM)
  --with-unitree-sdk2    Enable optional Unitree SDK2 backend
  --with-tests           Build C++ unit tests (BUILD_TESTING=ON)
  --jobs N               Max parallel compiler jobs (default: auto from available RAM & CPU)
  --cpu-quota PCT        Optional systemd CPU quota (e.g. 60%, 150%) if systemd-run is available
  --mem-max SIZE         Optional systemd memory ceiling (e.g. 3G) if systemd-run is available
  -h, --help             Show this help
EOF
}

while [[ "$#" -gt 0 ]]; do
  case "$1" in
    --full) EDGE_ONLY=0; shift ;;
    --edge-only) EDGE_ONLY=1; shift ;;
    --with-pinocchio) ENABLE_PINOCCHIO=1; shift ;;
    --with-unitree-sdk2) ENABLE_UNITREE_SDK2=1; shift ;;
    --with-tests) BUILD_TESTING=ON; shift ;;
    --jobs) JOBS="$2"; shift 2 ;;
    --cpu-quota) CPU_QUOTA="$2"; shift 2 ;;
    --mem-max) MEM_MAX="$2"; shift 2 ;;
    -h|--help) usage; exit 0 ;;
    *) PACKAGES+=("$1"); shift ;;
  esac
done

source_ros_setup() {
  local setup_file="$1"
  set +u
  # shellcheck disable=SC1090
  source "${setup_file}"
  set -u
}

if [[ -z "${ROS_DISTRO:-}" ]]; then
  if [[ -n "${CONDA_PREFIX:-}" && -f "${CONDA_PREFIX}/setup.bash" ]]; then
    source_ros_setup "${CONDA_PREFIX}/setup.bash"
  else
    for distro in humble jazzy iron galactic foxy; do
      if [[ -f "/opt/ros/${distro}/setup.bash" ]]; then
        source_ros_setup "/opt/ros/${distro}/setup.bash"
        break
      fi
    done
  fi
elif [[ -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]]; then
  source_ros_setup "/opt/ros/${ROS_DISTRO}/setup.bash"
fi

# Auto-compute conservative job count based on BOTH available RAM (~2GB/job) and CPU cores.
detect_safe_jobs() {
  local ncpu=1
  if command -v nproc >/dev/null 2>&1; then
    ncpu="$(nproc)"
  fi
  local avail_kb=2097152
  if [[ -r /proc/meminfo ]]; then
    avail_kb="$(awk '/MemAvailable:/ {print $2; exit}' /proc/meminfo || echo 2097152)"
  fi
  local ram_jobs=$(( avail_kb / 2097152 ))
  (( ram_jobs < 1 )) && ram_jobs=1
  local cpu_jobs=$(( ncpu > 2 ? ncpu - 1 : 1 ))
  # Cap edge default to at most 4 jobs unless user explicitly overrides --jobs
  local chosen=$(( ram_jobs < cpu_jobs ? ram_jobs : cpu_jobs ))
  (( chosen > 4 )) && chosen=4
  echo "${chosen}"
}

if [[ -z "${JOBS}" ]]; then
  JOBS="${OMNIMORPH_BUILD_JOBS:-$(detect_safe_jobs)}"
fi

# Crucial: colcon's cmake backend spawns parallel make jobs unless MAKEFLAGS caps -j AND -l!
export CMAKE_BUILD_PARALLEL_LEVEL="${JOBS}"
export MAKEFLAGS="-j${JOBS} -l${JOBS}"

cmake_args=(
  --no-warn-unused-cli
  -Wno-dev
  -DCMAKE_BUILD_TYPE=Release
  -DBUILD_TESTING="${BUILD_TESTING}"
  -DRL_MASTER_LOW_MEMORY_BUILD=ON
  -DMUJOCO_SIM2SIM_LOW_MEMORY_BUILD=ON
  -DRL_MASTER_ENABLE_NATIVE_TUNING=OFF
  -DMUJOCO_SIM2SIM_ENABLE_NATIVE_TUNING=OFF
  -DRL_MASTER_ENABLE_PINOCCHIO="$([[ "${ENABLE_PINOCCHIO}" == "1" ]] && echo ON || echo OFF)"
  -DRL_MASTER_ENABLE_UNITREE_SDK2="$([[ "${ENABLE_UNITREE_SDK2}" == "1" ]] && echo ON || echo OFF)"
  -DRL_MASTER_BUILD_TEST_TOOLS="$([[ "${BUILD_TEST_TOOLS}" == "1" ]] && echo ON || echo OFF)"
)

if [[ "${#PACKAGES[@]}" -eq 0 && "${EDGE_ONLY}" == "1" ]]; then
  PACKAGES=(SharedMemory rl_master)
fi

colcon_args=(build --executor sequential --parallel-workers 1 --event-handlers console_direct+)
if [[ "${#PACKAGES[@]}" -gt 0 ]]; then
  colcon_args+=(--packages-select "${PACKAGES[@]}")
fi
colcon_args+=(--cmake-args "${cmake_args[@]}")

echo "[INFO] Edge-safe build in ${WORKSPACE_DIR}"
echo "[INFO] Jobs=${JOBS} | Pinocchio=${ENABLE_PINOCCHIO} | UnitreeSDK2=${ENABLE_UNITREE_SDK2} | Packages=${PACKAGES[*]:-ALL}"
echo "[INFO] MAKEFLAGS=${MAKEFLAGS}"

cd "${WORKSPACE_DIR}"

runner=(nice -n 15)
if command -v ionice >/dev/null 2>&1; then
  runner=(ionice -c 3 "${runner[@]}")
fi

if [[ -n "${CPU_QUOTA}" || -n "${MEM_MAX}" ]] && command -v systemd-run >/dev/null 2>&1; then
  sd_args=(systemd-run --user --scope)
  [[ -n "${CPU_QUOTA}" ]] && sd_args+=(-p "CPUQuota=${CPU_QUOTA}")
  [[ -n "${MEM_MAX}" ]] && sd_args+=(-p "MemoryMax=${MEM_MAX}")
  exec "${sd_args[@]}" "${runner[@]}" colcon "${colcon_args[@]}"
fi

exec "${runner[@]}" colcon "${colcon_args[@]}"
