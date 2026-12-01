#!/bin/bash
# Configure a ROS 2 Humble shell without inheriting Conda or unrelated overlays.

_legged_filter_path() {
  local value=":${1}:"
  value="${value//:$HOME\/miniconda3\/bin:/:}"
  value="${value//:$HOME\/miniconda3\/condabin:/:}"
  value="${value#:}"
  value="${value%:}"
  printf '%s' "$value"
}

_legged_ws_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [ -n "${CONDA_PREFIX:-}" ]; then
  _legged_path=":$PATH:"
  _legged_path="${_legged_path//:"$CONDA_PREFIX/bin":/:}"
  PATH="${_legged_path#:}"
  PATH="${PATH%:}"
  unset _legged_path
fi
export PATH="$(_legged_filter_path "$PATH")"
unset CONDA_PREFIX CONDA_DEFAULT_ENV CONDA_PROMPT_MODIFIER CONDA_PYTHON_EXE
unset CONDA_EXE CONDA_SHLVL _CONDA_EXE _CONDA_ROOT
unset PYTHONHOME PYTHONPATH
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH LD_LIBRARY_PATH
unset Python3_ROOT_DIR Python3_EXECUTABLE
unset TinyXML2_DIR console_bridge_DIR fmt_DIR octomap_DIR urdfdom_headers_DIR

source /opt/ros/humble/setup.bash

# Pinocchio is installed outside the ROS prefix on this machine.
export PATH="/opt/openrobots/bin:$PATH"
export CMAKE_PREFIX_PATH="/opt/openrobots:${CMAKE_PREFIX_PATH:-}"
export LD_LIBRARY_PATH="/opt/openrobots/lib:${LD_LIBRARY_PATH:-}"
export PKG_CONFIG_PATH="/opt/openrobots/lib/pkgconfig:${PKG_CONFIG_PATH:-}"

_legged_source_overlay() {
  local overlay="$1" prefix
  if [ ! -f "$overlay/local_setup.bash" ]; then
    return 0
  fi
  source "$overlay/local_setup.bash"

  # Some OCS2 packages lack their own CMake prefix hook.
  for prefix in "$overlay"/*; do
    if [ -d "$prefix/share" ]; then
      export CMAKE_PREFIX_PATH="$prefix:${CMAKE_PREFIX_PATH:-}"
    fi
  done
}

_legged_source_overlay "$_legged_ws_root/../ocs2_humble_ws/install"
_legged_source_overlay "$_legged_ws_root/install"

unset _legged_ws_root
unset -f _legged_filter_path _legged_source_overlay
