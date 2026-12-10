#!/usr/bin/env bash
# Sourced by Pixi whenever the Warrior environment is activated.

if [[ -n "${PIXI_PROJECT_ROOT:-}" ]]; then
    WARRIOR_PIXI_ROOT="${PIXI_PROJECT_ROOT}"
elif [[ -n "${PIXI_WORKSPACE_ROOT:-}" ]]; then
    WARRIOR_PIXI_ROOT="${PIXI_WORKSPACE_ROOT}"
else
    WARRIOR_PIXI_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
fi

# Strip an apt ROS (/opt/ros/...) and other colcon workspaces (.../install)
# that the parent shell may have sourced — e.g. an editor server started
# before `source /opt/ros/humble/setup.bash` was removed from ~/.bashrc.
# Otherwise LD_LIBRARY_PATH beats the binaries' RUNPATH and Pixi-built nodes
# load /opt/ros/humble/lib/*.so, and CMake picks up /opt/ros config files.
_warrior_strip_foreign_ros() {
    local var="$1" entry kept="" IFS=':'
    for entry in ${!var-}; do
        case "${entry}" in
            ""|/opt/ros/*) continue ;;
            "${WARRIOR_PIXI_ROOT}"/*) ;;
            */install|*/install/*) continue ;;
        esac
        kept="${kept:+${kept}:}${entry}"
    done
    if [[ -n "${kept}" ]]; then export "${var}=${kept}"; else unset "${var}"; fi
}
_warrior_strip_all() {
    local var
    for var in PATH LD_LIBRARY_PATH PYTHONPATH CMAKE_PREFIX_PATH \
               AMENT_PREFIX_PATH COLCON_PREFIX_PATH PKG_CONFIG_PATH; do
        _warrior_strip_foreign_ros "${var}"
    done
}
_warrior_strip_all

# Pixi uses a dedicated overlay so an older apt/Docker-era build is not loaded
# automatically. Do not activate an apt-installed ROS in the same shell.
if [[ -f "${WARRIOR_PIXI_ROOT}/install/pixi/setup.bash" ]]; then
    # shellcheck disable=SC1091
    source "${WARRIOR_PIXI_ROOT}/install/pixi/setup.bash"
fi
# Again: an overlay built in a polluted shell chains those workspaces from
# its setup.bash. (A rebuild in this clean env drops the chain.)
_warrior_strip_all
unset -f _warrior_strip_foreign_ros _warrior_strip_all

export WARRIOR_WORKSPACE="${WARRIOR_PIXI_ROOT}"
export ROS_LOG_DIR="${ROS_LOG_DIR:-${WARRIOR_PIXI_ROOT}/log/ros}"
mkdir -p "${ROS_LOG_DIR}"
unset WARRIOR_PIXI_ROOT

