# Sourced by the entrypoint, interactive shells and `warrior`.
# Activates the baked pixi env, then the workspace overlay built for this image.

[[ -n "${WARRIOR_DOCKER_ENV:-}" ]] && return 0
export WARRIOR_DOCKER_ENV=1

export ROS_LOG_DIR="${ROS_LOG_DIR:-/ws/log/ros}"
# shellcheck disable=SC1091
source /opt/warrior/activate.sh

# pixi_activate.sh points these at the manifest dir (/opt/warrior); the
# workspace actually lives at /ws (warrior_driver.launch.py reads it).
export WARRIOR_WORKSPACE=/ws
mkdir -p "${ROS_LOG_DIR}" 2>/dev/null || true

if [[ -f /ws/install/docker/setup.bash ]]; then
    # shellcheck disable=SC1091
    source /ws/install/docker/setup.bash
fi
