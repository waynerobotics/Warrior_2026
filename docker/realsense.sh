#!/usr/bin/env bash
# RealSense D435i driver with the lane-detection settings (aligned depth, URDF
# owns the camera TF). Extra args go to rs_launch.py, e.g.
#   warrior camera rgb_camera.color_profile:=640x480x30
#
# Prefers realsense2_camera built from third_party/realsense-ros against the
# pixi env's librealsense (`warrior build`). Falls back to the apt driver when
# the image was built with INSTALL_REALSENSE=true; that one runs in a clean
# env because the pixi (RoboStack) and apt ROS installs must never share a
# shell. Both use rmw_fastrtps_cpp on the same domain and talk over DDS.
set -euo pipefail
args=(align_depth.enable:=true publish_tf:=false "$@")

if [[ -f /ws/install/docker/share/realsense2_camera/package.xml ]]; then
    # shellcheck disable=SC1091
    source /opt/warrior/env.sh
    exec ros2 launch realsense2_camera rs_launch.py "${args[@]}"
fi

if [[ -f /opt/ros/humble/setup.bash ]]; then
    echo "realsense: workspace driver not built; using the apt driver" >&2
    exec env -i \
        HOME="${HOME}" USER="${USER:-warrior}" TERM="${TERM:-xterm}" \
        PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin \
        ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
        ROS_LOG_DIR="${ROS_LOG_DIR:-/ws/log/ros}" \
        bash -c 'source /opt/ros/humble/setup.bash && exec ros2 launch realsense2_camera rs_launch.py "$@"' \
        realsense "${args[@]}"
fi

echo "realsense: run \`warrior build\` first (builds third_party/realsense-ros)" >&2
exit 1
