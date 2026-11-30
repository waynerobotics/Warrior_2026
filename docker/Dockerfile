# syntax=docker/dockerfile:1.7
#
# Warrior_2026 runtime + dev image, built from pixi.toml / pixi.lock.
#
#   docker compose -f docker/compose.yaml build
#   docker compose -f docker/compose.yaml run --rm warrior warrior build
#
# Layout inside the container:
#   /opt/warrior   pixi environment, installed --locked at image build time
#   /ws            the repository, bind-mounted from the host (live source)
#   /ws/{build,install,log}/docker   colcon output for this image; kept apart
#                  from the host's */pixi dirs because conda envs hard-code
#                  their prefix path
#   RealSense      librealsense comes from pixi (conda-forge); realsense2_camera
#                  is built from third_party/realsense-ros by `warrior build`.
#                  INSTALL_REALSENSE=true adds the apt driver under
#                  /opt/ros/humble as a fallback (`warrior camera` picks it up;
#                  it never shares a shell with the pixi env)
#
# Ubuntu 22.04 matches JetPack 6 (L4T R36) and the glibc 2.35 the lock targets.

ARG UBUNTU_VERSION=22.04
FROM ubuntu:${UBUNTU_VERSION}

ARG PIXI_VERSION=v0.84.2
ARG INSTALL_REALSENSE=false
ARG USERNAME=warrior
ARG UID=1000
ARG GID=1000

ENV DEBIAN_FRONTEND=noninteractive \
    LANG=C.UTF-8 \
    LC_ALL=C.UTF-8

# Base OS: GL/EGL for RViz and Gazebo (the Tegra driver libs come in through
# the nvidia runtime), libusb/udev for the RealSense and SPARK MAX USB devices.
RUN apt-get update && apt-get install -y --no-install-recommends \
        bash-completion ca-certificates curl git less libegl1 libgl1 \
        libusb-1.0-0 sudo tini udev usbutils \
    && rm -rf /var/lib/apt/lists/*

# Optional fallback: apt ROS 2 Humble RealSense driver, isolated under /opt/ros/humble.
RUN if [ "${INSTALL_REALSENSE}" = "true" ]; then \
        set -eux; \
        codename="$(. /etc/os-release && echo "${VERSION_CODENAME}")"; \
        ver="$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
               | grep -F '"tag_name"' | cut -d'"' -f4)"; \
        curl -fsSL -o /tmp/ros2-apt-source.deb \
            "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ver}/ros2-apt-source_${ver}.${codename}_all.deb"; \
        apt-get update; \
        apt-get install -y --no-install-recommends /tmp/ros2-apt-source.deb; \
        apt-get update; \
        apt-get install -y --no-install-recommends \
            ros-humble-realsense2-camera ros-humble-rmw-fastrtps-cpp ros-humble-ros2launch; \
        rm -rf /var/lib/apt/lists/* /tmp/ros2-apt-source.deb; \
    fi

# pixi, pinned to the version the host uses. Kept off PATH on purpose: running
# pixi inside /ws would pick up the host's mounted .pixi env. Use `warrior`.
RUN set -eux; \
    mkdir -p /opt/pixi/bin; \
    curl -fsSL "https://github.com/prefix-dev/pixi/releases/download/${PIXI_VERSION}/pixi-$(uname -m)-unknown-linux-musl.tar.gz" \
        | tar -xz -C /opt/pixi/bin pixi; \
    /opt/pixi/bin/pixi --version

# Non-root user matching the host UID/GID so files written into /ws stay yours.
# Device-group access (dialout, video, input, ...) is added in compose.yaml.
RUN groupadd -g "${GID}" "${USERNAME}" \
    && useradd -m -s /bin/bash -u "${UID}" -g "${GID}" -G dialout,video,plugdev "${USERNAME}" \
    && echo "${USERNAME} ALL=(ALL) NOPASSWD:ALL" > "/etc/sudoers.d/${USERNAME}" \
    && chmod 0440 "/etc/sudoers.d/${USERNAME}"

# The pixi environment. Only the manifest, lock and activation script are
# copied, so source edits never invalidate this (multi-GB) layer.
WORKDIR /opt/warrior
COPY pixi.toml pixi.lock ./
COPY warrior_scripts/pixi_activate.sh warrior_scripts/pixi_activate.sh
RUN --mount=type=cache,target=/root/.cache/rattler,sharing=locked \
    --mount=type=cache,target=/root/.cache/uv,sharing=locked \
    set -eux; \
    /opt/pixi/bin/pixi install --locked --environment default; \
    ROS_LOG_DIR=/tmp/ros-log /opt/pixi/bin/pixi shell-hook --environment default --shell bash \
        > /opt/warrior/activate.sh; \
    chown -R "${UID}:${GID}" /opt/warrior

COPY docker/env.sh docker/entrypoint.sh docker/tasks.py docker/realsense.sh /opt/warrior/
COPY docker/warrior /usr/local/bin/warrior
RUN chmod 0755 /opt/warrior/entrypoint.sh /opt/warrior/realsense.sh /usr/local/bin/warrior \
    && echo '[ -n "${PS1:-}" ] && source /opt/warrior/env.sh' >> /etc/bash.bashrc

USER ${USERNAME}
WORKDIR /ws
ENTRYPOINT ["/usr/bin/tini", "--", "/opt/warrior/entrypoint.sh"]
CMD ["bash"]
