# Docker

A container with the exact pixi environment from `pixi.lock`, for the robot
(Jetson, L4T R36 / aarch64) or an x86_64 dev PC.

```bash
docker compose -f docker/compose.yaml build      # ~10 min first time; re-runs only when pixi.toml/pixi.lock change
docker compose -f docker/compose.yaml up -d      # long-running container named "warrior"

docker exec -it warrior warrior build            # colcon build (pixi `build` task)
docker exec -it warrior warrior launch-real      # any pixi.toml task: `warrior list`
docker exec -it warrior warrior camera           # RealSense D435i, aligned depth
docker exec -it warrior bash                     # shell with ROS + workspace sourced
```

For RViz or Gazebo, run `xhost +local:` on the host first.

## How it fits together

| Path in container | What |
|---|---|
| `/opt/warrior` | pixi env, installed `--locked` at image build |
| `/ws` | this repo, bind-mounted, so edits on the host are live |
| `/ws/{build,install,log}/docker` | colcon output for the container |

- **Separate build dirs.** The container builds into `*/docker`, not the
  host's `*/pixi`. Conda environments hard-code their install path, so the two
  overlays can't be shared. Build once on each side.
- **`warrior <task>`** reads `[tasks]` from `/ws/pixi.toml` at run time and
  runs them like `pixi run` (depends-on first, extra args go to the last
  command), with `*/pixi` rewritten to `*/docker`. New tasks appear without
  rebuilding the image. `pixi` itself is not on PATH: inside `/ws` it would
  pick up the host's mounted `.pixi`.
- **Devices.** The container is privileged and mounts all of `/dev`, so
  replugged Arduinos and SPARK MAXes are rediscovered (CLAUDE.md rule 1: never
  pin a port). The user is in the host's dialout/video/plugdev/input/render
  groups. If your GIDs differ (`getent group`), edit `group_add` in
  `compose.yaml`.
- **DDS.** Host network and host IPC, so nodes inside and outside the
  container see each other and camera frames go over shared memory.
- **GPU.** `runtime: nvidia` (Jetson GL/CUDA libs). Remove it on a machine
  without the NVIDIA container toolkit.
- **RealSense.** `librealsense` comes from pixi; `realsense2_camera` is built
  from `third_party/realsense-ros` by `warrior build`. To also install the apt
  driver as a fallback, build with `INSTALL_REALSENSE=true`.
- **UID.** The image user matches UID/GID 1000. If yours differ, build with
  `WARRIOR_UID=$(id -u) WARRIOR_GID=$(id -g)`.

Don't run `launch-real` on the host and in the container at the same time:
both will try to own the same serial ports.
