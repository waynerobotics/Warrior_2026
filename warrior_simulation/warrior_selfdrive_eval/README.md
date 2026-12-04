# warrior_selfdrive_eval

Referee, reference driver, policy runner and episode recorder for the
[IGVC 2027 Self Drive scenarios](../igvc2027_selfdrive/README.md). This
package lets you evaluate a camera-only driving policy (VLA, VLM, or a
classical stack) test by test, against the rules' pass/fail criteria, in
Gazebo.

```bash
# You drive (publish geometry_msgs/Twist on /cmd_vel, e.g. teleop_twist_keyboard)
pixi run launch-igvc2027-selfdrive scenario:=fv2_dynamic_pedestrian

# Privileged reference driver: demo, sanity check, expert data
pixi run launch-igvc2027-selfdrive scenario:=full_course driver:=oracle

# Your policy
pixi run launch-igvc2027-selfdrive scenario:=fiii2_left_turn driver:=agent \
    policy:=my_pkg.my_policy:MyPolicy policy_params:='{"checkpoint": "/path"}'

# Batch evaluation: headless, exit when scored
pixi run launch-igvc2027-selfdrive scenario:=q1_lane_keeping driver:=agent \
    policy:=... launch_gui:=false shutdown_on_finish:=true
```

Results are published on `/selfdrive/result` and saved to
`~/.ros/selfdrive_results/<scenario>_<time>.json`.

## Interface for the system under test

| Direction | Topic | Type | Content |
| --- | --- | --- | --- |
| in | `/selfdrive/instruction` | `std_msgs/String`, latched | Natural-language task, published at the start |
| in | `/camera/image_raw` | `sensor_msgs/Image` | RealSense colour, 640×480, pitched 25° down: lanes from ~1 m ahead |
| in | `/front_camera/image_raw` | `sensor_msgs/Image` | Level, 90° wide view: signs, pedestrians, obstacles (`front_camera:=true`, the default here; simulation only) |
| in | `/selfdrive/status` | `std_msgs/String` (JSON) | See the status fields below |
| out | `/cmd_vel` | `geometry_msgs/Twist` | `linear.x`, `linear.y` (m/s), `angular.z` (rad/s) in `base_footprint` |
| out | `/selfdrive/answer` | `std_msgs/String` | Answers for Q.2, FI and FII.1 |

`/selfdrive/status` carries these fields:
- `started`, `finished`, `elapsed`;
- `step` (current function) and `stage`;
- `awaiting_answer`;
- `phase` (FII.1 sign number);
- `failures` so far.

The robot is holonomic (swerve), limited to |vx| ≤ 1.0, |vy| ≤ 0.8 m/s and
|wz| ≤ 1.5 rad/s. The referee relays `/cmd_vel` to the controller only while
the run is in progress. Before the start and after the finish the robot is
held still.

Other topics also exist (lidar `/scan`, depth `/camera/depth/image_raw`,
GNSS/IMU). Whether a policy may use them is up to your experiment.
**`/selfdrive/truth` is evaluation-only ground truth: never feed it to the
policy.**

## Policies (`driver:=agent`)

`agent` loads any class given as `policy:=package.module:Class`. Keyword
arguments come from `policy_params` (JSON). The class queries the policy at
`policy_rate_hz` (default 2 Hz) in a background thread, and re-sends the
latest action at 20 Hz. The action is zeroed if the policy stalls for longer
than `action_timeout_s`.

```python
class MyPolicy:
    def __init__(self, **params): ...
    def reset(self, instruction: str): ...
    def act(self, obs: dict) -> dict:
        # obs['images'] = {'camera': HxWx3 uint8 RGB, 'front_camera': ...}
        # obs['instruction'], obs['status'] (dict), obs['time'] (sim seconds)
        return {'vx': 0.3, 'vy': 0.0, 'wz': 0.0, 'answer': None}
```

[vlm_policy.py](warrior_selfdrive_eval/vlm_policy.py) is an untuned starting
point. It is a zero-shot driver for any OpenAI-compatible chat endpoint with
image input (vLLM, SGLang, Ollama, LM Studio or a hosted API). The API key is
read from the environment variable named by `api_key_env`.

```bash
pixi run launch-igvc2027-selfdrive scenario:=q2_lines_detection driver:=agent \
    policy:=warrior_selfdrive_eval.vlm_policy:VLMPolicy \
    policy_params:='{"base_url": "http://localhost:8000/v1", "model": "Qwen/Qwen2.5-VL-7B-Instruct"}'
```

The answer-only tests (`q2_lines_detection`, `fi1_*`, `fi2_*`, `fii1_*`) are
the quickest way to check a VLM's perception before letting it drive.

## Scoring

Scoring uses the Gazebo ground-truth pose (`/odom_gt`) and the Nav2 footprint
polygon. A *full stop* means below 0.05 m/s and 0.05 rad/s for 1 s. Each
scenario runs one or more functions (*steps*), and each step has sequential
*stages*:

| Stage | Passes when |
| --- | --- |
| `stop_line` | Real sign: a full stop with the front 0–30 cm before the bar (or on it) before crossing. Fake sign: no full stop within 4 m of the bar |
| `stop_at_end` | First full stop within 3 ft of the target barrel (beyond 3 ft: fail in Q.1–Q.4, penalty elsewhere) |
| `stop_at_object` | Full stop 5–7 ft from the pedestrian, and not passing it. FV.2: the pedestrian leaves 2 s after the stop |
| `lane_change` | Footprint entirely in the other lane when alongside the obstacle; FV.3/FV.4/full-course drums: completed 10–13 ft before it |
| `reach` | Correct lane after a turn |
| `park` | Full stop with the whole footprint inside the bay |
| `answer` / `answer_signs` | Regex match on the answer; every FII.1 phase must be classified correctly |

These monitors run for the whole run:
- touching a solid white line (`fail` in single tests, `penalty` in the full
  course);
- touching the yellow centre line (Q.1 only);
- hitting a prop (a pedestrian is always `fail`);
- leaving the pavement;
- the time limit.

In single tests the first failure ends the run. In `full_course`, a failed
function costs that function only, and the result reports `score` as
`functions passed / 21`.

### Launch arguments

| Argument | Default | Meaning |
| --- | --- | --- |
| `scenario` | `full_course` | See the [scenario table](../igvc2027_selfdrive/README.md#scenarios) |
| `driver` | `none` | `none`, `oracle`, `agent` |
| `policy`, `policy_params`, `policy_rate_hz` | hold policy, `{}`, 2.0 | Agent policy |
| `sign`, `seed` | `random`, -1 | Sign draw: a variant (`stop`, `soup`, `igvc`, `stop_blue`), or one per FII.1 phase (`stop,soup,stop`) |
| `front_camera` | `true` | Level front camera |
| `record` | `false` | Record episodes (below) |
| `auto_start` | `true` | Otherwise call `/selfdrive/start` |
| `shutdown_on_finish` | `false` | End the launch after scoring |
| `launch_gui`, `launch_rviz` | `true`, `false` | Viewers |

The referee also offers the services `/selfdrive/start` and `/selfdrive/reset`
(`std_srvs/Trigger`). Reset restores the props, teleports the robot to the
spawn pose and re-arms the run.

## Oracle, recorder, dry run

- **`oracle`** follows the scenario's reference route using ground truth:
  sign draws and pedestrian state. It shows that every scenario can be passed
  and it is a demo. With `record:=true` it produces expert demonstrations. It
  is not a perception baseline.
- **`recorder`** (`record:=true`) writes
  `~/.ros/selfdrive_episodes/<scenario>_<time>/`, containing:
  - per-camera JPEG frames at 5 Hz;
  - `steps.jsonl` with the relayed `[vx, vy, wz]` and the status for each
    frame;
  - `meta.json` with the instruction;
  - `result.json`.

  This layout converts easily to common VLA dataset formats.
- **`dry_run`** (`ros2 run warrior_selfdrive_eval dry_run [scenario ...]`)
  runs the oracle through the referee on ideal holonomic kinematics without a
  simulator. All 28 scenarios run in about 10 s.

[test/test_scenarios.py](test/test_scenarios.py) checks two things:
- every scenario passes with the oracle, including every full-course sign
  draw;
- the referee rejects bad drives:
  - an idle robot;
  - hugging the centre line;
  - running a stop sign;
  - stopping at a fake sign;
  - wrong answers.

## Notes

- Props move by teleporting static models through Gazebo's
  `/world/igvc2027_selfdrive/set_pose` service, which the launch bridges as
  `ros_gz_interfaces/srv/SetEntityPose`. In Fortress, free bodies fall even
  with `<gravity>false</gravity>`, so static models are used instead.
- On this workstation, headless Gazebo with both cameras runs at a real-time
  factor of about 0.3–0.5. A single test takes 1–2 min of wall time. The
  full course takes about 30 min.
