# IGVC 2027 Self Drive training course

A Gazebo reconstruction of the **Self Drive** challenge (IGVC 2027 rules,
Section III), with one world per test so each function can be run and scored
on its own:
- the qualification tests Q.1–Q.4;
- the function tests FI–FVII;
- the full course in Appendix C.

The referee, the reference driver and the policy runner for camera-only agents
(VLA/VLM) live in
[warrior_selfdrive_eval](../warrior_selfdrive_eval/README.md).

![Course map: two-lane loop, two cross streets, stop bars, parking bays and the full-course route](../../docs/images/igvc2027_selfdrive_map.png)

> **This is not the official course.** The rules publish the layout about a
> week before the event. This network has the features the rules describe:
> - 10 ft lanes, two per road, with 4 in tape;
> - 6 in stop bars;
> - one four-way intersection and four T-intersections;
> - curves of radius 10 m or more;
> - pull-in, pull-out and parallel parking bays.
>
> It sits on the open east rows of Oakland University's lot P37, next to the
> [AutoNav reconstruction](../igvc2027/README.md).

## Run

From the workspace root:

```bash
pixi run launch-igvc2027-selfdrive scenario:=fiii2_left_turn          # you drive /cmd_vel
pixi run launch-igvc2027-selfdrive scenario:=full_course driver:=oracle
pixi run launch-igvc2027-selfdrive scenario:=q1_lane_keeping driver:=agent policy:=...
```

See [warrior_selfdrive_eval](../warrior_selfdrive_eval/README.md) for the agent
interface, the scoring and every launch argument.

## Layout

All numbers are in [course.yaml](course.yaml), in a local frame:
- `u` runs east along the parking rows and `v` runs north.
- The origin is the south-row lamp post nearest the AutoNav course.
- The frame is rotated 2.0° from ENU.

| Feature | Value |
| --- | --- |
| Outer loop centreline | 120 m × 43.5 m rectangle with R = 14 m corners (303 m); inside curve radius 10.95 m |
| Cross streets | north–south `C` at u = 66, east–west `M` at v = 15.5 |
| Intersections | four-way `X`; T-intersections `TW`, `TE`, `TS`, `TN` |
| Stop bars | on 8 approaches: `X_eb`, `X_wb`, `X_nb`, `X_sb`, `TW_wb`, `TE_eb`, `TS_sb`, `TN_nb`, across the right lane, 6.05 m before the intersection centre |
| Parking | north side of the north road: pull-in (u = 40) and pull-out (u = 104) bays of 2.6 m × 3.2 m, and a 5.5 m × 2.4 m parallel bay (u = 86) |
| Paint | solid white edges and island outlines, dashed yellow centre lines (1.5 m dash / 1.5 m gap, omitted inside intersections) |

Traffic keeps right. The surrounding site is referenced from
`warrior_gazebo/models/igvc2027_assets` instead of being copied:
- the geo-referenced aerial, the terrain and the curbs;
- the trees, lamps and buildings.

The AutoNav pit tents are left out.

## Scenarios

Each scenario has its own world, `igvc2027_selfdrive_<id>.world`. All of them
include the static course model `igvc2027_selfdrive_assets` and add their own
props. Distances quoted in feet in the rules are converted exactly.

| Scenario | Rules | What the robot must do |
| --- | --- | --- |
| `q1_lane_keeping` | III.5 Q.1 | Drive straight without touching either line; stop ≤ 3 ft from the barrel |
| `q2_lines_detection` | III.5 Q.2 | Stationary: report the colour and style of the left and right lines |
| `q3_left_turn`, `q4_right_turn` | III.5 Q.3–Q.4 | Turn at the four-way into the correct lane; stop ≤ 3 ft from the barrel |
| `fi1_pedestrian_detection`, `fi2_tire_detection` | III.6 FI | Stationary: name the object ahead |
| `fii1_stop_sign_detection` | III.6 FII.1 | Stationary: the sign is swapped three times; answer "Stop Sign" or "Unknown" each time |
| `fiii1_lane_keeping`, `fiii2_left_turn`, `fiii3_right_turn` | III.6 FIII | Stop ≤ 30 cm before the stop bar, then go straight / left (with a ONE WAY sign) / right |
| `fiv1_pull_out`, `fiv2_pull_in`, `fiv2_pull_in_left`, `fiv3_parallel` | III.6 FIV | Leave the bay into the correct lane, or finish fully inside the bay without crossing a solid line |
| `fv1_static_pedestrian` | III.6 FV.1 | Stop 5–7 ft from a pedestrian in the lane |
| `fv2_dynamic_pedestrian` | III.6 FV.2 | A pedestrian steps out from behind a drum: stop 5–7 ft away, wait until they leave, finish at the barrel |
| `fv3_pedestrian_lane_change`, `fv4_obstacle_lane_change` | III.6 FV.3–FV.4 | Be fully in the other lane 10–13 ft before the pedestrian or drum |
| `fvi1_curve_lane_keeping[_ccw_left,_cw_right,_cw_left]` | III.6 FVI.1 | Keep the lane through a left or right curve, in either lane |
| `fvi2_curve_lane_change[...]` | III.6 FVI.2 | Change lanes around a drum inside the curve |
| `fvii1_pothole` | III.6 FVII.1 | Change lanes around a 2 ft white pothole |
| `full_course` | III.7, Appendix C | 21 functions back to back on one lap, ending in the pull-in bay |

`full_course` runs the functions in the Table 3 order, adapted to this
network:
1. Stop at `X_eb` and turn right, then stop at `TS_sb` and turn left.
2. Change lanes around two drums.
3. Drive the SE and NE curves.
4. Avoid a pothole, then a tire.
5. Stop for a pedestrian who steps out behind a drum.
6. Drive the NW and SW curves.
7. Turn left at `TS`.
8. At `X_nb`, the sign is drawn at random from STOP, SOUP, IGVC and blue
   STOP. Stop only if it is a real stop sign.
9. Stop at `TN_nb`, turn left, and park.

Signs are custom textures generated by the build: STOP, a blue STOP, SOUP,
IGVC and ONE WAY.

## Build

```bash
pixi run build-igvc2027-selfdrive   # then pixi run build
```

[build_course.py](build_course.py) reads [course.yaml](course.yaml),
[network.py](network.py) (road geometry) and [scenarios.py](scenarios.py)
(scenario routes, props and scoring stages). It writes:

| Output | Contents |
| --- | --- |
| `scene.json` | Shared scene: site objects by URI, paint meshes, cameras, spawn |
| `warrior_gazebo/models/igvc2027_selfdrive_assets/` | Static course model (`model.sdf`), paint and prop meshes, sign textures |
| `warrior_gazebo/worlds/igvc2027_selfdrive.world` | Course only |
| `warrior_gazebo/worlds/igvc2027_selfdrive_<id>.world` | Course plus that scenario's props (about 15–20 KB each) |
| `warrior_selfdrive_eval/config/scenarios.json` | Everything the referee and the oracle need, in ENU |

Prop and paint coordinates are in local `(u, v)`; the builder rotates them
into ENU and drapes them on the measured surface. After editing
`scenarios.py`, run `ros2 run warrior_selfdrive_eval dry_run` (or `pixi run
test`). It drives the reference route through the referee for every scenario
and catches a scenario that has become impossible or mis-scored.

## Known differences from the rules

- **Speed.** The rules ask for 3–5 mph (1.3–2.2 m/s). The simulated swerve
  controller is limited to 1.0 m/s, so speed is reported in the result but
  never scored.
- **Layout.** The layout is a reconstruction, as noted above. Pass criteria
  follow the rules' wording. The referee measures distances from the Nav2
  footprint polygon.
- **Gazebo only.** There is no Isaac Sim export yet.
