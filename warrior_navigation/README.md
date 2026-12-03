# warrior_navigation

Directory grouping Warrior's navigation packages. It is not a ROS package
itself; colcon finds the packages below it.

| Package | Type | What it does |
|---|---|---|
| [warrior_nav_core](warrior_nav_core/) | ament_python | Nav2 params and launch files, lane follower, lane mission, GPS waypoint follower, custom A\* stack |
| [warrior_costmap_plugins](warrior_costmap_plugins/) | ament_cmake | Nav2 costmap layer `LaneLayer` (lane lines and potholes from `warrior_lane_detection`) |
| [warrior_nav_controllers](warrior_nav_controllers/) | ament_cmake | Nav2 controller `HolonomicPurePursuit` for the swerve base |

`warrior_nav_core` was called `warrior_navigation` before 2026-12-03. After
pulling the rename, delete the old build/install directories once:

```bash
rm -rf build/pixi/warrior_navigation install/pixi/warrior_navigation \
       build/pixi/warrior_costmap_plugins build/pixi/warrior_nav_controllers
pixi run build
```
