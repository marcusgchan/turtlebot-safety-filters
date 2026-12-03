# Running the learned HJ reach filter (turtlebot-hj-safety-filter) on TurtleBot3

This assumes that your ros environment is fully setup and you can connect to the robot. It also assumes you have the current repo cloned under ~/repos/ros_ws and the [turtlebot-hj-safety-filter](https://github.com/lunaS112/turtlebot-hj-safety-filter/tree/stage2-learned-reach-filter) cloned under ~/repos/turtlebot-hj-safety-filter.

## 0. Build

```bash
cd ~/repos/ros_ws
colcon build --symlink-install --packages-select my_robot_controller my_robot_controller_msgs
colcon build --symlink-install --base-paths ~/repos/turtlebot-hj-safety-filter/hj_filter_pkg
source install/setup.bash
```

## 1. Bring up the robot

On the robot (or via SSH to it):

```bash
ros2 launch turtlebot3_bringup robot.launch.py
```

## 2. Map the room

In the container, with the robot driving around (teleop):

```bash
ros2 launch turtlebot3_cartographer cartographer.launch.py use_sim_time:=false   # or: ros2 launch slam_toolbox online_async_launch.py use_sim_time:=false
ros2 run turtlebot3_teleop teleop_keyboard
```

Drive it around the room you'll test in, then save the map:

```bash
ros2 run nav2_map_server map_saver_cli -f ~/repos/ros_ws/maps/room
```

After you have the map saved, you can reuse it next time.

## 3. Localise against that map

```bash
ros2 launch nav2_bringup localization_launch.py map:=$HOME/repos/ros_ws/maps/room.yaml use_sim_time:=false
```

View the map in RViz and set the initial pose estimate:

- Add a `Map` display (topic `/map`) and a `LaserScan` display (topic `/scan`)
- Expand the `Map` display's `Topic` row (small ▶) and set `Durability Policy` -> `Transient Local`.
- Click **"2D Pose Estimate"**, then click-and-drag on the map at the robot's real location/heading

## 4. Publish `/robot_pose`

```bash
ros2 run my_robot_controller robot_pose_publisher
```

## 5. Calibrate `hj_filter_pkg/config/robot.json`

The value function was trained in abstract "model units" -- an imaginary car on a 6x5 unit plane.
`scaling.py` + `robot.json` are the only thing connecting that abstract math to your real room in
meters and your real TurtleBot3. Two separate things need calibrating, for two separate reasons.

### (a) `yaw_rate_gain` -- does the robot turn as much as you command?

Why it matters: the filter predicts where the robot's heading will go using the model's turning
dynamics. If you command 0.3 rad/s but the robot only actually turns at 0.28 rad/s (wheel slip,
calibration drift, whatever), the filter's internal prediction of future heading is systematically
wrong. This kind of error is exactly what pushed the course's own Gazebo demo from `eps=0.05` to
needing `eps=0.1`.

A script does this whole measurement for you -- `scripts/calibrate_yaw_rate_gain.py` in this repo:

```bash
python3 ~/repos/ros_ws/scripts/calibrate_yaw_rate_gain.py
```

It prints the before/after yaw, `commanded_yaw_change`, `measured_yaw_change`, the computed
`yaw_rate_gain`, and the exact line to put in `robot.json`. That's the entire output of this step --
move on to part (b) next.

### (b) `origin_x`, `origin_y`, `origin_yaw` -- where does the model's frame sit in your room?

You can leave it at 0 which will use the map frame. Then you will need to ensure you start the robot near the origin because the HJ equation is only solved from the origin

## 6. Position the robot, then launch the filter (auto-starts immediately)

Launch node that publishes speed. The robot won't move until you run `hj_filter_autostart.launch.py` in the next 2 steps:

```bash
ros2 run hj_filter nominal_node --ros-args -p speed:=0.18 -p yaw_rate:=0.0
```

Now drive the robot to the intended start position and heading, and confirm with. Or you can use rviz2 and reset the pose. If you left origin at 0 in robot.json then you will need to set the pose near the map origin:

```bash
ros2 topic echo /robot_pose --once
```

Once it's in position, launch the filter and the robot will start moving:

```bash
ros2 launch my_robot_controller hj_filter_autostart.launch.py model:=hybrid eps:=0.1 initial_speed_mps:=0.18 deadline_s:=15.0
```