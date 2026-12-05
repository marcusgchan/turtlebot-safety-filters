## Introduction

The following explains how to run turtlebot3 with optimized_dp package. If you are interested to run with the learned HJ safety filter, checkout [hj_reach_filter_robot_setup.md](hj_reach_filter_robot_setup.md). The following instructions assume you have optimized_dp and ros environment setup with a working connection to the turtlebot3 robot. You can use [this](environmnet-setup.md) to setup your ros environment.

## Compute offline

In optimized_dp, run the following command. You can copy over the file from examples/turtlebot_4d_avoid_test.py in this repo to optimized_dp as it is slightly different. You will need to follow the setup in optimized_dp for the conda environment.

```sh
conda activate odp
python examples/turtlebot_4d_avoid_test.py
```

## Build the package

Prerequsits: enter into environment with ros installed.

```sh
colcon build --packages-select my_robot_controller --symlink-install
```

## Launch nodes

You will need to update the path in `src/my_robot_controller/my_robot_controller/safety_filter.py` and point it to the .npz file with the solved HJI equation:

```python
DEFAULT_VALUE_FUNCTION_PATH = str(
    Path.home() / "repos" / "optimized_dp" / "turtlebot_4d_avoid_value_function.npz"
)
```

Run the following command on the turtlebot:

```sh
ros2 launch turtlebot3_bringup robot.launch.py
```

Ensure your laptop can reach the robot. You can test with ros topic list command.

Use the launch command on your laptop to automatically, launch the 3 nodes (obstacle_detector, safety_filter, drive_foward).

This will drive the robot forward and for all clustered objects detected from the lidar sensor, look up the safety value. Then it picks the minimum and runs the safety filter on that object.

```sh
ros2 launch my_robot_controller safety_filter.launch.py
```

If you want Lidar infomation for debugging, launch visualizer node:

```sh
ros2 launch my_robot_controller obstacle_detector.launch.py
```
