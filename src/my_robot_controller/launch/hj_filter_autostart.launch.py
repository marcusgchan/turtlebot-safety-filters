"""reach_filter_node alone, auto-starting immediately instead of waiting for the ~/start service.

Same parameters as turtlebot-hj-safety-filter's hj_filter_pkg/launch/filter.launch.py, except
auto_start is forced True: as soon as the node has both a pose (from robot_pose_publisher) and a
nominal command (from nominal_node, which can already be running -- it only publishes to
/cmd_vel_nominal and causes no motion by itself), it starts the deadline clock on its very next
tick. No manual service call needed.

Intended workflow: position the robot manually first (nominal_node can already be running in the
background, harmlessly), confirm with `ros2 topic echo /robot_pose --once`, then launch this --
driving and the deadline clock both begin immediately.

IMPORTANT: with runup_s=0, start_run() fires on the very first tick, before the node ever gets a
chance to pick up nominal_node's speed on its own (that pickup normally happens during the
pass-through phase, which this skips). Pass initial_speed_mps explicitly, matching whatever speed
you gave nominal_node, or the filter starts thinking the robot is at rest (v=0) regardless of what
nominal_node is actually commanding -- given how small the model's acceleration bound is after
scaling, that leaves the robot crawling near-zero speed for most of the run.

    ros2 launch my_robot_controller hj_filter_autostart.launch.py model:=hybrid deadline_s:=15.0 \\
      initial_speed_mps:=0.084   # match whatever you passed to nominal_node's speed
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def find_hj_filter_repo():
    return os.environ.get("HJ_FILTER_REPO", os.path.expanduser("~/repos/turtlebot-hj-safety-filter"))


def setup(context):
    get = lambda name: LaunchConfiguration(name).perform(context)
    repo = get("repo")
    model_path = os.path.join(repo, "models", "reach4d", f"{get('model')}_seed1.npz")
    config_path = get("robot_config") or os.path.join(repo, "hj_filter_pkg", "config", "robot.json")
    if not os.path.isfile(model_path):
        raise RuntimeError(f"model not found: {model_path}. Pass repo:=/path/to/turtlebot-hj-safety-filter")
    return [Node(package="hj_filter", executable="reach_filter_node", output="screen",
                 parameters=[{"model_path": model_path, "robot_config": config_path, "eps": float(get("eps")),
                              "eps_release": float(get("eps_release")), "deadline_s": float(get("deadline_s")),
                              "speed_source": get("speed_source"), "pose_topic": get("pose_topic"),
                              "nominal_topic": get("nominal_topic"), "cmd_topic": get("cmd_topic"),
                              "auto_start": True, "runup_s": float(get("runup_s")),
                              "initial_speed_mps": float(get("initial_speed_mps")),
                              "log_csv": get("log_csv")}])]


def generate_launch_description():
    args = [("model", "hybrid"), ("eps", "0.1"), ("eps_release", "-1.0"), ("deadline_s", "15.0"),
            ("speed_source", "command"), ("pose_topic", "/robot_pose"), ("nominal_topic", "/cmd_vel_nominal"),
            ("cmd_topic", "/cmd_vel"), ("runup_s", "0.0"), ("initial_speed_mps", "0.0"), ("log_csv", ""),
            ("robot_config", ""), ("repo", find_hj_filter_repo())]
    return LaunchDescription([DeclareLaunchArgument(n, default_value=d) for n, d in args] + [OpaqueFunction(function=setup)])
