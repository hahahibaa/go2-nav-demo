"""RViz2 view of the Go2 construction site (ROS 2 Humble).

    ros2 launch "<repo>/sim/ros/view_site.launch.py"
    ros2 launch ".../ros/view_site.launch.py" view:=closeup      # angled close-up of the Go2 at the gate

Starts: site_viz.py (markers + Go2 joint states), robot_state_publisher (Go2 URDF),
static TF map -> base_link at wp_01, and rviz2 with ros/site_<view>.rviz.
The project path contains a space, which file:// mesh URIs do not like, so a space-free
symlink ~/.go2_site_link -> project is created and used for every path.
"""
import json
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PROJECT = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
LINK = os.path.expanduser("~/.go2_site_link")


def setup(context, *args, **kwargs):
    if os.path.realpath(LINK) != PROJECT:
        if os.path.islink(LINK):
            os.remove(LINK)
        os.symlink(PROJECT, LINK)
    urdf = open(os.path.join(LINK, "ros", "go2.urdf.in")).read().replace("@MESH_DIR@", os.path.join(LINK, "ros", "meshes", "go2"))
    meta = json.load(open(os.path.join(LINK, "site_metadata.json")))
    r = meta["robot"]
    x, y, z = r["position"]
    yaw = r["yaw_deg"] * 3.141592653589793 / 180.0
    view = LaunchConfiguration("view").perform(context)
    return [
        ExecuteProcess(cmd=["python3", os.path.join(LINK, "ros", "site_viz.py"), "--root", LINK], output="screen"),
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
             parameters=[{"robot_description": urdf}]),
        Node(package="tf2_ros", executable="static_transform_publisher", name="go2_at_wp01",
             arguments=["--x", str(x), "--y", str(y), "--z", str(z + r["base_height_m"]), "--yaw", str(yaw),
                        "--frame-id", "map", "--child-frame-id", "base_link"]),
        Node(package="rviz2", executable="rviz2", output="screen",
             arguments=["-d", os.path.join(LINK, "ros", f"site_{view}.rviz")]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("view", default_value="overview", description="overview | closeup"),
        OpaqueFunction(function=setup),
    ])
