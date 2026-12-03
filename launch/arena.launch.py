import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def _setup(context):
    lane = LaunchConfiguration("lane").perform(context)
    use_rviz = LaunchConfiguration("rviz").perform(context) == "true"
    rviz_cfg = os.path.join(get_package_share_directory("asv_arena"), "rviz", "arena.rviz")
    fname = "asv_arena_right.sdf" if lane == "right" else "asv_arena.sdf"
    world = os.path.join(get_package_share_directory("asv_arena"), "worlds", fname)
    bridge = Node(
        package="ros_gz_bridge", executable="parameter_bridge", output="screen",
        arguments=[
            "/model/asv/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
            "/model/asv/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry",
            "/camera/surface/image@sensor_msgs/msg/Image[gz.msgs.Image",
            "/camera/underwater/image@sensor_msgs/msg/Image[gz.msgs.Image",
        ],
        remappings=[("/model/asv/cmd_vel", "/cmd_vel"), ("/model/asv/odometry", "/odom")],
    )
    mission = Node(package="asv_arena", executable="mission", output="screen",
                   parameters=[{"lane": lane}])
    acts = [ExecuteProcess(cmd=["gz", "sim", "-r", world], output="screen"), bridge, mission]
    if use_rviz:
        acts.append(Node(package="rviz2", executable="rviz2", arguments=["-d", rviz_cfg], output="log"))
    return acts


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("lane", default_value="left"),
        DeclareLaunchArgument("rviz", default_value="true"),
        OpaqueFunction(function=_setup),
    ])
