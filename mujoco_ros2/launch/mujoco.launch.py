from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import Command
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    # configs
    mujoco_config = os.path.join(
        get_package_share_directory("mujoco_ros2"),
        "config",
        "mujoco_ros2.yaml",
    )



    # 1) MuJoCo bridge
    robot_node = Node(
        package="mujoco_ros2",
        executable="sim_node",
        name="mujoco_ros2_bridge",
        output="screen",
        parameters=[mujoco_config],
    )


    return LaunchDescription([
        robot_node,
    ])