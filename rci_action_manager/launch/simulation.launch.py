from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # 1. 패키지 경로 설정
    mujoco_ros2_dir = get_package_share_directory("mujoco_ros2")
    rci_action_manager_dir = get_package_share_directory("rci_action_manager")

    # 2. MuJoCo 설정 파일 경로
    mujoco_config = os.path.join(
        mujoco_ros2_dir,
        "config",
        "mujoco_ros2.yaml",
    )
    # 2. MuJoCo 설정 파일 경로
    openarm_config = os.path.join(
        rci_action_manager_dir,
        "config",
        "franka_controller.yaml",
    )

    # 3. 노드 정의: MuJoCo bridge
    mujoco_node = Node(
        package="mujoco_ros2",
        executable="sim_node",
        name="mujoco_ros2_bridge",
        output="screen",
        parameters=[mujoco_config],
    )

    # 4. 노드 정의: rci_action_manager simulation (simulation.cpp)
    # CMakeLists.txt의 add_executable(${PROJECT_NAME}_simulation ...) 에 따라 
    # 실행 파일명은 rci_action_manager_simulation 입니다.
    simulation_node = Node(
        package="rci_action_manager",
        executable="rci_action_manager_simulation",
        name="rci_simulation_node",
        output="screen",
        parameters=[openarm_config]
    )

    return LaunchDescription([
        mujoco_node,
        simulation_node,
    ])