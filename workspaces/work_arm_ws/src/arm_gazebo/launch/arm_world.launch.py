import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
import xacro

def generate_launch_description():
    # 1. Processar o arquivo Xacro
    pkg_description = get_package_share_directory('arm_description')
    xacro_file = os.path.join(pkg_description, 'urdf', 'arm.urdf.xacro')
    robot_description_raw = xacro.process_file(xacro_file).toxml()

    # 2. Configurar o Robot State Publisher
    node_robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description_raw, 'use_sim_time': True}]
    )

    # 3. Lançar o Gazebo (Mundo vazio)
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')]),
    )

    # 4. Spawn do robô no Gazebo
    spawn_entity = Node(package='gazebo_ros', executable='spawn_entity.launch.py',
                        arguments=['-topic', 'robot_description', '-entity', 'work_arm'],
                        output='screen')

    return LaunchDescription([
        node_robot_state_publisher,
        gazebo,
        spawn_entity,
    ])
