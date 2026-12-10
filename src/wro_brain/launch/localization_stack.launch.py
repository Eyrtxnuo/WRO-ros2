import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    desc_pkg = get_package_share_directory('wro_robot_description')
    brain_pkg = get_package_share_directory('wro_brain')
    slam_pkg = get_package_share_directory('slam_toolbox')

    xacro_file = os.path.join(desc_pkg, 'urdf', 'wro_robot.urdf.xacro')
    robot_description = xacro.process_file(xacro_file).toxml()

    ekf_config = os.path.join(brain_pkg, 'config', 'ekf.yaml')
    slam_config = os.path.join(brain_pkg, 'config', 'slam_wro_loc.yaml')

    return LaunchDescription([
        # 0. Modello URDF e TF statici dei sensori (senza GUI)
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description}]
        ),

        # Garantisce il collegamento TF per gyro_link usato da /imu/data
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=[
                '--x', '0.0', '--y', '0.0', '--z', '0.05',
                '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0',
                '--frame-id', 'base_link', '--child-frame-id', 'gyro_link'
            ]
        ),

        # STADIO 1: Fusione Encoder (/odom) + IMU (/imu/data) -> pubblica odom -> base_footprint
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[ekf_config]
        ),

        # STADIO 2: Localizzazione LiDAR (/scan) sulla mappa -> pubblica map -> odom
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(slam_pkg, 'launch', 'online_async_launch.py')
            ),
            launch_arguments={
                'slam_params_file': slam_config,
                'use_sim_time': 'false'
            }.items()
        ),
    ])