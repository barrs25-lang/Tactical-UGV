# Launch robot_state_publisher (ARTcar URDF), octomap_server and RViz2 for demo_ROS_artcar_depth.
#
#   ros2 launch ~/Tactical-UGV/sim/chrono/rviz/artcar_rviz.launch.py
#
# The demo itself publishes world -> artcar_chassis and artcar_chassis -> depth_camera on /tf, and the cloud on
# /pointcloud (frame depth_camera).
#
# NOTE: do NOT use sim time here. Chrono::ROS stamps /tf and /pointcloud with the ROS node's (wall) clock, so
# consumers must also run on wall time or TF lookups fail.

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

HERE = os.path.dirname(os.path.abspath(__file__))
URDF = os.path.join(HERE, 'artcar.urdf')
RVIZ_CONFIG = os.path.join(HERE, 'artcar.rviz')


def generate_launch_description():
    with open(URDF, 'r') as f:
        robot_description = f.read()

    return LaunchDescription([
        DeclareLaunchArgument('resolution', default_value='0.1', description='Octomap voxel size [m]'),
        DeclareLaunchArgument('max_range', default_value='10.0', description='Max sensor range integrated [m]'),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': ParameterValue(robot_description, value_type=str)}],
        ),
        # 3D occupancy map built from the depth-camera point cloud
        Node(
            package='octomap_server',
            executable='octomap_server_node',
            name='octomap_server',
            parameters=[{
                'frame_id': 'world',  # map frame; the cloud is transformed into it via /tf
                'resolution': LaunchConfiguration('resolution'),
                'sensor_model.max_range': LaunchConfiguration('max_range'),
                'latch': False,
            }],
            remappings=[('cloud_in', '/pointcloud')],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', RVIZ_CONFIG],
        ),
    ])
