from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import os


def generate_launch_description():
    # Declare arguments
    output_path_arg = DeclareLaunchArgument(
        'output_path',
        default_value='/tmp/map.pgm',
        description='Output path for the PGM map file'
    )
    
    map_name_arg = DeclareLaunchArgument(
        'map_name',
        default_value='map',
        description='Name of the map'
    )
    
    resolution_arg = DeclareLaunchArgument(
        'resolution',
        default_value='0.05',
        description='Map resolution in meters per pixel'
    )
    
    x_min_arg = DeclareLaunchArgument(
        'x_min',
        default_value='-10.0',
        description='Minimum X coordinate'
    )
    
    x_max_arg = DeclareLaunchArgument(
        'x_max',
        default_value='10.0',
        description='Maximum X coordinate'
    )
    
    y_min_arg = DeclareLaunchArgument(
        'y_min',
        default_value='-10.0',
        description='Minimum Y coordinate'
    )
    
    y_max_arg = DeclareLaunchArgument(
        'y_max',
        default_value='10.0',
        description='Maximum Y coordinate'
    )

    # PGM Map Creator Node
    pgm_map_creator_node = Node(
        package='pgm_map_creator_ignition',
        executable='pgm_map_creator_node',
        name='pgm_map_creator',
        output='screen',
        parameters=[{
            'output_path': LaunchConfiguration('output_path'),
            'map_name': LaunchConfiguration('map_name'),
            'resolution': LaunchConfiguration('resolution'),
            'x_min': LaunchConfiguration('x_min'),
            'x_max': LaunchConfiguration('x_max'),
            'y_min': LaunchConfiguration('y_min'),
            'y_max': LaunchConfiguration('y_max'),
        }]
    )

    return LaunchDescription([
        output_path_arg,
        map_name_arg,
        resolution_arg,
        x_min_arg,
        x_max_arg,
        y_min_arg,
        y_max_arg,
        pgm_map_creator_node,
    ])
