from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
import os


def generate_launch_description():
    # Get package share directory
    pkg_share = FindPackageShare('pgm_map_creator_ignition')
    
    # World file argument
    world_file_arg = DeclareLaunchArgument(
        'world',
        default_value='example_world.sdf',
        description='Name of the world file to load'
    )
    
    # Build world path
    world_path = PathJoinSubstitution([
        pkg_share,
        'worlds',
        LaunchConfiguration('world')
    ])

    # Set IGN_GAZEBO_SYSTEM_PLUGIN_PATH untuk load custom plugin
    plugin_path = PathJoinSubstitution([pkg_share, '..', '..', 'lib', 'pgm_map_creator_ignition'])
    
    set_plugin_path = SetEnvironmentVariable(
        name='IGN_GAZEBO_SYSTEM_PLUGIN_PATH',
        value=[plugin_path, ':', os.environ.get('IGN_GAZEBO_SYSTEM_PLUGIN_PATH', '')]
    )

    # Launch Ignition Gazebo
    gz_sim = ExecuteProcess(
        cmd=['ign', 'gazebo', world_path, '-v', '4', '-r'],
        output='screen'
    )

    return LaunchDescription([
        world_file_arg,
        set_plugin_path,
        gz_sim,
    ])
