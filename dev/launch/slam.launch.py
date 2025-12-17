import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    
    dev_pkg = get_package_share_directory('dev')
    
    slam_config_file_path = os.path.join(dev_pkg, 'config', 'mapper_params_online_async.yaml')
    
    slam_params_file = LaunchConfiguration('slam_params_file')

    rviz_config_dir = os.path.join(get_package_share_directory('dev'), 'rviz', 'slam_config.rviz')

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true')

    declare_slam_params_file_cmd = DeclareLaunchArgument(
        'slam_params_file',
        default_value=slam_config_file_path,
        description='Full path to the ROS2 parameters file to use for the slam_toolbox node')

    start_async_slam_toolbox_node = Node(
        parameters=[
          slam_params_file, 
          {'use_sim_time': use_sim_time}
        ],
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen')
    
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_dir], 
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    delayed_rviz_node = TimerAction(
        period=5.0, 
        actions=[rviz_node]
    )

    return LaunchDescription([
        declare_use_sim_time_cmd,
        declare_slam_params_file_cmd,
        start_async_slam_toolbox_node,
        delayed_rviz_node
    ])