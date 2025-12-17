import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, ExecuteProcess, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    pkg_dev = get_package_share_directory('dev')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    
    map_file_path = os.path.join(pkg_dev, 'maps', 'mappa_facility.yaml')
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    params_file = os.path.join(nav2_bringup_dir, 'params', 'nav2_params.yaml')

    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'bringup_launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'map': map_file_path,
            'params_file': params_file,
            'autostart': 'true',
            'set_initial_pose': 'true',
            'initial_pose_x': '5.0',    # Coordinata X dello spawn
            'initial_pose_y': '-1.0',   # Coordinata Y dello spawn
            'initial_pose_z': '0.0',
            'initial_pose_yaw': '-3.14' # Rotazione dello spawn 
        }.items()
    )

    set_initial_pose_cmd = ExecuteProcess(
        cmd=[
            'ros2', 'topic', 'pub', '-1', '/initialpose', 
            'geometry_msgs/msg/PoseWithCovarianceStamped',
            '{ header: { frame_id: "map" }, pose: { pose: { position: { x: 5.0, y: -1.0, z: 0.0 }, orientation: { x: 0.0, y: 0.0, z: 1.0, w: 0.0 } } } }'
        ],
        output='screen'
    )

    # Ritarda il comando di 4 secondi per dare tempo ad AMCL di accendersi
    delayed_initial_pose = TimerAction(
        period=4.0,
        actions=[set_initial_pose_cmd]
    )

    
    return LaunchDescription([
        nav2_launch,
        delayed_initial_pose
    ])