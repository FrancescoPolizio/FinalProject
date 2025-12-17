import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction, ExecuteProcess, RegisterEventHandler, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch.event_handlers import OnShutdown
from launch.conditions import IfCondition, UnlessCondition

def generate_launch_description():
    pkg_share = get_package_share_directory('dev')
    arm_pkg_share = get_package_share_directory('ur_description')
    diffDrive_pkg_share = get_package_share_directory('neo_simulation2')
    ekf_config_path = os.path.join(pkg_share, 'config', 'ekf.yaml')

    # Paths
    world_file = os.path.join(pkg_share, 'world', 'facility_env.sdf')
    payload_file = os.path.join(pkg_share, 'world', 'payload.sdf')
    xacro_arm = os.path.join(pkg_share, 'urdf', 'ur10e_gripper.xacro')
    urdf_mobile = os.path.join(diffDrive_pkg_share, 'robots/mp_400', 'mp_400.urdf')
    controllers_file = os.path.join(pkg_share, 'config', 'my_controllers.yaml')

    # Arm Config
    ur_type = 'ur10e'
    joint_limit_params = os.path.join(arm_pkg_share, 'config', ur_type, 'joint_limits.yaml')
    kinematics_params = os.path.join(arm_pkg_share, 'config', ur_type, 'default_kinematics.yaml')
    physical_params = os.path.join(arm_pkg_share, 'config', ur_type, 'physical_parameters.yaml')
    visual_params = os.path.join(arm_pkg_share, 'config', ur_type, 'visual_parameters.yaml')

    configBridgeForMP400 = os.path.join(diffDrive_pkg_share, 'configs/gz_bridge/', 'gz_bridge_config.yaml')

    # Launch Arguments
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    start_controller_manager = LaunchConfiguration('start_controller_manager', default='true')
    use_navigation = LaunchConfiguration('use_navigation', default='true')
    
    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation clock'
    )

    # 1. Gazebo Sim
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={
            'gz_args': f'-r {world_file}',
            'use_sim_time': use_sim_time
        }.items(),
    )

    # 2. Arm Robot State Publisher & Spawn
    robot_desc_arm = Command([
        'xacro ', xacro_arm,
        ' name:=industrial_arm', ' ur_type:=', ur_type, ' sim_ignition:=true',
        ' simulation_controllers:=', controllers_file,
        ' joint_limit_params:=', joint_limit_params,
        ' kinematics_params:=', kinematics_params,
        ' physical_params:=', physical_params,
        ' visual_params:=', visual_params,
    ])
    
    node_robot_state_publisher_arm = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_desc_arm,
            'use_sim_time': use_sim_time
        }]
    )

    spawn_arm = Node(
        package='ros_gz_sim', 
        executable='create',
        arguments=[
            '-name', 'industrial_arm', 
            '-topic', '/robot_description', 
            '-x', '0.0', '-y', '0.0', '-z', '0.0'
        ],
        output='screen'
    )

    # 3. Mobile Robot State Publisher & Spawn
    with open(urdf_mobile, 'r') as infp:
        robot_desc_mobile = infp.read()

    node_robot_state_publisher_mobile = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='mobile_robot_state_publisher', 
        output='screen',
        parameters=[{
            'robot_description': robot_desc_mobile,
            'use_sim_time': use_sim_time
        }],
        remappings=[
            ('/robot_description', '/mobile_robot_description') 
        ]
    )

    spawn_mobile = Node(
        package='ros_gz_sim', 
        executable='create',
        arguments=[
            '-name', 'mp_400',
            '-topic', '/mobile_robot_description', 
            '-x', '5.0', '-y', '-1.00', '-z', '0.05', '-Y', '-3.14'
        ],
        output='screen'
    )

    

    # 5. Bridge
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{
            'config_file': configBridgeForMP400, 
            'use_sim_time': use_sim_time
        }],
        remappings=[
            ('/mobile/scan', '/scan'),
            ('/mobile/cmd_vel', '/cmd_vel'),
            ('/mobile/odom', '/odom'),
            ('/world/industrial_loop_facility/model/mp_400/joint_state', '/mobile/joint_states') 
        ],
        output='screen'
    )

    # 6. Payload
    spawn_payload = Node(
        package='ros_gz_sim', 
        executable='create',
        arguments=[
            '-name', 'heavy_cube', 
            '-file', payload_file, 
            '-x', '5.0', '-y', '1.00', '-z', '0.4'
        ],
        output='screen'
    )
    
    # 7. Controllers - DELAYED to ensure controller_manager is ready
    spawn_controllers = TimerAction(
        period=5.0, 
        actions=[
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=['joint_state_broadcaster'],
                output='screen',
                condition=IfCondition(start_controller_manager)
            ),
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=['joint_trajectory_controller'],
                output='screen',
                condition=IfCondition(start_controller_manager)
            ),
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=['gripper_controller'],
                output='screen',
                condition=IfCondition(start_controller_manager)
            )
        ]
    )

    # 8. EKF
    robot_localization_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_config_path, {'use_sim_time': use_sim_time}]
    )

    delayed_ekf = TimerAction(period=8.0, actions=[robot_localization_node])

    static_tf_world_to_map = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='world_to_map_broadcaster',
        
        arguments=['5.0', '-1.0', '0.05', '-3.14', '0', '0', 'world', 'map'], 
        output='screen'
        
    )

    static_tf_map_to_odom = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_to_odom_broadcaster',
        arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom'], 
        output='screen',
        condition=UnlessCondition(use_navigation)
    )

    return LaunchDescription([
        declare_use_sim_time_cmd,
        gazebo,
        node_robot_state_publisher_arm,
        spawn_arm,
        node_robot_state_publisher_mobile,
        spawn_mobile,
        bridge,
        TimerAction(period=2.0, actions=[spawn_payload]),
        spawn_controllers,
        delayed_ekf,
        static_tf_world_to_map,
        static_tf_map_to_odom,
        RegisterEventHandler(
            event_handler=OnShutdown(
                on_shutdown=[
                    ExecuteProcess(cmd=['pkill', '-9', '-f', 'ign gazebo'], output='screen'),
                    ExecuteProcess(cmd=['pkill', '-9', '-f', 'ros2'], output='screen'),
                    ExecuteProcess(cmd=['pkill', '-9', '-f', 'robot_state_publisher'], output='screen'),
                    ExecuteProcess(cmd=['pkill', '-9', '-f', 'gzserver'], output='screen'),
                    ExecuteProcess(cmd=['pkill', '-9', '-f', 'gzclient'], output='screen'),
                    ExecuteProcess(cmd=['pkill', '-9', '-f', 'movegroup'], output='screen'),
                    ExecuteProcess(cmd=['pkill', '-9', '-f', 'rviz2'], output='screen'),
                    ExecuteProcess(cmd=['pkill', '-9', '-f', 'servo_node_main'], output='screen'),
                    ExecuteProcess(cmd=['pkill', '-9', '-f', 'ekf_node'], output='screen'),
                    ExecuteProcess(cmd=['ros2', 'daemon', 'stop'], output='screen')
                ]
            )
        )
    ])

