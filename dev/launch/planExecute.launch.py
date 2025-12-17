import os
import yaml
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration, Command, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory

# UTILITY FUNCTION TO LOAD YAML PARAMETERS
def load_yaml(package_name, file_path):
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)
    
    try:
        with open(absolute_file_path, 'r') as file:
            return yaml.safe_load(file)
    except EnvironmentError: 
        return None

def generate_launch_description():
    
    
    #pkg where the executable is stored
    cpp_node_package = "dev" 
    
    # MOVEIT CONFIG PKG
    moveit_config_package = "ur_moveit_config" 
    
    # URDF/XACRO DESCRIPTION
    description_package = "dev"

    # FILE NAME SETTING
    urdf_file_name = "ur10e_gripper.xacro" 
    srdf_file_name = "ur.srdf.xacro"      
    
    #LOADING PARAMETERS

    # ROBOT DESCRIPTION (URDF)
    robot_description_content = Command(
        ['xacro ', PathJoinSubstitution([FindPackageShare(description_package), "urdf", urdf_file_name]),
         ' ',
         'name:=ur10e_gripper',
         ' ',
         'prefix:=""'
         ]
    )
    robot_description = {"robot_description": robot_description_content}

    #  ROBOT DESCRIPTION SEMANTIC (SRDF)
    robot_description_semantic_content = Command(
        ['xacro ', PathJoinSubstitution([FindPackageShare(moveit_config_package), "srdf", srdf_file_name]),
         ' ',
         'name:=ur10e_gripper',
         ' ',
         'prefix:=""'
         ]
    )
    robot_description_semantic = {"robot_description_semantic": robot_description_semantic_content}

    #  KINEMATICS 
    kinematics_yaml = load_yaml(moveit_config_package, "config/kinematics.yaml")
    if kinematics_yaml and '/**' in kinematics_yaml:
        kinematics_yaml = kinematics_yaml['/**']['ros__parameters']
    # JOINT LIMITS 
    joint_limits_yaml = load_yaml(moveit_config_package, "config/joint_limits.yaml")

    # E. PLANNING PIPELINES (OMPL)
    ompl_planning_pipeline_config = {
        "move_group": {
            "planning_plugin": "ompl_interface/OMPLPlanner",
            "request_adapters": """default_planner_request_adapters/AddTimeOptimalParameterization default_planner_request_adapters/FixWorkspaceBounds default_planner_request_adapters/FixStartStateBounds default_planner_request_adapters/FixStartStateCollision default_planner_request_adapters/FixStartStatePathConstraints""",
            "start_state_max_bounds_error": 0.1,
        }
    }
    # OMPL specifics
    ompl_planning_yaml = load_yaml(moveit_config_package, "config/ompl_planning.yaml")
    ompl_planning_pipeline_config["move_group"].update(ompl_planning_yaml)


    # NODE DEFINITION

    
    pick_place_node = Node(
        package=cpp_node_package,
        executable="pick_place_node", 
        name="pick_place_task_node",
        output="screen",
        parameters=[
            robot_description,
            robot_description_semantic,
            kinematics_yaml,
            joint_limits_yaml,
            ompl_planning_pipeline_config,
            {"use_sim_time": True} 
        ],
    )

    return LaunchDescription([
        pick_place_node
    ])