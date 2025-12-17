#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <geometry_msgs/msg/pose.hpp>
#include <thread>
#include <vector>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <rclcpp/qos.hpp>


const std::string ARM_GROUP_NAME = "arm_ur10e_gripper_manipulator";  
const std::string GRIPPER_GROUP_NAME = "gripper";

// GRIPPER POSES (SRDF)
const std::string GRIPPER_OPEN = "open";              
const std::string GRIPPER_CLOSE = "close";
const std::string GRIPPER_GRASP = "grasp_box";              

// REFERENCE FRAME
const std::string WORLD_FRAME_ID = "world";

// PAYLOAD
const double PAYLOAD_SIZE = 0.06;                     
const double PAYLOAD_X = 5.0;                         
const double PAYLOAD_Y = 1.00;                         
const double GRASP_HEIGHT_Z_CORRECTED = 0.20; 
const double SAFETY_CLEARANCE = 0.15; 

// MOBILE ROBOT 
const double MOBILE_ROBOT_L = 0.6;                    
const double MOBILE_ROBOT_W = 0.57;                    
const double MOBILE_ROBOT_H = 0.42;                    
const double TARGET_PLACE_X = 5;                   
const double TARGET_PLACE_Y = -1.00;                    


class PickPlaceTask : public rclcpp::Node
{
public:
    PickPlaceTask() : Node("pick_place_node") {}

    void run_task(std::shared_ptr<rclcpp::Node> node_ptr);
    
private:
    void setup_environment(moveit::planning_interface::PlanningSceneInterface& psi);
    bool move_to_pose(moveit::planning_interface::MoveGroupInterface& move_group, geometry_msgs::msg::Pose& target);
    bool move_cartesian(moveit::planning_interface::MoveGroupInterface& move_group, double dx, double dy, double dz, bool avoid_collisions);
    void operate_gripper(moveit::planning_interface::MoveGroupInterface& gripper_group, std::string target_name);
    
    
    
    moveit_msgs::msg::CollisionObject create_payload_object();
    moveit_msgs::msg::CollisionObject create_mobile_robot_obstacle();
    moveit_msgs::msg::CollisionObject create_ground_plane();
    
    
    rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr detach_pub_;
    rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr attach_pub_;
    rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr done_pub_;
};




// Ground for collisions
moveit_msgs::msg::CollisionObject PickPlaceTask::create_ground_plane()
{
    moveit_msgs::msg::CollisionObject ground_plane;
    ground_plane.header.frame_id = WORLD_FRAME_ID; 
    ground_plane.id = "ground_plane";

    shape_msgs::msg::SolidPrimitive floor_box;
    floor_box.type = floor_box.BOX;
    floor_box.dimensions = {20.0, 20.0, 0.05}; 

    geometry_msgs::msg::Pose floor_pose;
    floor_pose.position.x = 0.0;
    floor_pose.position.y = 0.0;
    floor_pose.position.z = -0.05; 
    floor_pose.orientation.w = 1.0;

    ground_plane.primitives.push_back(floor_box);
    ground_plane.primitive_poses.push_back(floor_pose);
    ground_plane.operation = ground_plane.ADD;
    return ground_plane;
}

// Payload for collisions
moveit_msgs::msg::CollisionObject PickPlaceTask::create_payload_object()
{
    moveit_msgs::msg::CollisionObject payload;
    payload.header.frame_id = WORLD_FRAME_ID;
    payload.id = "heavy_cube";
    shape_msgs::msg::SolidPrimitive prim_pay;
    prim_pay.type = prim_pay.BOX;
    prim_pay.dimensions = {PAYLOAD_SIZE, PAYLOAD_SIZE, PAYLOAD_SIZE};

    geometry_msgs::msg::Pose pay_pose;
    pay_pose.orientation.w = 1.0;
    pay_pose.position.x = PAYLOAD_X;
    pay_pose.position.y = PAYLOAD_Y;
    pay_pose.position.z = PAYLOAD_SIZE / 2.0; 
    
    payload.primitives.push_back(prim_pay);
    payload.primitive_poses.push_back(pay_pose);
    payload.operation = payload.ADD;
    return payload;
}

// Mobile robot collision box
moveit_msgs::msg::CollisionObject PickPlaceTask::create_mobile_robot_obstacle()
{
    moveit_msgs::msg::CollisionObject obstacle;
    obstacle.header.frame_id = WORLD_FRAME_ID;
    obstacle.id = "receiving_robot_base"; 
    shape_msgs::msg::SolidPrimitive prim_obs;
    prim_obs.type = prim_obs.BOX;
    prim_obs.dimensions = {MOBILE_ROBOT_L , MOBILE_ROBOT_W , MOBILE_ROBOT_H};

    geometry_msgs::msg::Pose obs_pose;
    obs_pose.orientation.w = 1.0;
    obs_pose.position.x = TARGET_PLACE_X;
    obs_pose.position.y = TARGET_PLACE_Y;
    obs_pose.position.z = MOBILE_ROBOT_H / 2.0; 

    obstacle.primitives.push_back(prim_obs);
    obstacle.primitive_poses.push_back(obs_pose);
    obstacle.operation = obstacle.ADD;
    return obstacle;
}

// Scene set-up
void PickPlaceTask::setup_environment(moveit::planning_interface::PlanningSceneInterface& psi)
{
    std::vector<moveit_msgs::msg::CollisionObject> collision_objects;

    collision_objects.push_back(create_ground_plane()); 
    collision_objects.push_back(create_payload_object());
    collision_objects.push_back(create_mobile_robot_obstacle());

    psi.addCollisionObjects(collision_objects);
    RCLCPP_INFO(this->get_logger(), "Environment Objects Added (Ground, Payload, Obstacle)");
    
    rclcpp::sleep_for(std::chrono::seconds(1));
}

// Point-to-Point Motion
bool PickPlaceTask::move_to_pose(moveit::planning_interface::MoveGroupInterface& move_group, geometry_msgs::msg::Pose& target)
{
    move_group.setPoseTarget(target);
    moveit::planning_interface::MoveGroupInterface::Plan my_plan;
    bool success = (move_group.plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);
    if(success) {
        move_group.execute(my_plan);
        return true;
    } else {
        RCLCPP_ERROR(this->get_logger(), "Planning PTP failed!");
        return false;
    }
}

//  Cartesian motion
bool PickPlaceTask::move_cartesian(moveit::planning_interface::MoveGroupInterface& move_group, 
                    double dx, double dy, double dz, 
                    bool check_collision = true) 
{
    std::vector<geometry_msgs::msg::Pose> waypoints;
    geometry_msgs::msg::Pose target_pose = move_group.getCurrentPose().pose;
    
    target_pose.position.x += dx;
    target_pose.position.y += dy;
    target_pose.position.z += dz;
    waypoints.push_back(target_pose);

    moveit_msgs::msg::RobotTrajectory trajectory;
    
    
    double fraction = move_group.computeCartesianPath(
        waypoints, 
        0.05,  
        0.0,  
        trajectory, 
        check_collision // if false doesn't check collisions
    );

    if(fraction > 0.7) { 
        move_group.execute(trajectory);
        return true;
    } else {
        RCLCPP_ERROR(this->get_logger(), "Cartesian path incomplete (only %.2f%%).", fraction * 100.0);
        return false;
    }
}

// Gripper
void PickPlaceTask::operate_gripper(moveit::planning_interface::MoveGroupInterface& gripper_group, std::string target_name)
{
    gripper_group.setMaxVelocityScalingFactor(0.5);
    gripper_group.setMaxAccelerationScalingFactor(0.5);
    gripper_group.setPlanningTime(5.0);
    gripper_group.setGoalJointTolerance(0.1); 
    gripper_group.setGoalPositionTolerance(0.1);

    gripper_group.setNamedTarget(target_name);

    moveit::core::MoveItErrorCode result = gripper_group.move();
    
    if (result == moveit::core::MoveItErrorCode::SUCCESS) {
        RCLCPP_INFO(this->get_logger(), "Gripper action '%s' SUCCESS", target_name.c_str());
    } else {
        RCLCPP_WARN(this->get_logger(), "Gripper action '%s' FAILED. Result: %d", target_name.c_str(), result.val);
    }

    rclcpp::sleep_for(std::chrono::milliseconds(100)); 
}

void PickPlaceTask::run_task(std::shared_ptr<rclcpp::Node> node_ptr)
{
    //scene set-up
    moveit::planning_interface::MoveGroupInterface move_group_arm(node_ptr, ARM_GROUP_NAME);
    moveit::planning_interface::MoveGroupInterface move_group_gripper(node_ptr, GRIPPER_GROUP_NAME);
    moveit::planning_interface::PlanningSceneInterface planning_scene_interface;

    //topic for attach/detach
    auto qos = rclcpp::QoS(rclcpp::KeepLast(1)); 
    qos.transient_local();      
    qos.reliable();

    attach_pub_ = this->create_publisher<std_msgs::msg::Empty>("/gripper/attach", qos);
    detach_pub_ = this->create_publisher<std_msgs::msg::Empty>("/gripper/detach", qos);

    done_pub_ = this->create_publisher<std_msgs::msg::Empty>("/task/manipulator_done", qos);


    //scene  parameters
    move_group_gripper.setGoalJointTolerance(0.5);
    move_group_gripper.setMaxVelocityScalingFactor(0.7); 
    move_group_gripper.setMaxAccelerationScalingFactor(0.7);
    move_group_arm.setMaxVelocityScalingFactor(0.7);
    move_group_arm.setMaxAccelerationScalingFactor(0.7);
    move_group_arm.setPlanningTime(20.0); 
    move_group_arm.setNumPlanningAttempts(20); 

    RCLCPP_INFO(this->get_logger(), "=== START ===");

    // SETUP
    setup_environment(planning_scene_interface);

    
    // Reset Physics
    
    detach_pub_->publish(std_msgs::msg::Empty());
    rclcpp::sleep_for(std::chrono::milliseconds(100));
    
    
    //PICK 
    
    // 1.1 Move to Pre-Grasp Pose
    geometry_msgs::msg::Pose target_pose;
    
    
    target_pose.orientation.x = 1.0; 
    target_pose.orientation.y = 0.0;
    target_pose.orientation.z = 0.0;
    target_pose.orientation.w = 0.0; 

    target_pose.position.x = PAYLOAD_X-0.1;
    target_pose.position.y = PAYLOAD_Y;
    target_pose.position.z = 0.80; 
    
    RCLCPP_INFO(this->get_logger(), "1. Moving to Pre-Grasp Pose...");
    if(!move_to_pose(move_group_arm, target_pose)) return;

    // open gripper
    operate_gripper(move_group_gripper, GRIPPER_OPEN);


    

    // 1.3 Cartesian movement to get down
    RCLCPP_INFO(this->get_logger(), "2. Approaching Payload...");
    double current_z = move_group_arm.getCurrentPose().pose.position.z; 
    double dz_approach = GRASP_HEIGHT_Z_CORRECTED - current_z; 
    
    if(!move_cartesian(move_group_arm, 0.1, 0.0, dz_approach)) return; 
    
    
    RCLCPP_INFO(this->get_logger(), ">>> REMOVING GROUND TEMPORARILY <<<");
    //otherwise the collisions block everything
    std::vector<std::string> ground_id = {"ground_plane"};
    planning_scene_interface.removeCollisionObjects(ground_id);
    rclcpp::sleep_for(std::chrono::milliseconds(500));

    //disable collision between gripper and payload
    std::vector<std::string> touch_links;
    touch_links.push_back("robotiq_85_left_finger_tip_link");  
    touch_links.push_back("robotiq_85_right_finger_tip_link");
    touch_links.push_back("robotiq_85_left_inner_knuckle_link"); 
    touch_links.push_back("robotiq_85_right_inner_knuckle_link");
    touch_links.push_back("robotiq_85_base_link");
    touch_links.push_back("robotiq_85_right_finger_link");
    touch_links.push_back("robotiq_85_left_finger_link");
    touch_links.push_back("robotiq_85_left_knuckle_link");
    touch_links.push_back("robotiq_85_right_knuckle_link");
    
    touch_links.push_back("left_inner_finger_pad");
    touch_links.push_back("right_inner_finger_pad");
    
    touch_links.push_back("arm_tool0");
    
   
    //Logical attachment (for moveit planner)
    move_group_arm.attachObject("heavy_cube", "arm_tool0",touch_links);
    RCLCPP_INFO(this->get_logger(), "3. Object Attached (MoveIt Logical).");
    rclcpp::sleep_for(std::chrono::milliseconds(100));

    
    // Gripper closed
    operate_gripper(move_group_gripper, GRIPPER_CLOSE);
    rclcpp::sleep_for(std::chrono::milliseconds(100)); 


    // physical attachment (gazebo)
    RCLCPP_INFO(this->get_logger(), "Command: GAZEBO ATTACH");
    attach_pub_->publish(std_msgs::msg::Empty());
    rclcpp::sleep_for(std::chrono::milliseconds(1));
    
    RCLCPP_INFO(this->get_logger(), "COMMAND: Attach Payload sent (Gazebo)!");

    

    

    // CArtesian movement to get up
    if(!move_cartesian(move_group_arm, 0.0, 0.0, SAFETY_CLEARANCE, false)) return; 

    /*
    RCLCPP_INFO(this->get_logger(), ">>> RESTORING GROUND PLANE <<<");
    std::vector<moveit_msgs::msg::CollisionObject> collision_objects1;
    collision_objects1.push_back(create_ground_plane());
    planning_scene_interface.addCollisionObjects(collision_objects1);
    rclcpp::sleep_for(std::chrono::milliseconds(100));*/

    //TRANSFER

    target_pose.position.x = 4.8;

    target_pose.position.y = -1.0; 

    target_pose.position.z = 0.85; 

    target_pose.orientation.x = 1.0; 
    target_pose.orientation.y = 0.0;
    target_pose.orientation.z = 0.0;
    target_pose.orientation.w = 0.0; 

    
    if(!move_to_pose(move_group_arm, target_pose)) {
        RCLCPP_ERROR(this->get_logger(), "Failed movement");
    }

    rclcpp::sleep_for(std::chrono::milliseconds(500));    
    RCLCPP_INFO(this->get_logger(), "4. Transferring to Mobile Robot...");

    if(!move_cartesian(move_group_arm, 0.2, 0.0, -SAFETY_CLEARANCE),false) return;


    //RELEASE PAYLOAD 
    
 
    // Open gripper
    operate_gripper(move_group_gripper, GRIPPER_OPEN);
    rclcpp::sleep_for(std::chrono::milliseconds(200));

    // Logical DETACH 
    
    planning_scene_interface.removeCollisionObjects({"heavy_cube"});
    rclcpp::sleep_for(std::chrono::milliseconds(100));

    //physical DETACH  (Gazebo)
    detach_pub_->publish(std_msgs::msg::Empty());
    rclcpp::sleep_for(std::chrono::milliseconds(100));
    RCLCPP_INFO(this->get_logger(), "COMMAND: Detach Payload (Gazebo)");
    rclcpp::sleep_for(std::chrono::seconds(1)); 

    //return to initial pose
    RCLCPP_INFO(this->get_logger(), "7. Going Home...");
    
    move_group_arm.setNamedTarget("arm_home"); 
    move_group_arm.move();

    RCLCPP_INFO(this->get_logger(), "task completed");

    RCLCPP_INFO(this->get_logger(), "contacting mobile robot... (/task/manipulator_done)...");
    done_pub_->publish(std_msgs::msg::Empty());

    RCLCPP_INFO(this->get_logger(), "TRANSMISSION...");
    rclcpp::sleep_for(std::chrono::seconds(2)); 

    // 3. ORA puoi morire in pace
    RCLCPP_INFO(this->get_logger(), "Signal sent. Closing");

}


int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PickPlaceTask>();
    
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    std::thread spinner_thread([&executor]() { executor.spin(); });

    node->run_task(node);

    executor.cancel();
    if (spinner_thread.joinable()) {
        spinner_thread.join();
    }

    rclcpp::shutdown();
    return 0;
}