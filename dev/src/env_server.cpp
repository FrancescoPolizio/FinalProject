#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "gazebo_msgs/srv/set_entity_state.hpp"

using std::placeholders::_1;
using std::placeholders::_2;

class EnvironmentServer : public rclcpp::Node
{
public:
    EnvironmentServer() : Node("environment_server")
    {

        //1. GESTIONE PORTE 
        door1_cmd_pub_ = this->create_publisher<std_msgs::msg::Float64>("/door_1/cmd_pos", 10);
        door2_cmd_pub_ = this->create_publisher<std_msgs::msg::Float64>("/door_2/cmd_pos", 10);
        door1_service_ = this->create_service<std_srvs::srv::SetBool>(
            "open_door_north", std::bind(&EnvironmentServer::handle_door1_request, this, _1, _2));
        pwd_sub_ = this->create_subscription<std_msgs::msg::String>(
            "security/password_input", 10, std::bind(&EnvironmentServer::check_password_callback, this, _1));
        access_pub_ = this->create_publisher<std_msgs::msg::Bool>("security/access_granted", 10);

        // Ascolta quando il manipolatore ha finito
        sub_manipulator_done_ = this->create_subscription<std_msgs::msg::Empty>(
            "/task/manipulator_done", 10, 
            [this](const std_msgs::msg::Empty::SharedPtr msg) {
                (void)msg;
                if (!load_complete_) {
                    RCLCPP_INFO(this->get_logger(), "PONTE: Manipolatore ha finito. Attivo segnale per Robot Mobile.");
                    load_complete_ = true;
                    pub_mission_start_->publish(std_msgs::msg::Empty());
                }
            });


        // Publisher per dire al robot di partire
        rclcpp::QoS qos_profile(1);
        qos_profile.transient_local(); 
        qos_profile.reliable();
        pub_mission_start_ = this->create_publisher<std_msgs::msg::Empty>("/task/mobile_start", qos_profile);

        // DELOADING (teletrasporto)
        unload_sub_ = this->create_subscription<std_msgs::msg::Empty>(
            "/task/unload_complete", 10, std::bind(&EnvironmentServer::unload_callback, this, _1));
        
        gazebo_set_state_client_ = this->create_client<gazebo_msgs::srv::SetEntityState>("/set_entity_state");

        
        // Servizio per attivare/disattivare la colla (attacco cubo al mobile robot)
        glue_service_ = this->create_service<std_srvs::srv::SetBool>(
            "glue_cube", 
            [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
                   std::shared_ptr<std_srvs::srv::SetBool::Response> res) {
                glue_active_ = req->data;
                res->success = true;
                res->message = req->data ? "Colla ATTIVA" : "Colla DISATTIVATA";
                RCLCPP_INFO(this->get_logger(), "Stato Colla: %s", req->data ? "ON" : "OFF");
            });

        // Timer veloce (20Hz) per forzare la posizione del cubo
        glue_timer_ = this->create_wall_timer(std::chrono::milliseconds(50), 
            std::bind(&EnvironmentServer::glue_update, this));

        RCLCPP_INFO(this->get_logger(), "Environment Server: PRONTO (Porte + Sync + Colla).");
    }

private:
    
    const std::string SECRET_PASS = "OPENSESAME";
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr door1_cmd_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr door2_cmd_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr access_pub_;
    rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr door1_service_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr pwd_sub_;
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr unload_sub_;
    rclcpp::Client<gazebo_msgs::srv::SetEntityState>::SharedPtr gazebo_set_state_client_;

    
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr sub_manipulator_done_;
    rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr pub_mission_start_;
    rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr glue_service_;
    rclcpp::TimerBase::SharedPtr glue_timer_;
    bool load_complete_ = false;
    bool glue_active_ = false;

    
    void handle_door1_request(const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
                              std::shared_ptr<std_srvs::srv::SetBool::Response> response)
    {
        move_door(door1_cmd_pub_, request->data ? 2.1 : 0.0);
        response->success = true;
        response->message = request->data ? "Porta Aperta" : "Porta Chiusa";
    }

    void check_password_callback(const std_msgs::msg::String::SharedPtr msg)
    {
        auto result = std_msgs::msg::Bool();
        if (msg->data == SECRET_PASS) {
            move_door(door2_cmd_pub_, 2.1);
            result.data = true;
        } else {
            move_door(door2_cmd_pub_, 0.0);
            result.data = false;
        }
        access_pub_->publish(result);
    }

    void move_door(rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub, double value)
    {
        auto msg = std_msgs::msg::Float64();
        msg.data = value;
        pub->publish(msg);
    }

    
    void unload_callback(const std_msgs::msg::Empty::SharedPtr msg)
    {
        (void)msg;
        RCLCPP_INFO(this->get_logger(), "Ricevuto segnale scarico. Reset Cubo...");

        // Sicurezza: Disattiva la colla prima di teletrasportare via
        glue_active_ = false; 

        if (!gazebo_set_state_client_->wait_for_service(std::chrono::seconds(1))) {
            RCLCPP_ERROR(this->get_logger(), "Gazebo service non disponibile!");
            return;
        }

        auto request = std::make_shared<gazebo_msgs::srv::SetEntityState::Request>();
        request->state.name = "heavy_cube"; 
        request->state.pose.position.x = 5.0; // Reset al tavolo
        request->state.pose.position.y = 1.0;
        request->state.pose.position.z = 0.4; 
        request->state.pose.orientation.w = 1.0;
        request->state.reference_frame = "world";

        gazebo_set_state_client_->async_send_request(request);
    }

    
    void glue_update() 
    {
        if (!glue_active_) return;

        // Teletrasporta continuamente il cubo relativo al robot mobile
        auto request = std::make_shared<gazebo_msgs::srv::SetEntityState::Request>();
        request->state.name = "heavy_cube";
        
        
        request->state.reference_frame = "base_link"; // Relativo al robot mobile
        
        request->state.pose.position.x = 0.20; 
        request->state.pose.position.y = 0.0;
        request->state.pose.position.z = 0.45; 
        request->state.pose.orientation.w = 1.0;

        gazebo_set_state_client_->async_send_request(request);
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<EnvironmentServer>());
    rclcpp::shutdown();
    return 0;
}