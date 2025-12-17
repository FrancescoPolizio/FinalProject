#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include <chrono>
#include <cmath>

using namespace std::chrono_literals;

class MobileMissionNav2 : public rclcpp::Node
{
public:
    using NavigateToPose = nav2_msgs::action::NavigateToPose;
    using GoalHandleNav = rclcpp_action::ClientGoalHandle<NavigateToPose>;

    MobileMissionNav2() : Node("mobile_mission_nav2")
    {
        // --- CLIENT ---
        nav_client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");
        door_north_client_ = this->create_client<std_srvs::srv::SetBool>("open_door_north"); 
        glue_client_ = this->create_client<std_srvs::srv::SetBool>("glue_cube"); 

        // --- PUB/SUB ---
        pwd_pub_ = this->create_publisher<std_msgs::msg::String>("security/password_input", 10);
        unload_pub_ = this->create_publisher<std_msgs::msg::Empty>("/task/unload_complete", 10);
        
        access_sub_ = this->create_subscription<std_msgs::msg::Bool>(
            "security/access_granted", 10, 
            std::bind(&MobileMissionNav2::access_callback, this, std::placeholders::_1));

        // Start when manipulator stops
        rclcpp::QoS qos_profile(1);
        qos_profile.transient_local();
        qos_profile.reliable();

        start_sub_ = this->create_subscription<std_msgs::msg::Empty>(
            "/task/mobile_start", 
            qos_profile, 
            [this](const std_msgs::msg::Empty::SharedPtr msg) {
                (void)msg;
                if (state_ == State::IDLE) {
                    RCLCPP_INFO(this->get_logger(), "START RICEVUTO! Attivo Colla e parto...");
                    call_glue_service(true); 
                    start_mission();
                }
            });
        
        RCLCPP_INFO(this->get_logger(), "Mobile Mission Node: PRONTO.");
    }

private:
    enum class State { 
        IDLE, 
        NAV_TO_ENTRY_CHECKPOINT, 
        WAIT_ENTRY_OPEN,         
        CROSS_ENTRY,             
        NAV_TO_GOAL,             
        UNLOAD_WAIT,             
        NAV_TO_EXIT_CHECKPOINT,  
        OPEN_EXIT,               
        CROSS_EXIT,              
        NAV_TO_HOME              
    };
    
    State state_ = State::IDLE;

    
    int retry_count_ = 0;
    const int MAX_RETRIES = 5; // Riprova 5 volte prima di fallire davvero
    double last_goal_x_, last_goal_y_, last_goal_yaw_; 

    rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
    rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr door_north_client_;
    rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr glue_client_; 

    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pwd_pub_;
    rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr unload_pub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr access_sub_;
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr start_sub_; 
    
    rclcpp::TimerBase::SharedPtr wait_timer_; 

    

    void start_mission()
    {
        retry_count_ = 0; // Reset retries
        RCLCPP_INFO(this->get_logger(), ">>> STEP 1: Avvicinamento Porta SUD <<<");
        state_ = State::NAV_TO_ENTRY_CHECKPOINT;
        
        // CHECKPOINT 1
        send_nav_goal(-1.5, -6.15, 3.14); 
    }

    void nav_result_callback(const GoalHandleNav::WrappedResult & result)
    {
        if (result.code != rclcpp_action::ResultCode::SUCCEEDED) {
            if (retry_count_ < MAX_RETRIES) {
                retry_count_++;
                RCLCPP_WARN(this->get_logger(), "Navigazione fallita/abortita. TENTATIVO DI RIPROVA %d/%d...", retry_count_, MAX_RETRIES);
                
                // Riprova lo stesso identico goal 
                send_nav_goal(last_goal_x_, last_goal_y_, last_goal_yaw_);
                return;
            } else {
                RCLCPP_ERROR(this->get_logger(), "Navigazione FALLITA definitivamente dopo %d tentativi. Stop.", MAX_RETRIES);
                state_ = State::IDLE; // Reset o gestisci errore
                return; 
            }
        }

        //Success -> restart counter
        retry_count_ = 0;

        switch (state_) {
            case State::NAV_TO_ENTRY_CHECKPOINT:
                RCLCPP_INFO(this->get_logger(), "Arrivato al Checkpoint Sud. Invio Password...");
                state_ = State::WAIT_ENTRY_OPEN;
                authenticate_door_2();
                break;

            case State::CROSS_ENTRY:
                RCLCPP_INFO(this->get_logger(), "Sono DENTRO. Vado al Goal...");
                state_ = State::NAV_TO_GOAL;
                send_nav_goal(-8.0, 0.0, -3.14); 
                break;

            case State::NAV_TO_GOAL:
                RCLCPP_INFO(this->get_logger(), "ARRIVATO AL GOAL. Scarico...");
                state_ = State::UNLOAD_WAIT;
                call_glue_service(false); 
                
                wait_timer_ = this->create_wall_timer(2s, [this](){
                    wait_timer_->cancel();
                    perform_unload_procedure();
                });
                break;

            case State::UNLOAD_WAIT: break; 

            case State::NAV_TO_EXIT_CHECKPOINT:
                RCLCPP_INFO(this->get_logger(), "Arrivato al Checkpoint Nord. Apro porta...");
                state_ = State::OPEN_EXIT;
                handle_door_1(true); 
                break;

            case State::CROSS_EXIT:
                RCLCPP_INFO(this->get_logger(), "Uscito. Torno alla Home...");
                handle_door_1(false);
                state_ = State::NAV_TO_HOME;
                send_nav_goal(5.0, -1.0, 0.0); 
                break;

            case State::NAV_TO_HOME:
                RCLCPP_INFO(this->get_logger(), ">>> GIRO COMPLETATO. IDLE <<<");
                state_ = State::IDLE;
                break;

            default: break;
        }
    }

 

    void authenticate_door_2()
    {
        std_msgs::msg::String pwd;
        pwd.data = "OPENSESAME";
        pwd_pub_->publish(pwd);
    }

    void access_callback(const std_msgs::msg::Bool::SharedPtr msg)
    {
        if (state_ == State::WAIT_ENTRY_OPEN && msg->data == true) {
            RCLCPP_INFO(this->get_logger(), "Accesso OK. Attendo apertura fisica (6s per sicurezza)...");
            
            
            wait_timer_ = this->create_wall_timer(6s, [this]() {
                wait_timer_->cancel();
                
                RCLCPP_INFO(this->get_logger(), "Tempo scaduto. ATTRAVERSO!");
                state_ = State::CROSS_ENTRY;
                
                
                send_nav_goal(-5.5, -6.15, 3.14); 
            });
        }
    }

    void perform_unload_procedure()
    {
        auto msg = std_msgs::msg::Empty();
        unload_pub_->publish(msg); 
        RCLCPP_INFO(this->get_logger(), "Segnale Scarico Inviato.");

        wait_timer_ = this->create_wall_timer(3s, [this]() {
            wait_timer_->cancel();
            
            RCLCPP_INFO(this->get_logger(), "Vado verso l'uscita (Nord)...");
            state_ = State::NAV_TO_EXIT_CHECKPOINT;
            
            //CHECKPOINT NORD
            send_nav_goal(-5.0, 6.15, 0.0); 
        });
    }

    void handle_door_1(bool open)
    {
        auto req = std::make_shared<std_srvs::srv::SetBool::Request>();
        req->data = open;
        door_north_client_->async_send_request(req);
        
        if (open) {
        
            wait_timer_ = this->create_wall_timer(6s, [this]() {
                wait_timer_->cancel();
                if (state_ == State::OPEN_EXIT) {
                    RCLCPP_INFO(this->get_logger(), "Porta aperta. ESCO!");
                    state_ = State::CROSS_EXIT;
                    
                    //EXIT DOOR
                    send_nav_goal(-1.0, 6.15, 0.0); 
                }
            });
        }
    }

    void send_nav_goal(double x, double y, double yaw)
    {
        
        last_goal_x_ = x;
        last_goal_y_ = y;
        last_goal_yaw_ = yaw;

        if (!nav_client_->wait_for_action_server(std::chrono::seconds(5))) {
            RCLCPP_ERROR(this->get_logger(), "Nav2 Action Server non disponibile!");
            return;
        }
        auto goal = NavigateToPose::Goal();
        goal.pose.header.frame_id = "map";
        goal.pose.header.stamp = this->now();
        goal.pose.pose.position.x = x;
        goal.pose.pose.position.y = y;
        goal.pose.pose.orientation.z = sin(yaw / 2.0);
        goal.pose.pose.orientation.w = cos(yaw / 2.0);

        auto opt = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
        opt.result_callback = std::bind(&MobileMissionNav2::nav_result_callback, this, std::placeholders::_1);
        nav_client_->async_send_goal(goal, opt);
    }

    void call_glue_service(bool active) {
        auto req = std::make_shared<std_srvs::srv::SetBool::Request>();
        req->data = active;
        glue_client_->async_send_request(req);
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MobileMissionNav2>());
    rclcpp::shutdown();
    return 0;
}