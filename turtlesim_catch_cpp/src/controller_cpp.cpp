#include "rclcpp/rclcpp.hpp"
#include "turtlesim/msg/pose.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include"my_robot_interfaces/msg/alive_turtles.hpp"
#include"my_robot_interfaces/msg/turtle.hpp"
#include "my_robot_interfaces/srv/catch_turtle.hpp"
#include<cmath>
#include <cstdlib>
using namespace std::placeholders;
using namespace std::chrono_literals;

// Drives turtle1 to the closest spawned turtle, then asks the spawner
// (Catch_turtle service) to kill it. Stops when turtlesim or the spawner is gone.
class controllerNode: public rclcpp::Node {
    public:
        controllerNode():Node("controller"){
            RCLCPP_INFO(this->get_logger(), "Controller Node has been started...");
            // true: chase the closest turtle; false: chase the first one in the list
            this->declare_parameter("catch_closest_turtle_first",true);
            closestTurtle_catch_first_=this->get_parameter("catch_closest_turtle_first").as_bool();
            pos_subscriber_=this->create_subscription<turtlesim::msg::Pose>(
                "/turtle1/pose",10,std::bind(&controllerNode::callback_position,this,_1));
            cmd_vel_publisher_=this->create_publisher<geometry_msgs::msg::Twist>("/turtle1/cmd_vel",10);
            // 10 ms control loop (100 Hz)
            control_loop_timer_=this->create_wall_timer(0.01s,std::bind(&controllerNode::controlLoop,this));
            alive_turtle_subscriber_=this->create_subscription<my_robot_interfaces::msg::AliveTurtles>("/alive_turtles",10,std::bind(&controllerNode::callback_alive_turtle,this,_1));
            catch_turtle_client_=this->create_client<my_robot_interfaces::srv::CatchTurtle>("Catch_turtle");
        }

    private:
        turtlesim::msg::Pose pose_;
        bool turtlesim_up_=false;         // true once a pose message has arrived
        bool closestTurtle_catch_first_;
        bool has_target_=false;          // true once a turtle to chase has been chosen
        std::string last_time_printed_target_;
        rclcpp::Time last_time_pose;     // when the last pose arrived, used to detect a closed turtlesim
        my_robot_interfaces::msg::Turtle turtle_to_catch_;
        rclcpp::Subscription<turtlesim::msg::Pose>::SharedPtr pos_subscriber_;
        rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_publisher_;
        rclcpp::TimerBase::SharedPtr control_loop_timer_;
        rclcpp::Subscription<my_robot_interfaces::msg::AliveTurtles>::SharedPtr alive_turtle_subscriber_;
        rclcpp::Client<my_robot_interfaces::srv::CatchTurtle>::SharedPtr  catch_turtle_client_;


        
        void call_catch_turtle_service(std::string turtle_name){
            
            auto request=std::make_shared<my_robot_interfaces::srv::CatchTurtle::Request>();
            request->name=turtle_name;

            catch_turtle_client_->async_send_request(request,[this ,turtle_name](rclcpp::Client<my_robot_interfaces::srv::CatchTurtle>::SharedFuture future){

            this->callback_call_catch_turtle_service(future,turtle_name);
            });
        }
        void callback_call_catch_turtle_service(rclcpp::Client<my_robot_interfaces::srv::CatchTurtle>::SharedFuture future,std::string turtle_name){
            auto response=future.get();
            if (response->success)RCLCPP_INFO(this->get_logger(),"%s got caught...",turtle_name.c_str());
            else RCLCPP_INFO(this->get_logger(),"%s could not be caught...",turtle_name.c_str());
        }

        void callback_position(const turtlesim::msg::Pose::SharedPtr msg){
            pose_=*msg;
            turtlesim_up_=true;
            last_time_pose=this->get_clock()->now();
        }

        double getDistancefromCurrentPose(my_robot_interfaces::msg::Turtle turtle){
            double dist_x=turtle.x-pose_.x;
            double dist_y=turtle.y-pose_.y;
            double distance=std::sqrt(dist_x*dist_x+dist_y*dist_y);
            
            return distance;
        }

        // Called when the spawner publishes the list. Picks the target:
        // the closest turtle, or the first one if the parameter is false.
        void callback_alive_turtle( const my_robot_interfaces::msg::AliveTurtles::SharedPtr msg){
            if (!msg->turtles.empty()){
                if (closestTurtle_catch_first_){
                    auto closest_turtle_=msg->turtles[0];
                    double closestDistance=getDistancefromCurrentPose(closest_turtle_);
                    for (size_t i=1;i<msg->turtles.size();i++){
                    
                        double distance=getDistancefromCurrentPose(msg->turtles[i]);
                        if (distance<closestDistance){
                            closestDistance=distance;
                            closest_turtle_=msg->turtles[i];
                        }
                    }
                    turtle_to_catch_=closest_turtle_;
                    has_target_=true;
                }else {
                    turtle_to_catch_=msg->turtles[0];
                    has_target_=true;
                }
            }
        }

        // Turtlesim publishes the pose about 60 times a second, so no message for
        // 2 seconds means turtlesim has been closed.
        bool posIsStale(double timeout_sec=2.0){
            if(!turtlesim_up_)return true;
            return (this->get_clock()->now()-last_time_pose).seconds()>timeout_sec;
        }


        void controlLoop(){
            // 1. Wait until turtlesim is running
            if (!turtlesim_up_|| posIsStale()){
                turtlesim_up_=false;
                has_target_=false;
                RCLCPP_WARN_THROTTLE(this->get_logger(),*this->get_clock(),2000,
                    "Waiting for turtlesim node...");
                return;
            }
             // 2. Stop the turtle if the spawner node is gone
            //    (matched by node name, so it must equal Node("spawner"))
            auto infos=this->get_publishers_info_by_topic("/alive_turtles");
            bool spawner_found=false;
            for (const auto &info:infos){
                if (info.node_name()=="spawner"){
                    spawner_found=true;
                    break;
                }
            }
            
            if(!spawner_found){
                has_target_=false;
                cmd_vel_publisher_->publish(geometry_msgs::msg::Twist());
                RCLCPP_WARN_THROTTLE(get_logger(),*this->get_clock(),2000,"Waiting for spawner node...");
                return;
            }
            // 3. Wait until a target exists
            if (!has_target_){
                RCLCPP_WARN_THROTTLE(this->get_logger(),*this->get_clock(),2000,
                    "Waiting for a turtle to chase...");
                return;
            }

            double dist_x=turtle_to_catch_.x-pose_.x;
            double dist_y = turtle_to_catch_.y-pose_.y;
            double distance=std::sqrt(dist_x*dist_x+dist_y*dist_y);

            if (turtle_to_catch_.name!=last_time_printed_target_){
                RCLCPP_INFO(this->get_logger(),"Turtle to catch: %s, distance: %.2f",turtle_to_catch_.name.c_str(),distance);
                last_time_printed_target_=turtle_to_catch_.name;
            }
            auto cmd=geometry_msgs::msg::Twist();

            if (distance>0.5){
                // Proportional control: speed and turn rate grow with the error
                cmd.linear.x=2*distance;

                //orientation
                double steering_angle=std::atan2(dist_y,dist_x);
                double angle_diff=steering_angle-pose_.theta;
                // Wrap the angle into [-pi, pi] so the turtle turns the short way round
                if (angle_diff>M_PI){
                    angle_diff-=2*M_PI;                           
                }else if (angle_diff<-M_PI){
                    angle_diff+=2*M_PI;
                }
                cmd.angular.z=4*angle_diff;
            }else{
                cmd.linear.x=0.0;
                cmd.angular.z=0.0;
                // Close enough (0.5): stop, ask the spawner to catch it, then drop the
                // target so the next list message chooses a new one
                if (catch_turtle_client_->service_is_ready()){
                    call_catch_turtle_service(turtle_to_catch_.name);                   
                    has_target_=false;                                                  
                }else{
                    RCLCPP_WARN_THROTTLE(get_logger(),*this->get_clock(),2000,"Waiting for the catch turtle service...");
                }
            }
            cmd_vel_publisher_->publish(cmd);
            
        }
};

int main(int argc,char **argv){
    rclcpp::init(argc,argv);
    auto node=std::make_shared<controllerNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
}
