#include<rclcpp/rclcpp.hpp>
#include"turtlesim/srv/spawn.hpp"
#include"turtlesim/srv/kill.hpp"
#include<cmath>
#include <cstdlib>
#include<random>
#include<my_robot_interfaces/msg/alive_turtles.hpp>
#include<my_robot_interfaces/msg/turtle.hpp>
#include<my_robot_interfaces/srv/catch_turtle.hpp>
using namespace std::chrono_literals;
using namespace std::placeholders;

// Spawns a turtle on a timer, keeps the list of alive turtles and publishes it
// on /alive_turtles. Serves Catch_turtle: kills the caught turtle and updates the list.
class spawnerNode : public rclcpp::Node{
    public:
        spawnerNode():Node("spawner"){
            RCLCPP_INFO(this->get_logger(), "Spawner node has started...");
            // Prefix for turtle names (turtle -> turtle2, turtle3, ...)
            this->declare_parameter("turtle_prefix_name","turtle");
            turtle_prefix_name_=this->get_parameter("turtle_prefix_name").as_string();
            // Turtles spawned per second (0.5 = one every 2 seconds)
            this->declare_parameter("spawn_frequency",0.5);
            spawnFrequency=this->get_parameter("spawn_frequency").as_double();
            turtle_spawn_client_=this->create_client<turtlesim::srv::Spawn>("/spawn");
            turtle_kill_client_=this->create_client<turtlesim::srv::Kill>("/kill");
            spawn_timer_=this->create_wall_timer(std::chrono::duration<double>(1.0/spawnFrequency),std::bind(&spawnerNode::spawnNewTurtle,this));
            alive_turtle_publisher_=this->create_publisher<my_robot_interfaces::msg::AliveTurtles>("/alive_turtles",10);
            catch_turtle_server_=this->create_service<my_robot_interfaces::srv::CatchTurtle>("Catch_turtle",std::bind(&spawnerNode::callback_catch_turtle_service,this,_1,_2));
        }
    private:
        int turtle_counter_= 1;                                   // starts at 1 because turtle1 already exists
        std::string  turtle_prefix_name_="turtle";
        double spawnFrequency;
        std::vector<my_robot_interfaces::msg::Turtle> alive_turtles_;           // turtles spawned and not yet caught
        rclcpp::Client<turtlesim::srv::Spawn>::SharedPtr turtle_spawn_client_;
        rclcpp::TimerBase::SharedPtr spawn_timer_;
        rclcpp::Publisher<my_robot_interfaces::msg::AliveTurtles>::SharedPtr alive_turtle_publisher_;
        rclcpp::Client<turtlesim::srv::Kill>::SharedPtr turtle_kill_client_;
        rclcpp::Service<my_robot_interfaces::srv::CatchTurtle>::SharedPtr catch_turtle_server_;
        
        // Random number in [min, max)
        double randomDouble(double min,double max){
            return min + double(std::rand()/(RAND_MAX+1.0)) * (max-min);
        }
        void spawnNewTurtle(){
            // Skip this round if turtlesim's Spawn service is not available
            if(!turtle_spawn_client_->wait_for_service(1s)){
                RCLCPP_WARN(this->get_logger(),"Waiting for the Spawn service...");
                return;
            }
            // Spawn only while the controller is subscribed to /alive_turtles.
            // Matched by node name, so it must equal Node("controller").
            auto infos=this->get_subscriptions_info_by_topic("/alive_turtles");
            bool controller_found=false;
            for (const auto &info:infos){
                if (info.node_name()=="controller"){
                    controller_found=true;
                    break;
                }
            }
            if (!controller_found ){
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                             "Waiting for the controller node...");
                return;   
            }
            // Increment only after both checks pass, so names are not skipped
            turtle_counter_+=1;
            std::string turtle_name=turtle_prefix_name_+std::to_string(turtle_counter_);
            double x=randomDouble(0.0,7.0);
            double y=randomDouble(0.0,7.0);                            
            double theta=randomDouble(0.0,2*M_PI);
            call_spawn_service(x,y,theta,turtle_name);
            

        }
        void call_spawn_service(double x,double y,double theta,std::string turtle_name){
            
            auto request=std::make_shared<turtlesim::srv::Spawn::Request>();
            request->x=x;
            request->y=y;
            request->theta=theta;
            request->name=turtle_name;

            turtle_spawn_client_->async_send_request(request,[this,x,y,theta](rclcpp::Client<turtlesim::srv::Spawn>::SharedFuture future){
                this->callback_call_spawn_service(future,x,y,theta);
            });

        }
        // The Spawn response only contains the name, so x, y and theta are passed in
        // through the lambda from the request
        void callback_call_spawn_service(rclcpp::Client<turtlesim::srv::Spawn>::SharedFuture future,double x,double y,double theta){
            auto response=future.get();
            if (response->name!=""){
                RCLCPP_INFO(get_logger(),"%s is now alive.",response->name.c_str());
                auto turtle_to_save_=my_robot_interfaces::msg::Turtle();
                turtle_to_save_.x=x;

                turtle_to_save_.y=y;
                turtle_to_save_.theta=theta;
                turtle_to_save_.name=response->name;
                alive_turtles_.push_back(turtle_to_save_);
                publish_alive_turtles();
            }
        }

        void publish_alive_turtles(){
            auto msg=my_robot_interfaces::msg::AliveTurtles();
            msg.turtles=alive_turtles_;
            alive_turtle_publisher_->publish(msg);
        }
        // The Kill response is empty, so the name is passed in through the lambda
        // just to print it
        void call_kill_service(std::string turtle_name){
            if(!turtle_kill_client_->wait_for_service(1.0s)){
                RCLCPP_INFO(this->get_logger(),"Waiting for kill service...");
                return;
            }

            auto request=std::make_shared<turtlesim::srv::Kill::Request>();
            request->name=turtle_name;

            turtle_kill_client_->async_send_request(request,[this,turtle_name](rclcpp::Client<turtlesim::srv::Kill>::SharedFuture future){
                this->callback_callkillService(future,turtle_name);
            });
        }
        void callback_callkillService(rclcpp::Client<turtlesim::srv::Kill>::SharedFuture future,std::string turtle_name){
            future.get();
            RCLCPP_INFO(this->get_logger(),"%s got killed..",turtle_name.c_str());
        }
        // Runs when the controller requests a catch. If the turtle is in the list,
        // remove it, kill it in turtlesim and republish the list; otherwise success=false.
        void callback_catch_turtle_service(const my_robot_interfaces::srv::CatchTurtle::Request::SharedPtr request,
                                            const my_robot_interfaces::srv::CatchTurtle::Response::SharedPtr response){
                                                response->success=false;

                                                for (size_t i=0;i<alive_turtles_.size();i++){
                                                    if (alive_turtles_[i].name==request->name){
                                                       alive_turtles_.erase(alive_turtles_.begin()+i);
                                                       response->success=true;
                                                       break;
                                                    }
                                                }

                                                if (response->success){
                                                    call_kill_service(request->name);
                                                    publish_alive_turtles();
                                                }  
                                            }
};

int main(int args,char **argc){
    rclcpp::init(args,argc);
    auto node=std::make_shared<spawnerNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
}

