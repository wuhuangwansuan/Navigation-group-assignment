#include<state_interfaces/srv/state.hpp>
#include<ctime>
#include<chrono>
#include<random>
#include"rclcpp/rclcpp.hpp"
#include"rcl_interfaces/msg/set_parameters_result.hpp"
#include"turtlesim/msg/pose.hpp"

using namespace std::chrono_literals;
using State = state_interfaces::srv::State;
enum class swich_state{SENTING,ADDING};
class CreatTargetpoints:public rclcpp::Node
{
private:

std::mt19937 rng_;                         // 随机数引擎
std::uniform_int_distribution<int> dist_;  // 均匀整数分布

swich_state swich_state_ = swich_state::SENTING;

rclcpp::Client<State>::SharedPtr State_client_;
rclcpp::TimerBase::SharedPtr timer_;

public:
    CreatTargetpoints(const std::string&node_name):Node(node_name),rng_(std::random_device{}()), dist_(1, 10)
    {
        State_client_ = this->create_client<State>("State");
        timer_ = this->create_wall_timer(2s,[&]()->void
        {        
            while (!this->State_client_->wait_for_service(1s))
            {
                if(!rclcpp::ok())
                {
                    RCLCPP_ERROR(this->get_logger(),"rclcpp寄了,臣妾告退...");
                    return;
                }
                RCLCPP_INFO(this->get_logger(),"请求中......");
            }
            auto requst = std::make_shared<State::Request>();
            if(swich_state_ == swich_state::SENTING)
            {
                requst->target_x = dist_(rng_);
                requst->target_y = dist_(rng_);
                RCLCPP_INFO(this->get_logger(),"生成目标点(%f%f)",requst->target_x,requst->target_y);
                this->State_client_->async_send_request(requst,[this,requst](rclcpp::Client<State>::SharedFuture requst_future)->void
                {
                    auto response = requst_future.get();
                    if(response->result == State::Response::SUCCESS)//turtle_navigation中记录的点达到5时返回SUCCESS
                    {
                        RCLCPP_INFO(this->get_logger(),"目标点生成成功");
                        if(response->times >= 5)
                        {
                            // timer_->cancel();
                            swich_state_ = swich_state::ADDING;
                            RCLCPP_INFO(this->get_logger(),"生成%d次",response->times);
                        }
                    }
                    if(response->result == State::Response::FAIL)
                    {
                        RCLCPP_INFO(this->get_logger(),"目标点生成失败");
                    }
                });
            }
            if(swich_state_ == swich_state::ADDING)
            {
                this->State_client_->async_send_request(requst,[this](rclcpp::Client<State>::SharedFuture requst_future)->void
                {
                    auto response = requst_future.get();
                    RCLCPP_INFO(this->get_logger(),"当前状态：%s",response->state.c_str());
                    RCLCPP_INFO(this->get_logger(),"运行路程:%f",response->distence);   
                });
            }
        });
    }
};

int main(int argc,char* argv[])
{
    rclcpp::init(argc,argv);
    auto node = std::make_shared<CreatTargetpoints>("creat_target_points");
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}