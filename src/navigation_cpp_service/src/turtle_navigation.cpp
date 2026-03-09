#include<rclcpp/rclcpp.hpp>
#include<chrono>
#include<vector>
#include<queue>
#include<future>
#include<cmath>
#include<limits>
#include<rclcpp/executors.hpp>
#include<rcl_interfaces/msg/set_parameters_result.hpp>
#include"state_interfaces/srv/state.hpp"
#include"turtlesim/msg/pose.hpp"
#include"geometry_msgs/msg/twist.hpp"

using namespace std::chrono_literals;
using State = state_interfaces::srv::State;
using SetParametersResult = rcl_interfaces::msg::SetParametersResult;

typedef std::pair<double,double>PII;

enum class current_swich_state{GETORIGINPOSE,GETTARGETPOINT,MOVING};

//对生成的点进行顺序排列
class TurtleNavigation:public rclcpp::Node
{
    private:
    rclcpp::Service<State>::SharedPtr service_get_targetpoints_;
    rclcpp::Subscription<turtlesim::msg::Pose>::SharedPtr robopose_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr movemsgs_publisher_;

    std::vector<PII> target_points;//储存传入的目标点
    std::queue<PII> point_sequence;//储存经过排序的点

    turtlesim::msg::Pose::SharedPtr last_turtlepose;
    std::pair<float,float> originpose;

    int time = 1;
    int robot_state = 0;
    double distence_of_turtle_move = 0;
    double target_x{1.0};
    double target_y{1.0};
    double k{1.0};
    double max_speed{2.0};
    double all_distence{0.0};
    bool done = 0;
    bool turtle_has_move = false;

    current_swich_state current_swich_state_ = current_swich_state::GETORIGINPOSE;
    
    public:
    TurtleNavigation(const std::string&node_name):Node(node_name)
    {
        
        if(current_swich_state_ == current_swich_state::GETORIGINPOSE)
        {
            get_originpose();
            RCLCPP_INFO(this->get_logger(),"初始位置(%f,%f)",originpose.first,originpose.second);
            distory_ssubscription();
            current_swich_state_ = current_swich_state::GETTARGETPOINT;
        }
        service_get_targetpoints_ = this->create_service<State>("State",[&](State::Request::SharedPtr requst,State::Response::SharedPtr response)->void
        { 
            if(current_swich_state_ == current_swich_state::GETTARGETPOINT)
            {
                get_target_points(requst,response);
            }
            if(current_swich_state_ == current_swich_state::MOVING)
            {
                RCLCPP_INFO(this->get_logger(),"changed");
                move_control();
                state_back2client(response);
            }
        });
    }

    void check_plan()
    {
        for(size_t q = 1;q<=point_sequence.size();q++)
        {
            PII p_c = point_sequence.front();
            point_sequence.pop();
            RCLCPP_INFO(this->get_logger(),"第%ld个点(%f,%f)",q,p_c.first,p_c.second);
        }
    }

    void MakePlan(const std::pair<float,float>& originpose)
    {
        auto current_x = originpose.first;
        auto current_y = originpose.second;
        RCLCPP_INFO(this->get_logger(),"规划中"); 
        planning(1,current_x,current_y);
        
        return;
    }

    void planning(int x_t,float x,float y)//
    {
        RCLCPP_INFO(this->get_logger(),"规划中(1)"); 
        if(target_points.empty())
        {
            return;
        }
        size_t size = target_points.size();
        double d = 100.0;
        int t = 0;
        for(size_t i = 0;i<target_points.size();i++)
        {
            auto p = target_points[i];
            auto distence = std::sqrt((p.first-x)*(p.first-x)+(p.second-y)*(p.second-y));
            if(d>=distence)
            {
                d = distence;
                t = i;
            }
            if(i==size-1)
            {
                point_sequence.push(target_points[t]);
                auto p_r = target_points[t];
                target_points.erase(target_points.begin()+t);
                planning(x_t+1,p_r.first,p_r.second);
                return;
            }
        }
    }

    void distory_ssubscription()
    {
        robopose_.reset();
    }

    void get_originpose()
    {
        std::promise<turtlesim::msg::Pose::SharedPtr>promise_;
        auto robopose_future = promise_.get_future();
        robopose_ = this->create_subscription<turtlesim::msg::Pose>("/turtle1/pose",10,[this,&promise_](const turtlesim::msg::Pose::SharedPtr pose)->void
        {
            originpose.first = pose->x;
            originpose.second = pose->y;
            promise_.set_value(pose); 
        });
        rclcpp::executors::SingleThreadedExecutor executors;
        executors.add_node(this->get_node_base_interface());
        auto status = executors.spin_until_future_complete(robopose_future,3s);
        if(status != rclcpp::FutureReturnCode::SUCCESS)
        {
            RCLCPP_INFO(this->get_logger(),"未请求到初始位置，使用默认值进行规划");
            originpose.first = 5.544;
            originpose.second = 5.544;
        }
    }

    void get_target_points(State::Request::SharedPtr requst,State::Response::SharedPtr response)
    {
        if(0<requst->target_x&&requst->target_x<11.0f&&0<requst->target_y&&requst->target_y<11.0f)
        {
            PII p;
            this->target_x = requst->target_x;
            this->target_y = requst->target_y;
            p = {target_x,target_y};
            target_points.push_back(p);
            response->result = State::Response::SUCCESS;
            RCLCPP_INFO(this->get_logger(),"获取目标点(%d)",time);
            if(time>=5)
            {
                RCLCPP_INFO(this->get_logger(),"目标点获取完毕，初始位置(%f,%f)开始规划",originpose.first,originpose.second);
                MakePlan(originpose);
                // check_plan();
                RCLCPP_INFO(this->get_logger(),"规划完毕");
                RCLCPP_INFO(this->get_logger(),"point_sequence(%ld)",point_sequence.size());
                current_swich_state_ = current_swich_state::MOVING;
            }
            response->times = time++;
        }
        else
        {
            response->result = State::Response::FAIL;
        }
    }
    void move_control()
    {
        movemsgs_publisher_ = this->create_publisher<geometry_msgs::msg::Twist>("/turtle1/cmd_vel",10);
        robopose_ = this->create_subscription<turtlesim::msg::Pose>("/turtle1/pose",10,[this](const turtlesim::msg::Pose::SharedPtr pose)->void
        {
            if(!last_turtlepose)
            {
                last_turtlepose = pose;
            }else
            {
                double dx = pose->x - last_turtlepose->x;
                double dy = pose->y - last_turtlepose->y;
                double Differential_path = std::sqrt(dx*dx + dy*dy);
                distence_of_turtle_move = distence_of_turtle_move+Differential_path;
                last_turtlepose = pose;
            }
            auto current_x = pose->x;
            auto current_y = pose->y;
            auto rob_msgs = geometry_msgs::msg::Twist();
            if(!point_sequence.empty())
            {
                auto t = point_sequence.front();
                this->target_x = t.first;
                this->target_y = t.second;

                auto distance = std::sqrt((target_x-current_x)*(target_x-current_x)+(target_y-current_y)*(target_y-current_y));
                auto angle = std::atan2((target_y-current_y),(target_x-current_x)) - pose->theta;
                if(distance>0.1)
                {
                    if(fabs(angle)>0.1)
                    {
                        rob_msgs.angular.z = fabs(angle);
                    }else
                    {
                        rob_msgs.linear.x = k*distance;
                    }
                    if(rob_msgs.linear.x>max_speed)
                    {
                        rob_msgs.linear.x = max_speed;
                    }
                    robot_state = 1;
                }
                if(distance<0.13)
                {
                    point_sequence.pop();
                    robot_state = 2;
                }
            }else
            {
                robot_state = 3;
                last_turtlepose = nullptr;
                originpose = {0.0f,0.0f};
            }
            movemsgs_publisher_->publish(rob_msgs);
        });
    }

    void state_back2client(State::Response::SharedPtr response)
    {
        response->distence = distence_of_turtle_move;
        if(!(robot_state==0))
        {
            switch (robot_state)
            {
            case 1:
                response->state = "waiting";
                break;
            case 2:
                response->state = "running";
                break;
            case 3:
            response->state = "navigationDone!!!";
            break;
            default:
                break;
            }
        }
    }

};

int main(int argc,char* argv[])
{
    rclcpp::init(argc,argv);//资源初始化
    auto node = std::make_shared<TurtleNavigation>("turtle_navigation_");
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}