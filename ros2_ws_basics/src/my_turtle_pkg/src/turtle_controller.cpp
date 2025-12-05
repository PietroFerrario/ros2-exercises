#include "rclcpp/rclcpp.hpp"
#include "turtlesim/msg/pose.hpp"
#include "my_robot_interfaces/srv/turtle.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "my_robot_interfaces/msg/turtles_array.hpp"

using namespace std::placeholders;
using namespace std::chrono_literals;

class TurleControllerNode : public rclcpp::Node
{
public:
    TurleControllerNode() : Node("turtle_controller")
    {
        this->declare_parameter("catch_closet_turtle_first", bool{false});
        m_catch_closet_turtle_first = this->get_parameter("catch_closet_turtle_first").as_bool();
        m_pose_subscriber = this->create_subscription<turtlesim::msg::Pose>(
            "turtle1/pose", 10,
            std::bind(&TurleControllerNode::callbackPoseSubscriber, this, _1));

        m_desired_pose_publisher = this->create_publisher<geometry_msgs::msg::Twist>(
            "turtle1/cmd_vel", 10);

        m_timer = this->create_wall_timer(0.10s, std::bind(&TurleControllerNode::controlStep, this));

        m_turtles_array_subscriber = this->create_subscription<my_robot_interfaces::msg::TurtlesArray>(
            "alive_turtles", 10,
            std::bind(&TurleControllerNode::callbackTurtleArraySubscriber, this, _1));

        m_turtle_popper_client = this->create_client<my_robot_interfaces::srv::Turtle>("catch_turtle");

        while (!m_turtle_popper_client->wait_for_service(3s))
        {
            RCLCPP_WARN(this->get_logger(), "Waiting for Service Server to be up...\n Waiting for turtles to spawn...");
        }

        RCLCPP_INFO(this->get_logger(), "Turtle controller started");
    }

private:
    bool m_catch_closet_turtle_first;
    std::pair<double, double> computeDistance(const my_robot_interfaces::msg::Turtle &turtle)
    {
        double delta_x{turtle.x - m_x};
        double delta_y{turtle.y - m_y};
        double distance{std::sqrt(std::pow(delta_x, 2) + std::pow(delta_y, 2))};
        double desired_heading{atan2(delta_y, delta_x)};
        double error{desired_heading - m_theta};
        double normalized_error{atan2(sin(error), cos(error))};
        return std::make_pair(normalized_error, distance);
    }

    void controlStep()
    {
        if (m_target_turtle.name.empty())
        {
            return;
        }
        auto pair{computeDistance(m_target_turtle)};
        double error{pair.first};
        double distance{pair.second};

        double omega{m_k_ang * error};
        double velocity{m_k_linear * distance * std::max(0.0, std::cos(error))};

        geometry_msgs::msg::Twist msg;
        msg.linear.x = velocity;
        msg.angular.z = omega;
        m_desired_pose_publisher->publish(msg);

        if (distance <= 0.1)
        {
            callPopTurtle();
        }
    }

    void callbackPoseSubscriber(const turtlesim::msg::Pose::SharedPtr msg)
    {
        m_x = msg->x;
        m_y = msg->y;
        m_theta = msg->theta;
        m_linear_velocity = msg->linear_velocity;
        m_angular_velocity = msg->angular_velocity;
    }

    rclcpp::Subscription<turtlesim::msg::Pose>::SharedPtr m_pose_subscriber;
    double m_x;
    double m_y;
    double m_theta;
    double m_linear_velocity;
    double m_angular_velocity;

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr m_desired_pose_publisher;
    // double m_desired_x;
    // double m_desired_y;

    double m_k_ang{4.0};
    double m_k_linear{1.0};

    rclcpp::TimerBase::SharedPtr m_timer;

    rclcpp::Subscription<my_robot_interfaces::msg::TurtlesArray>::SharedPtr m_turtles_array_subscriber;
    my_robot_interfaces::msg::Turtle m_target_turtle;

    void callbackTurtleArraySubscriber(const my_robot_interfaces::msg::TurtlesArray::SharedPtr msg)
    {
        if (!msg->turtles_array.empty())
        {
            if (m_catch_closet_turtle_first)
            {
                m_turtle_array = msg->turtles_array;
                m_target_turtle = *std::min_element(m_turtle_array.begin(), m_turtle_array.end(), [&](const auto &a, const auto &b)
                                                    { return computeDistance(a).second < computeDistance(b).second; });
            }
            else
            {
                m_target_turtle = msg->turtles_array.front();
            }
        }
    }

    std::vector<my_robot_interfaces::msg::Turtle> m_turtle_array;

    rclcpp::Client<my_robot_interfaces::srv::Turtle>::SharedPtr m_turtle_popper_client;

    void callPopTurtle()
    {
        auto request = std::make_shared<my_robot_interfaces::srv::Turtle::Request>();
        request->name = m_target_turtle.name;

        auto future = m_turtle_popper_client->async_send_request(request, std::bind(&TurleControllerNode::callbackCallPopTurtle, this, _1));
    }

    void callbackCallPopTurtle(rclcpp::Client<my_robot_interfaces::srv::Turtle>::SharedFuture future)
    {
        auto response = future.get();
        if (response->success)
        {
            RCLCPP_INFO_STREAM(this->get_logger(), "Turtle " << m_target_turtle.name << " was killed.");
        }
        else
        {
            RCLCPP_INFO(this->get_logger(), "No turtle was killed.");
        }
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<TurleControllerNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
