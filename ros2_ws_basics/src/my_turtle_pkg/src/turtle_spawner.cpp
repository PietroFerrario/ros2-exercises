#include "rclcpp/rclcpp.hpp"
#include "turtlesim/srv/spawn.hpp"
#include "turtlesim/srv/kill.hpp"
#include "random_numbers/random_numbers.h"
#include "my_robot_interfaces/msg/turtles_array.hpp"
#include "my_robot_interfaces/msg/turtle.hpp"
#include "my_robot_interfaces/srv/turtle.hpp"

using namespace std::placeholders;
using namespace std::chrono_literals;

class TurtleSpawnerNode : public rclcpp::Node
{
public:
    TurtleSpawnerNode() : Node("turtle_spawner")
    {
        this->declare_parameter("spawn_frequency", double{0.5});
        m_spawn_frequency = this->get_parameter("spawn_frequency").as_double();

        this->declare_parameter("turtle_name_prefix", std::string{"dumb"});
        m_turtle_name_prefix = this->get_parameter("turtle_name_prefix").as_string();

        m_turtle_spawner = this->create_client<turtlesim::srv::Spawn>("spawn");
        m_timer_turtle_spawn = this->create_wall_timer(std::chrono::duration<double>(m_spawn_frequency),
                                                       std::bind(&TurtleSpawnerNode::callSpawnTurtle, this));

        m_turtles_array_publisher = this->create_publisher<my_robot_interfaces::msg::TurtlesArray>("alive_turtles", 10);
        m_timer_array_publisher = this->create_wall_timer(0.5s,
                                                          std::bind(&TurtleSpawnerNode::publishArrayTurtle, this));

        m_turtle_popper_server = this->create_service<my_robot_interfaces::srv::Turtle>(
            "catch_turtle",
            std::bind(&TurtleSpawnerNode::callbackCatchTurtle, this, _1, _2));

        m_turtle_killer = this->create_client<turtlesim::srv::Kill>("kill");
        RCLCPP_INFO(this->get_logger(), "Turtle Spawner started. Spawning turtles...");
    }

private:
    double m_spawn_frequency;
    std::string m_turtle_name_prefix;

    void callbackCatchTurtle(const my_robot_interfaces::srv::Turtle::Request::SharedPtr request,
                             const my_robot_interfaces::srv::Turtle::Response::SharedPtr response)
    {

        std::string turtle_to_kill = request->name;
        killTurtle(turtle_to_kill);

        m_turtle_vec.erase(std::remove_if(m_turtle_vec.begin(), m_turtle_vec.end(),
                                          [&](const auto &t)
                                          { return t.name == turtle_to_kill; }),
                           m_turtle_vec.end());

        response->success = true;
    }

    void callbackKillTurtle(rclcpp::Client<turtlesim::srv::Kill>::SharedFuture future)
    {
        auto response = future.get();
    }

    void killTurtle(std::string &turtle)
    {
        auto request = std::make_shared<turtlesim::srv::Kill::Request>();
        request->name = turtle;
        auto future = m_turtle_killer->async_send_request(request, std::bind(&TurtleSpawnerNode::callbackKillTurtle, this, _1));
    }

    void publishArrayTurtle()
    {
        auto msg = my_robot_interfaces::msg::TurtlesArray();
        msg.turtles_array = m_turtle_vec;
        m_turtles_array_publisher->publish(msg);
    }

    void callSpawnTurtle()
    {
        auto request = std::make_shared<turtlesim::srv::Spawn::Request>();
        double x{rng.uniformReal(0.0, 11.0)};
        request->set__x(x);
        double y{rng.uniformReal(0.0, 11.0)};
        request->set__y(y);
        double theta{rng.uniformReal(0.0, 2.0 * M_PI)};
        request->set__theta(theta);
        std::string name{m_turtle_name_prefix + std::string("_turtle") + std::to_string(m_turtleCounter)};
        request->set__name(name);
        addTurtle(x, y, theta, name);
        ++m_turtleCounter;

        auto future = m_turtle_spawner->async_send_request(request, std::bind(&TurtleSpawnerNode::callbackCallSpawnTurtle, this, _1));
    }

    void callbackCallSpawnTurtle(rclcpp::Client<turtlesim::srv::Spawn>::SharedFuture future)
    {
        auto response = future.get();
        auto turtle_name{response->name};
        RCLCPP_INFO_STREAM(this->get_logger(), "Turtle with name " << turtle_name << " spawned");
    }

    void addTurtle(double x, double y, double theta, std::string &name)
    {
        my_robot_interfaces::msg::Turtle t;
        t.name = name;
        t.x = x;
        t.y = y;
        t.theta = theta;

        m_turtle_vec.push_back(std::move(t));
    }
    rclcpp::Client<turtlesim::srv::Spawn>::SharedPtr m_turtle_spawner;
    rclcpp::TimerBase::SharedPtr m_timer_turtle_spawn;
    int m_turtleCounter{2};

    random_numbers::RandomNumberGenerator rng;

    std::vector<my_robot_interfaces::msg::Turtle> m_turtle_vec;

    rclcpp::Publisher<my_robot_interfaces::msg::TurtlesArray>::SharedPtr m_turtles_array_publisher;
    rclcpp::TimerBase::SharedPtr m_timer_array_publisher;

    rclcpp::Service<my_robot_interfaces::srv::Turtle>::SharedPtr m_turtle_popper_server;

    rclcpp::Client<turtlesim::srv::Kill>::SharedPtr m_turtle_killer;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<TurtleSpawnerNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
