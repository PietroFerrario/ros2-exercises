#include "rclcpp/rclcpp.hpp"
#include "turtlesim/srv/spawn.hpp"
#include "turtlesim/srv/kill.hpp"
#include "turtlesim/msg/pose.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "third_interfaces/action/move_turtle.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

using LifecycleCallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

using MoveTurtle = third_interfaces::action::MoveTurtle;
using MoveTurtleGoalHandle = rclcpp_action::ServerGoalHandle<MoveTurtle>;

namespace final_project
{

	class TurtleController : public rclcpp_lifecycle::LifecycleNode
	{
	public:
		TurtleController(const rclcpp::NodeOptions &options);

		LifecycleCallbackReturn on_configure(const rclcpp_lifecycle::State &previous_state);
		LifecycleCallbackReturn on_cleanup(const rclcpp_lifecycle::State &previous_state);
		LifecycleCallbackReturn on_activate(const rclcpp_lifecycle::State &previous_state);
		LifecycleCallbackReturn on_deactivate(const rclcpp_lifecycle::State &previous_state);
		LifecycleCallbackReturn on_shutdown(const rclcpp_lifecycle::State &previous_state);

	private:
		rclcpp_action::GoalResponse goal_callback(
			const rclcpp_action::GoalUUID &uuid, std::shared_ptr<const MoveTurtle::Goal> goal);

		// Cancel call back -> stop the turtle and send result
		rclcpp_action::CancelResponse cancel_callback(
			const std::shared_ptr<const MoveTurtleGoalHandle> goal_handle);

		// Policy: reject new goal if previous goal still running
		void handle_accepted_goal(const std::shared_ptr<MoveTurtleGoalHandle> goal_handle);

		// Executing the goal -> moving the turtle for the assigned time
		void execute_goal(const std::shared_ptr<MoveTurtleGoalHandle> goal_handle);

		// Pose subscriber callback
		void callbackPoseSubscriber(const turtlesim::msg::Pose::SharedPtr msg);

		// Requesting spawning turtle at 5.0 5.0 0.0
		void callSpawnTurtle();

		// Spawning the turtle
		void spawnTurtle(double x, double y, double theta, std::string name);

		void callbackSpawnTurtle(rclcpp::Client<turtlesim::srv::Spawn>::SharedFuture future);

		// Kill turtle
		void killTurtle(std::string &name);

		rclcpp::Client<turtlesim::srv::Spawn>::SharedPtr spawn_turtle_client_;
		rclcpp::Client<turtlesim::srv::Kill>::SharedPtr kill_turtle_client_;

		std::string turtle_name_;
		bool isTurtleAlive_;

		rclcpp::CallbackGroup::SharedPtr cb_group_;

		rclcpp_action::Server<MoveTurtle>::SharedPtr move_turtle_server_;

		rclcpp::Subscription<turtlesim::msg::Pose>::SharedPtr current_pose_subscriber_;
		double current_position_x_;
		double current_position_y_;
		double current_position_theta_;

		rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr desired_pose_publisher_;

		std::mutex mutex_;
		std::shared_ptr<MoveTurtleGoalHandle> goal_handle_;

		bool server_activated_;
	};
} // namespace final_project