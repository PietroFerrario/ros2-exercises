#include "rclcpp/rclcpp.hpp"

// #include "turtlesim/msg/pose.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "third_interfaces/action/move_turtle.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

using LifecycleCallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

using MoveTurtle = third_interfaces::action::MoveTurtle;
using MoveTurtleGoalHandle = rclcpp_action::ServerGoalHandle<MoveTurtle>;

namespace final_project
{

	class TurtleBotController : public rclcpp_lifecycle::LifecycleNode
	{
	public:
		TurtleBotController(const rclcpp::NodeOptions &options);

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

		// // Pose subscriber callback
		// void callbackPoseSubscriber(const turtlesim::msg::Pose::SharedPtr msg);

		rclcpp::CallbackGroup::SharedPtr cb_group_;

		rclcpp_action::Server<MoveTurtle>::SharedPtr move_turtle_server_;

		// rclcpp::Subscription<turtlesim::msg::Pose>::SharedPtr current_pose_subscriber_;
		double current_position_x_;
		double current_position_y_;
		double current_position_theta_;

		rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr desired_pose_publisher_;

		std::mutex mutex_;
		std::shared_ptr<MoveTurtleGoalHandle> goal_handle_;

		bool server_activated_;
	};
} // namespace final_project