#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "third_interfaces/action/move_robot.hpp"
#include "third_interfaces/msg/cancel_move.hpp"
#include "example_interfaces/msg/empty.hpp"

using MoveRobot = third_interfaces::action::MoveRobot;
using MoveRobotGoalHandle = rclcpp_action::ClientGoalHandle<MoveRobot>;

using namespace std::placeholders;

class MoveRobotClientNode : public rclcpp::Node
{
public:
	MoveRobotClientNode() : Node("move_robot_client")
	{

		cancel_move_subscriber_ = this->create_subscription<example_interfaces::msg::Empty>(
			"cancel_move", 10, std::bind(&MoveRobotClientNode::callbackCancelMove, this, _1));

		move_robot_client_ =
			rclcpp_action::create_client<MoveRobot>(this, "move_robot");
	}

	void send_goal(int position, int velocity)
	{
		// Wait for server
		move_robot_client_->wait_for_action_server();

		// Create a goal
		auto goal = MoveRobot::Goal();
		goal.position = position;
		goal.velocity = velocity;

		// Add callbacks!
		auto options = rclcpp_action::Client<MoveRobot>::SendGoalOptions();

		options.result_callback =
			std::bind(&MoveRobotClientNode::goal_result_callback, this, _1);

		options.goal_response_callback =
			std::bind(&MoveRobotClientNode::goal_response_callback, this, _1);

		options.feedback_callback =
			std::bind(&MoveRobotClientNode::goal_feedback_callback, this, _1, _2);

		// Send the goal
		RCLCPP_INFO(this->get_logger(), "Sending a goal");
		move_robot_client_->async_send_goal(goal, options);

		// Send cancel request (testing cancelling)
		// 	cancel_timer_ = this->create_wall_timer(
		// 		std::chrono::seconds(2),
		// 		std::bind(&MoveRobotClientNode::cancel_timer_callback, this));
	}

private:
	// Callback for cancel_move subscriber
	void callbackCancelMove(const example_interfaces::msg::Empty::SharedPtr msg)
	{
		if (this->goal_handle_)
		{
			(void)msg;
			RCLCPP_INFO(this->get_logger(), "Cancel the goal (from topic)");
			move_robot_client_->async_cancel_goal(goal_handle_);
			goal_handle_.reset();
		}
	}

	// Timer callback (testing cancelling)
	void cancel_timer_callback()
	{
		RCLCPP_INFO(this->get_logger(), "Cancel the goal");
		move_robot_client_->async_cancel_goal(goal_handle_);
		cancel_timer_->cancel();
	}

	// Callback to know if the goal was accepted or rejected
	void goal_response_callback(const MoveRobotGoalHandle::SharedPtr &goal_handle)
	{

		if (!goal_handle)
		{
			RCLCPP_INFO(this->get_logger(), "Goal got rejected");
		}
		else
		{
			this->goal_handle_ = goal_handle;
			RCLCPP_INFO(this->get_logger(), "Goal got accepted");
		}
	}

	// Callback to get the feedback
	void goal_feedback_callback(const MoveRobotGoalHandle::SharedPtr &goal_handle,
								const std::shared_ptr<const MoveRobot::Feedback> feedback)
	{
		(void)goal_handle;
		int current_position = feedback->current_position;
		RCLCPP_INFO(this->get_logger(), "Feedback on current position: %d", current_position);
	}

	// Callback to receive the result once the goal is done
	void goal_result_callback(const MoveRobotGoalHandle::WrappedResult &result)
	{
		auto status = result.code;
		if (status == rclcpp_action::ResultCode::SUCCEEDED)
		{
			RCLCPP_INFO(this->get_logger(), "Succeeded");
		}
		else if (status == rclcpp_action::ResultCode::ABORTED)
		{
			RCLCPP_ERROR(this->get_logger(), "Aborted");
		}
		else if (status == rclcpp_action::ResultCode::CANCELED)
		{
			RCLCPP_WARN(this->get_logger(), "Cancelled");
		}

		int reached_position = result.result->position;
		std::string message = result.result->message;
		RCLCPP_INFO_STREAM(this->get_logger(), message << ": " << reached_position);
	}

	rclcpp_action::Client<MoveRobot>::SharedPtr move_robot_client_;
	rclcpp::TimerBase::SharedPtr cancel_timer_;
	MoveRobotGoalHandle::SharedPtr goal_handle_;

	rclcpp::Subscription<example_interfaces::msg::Empty>::SharedPtr cancel_move_subscriber_;
};

int main(int argc, char **argv)
{
	rclcpp::init(argc, argv);
	auto node = std::make_shared<MoveRobotClientNode>();
	node->send_goal(99, 1);
	rclcpp::spin(node);
	rclcpp::shutdown();
	return 0;
}
