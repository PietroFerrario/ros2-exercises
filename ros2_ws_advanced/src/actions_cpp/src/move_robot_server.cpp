#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "third_interfaces/action/move_robot.hpp"

using MoveRobot = third_interfaces::action::MoveRobot;
using MoveRobotGoalHandle = rclcpp_action::ServerGoalHandle<MoveRobot>;

using namespace std::placeholders;

class MoveRobotServerNode : public rclcpp::Node
{
public:
	MoveRobotServerNode() : Node("move_robot_server")
	{
		cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
		current_position_ = 0;
		max_position_ = 100;
		min_position_ = 0;
		max_velocity_ = 10;
		min_velocity_ = 1;
		move_robot_server_ = rclcpp_action::create_server<MoveRobot>(
			this,
			"move_robot",
			std::bind(&MoveRobotServerNode::goal_callback, this, _1, _2),
			std::bind(&MoveRobotServerNode::cancel_callback, this, _1),
			std::bind(&MoveRobotServerNode::handle_accepted_goal, this, _1),
			rcl_action_server_get_default_options(),
			cb_group_);

		RCLCPP_INFO(this->get_logger(), "Action server as been started");
	}

private:
	rclcpp_action::GoalResponse goal_callback(
		const rclcpp_action::GoalUUID &uuid, std::shared_ptr<const MoveRobot::Goal> goal)
	{
		(void)uuid;
		RCLCPP_INFO(this->get_logger(), "Received a goal");

		if (goal->position > max_position_ || goal->position < min_position_ ||
			goal->velocity > max_velocity_ || goal->velocity < min_velocity_)
		{
			RCLCPP_INFO(this->get_logger(), "Rejecting the goal");
			return rclcpp_action::GoalResponse::REJECT;
		}

		// Policy -> preempt existing goal when receiving a new valid goal
		{
			std::lock_guard<std::mutex> lock(mutex_);
			if (goal_handle_)
			{
				if (goal_handle_->is_active())
				{
					RCLCPP_INFO(this->get_logger(), "Abort current goal and eccept new goal");
					preempted_goal_id_ = goal_handle_->get_goal_id();
				}
			}
		}

		RCLCPP_INFO(this->get_logger(), "Accepting the goal");
		return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
	}

	rclcpp_action::CancelResponse cancel_callback(
		const std::shared_ptr<const MoveRobotGoalHandle> goal_handle)
	{
		RCLCPP_INFO(this->get_logger(), "Received cancel request");
		(void)goal_handle;
		return rclcpp_action::CancelResponse::ACCEPT;
	}

	void handle_accepted_goal(const std::shared_ptr<MoveRobotGoalHandle> goal_handle)
	{
		RCLCPP_INFO(this->get_logger(), "Executing the goal");
		execute_goal(goal_handle);
	}

	void execute_goal(const std::shared_ptr<MoveRobotGoalHandle> goal_handle)
	{
		{
			std::lock_guard<std::mutex> lock(mutex_);
			this->goal_handle_ = goal_handle;
		}
		// Get request from the goal
		int goal_position = goal_handle->get_goal()->position;
		int goal_velocity = goal_handle->get_goal()->velocity;

		auto result = std::make_shared<MoveRobot::Result>();
		auto feedback = std::make_shared<MoveRobot::Feedback>();

		// Executing the action
		RCLCPP_INFO(this->get_logger(), "Start moving from position %d with velocity %d", current_position_, goal_velocity);

		rclcpp::Rate loop_rate(1.0);
		while (current_position_ != goal_position)
		{
			// Policy: Preempting current goal
			{
				std::lock_guard<std::mutex> lock(mutex_);
				if (goal_handle->get_goal_id() == preempted_goal_id_)
				{
					result->position = current_position_;
					result->message = std::string("The goal has been prempted. Position reached:");
					goal_handle->abort(result);
					return;
				}
			}

			// Check for cancelling
			if (goal_handle->is_canceling())
			{
				result->position = current_position_;
				if (goal_position == current_position_)
				{
					result->message = std::string("The goal succeed after being cancelled. Positionr reached:");
					goal_handle->succeed(result);
				}
				else
				{
					result->message = std::string("The goal has been cancelled. Position reached:");
					goal_handle->canceled(result);
				}
				return;
			}

			if (current_position_ < goal_position)
			{
				current_position_ = ((goal_position - current_position_) < goal_velocity)
										? goal_position
										: (current_position_ + goal_velocity);
			}
			else
			{
				current_position_ = ((current_position_ - goal_position) < goal_velocity)
										? goal_position
										: (current_position_ - goal_velocity);
			}
			RCLCPP_INFO(this->get_logger(), "Current position %d", current_position_);
			feedback->current_position = current_position_;
			goal_handle->publish_feedback(feedback);
			loop_rate.sleep();
		}

		// Set final state and return result
		result->message = std::string("Reached final position");
		result->position = current_position_;
		goal_handle->succeed(result);
	}

	rclcpp_action::Server<MoveRobot>::SharedPtr move_robot_server_;
	int current_position_;
	int max_position_;
	int min_position_;
	int max_velocity_;
	int min_velocity_;
	rclcpp::CallbackGroup::SharedPtr cb_group_;
	std::shared_ptr<MoveRobotGoalHandle> goal_handle_;
	std::mutex mutex_;
	rclcpp_action::GoalUUID preempted_goal_id_;
};

int main(int argc, char **argv)
{
	rclcpp::init(argc, argv);
	auto node = std::make_shared<MoveRobotServerNode>();
	rclcpp::executors::MultiThreadedExecutor executor;
	executor.add_node(node);
	executor.spin();
	// rclcpp::spin(node);
	rclcpp::shutdown();
	return 0;
}
