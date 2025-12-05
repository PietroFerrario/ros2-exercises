#include "rclcpp/rclcpp.hpp"

#include "final_project_cpp/final_project_turtlebot.hpp"

using namespace std::chrono_literals;
using namespace std::placeholders;

namespace final_project
{

	TurtleBotController::TurtleBotController(const rclcpp::NodeOptions &options) : LifecycleNode("turtle_controller", options)
	{
		server_activated_ = false;
		cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
	}

	LifecycleCallbackReturn TurtleBotController::on_configure(const rclcpp_lifecycle::State &previous_state)
	{
		(void)previous_state;

		// current_pose_subscriber_ = this->create_subscription<turtlesim::msg::Pose>(
		// 	turtle_name_ + "/pose",
		// 	10,
		// 	std::bind(&TurtleBotController::callbackPoseSubscriber, this, _1));

		desired_pose_publisher_ = this->create_publisher<geometry_msgs::msg::TwistStamped>(
			"/cmd_vel", 10);

		move_turtle_server_ = rclcpp_action::create_server<MoveTurtle>(
			this,
			"move_turtle",
			std::bind(&TurtleBotController::goal_callback, this, _1, _2),
			std::bind(&TurtleBotController::cancel_callback, this, _1),
			std::bind(&TurtleBotController::handle_accepted_goal, this, _1),
			rcl_action_server_get_default_options(),
			cb_group_);

		RCLCPP_INFO(this->get_logger(), "Control Turtle Action server has been started");

		return LifecycleCallbackReturn::SUCCESS;
	}

	LifecycleCallbackReturn TurtleBotController::on_cleanup(const rclcpp_lifecycle::State &previous_state)
	{

		(void)previous_state;
		move_turtle_server_.reset();
		// current_pose_subscriber_.reset();
		desired_pose_publisher_.reset();

		return LifecycleCallbackReturn::SUCCESS;
	}

	LifecycleCallbackReturn TurtleBotController::on_activate(const rclcpp_lifecycle::State &previous_state)
	{
		RCLCPP_INFO(this->get_logger(), "Node has been activated");
		server_activated_ = true;
		rclcpp_lifecycle::LifecycleNode::on_activate(previous_state);

		return LifecycleCallbackReturn::SUCCESS;
	}

	LifecycleCallbackReturn TurtleBotController::on_deactivate(const rclcpp_lifecycle::State &previous_state)
	{
		RCLCPP_INFO(this->get_logger(), "De-activate node ");
		{
			std::lock_guard<std::mutex> lock(mutex_);
			if (goal_handle_)
			{
				if (goal_handle_->is_active())
				{
					RCLCPP_WARN(this->get_logger(), "Abort current goal due to deactivation");
					// Deactivate on
				}
			}
		}
		server_activated_ = false;
		rclcpp_lifecycle::LifecycleNode::on_deactivate(previous_state);
		return LifecycleCallbackReturn::SUCCESS;
	}

	LifecycleCallbackReturn TurtleBotController::on_shutdown(const rclcpp_lifecycle::State &previous_state)
	{
		(void)previous_state;
		move_turtle_server_.reset();
		// current_pose_subscriber_.reset();
		desired_pose_publisher_.reset();

		return LifecycleCallbackReturn::SUCCESS;
	}

	rclcpp_action::GoalResponse TurtleBotController::goal_callback(
		const rclcpp_action::GoalUUID &uuid, std::shared_ptr<const MoveTurtle::Goal> goal)
	{
		(void)uuid;
		RCLCPP_INFO(this->get_logger(), "Received a new goal");

		if (!server_activated_)
		{
			RCLCPP_INFO(this->get_logger(), "The server hasn't beed activated yet, rejecting goal");
			return rclcpp_action::GoalResponse::REJECT;
		}

		// Goal Policy
		{
			std::lock_guard<std::mutex> lock(mutex_);
			if (goal_handle_)
			{
				if (goal_handle_->is_active())
				{
					RCLCPP_WARN(this->get_logger(), "Previous goal is still active, rejecting new goal");
					return rclcpp_action::GoalResponse::REJECT;
				}
			}
		}

		if (fabs(goal->linear_vel_x) > 3.0 || goal->duration <= 0.0 ||
			fabs(goal->angular_vel_z) > 2.0)
		{
			RCLCPP_WARN(this->get_logger(), "Rejecting the goal");
			return rclcpp_action::GoalResponse::REJECT;
		}

		RCLCPP_INFO(this->get_logger(), "Accepting the goal");
		return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
	}

	rclcpp_action::CancelResponse TurtleBotController::cancel_callback(
		const std::shared_ptr<const MoveTurtleGoalHandle> goal_handle)
	{
		RCLCPP_INFO(this->get_logger(), "Received cancel request");
		(void)goal_handle;
		return rclcpp_action::CancelResponse::ACCEPT;
	}

	void TurtleBotController::handle_accepted_goal(const std::shared_ptr<MoveTurtleGoalHandle> goal_handle)
	{
		RCLCPP_INFO(this->get_logger(), "Executing the goal");
		execute_goal(goal_handle);
	}

	void TurtleBotController::execute_goal(const std::shared_ptr<MoveTurtleGoalHandle> goal_handle)
	{
		{
			std::lock_guard<std::mutex> lock(mutex_);
			this->goal_handle_ = goal_handle;
		}

		// Get request from the goal
		double linear_velocity_x = goal_handle->get_goal()->linear_vel_x;
		double angular_velocity_z = goal_handle->get_goal()->angular_vel_z;
		double goal_duration = goal_handle->get_goal()->duration;

		auto result = std::make_shared<MoveTurtle::Result>();
		auto feedback = std::make_shared<MoveTurtle::Feedback>();

		// Executing the action
		RCLCPP_INFO(this->get_logger(),
					"Start moving from current position x: %f, y: %f", current_position_x_, current_position_y_);

		auto start = this->now();
		auto duration = rclcpp::Duration(goal_duration, 0);
		rclcpp::Rate rate(10);

		while (rclcpp::ok())
		{
			if ((this->now() - start) > duration)
			{
				geometry_msgs::msg::TwistStamped msg;
				msg.header.stamp = this->now();
				msg.twist.linear.x = 0;
				msg.twist.angular.z = 0;
				desired_pose_publisher_->publish(msg);

				result->position_x = current_position_x_;
				result->position_y = current_position_y_;
				result->success = true;
				result->message = std::string(
									  "Reached final position: x: ") +
								  std::to_string(result->position_x) + ", y: " +
								  std::to_string(result->position_y);
				goal_handle->succeed(result);
				return;
			}

			geometry_msgs::msg::TwistStamped msg;
			msg.header.stamp = this->now();
			msg.twist.linear.x = linear_velocity_x;
			msg.twist.angular.z = angular_velocity_z;

			desired_pose_publisher_->publish(msg);

			// Check cancelling
			if (goal_handle->is_canceling() || !server_activated_)
			{
				geometry_msgs::msg::TwistStamped msg;
				msg.header.stamp = this->now();
				msg.twist.linear.x = 0;
				msg.twist.angular.z = 0;
				desired_pose_publisher_->publish(msg);

				result->position_x = current_position_x_;
				result->position_y = current_position_y_;
				result->success = false;
				result->message = std::string(
									  "The goal has been cancelled or deactivated. Position reached: x: ") +
								  std::to_string(result->position_x) + ", y: " +
								  std::to_string(result->position_y);
				goal_handle->canceled(result);
				return;
			}

			// RCLCPP_INFO(this->get_logger(), "Current position: x: %f, y: %f", current_position_x_, current_position_y_);
			feedback->current_position_x = current_position_x_;
			feedback->current_position_y = current_position_y_;
			goal_handle->publish_feedback(feedback);
			rate.sleep();
		}
	}

	// Pose subscriber callback
	// void TurtleBotController::callbackPoseSubscriber(const turtlesim::msg::Pose::SharedPtr msg)
	// {
	// 	current_position_x_ = msg->x;
	// 	current_position_y_ = msg->y;
	// 	current_position_theta_ = msg->theta;
	// }

}; // namespace final_project

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(final_project::TurtleBotController);