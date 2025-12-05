// lifecycle_manager.cpp
#include "rclcpp/rclcpp.hpp"
#include "lifecycle_msgs/srv/change_state.hpp"
#include "lifecycle_msgs/msg/transition.hpp"

using lifecycle_msgs::msg::Transition;
using lifecycle_msgs::srv::ChangeState;

class LifecycleNodeManager : public rclcpp::Node
{
public:
	LifecycleNodeManager()
		: rclcpp::Node("lifecycle_manager")
	{
		// Declare + read parameter
		this->declare_parameter<std::string>("managed_node_name", "");
		node_name_ = this->get_parameter("managed_node_name").as_string();

		// Build service name: /<node>/change_state
		const std::string service_name = "/" + node_name_ + "/change_state";
		client_ = this->create_client<ChangeState>(service_name);
	}

	void initialization_sequence()
	{
		// Unconfigured -> Inactive (CONFIGURE)
		RCLCPP_INFO(get_logger(), "Trying to switch to configuring");
		Transition t_config;
		t_config.id = Transition::TRANSITION_CONFIGURE;
		t_config.label = "configure";
		change_state(t_config);
		RCLCPP_INFO(get_logger(), "Configuring OK, now inactive");

		// Sleep just like the Python example
		rclcpp::sleep_for(std::chrono::seconds(3));

		// Inactive -> Active (ACTIVATE)
		RCLCPP_INFO(get_logger(), "Trying to switch to activating");
		Transition t_activate;
		t_activate.id = Transition::TRANSITION_ACTIVATE;
		t_activate.label = "activate";
		change_state(t_activate);
		RCLCPP_INFO(get_logger(), "Activating OK, now active");
	}

private:
	void change_state(const Transition &transition)
	{
		// Wait for the service to appear
		while (!client_->wait_for_service(std::chrono::seconds(1)))
		{
			if (!rclcpp::ok())
			{
				RCLCPP_ERROR(get_logger(), "Interrupted while waiting for service");
				return;
			}
			RCLCPP_INFO(get_logger(), "Waiting for %s service...", client_->get_service_name());
		}

		auto req = std::make_shared<ChangeState::Request>();
		req->transition = transition;

		auto future = client_->async_send_request(req);

		// Block until the service responds (like rclpy.spin_until_future_complete)
		auto ret = rclcpp::spin_until_future_complete(this->get_node_base_interface(), future);
		if (ret != rclcpp::FutureReturnCode::SUCCESS)
		{
			RCLCPP_ERROR(get_logger(), "ChangeState call failed");
			return;
		}
		// You can inspect future.get()->success if you want:
		// bool ok = future.get()->success;
	}

	std::string node_name_;
	rclcpp::Client<ChangeState>::SharedPtr client_;
};

int main(int argc, char **argv)
{
	rclcpp::init(argc, argv);
	auto node = std::make_shared<LifecycleNodeManager>();
	node->initialization_sequence();
	rclcpp::shutdown();
	return 0;
}