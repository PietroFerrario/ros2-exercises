cmake_minimum_required(VERSION 3.8)
project(final_project_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(turtlesim REQUIRED)
find_package(third_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)

include_directories(include)

add_library(final_project_component SHARED src/final_project.cpp)
ament_target_dependencies(final_project_component rclcpp rclcpp_action 
	rclcpp_lifecycle rclcpp_components turtlesim geometry_msgs third_interfaces)
rclcpp_components_register_nodes(final_project_component "final_project::TurtleController")

add_library(turtlebot_control_component SHARED src/final_project_turtlebot.cpp)
ament_target_dependencies(turtlebot_control_component rclcpp rclcpp_action 
	rclcpp_lifecycle rclcpp_components geometry_msgs third_interfaces)
rclcpp_components_register_nodes(turtlebot_control_component "final_project::TurtleBotController")

#add_executable(final_project src/final_project.cpp)
#ament_target_dependencies(final_project rclcpp rclcpp_action rclcpp_lifecycle turtlesim geometry_msgs third_interfaces)

install(TARGETS 
	final_project_component
	turtlebot_control_component
	ARCHIVE DESTINATION lib
	LIBRARY DESTINATION lib 
	RUNTIME DESTINATION bin
	)

install(TARGETS
	DESTINATION lib/${PROJECT_NAME}
	)

ament_package()
