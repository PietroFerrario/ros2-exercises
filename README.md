# ROS2 Exercises

This repository contains a collection of ROS2 (Jazzy) packages, containing various exercises and projects.

## Workspace Overview 

### 'ros2_ws_basics'
ROS2 beginner exercises

- Nodes
- Topics
- Services
- Custom Messages
- Parameters
- Launch Files 

- 'my_turtle_project_bringup/' contains the launch setup for a small ROS2 project built on the 2D turtlesim environment. A central “hunter” turtle is spawned, random targets appear asynchronously, and an autonomous controller directs the main turtle to intercept the closest target using ROS2 topics, services, and custom interfaces.

### 'ros2_ws_advanced'
More advanced ROS2 topics

- Actions
- Lifecycle Nodes
- Executors
- Components
- URDF
- RViz
- Xacro
- Gazebo: spawning robot, controlling it and simulating sensors
- ROS2 packages and XML launch files 