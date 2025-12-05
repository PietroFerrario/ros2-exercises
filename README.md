# ROS2 Exercises

This repository contains a collection of ROS2 (Jazzy) packages, containing various exercises and projects.
 

## `ros2_ws_basics`
ROS2 beginner exercises:

- Nodes
- Topics
- Services
- Custom Messages
- Parameters
- Launch Files 

### Turtle Catcher project
Small ROS2 project built on the 2D Turtlesim environment. A central “hunter” turtle is spawned, random target turtles appear asynchronously, and an autonomous controller drives the hunter toward the closest target using ROS2 topics, services, and custom interfaces.

How to Run: 
`ros2 launch my_turtle_project_bringup my_turtle_project.launch.py`

---

## `ros2_ws_advanced`
More advanced ROS2 topics

- URDF
- RViz
- Xacro
- Gazebo: spawning robot, controlling it and simulating sensors
- ROS2 packages and XML launch files 

- Actions
- Lifecycle Nodes
- Executors
- Components


### Robot simulation bringup (URDF + GAZEBO + RViz)
A complete ROS 2 simulation setup for a custom mobile robot with a small arm and camera. Includes URDF modeling, Gazebo spawning, ROS–Gazebo bridging, RViz visualization, and control interfaces for base motion, joint actuation, and camera streaming.

How to Run: 
- `ros2 launch my_robot_bringup my_robot_gazebo.launch.xml`

### Action-based turtle control using lifecycle nodes
A ROS2 example that integrates lifecycle nodes, component containers, and action servers. Two TurtleController components are loaded into a shared container, brought through lifecycle transitions, and used to control individual turtles in Turtlesim through action goals.

How to Run: 
- `ros2 launch my_robot_bringup final_project.launch.xml`
