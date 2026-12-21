# Forest Altitude Control

Custom Altitude Controller for Autonomous
Adaptive-Altitude UAV Forest Health Monitoring.

# Development Environment
- Ubuntu 24.04 LTS
- ROS 2 Jazzy
- PX4 SITL
- Gazebo
- QGroundControl

# Current Progress
- PX4 and ROS 2 communication
- ROS 2 Offboard Control
- Custom proportional altitude controller
- Vertical velocity setpoint control
- Successful takeoff and hover at 2 meters

# Preliminary Test Results
- Kp: 0.5
- Target altitude: 2 m
- Maximum overshoot: approximately 1.5%
- Rise time: approximately 6.15 s
- Settling time: approximately 10.25 s
- Hover RMSE: approximately 0.013 m

Results are estimated from simulation telemetry logs.

# Future Development
- PI and PID controller implementation
- Controller tuning and performance analysis
- Dynamic altitude tracking
- Autonomous flight mission
- Computer vision integration
