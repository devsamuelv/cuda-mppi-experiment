# MPPI ROS 2 node scaffold

`mppi_node` is a C++ `rclcpp` starting point for a Model Predictive Path Integral
controller. It subscribes to `nav_msgs/msg/Odometry` and publishes
`ackermann_msgs/msg/AckermannDriveStamped` at a configurable rate.

The controller currently publishes a zero-speed, zero-steering command. Replace
`compute_control()` in `src/mppi.cpp` with the vehicle model, rollout sampling,
cost evaluation, and MPPI update before using it as a controller.

Parameters:

| Parameter | Default | Description |
| --- | --- | --- |
| `odom_topic` | `odom` | Odometry input topic |
| `command_topic` | `ackermann_cmd` | Ackermann command output topic |
| `horizon_steps` | `30` | Number of steps in each rollout horizon |
| `num_samples` | `1000` | Number of sampled rollouts |
| `time_step_sec` | `0.05` | Time step between rollout states |
| `temperature` | `1.0` | MPPI weighting temperature |
| `control_rate_hz` | `20.0` | Command publishing rate |

Build with `colcon build --packages-select mppi` and run with
`ros2 run mppi mppi_node`.
