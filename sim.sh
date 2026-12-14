# !/bin/bash

source install/setup.bash
ros2 launch f1tenth_gym_ros gym_bridge_launch.py map_path:=Spielberg open_foxglove:=false gazebo:=true use_sim_time:=true config:=/workspaces/cuda-mppi-experiment/config/sim.yaml