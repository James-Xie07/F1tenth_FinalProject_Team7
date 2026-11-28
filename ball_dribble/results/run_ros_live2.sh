#!/bin/bash
# Live ROS-simulator runs (f1tenth_gym_ros dynamics, real time), final obstacle configuration (sim_obstacles_levine2nd.yaml).
cd "$(dirname "$0")/.."
source ~/roboracer_ws/.venv/bin/activate
for L in 0 3 4; do
  scripts/run_ros_scenario.sh results/ros_live2/levine2nd_level${L}_s0.json results/ros_live2/run_level${L} 90
done
