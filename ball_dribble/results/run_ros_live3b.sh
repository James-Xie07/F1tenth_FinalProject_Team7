#!/bin/bash
# FAST 1 m/s closed obstacle lap, live (the launch's max_speed argument must be set too: it overrides params files)
cd "$(dirname "$0")/.."
source ~/roboracer_ws/.venv/bin/activate
D=results/ros_live3
scripts/run_ros_scenario.sh $D/levineclosed_lap5x2_s0.json $D/fast1_lap_v1 150 params:=$PWD/$D/fast1.yaml max_speed:=1.0
scripts/run_ros_scenario.sh $D/levineclosed_lap5x2_s0.json $D/fast1_lidar_lap_v1 150 params:=$PWD/$D/fast1.yaml max_speed:=1.0 lidar_obstacles:=true
