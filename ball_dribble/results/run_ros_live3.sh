#!/bin/bash
# Live ROS-simulator runs after E20-E25 (EventsExecutor + async planner, measured plant, 19 deg camera, gym LiDAR sees obstacles)
cd "$(dirname "$0")/.."
source ~/roboracer_ws/.venv/bin/activate
D=results/ros_live3
for N in levine2nd_level0_s0 levine2nd_level2_s0 levine2nd_level3_s0 levine2nd_level3_s1 levine2nd_level4_s0; do
  scripts/run_ros_scenario.sh $D/$N.json $D/impr_$N 90
done
for N in levine2nd_level3_s0 levine2nd_level4_s0; do
  scripts/run_ros_scenario.sh $D/$N.json $D/lidar_$N 90 lidar_obstacles:=true
done
scripts/run_ros_scenario.sh $D/levineclosed_lap5x2_s0.json $D/fast1_lap 150 params:=$PWD/$D/fast1.yaml
scripts/run_ros_scenario.sh $D/levineclosed_lap5x2_s0.json $D/fast1_lidar_lap 150 params:=$PWD/$D/fast1.yaml lidar_obstacles:=true
