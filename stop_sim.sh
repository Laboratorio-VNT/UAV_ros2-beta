#!/bin/bash
SESSION="uav_sim"

echo "🧹 Parando y limpiando la simulación..."
tmux kill-session -t $SESSION 2>/dev/null || true
pkill -9 -f "px4_sitl" 2>/dev/null || true
pkill -9 -f "gz sim" 2>/dev/null || true
pkill -9 -f "gz-sim" 2>/dev/null || true
pkill -9 -f "PX4-Autopilot/build" 2>/dev/null || true
pkill -9 -f "MicroXRCEAgent" 2>/dev/null || true
pkill -9 -f "odom_tf_broadcaster" 2>/dev/null || true
pkill -9 -f "gps_bridge" 2>/dev/null || true
pkill -9 -f "speed_bridge" 2>/dev/null || true
pkill -9 -f "foxglove_bridge" 2>/dev/null || true
pkill -9 -f "robot_state_publisher" 2>/dev/null || true
pkill -9 -f "camera_bridge" 2>/dev/null || true
pkill -9 -f "parameter_bridge" 2>/dev/null || true
pkill -9 -f "airsim_node" 2>/dev/null || true
pkill -9 -f "yolo_detector" 2>/dev/null || true

echo "✅ Todo parado."
