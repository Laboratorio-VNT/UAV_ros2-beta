#!/bin/bash
set -e
SESSION="uav_sim"

# Se auto-ubica a partir de donde esta el script (igual que setup_workspace.sh),
# en vez de depender de que $HOME/Workspace/UAV_lab/... exista tal cual --
# funciona sin editar mientras dependencias/ este al lado de Code/, como arma
# setup_workspace.sh.
SCRIPT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
UAV_LAB_DIR=$(cd "$SCRIPT_DIR/../.." && pwd)
WS_DIR="$SCRIPT_DIR"
PX4_DIR="$UAV_LAB_DIR/dependencias/PX4-Autopilot"

# Coordenadas de home para PX4 (Santiago, Chile)
PX4_LAT="-33.4489"
PX4_LON="-70.6693"
PX4_ALT="520"

echo "🔧 Ajustando límite de prioridad real-time (fix glibc tpp.c)..."
sudo prlimit --pid=$$ --rtprio=99:99 2>/dev/null || echo "⚠️  No se pudo ajustar rtprio, PX4 podría fallar con glibc error"

echo "🧹 Limpiando procesos anteriores..."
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
sleep 2
echo "✅ Limpieza completa. Levantando simulación..."

# ---------- Ventana 1: infraestructura (PX4+Gazebo, DDS Agent, Foxglove, Camera Bridge) ----------
tmux new-session -d -s $SESSION -n infra

# Panel 0: PX4 + Gazebo (con home en Santiago, Chile, modelo con cámara, world forest)
tmux send-keys -t $SESSION:infra.0 "cd $PX4_DIR && export PX4_HOME_LAT=$PX4_LAT && export PX4_HOME_LON=$PX4_LON && export PX4_HOME_ALT=$PX4_ALT && export PX4_GZ_WORLD=default && make px4_sitl gz_x500_mono_cam" C-m

# Panel 1: Micro XRCE-DDS Agent
tmux split-window -h -t $SESSION:infra
tmux send-keys -t $SESSION:infra.1 "MicroXRCEAgent udp4 -p 8888" C-m

# Panel 2: Foxglove bridge
tmux split-window -v -t $SESSION:infra.1
tmux send-keys -t $SESSION:infra.2 "source /opt/ros/jazzy/setup.bash && source $WS_DIR/install/setup.bash && sleep 5 && ros2 launch foxglove_bridge foxglove_bridge_launch.xml" C-m

# Panel 3: Camera bridge (Gazebo -> ROS2)
tmux split-window -v -t $SESSION:infra.0
tmux send-keys -t $SESSION:infra.3 "source /opt/ros/jazzy/setup.bash && sleep 8 && ros2 run ros_gz_bridge parameter_bridge /camera@sensor_msgs/msg/Image[gz.msgs.Image /camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo" C-m

tmux select-layout -t $SESSION:infra tiled

# ---------- Ventana 2: nodos propios ----------
tmux new-window -t $SESSION -n nodos

# Panel 0: odom_tf_broadcaster
tmux send-keys -t $SESSION:nodos.0 "cd $WS_DIR && source install/setup.bash && sleep 10 && ros2 run bridge_foxglove odom_tf_broadcaster" C-m

# Panel 1: gps_bridge
tmux split-window -h -t $SESSION:nodos
tmux send-keys -t $SESSION:nodos.1 "cd $WS_DIR && source install/setup.bash && sleep 10 && ros2 run bridge_foxglove gps_bridge" C-m

# Panel 2: speed_bridge
tmux split-window -v -t $SESSION:nodos.1
tmux send-keys -t $SESSION:nodos.2 "cd $WS_DIR && source install/setup.bash && sleep 10 && ros2 run bridge_foxglove speed_bridge" C-m

# Panel 3: robot_state_publisher (modelo 3D del dron)
tmux split-window -v -t $SESSION:nodos.0
tmux send-keys -t $SESSION:nodos.3 "cd $WS_DIR && source install/setup.bash && sleep 10 && ros2 launch bridge_foxglove rsp.launch.py" C-m

tmux select-layout -t $SESSION:nodos tiled

tmux select-window -t $SESSION:infra
tmux attach -t $SESSION
