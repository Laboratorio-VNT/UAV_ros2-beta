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
# El límite hay que subirlo en el SERVIDOR de tmux, no solo en este script: los
# paneles son hijos del servidor, no de este proceso, así que `--pid=$$` no los
# alcanza si el servidor ya venía corriendo de antes (otra sesión tmux abierta).
# En ese caso PX4 muere con "Fatal glibc error: tpp.c:83 ... assertion failed".
# Los rlimits se heredan en el fork, así que subirlo en el servidor antes de
# crear los paneles alcanza para que los nuevos paneles lo hereden.
sudo prlimit --pid=$$ --rtprio=99:99 2>/dev/null || echo "⚠️  No se pudo ajustar rtprio de este script"
TMUX_SERVER_PID=$(tmux display-message -p '#{pid}' 2>/dev/null || true)
if [ -n "$TMUX_SERVER_PID" ]; then
  sudo prlimit --pid="$TMUX_SERVER_PID" --rtprio=99:99 2>/dev/null \
    || echo "⚠️  No se pudo ajustar rtprio del servidor tmux (PID $TMUX_SERVER_PID), PX4 podría fallar"
fi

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
#
# OJO: se usan pane IDs (%0, %1, ...) capturados con `-P -F '#{pane_id}'`, NO
# índices tipo `infra.2`. tmux renumera los índices cada vez que se hace un
# split: al partir el panel 0 al final, el panel nuevo pasa a ser el índice 1 y
# todo lo que venía después se corre un lugar, así que un `send-keys -t infra.3`
# escrito de antemano termina en el panel equivocado. Ese era el motivo de que
# el bridge de cámara nunca arrancara (su comando caía en el panel de Foxglove,
# que ya tenía un proceso en foreground, y quedaba buffereado sin ejecutarse).
PANE_PX4=$(tmux new-session -d -s $SESSION -n infra -P -F '#{pane_id}')

# Panel: PX4 + Gazebo (con home en Santiago, Chile, modelo con cámara, world forest)
tmux send-keys -t "$PANE_PX4" "cd $PX4_DIR && export PX4_HOME_LAT=$PX4_LAT && export PX4_HOME_LON=$PX4_LON && export PX4_HOME_ALT=$PX4_ALT && export PX4_GZ_WORLD=default && make px4_sitl gz_x500_mono_cam" C-m

# Panel: Micro XRCE-DDS Agent
PANE_AGENT=$(tmux split-window -h -t "$PANE_PX4" -P -F '#{pane_id}')
tmux send-keys -t "$PANE_AGENT" "MicroXRCEAgent udp4 -p 8888" C-m

# Panel: Foxglove bridge
PANE_FOX=$(tmux split-window -v -t "$PANE_AGENT" -P -F '#{pane_id}')
tmux send-keys -t "$PANE_FOX" "source /opt/ros/jazzy/setup.bash && source $WS_DIR/install/setup.bash && sleep 5 && ros2 launch foxglove_bridge foxglove_bridge_launch.xml" C-m

# Panel: Camera bridge (Gazebo -> ROS2)
PANE_CAM=$(tmux split-window -v -t "$PANE_PX4" -P -F '#{pane_id}')
tmux send-keys -t "$PANE_CAM" "source /opt/ros/jazzy/setup.bash && sleep 8 && ros2 run ros_gz_bridge parameter_bridge /camera@sensor_msgs/msg/Image[gz.msgs.Image /camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo" C-m

tmux select-layout -t $SESSION:infra tiled

# ---------- Ventana 2: nodos propios ----------
# Misma lógica de pane IDs que la ventana infra, por el mismo motivo (acá el
# desviado era rsp.launch.py, que caía en el panel de speed_bridge).
PANE_ODOM=$(tmux new-window -t $SESSION -n nodos -P -F '#{pane_id}')

# Panel: odom_tf_broadcaster
tmux send-keys -t "$PANE_ODOM" "cd $WS_DIR && source install/setup.bash && sleep 10 && ros2 run bridge_foxglove odom_tf_broadcaster" C-m

# Panel: gps_bridge
PANE_GPS=$(tmux split-window -h -t "$PANE_ODOM" -P -F '#{pane_id}')
tmux send-keys -t "$PANE_GPS" "cd $WS_DIR && source install/setup.bash && sleep 10 && ros2 run bridge_foxglove gps_bridge" C-m

# Panel: speed_bridge
PANE_SPEED=$(tmux split-window -v -t "$PANE_GPS" -P -F '#{pane_id}')
tmux send-keys -t "$PANE_SPEED" "cd $WS_DIR && source install/setup.bash && sleep 10 && ros2 run bridge_foxglove speed_bridge" C-m

# Panel: robot_state_publisher (modelo 3D del dron)
PANE_RSP=$(tmux split-window -v -t "$PANE_ODOM" -P -F '#{pane_id}')
tmux send-keys -t "$PANE_RSP" "cd $WS_DIR && source install/setup.bash && sleep 10 && ros2 launch bridge_foxglove rsp.launch.py" C-m

tmux select-layout -t $SESSION:nodos tiled

tmux select-window -t $SESSION:infra
tmux attach -t $SESSION
