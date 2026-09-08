#!/bin/bash
set -e
SESSION="uav_sim"

# Mismo mecanismo de auto-ubicación que launch_sim.sh / setup_workspace.sh.
SCRIPT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
UAV_LAB_DIR=$(cd "$SCRIPT_DIR/../.." && pwd)
WS_DIR="$SCRIPT_DIR"
PX4_DIR="$UAV_LAB_DIR/dependencias/PX4-Autopilot"
AIRSIM_ROS_DIR="$UAV_LAB_DIR/dependencias/Cosys-AirSim/ros2"

# A diferencia de la versión Gazebo, el home/lat/lon del dron lo define
# settings.json (OriginGeopoint) del lado de Unreal/Cosys-AirSim, no variables
# de entorno de PX4 -- por eso no se exportan PX4_HOME_LAT/LON/ALT aqui.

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
pkill -9 -f "PX4-Autopilot/build" 2>/dev/null || true
pkill -9 -f "MicroXRCEAgent" 2>/dev/null || true
pkill -9 -f "odom_tf_broadcaster" 2>/dev/null || true
pkill -9 -f "gps_bridge" 2>/dev/null || true
pkill -9 -f "speed_bridge" 2>/dev/null || true
pkill -9 -f "foxglove_bridge" 2>/dev/null || true
pkill -9 -f "robot_state_publisher" 2>/dev/null || true
pkill -9 -f "airsim_node" 2>/dev/null || true
pkill -9 -f "yolo_detector" 2>/dev/null || true
pkill -9 -f "target_tracker" 2>/dev/null || true
sleep 2
echo "✅ Limpieza completa."
echo ""
echo "⚠️  Antes de continuar: abre el proyecto DronUAV en Unreal Editor (Windows)"
echo "   y presioná Play. PX4 y el nodo de AirSim esperan que el puerto TCP de"
echo "   Cosys-AirSim ya esté escuchando -- si Unreal no está en Play, PX4 va a"
echo "   quedarse reintentando la conexión y el nodo de ROS2 puede fallar al arrancar."
read -p "Presiona Enter cuando Unreal esté abierto y en Play... " _

echo "🚀 Levantando simulación (Unreal / Cosys-AirSim)..."

# ---------- Ventana 1: infraestructura (PX4, DDS Agent, Foxglove, AirSim ROS2 node) ----------
#
# OJO: se usan pane IDs (%0, %1, ...) capturados con `-P -F '#{pane_id}'`, NO
# índices tipo `infra.2`. tmux renumera los índices cada vez que se hace un
# split: al partir el panel 0 al final, el panel nuevo pasa a ser el índice 1 y
# todo lo que venía después se corre un lugar, así que un `send-keys -t infra.3`
# escrito de antemano termina en el panel equivocado (pisando el de Foxglove).
# Los pane IDs son estables de por vida y no sufren esto.
PANE_PX4=$(tmux new-session -d -s $SESSION -n infra -P -F '#{pane_id}')

# Panel: PX4 SITL contra Unreal (sin Gazebo, sin flags PX4_GZ_*)
tmux send-keys -t "$PANE_PX4" "cd $PX4_DIR && make px4_sitl_default none_iris" C-m

# Panel: Micro XRCE-DDS Agent
PANE_AGENT=$(tmux split-window -h -t "$PANE_PX4" -P -F '#{pane_id}')
tmux send-keys -t "$PANE_AGENT" "MicroXRCEAgent udp4 -p 8888" C-m

# Panel: Foxglove bridge
PANE_FOX=$(tmux split-window -v -t "$PANE_AGENT" -P -F '#{pane_id}')
tmux send-keys -t "$PANE_FOX" "source /opt/ros/jazzy/setup.bash && source $WS_DIR/install/setup.bash && sleep 5 && ros2 launch foxglove_bridge foxglove_bridge_launch.xml" C-m

# Panel: nodo ROS2 de Cosys-AirSim (reemplaza al ros_gz_bridge de camara).
#
# Se usa `ros2 run` en vez de `ros2 launch` porque hay que remapear los tópicos
# de cámara a /camera y /camera_info (para no romper layouts de Foxglove
# pensados para la versión Gazebo, que usaba esos nombres cortos via
# parameter_bridge) y el airsim_node.launch.py de upstream no expone
# `remappings=`.
#
# OJO: hay que pasar TODOS los parámetros a mano. El nodo usa
# `automatically_declare_parameters_from_overrides(true)`, así que un parámetro
# que no se pasa nunca se declara, y airsim_ros_wrapper.cpp lee varios sobre
# variables SIN INICIALIZAR:
#   - update_airsim_control_every_n_sec (línea ~127, timer en ~141)
#   - update_airsim_img_response_every_n_sec (línea ~416, solo si hay cámaras)
#   - is_vulkan_ / publish_clock_ (miembros sin inicializar en el header)
# Si faltan, esos doubles quedan con basura del stack y van directo a
# create_wall_timer() -> segfault no determinista (a veces arranca igual).
# Los valores son los mismos que usa airsim_node.launch.py de upstream.
#
# Si el tópico de imagen cambia de nombre en settings.json (ImageType != 0 o
# Camera != "front_cam"), hay que actualizar el remap acá también.
AIRSIM_PARAMS="-p host_ip:=localhost -p host_port:=41451 -p is_vulkan:=true -p publish_clock:=false -p enable_api_control:=false -p enable_object_transforms_list:=true -p update_airsim_control_every_n_sec:=0.01 -p update_airsim_img_response_every_n_sec:=0.05 -p update_lidar_every_n_sec:=0.01 -p update_gpulidar_every_n_sec:=0.01 -p update_echo_every_n_sec:=0.01"
AIRSIM_REMAPS="-r /airsim_node/PX4/front_cam_Scene/image:=/camera -r /airsim_node/PX4/front_cam_Scene/camera_info:=/camera_info"

PANE_AIRSIM=$(tmux split-window -v -t "$PANE_PX4" -P -F '#{pane_id}')
tmux send-keys -t "$PANE_AIRSIM" "cd $AIRSIM_ROS_DIR && source install/setup.bash && sleep 5 && ros2 run airsim_ros_pkgs airsim_node --ros-args $AIRSIM_PARAMS $AIRSIM_REMAPS" C-m

tmux select-layout -t $SESSION:infra tiled

# ---------- Ventana 2: nodos propios (sin cambios respecto a Gazebo) ----------
# Misma lógica de pane IDs que la ventana infra, por el mismo motivo.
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

# Panel: yolo_detector (detección de objetos sobre /camera).
#
# Arranca 15 s después -- más tarde que el resto -- porque hasta que airsim_node
# no está publicando /camera no tiene nada que hacer, y la carga del modelo
# compite por GPU justo cuando Unreal y PX4 están arrancando.
# Se puede desactivar con: YOLO=0 ./launch_sim_unreal.sh
if [ "${YOLO:-1}" != "0" ]; then
  PANE_YOLO=$(tmux split-window -v -t "$PANE_RSP" -P -F '#{pane_id}')
  tmux send-keys -t "$PANE_YOLO" "cd $WS_DIR && source install/setup.bash && sleep 15 && ros2 launch uav_perception yolo.launch.py" C-m

  # Panel: target_tracker (detecciones 2D -> objetivos en NED).
  #
  # Va colgado de YOLO porque sin /yolo/detections no tiene nada que hacer, y
  # arranca un poco después para no competir con la carga del modelo. Es el que
  # alimenta la misión de inspección (/mission/inspect); si no lo levantás, el
  # resto del stack funciona igual.
  # Se puede desactivar con: TRACKER=0 ./launch_sim_unreal.sh
  if [ "${TRACKER:-1}" != "0" ]; then
    PANE_TRACKER=$(tmux split-window -v -t "$PANE_YOLO" -P -F '#{pane_id}')
    tmux send-keys -t "$PANE_TRACKER" "cd $WS_DIR && source install/setup.bash && sleep 18 && ros2 launch uav_perception tracker.launch.py" C-m
  fi
fi

tmux select-layout -t $SESSION:nodos tiled

tmux select-window -t $SESSION:infra
tmux attach -t $SESSION
