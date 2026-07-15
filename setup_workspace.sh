#!/bin/bash
# Arma la estructura de carpetas UAV_lab/dependencias/... y clona ahi las
# dependencias externas que necesita launch_sim.sh. Se puede correr varias
# veces sin problema: si algo ya existe, lo saltea.
#
# Uso: ./setup_workspace.sh   (desde cualquier lado, no importa el cwd)

set -e

SCRIPT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
UAV_LAB_DIR=$(cd "$SCRIPT_DIR/../.." && pwd)
DEPS_DIR="$UAV_LAB_DIR/dependencias"

echo "UAV_lab detectado en: $UAV_LAB_DIR"
echo "  (esperado: <UAV_lab>/Code/UAV_ros2-beta -- si tu checkout esta en otro"
echo "   lado, movelo ahi o ajusta las rutas a mano)"
echo

mkdir -p "$DEPS_DIR/micro"

clone_if_missing() {
  local target="$1"
  local url="$2"
  shift 2
  if [ -d "$target/.git" ]; then
    echo "OK  $target ya existe, no se toca."
  else
    echo "--> Clonando $url en $target ..."
    git clone "$@" "$url" "$target"
  fi
}

clone_if_missing "$DEPS_DIR/PX4-Autopilot" \
  https://github.com/PX4/PX4-Autopilot.git --recursive

clone_if_missing "$DEPS_DIR/micro/Micro-XRCE-DDS-Agent" \
  https://github.com/eProsima/Micro-XRCE-DDS-Agent.git

echo
cd "$SCRIPT_DIR"
if [ -d src/px4_msgs/.git ] || [ -f src/px4_msgs/.git ]; then
  echo "OK  src/px4_msgs ya esta inicializado, no se toca (evita pisar una"
  echo "    sincronizacion de mensajes que ya hayas hecho a mano)."
else
  echo "--> Inicializando submodulo src/px4_msgs..."
  git submodule update --init --recursive
fi

cat <<EOF

Estructura lista:

  $UAV_LAB_DIR/
  |-- Code/UAV_ros2-beta/           (este repo)
  \`-- dependencias/
      |-- PX4-Autopilot/            (clonado)
      \`-- micro/Micro-XRCE-DDS-Agent/ (clonado)

Proximos pasos (manuales, ver README.md para el detalle):
  1. cd $DEPS_DIR/PX4-Autopilot && bash ./Tools/setup/ubuntu.sh && make px4_sitl
  2. Compilar e instalar Micro-XRCE-DDS-Agent (cmake/make/sudo make install)
  3. Sincronizar mensajes: src/px4_msgs debe coincidir con tu PX4-Autopilot
     (paso obligatorio, ver seccion "Sincronizar mensajes" del README)
  4. colcon build en $SCRIPT_DIR
  5. ./launch_sim.sh
EOF
