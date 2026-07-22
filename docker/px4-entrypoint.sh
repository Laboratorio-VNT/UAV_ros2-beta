#!/bin/bash
# Corre PX4+Gazebo y vigila que el binario px4 siga vivo. Si crashea (el
# error conocido de glibc/pthread_mutex bajo carga de CPU en WSL2), "make"
# no lo detecta ni sale -- gz sim queda huerfano y el contenedor sigue
# "Up" a medias. Este watchdog mata todo y sale con error para que la
# restart policy de docker-compose (restart: unless-stopped) recree el
# contenedor solo, en vez de quedar en un estado zombie que requiere
# force-recreate manual.
set -m

make px4_sitl_default gz_x500_mono_cam &
MAKE_PID=$!

# Tiempo de gracia: build/arranque de px4+gazebo tarda un rato antes de
# que el binario exista como proceso.
sleep 25

while kill -0 "$MAKE_PID" 2>/dev/null; do
    if ! pgrep -f "build/px4_sitl_default/bin/px4" > /dev/null; then
        echo "watchdog: proceso px4 murio, limpiando y saliendo para que se reinicie el contenedor"
        pkill -9 -f "gz sim" 2>/dev/null
        pkill -9 -f "build/px4_sitl_default/bin/px4" 2>/dev/null
        kill -9 "$MAKE_PID" 2>/dev/null
        wait "$MAKE_PID" 2>/dev/null
        exit 1
    fi
    sleep 5
done

wait "$MAKE_PID"
