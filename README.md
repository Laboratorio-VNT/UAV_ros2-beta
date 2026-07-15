# UAV_ros2-beta

Workspace ROS2 para simular y volar el dron en Gazebo vía PX4 SITL, con bridges propios (`bridge_foxglove`) para exponer GPS, velocidad, TF y cámara en Foxglove.

## Requisitos previos

- Ubuntu 24.04
- [ROS2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html) (`ros-jazzy-desktop`)
- Gazebo Harmonic (viene con las dependencias de PX4-Autopilot, ver abajo)
- [Micro XRCE-DDS Agent](https://github.com/eProsima/Micro-XRCE-DDS-Agent)
- `tmux`
- `colcon` (`sudo apt install python3-colcon-common-extensions`)

## 1. Estructura esperada

Este repo asume que vive dentro de una carpeta de proyecto junto a sus dependencias externas, así:

```
UAV_lab/
├── Code/
│   └── UAV_ros2-beta/       <- este repo
└── dependencias/
    ├── PX4-Autopilot/
    └── micro/
        └── Micro-XRCE-DDS-Agent/
```

Si tu checkout tiene otra estructura, ajustá las rutas (`PX4_DIR`, `WS_DIR`) en [launch_sim.sh](launch_sim.sh).

## 2. Clonar y armar la estructura

```sh
mkdir -p ~/Workspace/UAV_lab/Code
cd ~/Workspace/UAV_lab/Code
git clone https://github.com/Laboratorio-VNT/UAV_ros2-beta.git
cd UAV_ros2-beta
./setup_workspace.sh
```

[`setup_workspace.sh`](setup_workspace.sh) crea `~/Workspace/UAV_lab/dependencias/` y clona ahí `PX4-Autopilot` y `Micro-XRCE-DDS-Agent` (las rutas que espera [launch_sim.sh](launch_sim.sh)), y deja inicializado el submódulo `src/px4_msgs`. Es idempotente — correlo de nuevo cuando quieras, no pisa nada que ya esté clonado/sincronizado.

## 3. Instalar PX4-Autopilot (firmware + SITL)

```sh
cd ~/Workspace/UAV_lab/dependencias/PX4-Autopilot
bash ./Tools/setup/ubuntu.sh   # instala Gazebo Harmonic y dependencias de build
make px4_sitl                  # build inicial, valida que todo compile
```

> Usamos la rama `main` de PX4-Autopilot. Si tu firmware está en otra versión/rama, ver la sección **Sincronizar mensajes** más abajo — es un paso obligatorio, no opcional.

## 4. Instalar Micro XRCE-DDS Agent

```sh
cd ~/Workspace/UAV_lab/dependencias/micro/Micro-XRCE-DDS-Agent
mkdir build && cd build
cmake ..
make
sudo make install
sudo ldconfig /usr/local/lib/
```

## 5. Sincronizar mensajes de px4_msgs con tu firmware (⚠️ paso obligatorio)

`src/px4_msgs` es un submódulo que apunta a la rama `release/1.15` oficial de [PX4/px4_msgs](https://github.com/PX4/px4_msgs). Si tu `PX4-Autopilot` está en una versión distinta (por ejemplo `main`, como en el punto 3), **las definiciones de mensaje no van a coincidir con el firmware** y vas a ver mensajes descartados silenciosamente por DDS — el síntoma típico es que un tópico existe (`ros2 topic list` lo muestra) pero nunca llegan datos, y en los logs del nodo bridge correspondiente aparece:

```
RTPS_READER_HISTORY Error] Change payload size of 'X' bytes is larger than
the history payload size of 'Y' bytes and cannot be resized.
```

Para sincronizar los mensajes con tu propio checkout de firmware:

```sh
cd ~/Workspace/UAV_lab/Code/UAV_ros2-beta
PX4_MSGS=src/px4_msgs
PX4_FW=../../dependencias/PX4-Autopilot

rm -f "$PX4_MSGS"/msg/*.msg
rm -f "$PX4_MSGS"/srv/*.srv
cp "$PX4_FW"/msg/*.msg "$PX4_FW"/msg/versioned/*.msg "$PX4_MSGS"/msg/
cp "$PX4_FW"/srv/*.srv "$PX4_MSGS"/srv/
```

Esto deja `src/px4_msgs` con cambios locales sin commitear — es intencional, refleja tu propio firmware. No hace falta (ni conviene) pushear esos cambios al submódulo.

> ⚠️ Una vez sincronizado, **no vuelvas a correr `git submodule update`** sobre `src/px4_msgs` (ni manualmente ni via `setup_workspace.sh` en un repo ya inicializado) — te va a pisar la sincronización y volver al commit pineado por el submódulo. Si te pasa, `cd src/px4_msgs && git log --oneline` para encontrar tu commit de sync y `git checkout <sha>`.

## 6. Build del workspace

```sh
cd ~/Workspace/UAV_lab/Code/UAV_ros2-beta
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

## 7. Levantar la simulación

```sh
./launch_sim.sh
```

Esto crea una sesión `tmux` (`uav_sim`) con dos ventanas:
- **infra**: PX4 + Gazebo, Micro XRCE-DDS Agent, Foxglove bridge, camera bridge
- **nodos**: `odom_tf_broadcaster`, `gps_bridge`, `speed_bridge`, `robot_state_publisher`

Para ver la simulación: `tmux attach -t uav_sim` (salir sin cerrarla: `Ctrl+B`, luego `D`).

Conectate desde [Foxglove](https://app.foxglove.dev/) al bridge websocket (`ws://localhost:8765` por defecto) para ver GPS, velocidad, cámara y TF del dron.

### Si PX4 se crashea al arrancar

Si ves en la ventana `infra` un error tipo:
```
Fatal glibc error: pthread_mutex_lock.c / tpp.c ... assertion failed
```
es un problema conocido de prioridad real-time bajo carga de CPU alta (más frecuente con el mundo `forest`, que es pesado). El script ya intenta mitigarlo con `sudo prlimit --rtprio=99:99`, pero es intermitente bajo carga. Si pasa seguido, probá:
- Cambiar `PX4_GZ_WORLD=forest` a `PX4_GZ_WORLD=default` en `launch_sim.sh` (mundo mucho más liviano).
- Reintentar `./launch_sim.sh` — no es determinístico, a veces simplemente arranca bien al segundo intento.

## Notas para quien actualice PX4-Autopilot

Si hacés `git pull` en tu `PX4-Autopilot` y cambia de versión (o le agregás/modificás mensajes uORB custom), tenés que **repetir el paso 5** — cualquier tópico `/fmu/*` cuyo mensaje haya cambiado de tamaño en el firmware se va a romper igual que le pasó al GPS.
