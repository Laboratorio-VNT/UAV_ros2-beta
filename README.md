# UAV_ros2-beta

Workspace ROS2 para simular y volar el dron en Gazebo vía PX4 SITL, con bridges propios (`bridge_foxglove`) para exponer GPS, velocidad, TF y cámara en [Foxglove](https://foxglove.dev/).

> **¿Alcanza con clonar el repo?** No. Clonar es apenas un paso de la instalación. Además necesitás: un Ubuntu 24.04 (nativo o vía WSL2 si estás en Windows), ROS2 Jazzy instalado, compilar PX4-Autopilot (firmware + simulador), compilar el Micro XRCE-DDS Agent, y la app de Foxglove aparte. Es una instalación pesada — contá con **1-2 horas** la primera vez (la mayor parte es descargar/compilar Gazebo y PX4). Seguí esta guía en orden.
>
> Hay una alternativa con Docker que empaqueta casi todo eso (ROS2, PX4, el Micro XRCE-DDS Agent) en contenedores, así que te ahorrás gran parte de la instalación manual — ver [Alternativa: correr todo con Docker](#alternativa-correr-todo-con-docker). Igual necesitás clonar el repo, correr `setup_workspace.sh`, y la app de Foxglove aparte.

## Checklist rápido

- [ ] **(Solo Windows)** WSL2 + Ubuntu 24.04 — [Apéndice A](#apéndice-a-instalar-wsl2--ubuntu-2404-solo-windows)
- [ ] ROS2 Jazzy + herramientas base — [paso 0](#0-instalar-ros2-jazzy-y-herramientas-base)
- [ ] Clonar este repo y armar `dependencias/` — [paso 2](#2-clonar-y-armar-la-estructura)
- [ ] Compilar PX4-Autopilot — [paso 3](#3-instalar-px4-autopilot-firmware--sitl)
- [ ] Compilar e instalar Micro XRCE-DDS Agent — [paso 4](#4-instalar-micro-xrce-dds-agent)
- [ ] Instalar la app de Foxglove — [Apéndice B](#apéndice-b-instalar-foxglove)
- [ ] Sincronizar mensajes `px4_msgs` — [paso 5](#5-sincronizar-mensajes-de-px4_msgs-con-tu-firmware--paso-obligatorio) ⚠️ obligatorio
- [ ] `colcon build` — [paso 6](#6-build-del-workspace)
- [ ] `./launch_sim.sh` — [paso 7](#7-levantar-la-simulación)

## Recursos de la máquina

Esto corre Gazebo + PX4 SITL + ROS2 al mismo tiempo, es pesado:
- **CPU:** 6+ núcleos recomendado. Con menos, va a andar lento y PX4 puede llegar a crashear bajo carga (ver [troubleshooting](#si-px4-se-crashea-al-arrancar)).
- **RAM:** 8 GB mínimo, 16 GB cómodo.
- Si estás en WSL2, asigná recursos suficientes en `.wslconfig` (ver Apéndice A).

---

## Alternativa: correr todo con Docker

En vez de instalar ROS2, PX4-Autopilot y el Micro XRCE-DDS Agent a mano (pasos 0, 3, 4 y 6), podés usar `docker-compose.yml`, que arma un contenedor por cada proceso (el mismo split que antes vivía en paneles de `tmux`): `px4-gazebo`, `micro-agent`, `foxglove-bridge`, `camera-bridge`, y los 4 nodos de `bridge_foxglove`.

> ✅ Probado de punta a punta: los 8 servicios levantan, PX4 arranca sin crashear (a diferencia de la instalación nativa, que es más propensa al error de real-time priority), y GPS/velocidad/TF llegan a Foxglove. La cámara tiene una limitación conocida — ver más abajo.

### Qué sigue haciendo falta igual

Docker no reemplaza todo:
- **WSL2 + Ubuntu** si estás en Windows (Apéndice A) — recomendado instalar Docker *adentro* de esa distro Ubuntu, no usar Docker Desktop, porque necesitamos `network_mode: host` (el descubrimiento de ROS2/DDS y de uXRCE-DDS depende de multicast, que Docker Desktop en Windows/Mac no soporta bien en modo host).
- Clonar el repo y correr `./setup_workspace.sh` (paso 2) — Docker igual necesita tu checkout de `PX4-Autopilot` en `dependencias/` como fuente para compilar la imagen de `px4-gazebo` y para sincronizar `px4_msgs`.
- La app de Foxglove (Apéndice B) — sigue siendo aparte, Docker no la incluye.

### Instalar Docker (adentro de tu Ubuntu/WSL2)

```sh
curl -fsSL https://get.docker.com | sudo sh
sudo usermod -aG docker $USER
```

Cerrá sesión y volvé a entrar (o `newgrp docker`) para que el grupo tome efecto. Probá con `docker run hello-world`.

### Build y arranque

```sh
cd ~/Workspace/UAV_lab/Code/UAV_ros2-beta
docker compose build   # la primera vez tarda bastante (compila PX4, ROS2, etc.)
docker compose up
```

Esto deja todo corriendo en primer plano con logs mezclados de los 8 servicios. Para correrlo en background y mirar un servicio a la vez:

```sh
docker compose up -d
docker compose logs -f gps-bridge      # o px4-gazebo, foxglove-bridge, etc.
docker compose ps                      # ver estado de todos los servicios
docker compose down                    # apagar todo
```

Conectate desde Foxglove a `ws://localhost:8765` igual que en la instalación manual.

### Notas

- **Headless por defecto**: Gazebo corre sin ventana 3D dentro del contenedor (`HEADLESS=1`) — es más liviano de CPU y evita el problema de carga que vimos con la GUI nativa. Todo se ve igual por Foxglove.
- **Mundo por defecto**: usa `PX4_GZ_WORLD=default` (liviano). Para cambiarlo, copiá `.env.example` a `.env` y editá la variable, o exportala antes de `docker compose up`.
- **Prioridad real-time**: el servicio `px4-gazebo` pide `rtprio: 99` y `cap_add: SYS_NICE` en vez del `sudo prlimit` que usa `launch_sim.sh` — es el equivalente dentro de un contenedor, no necesita contraseña.
- **Rebuild tras cambiar código**: si tocás `src/bridge_foxglove` o `src/px4_msgs`, `docker compose build` de nuevo antes de `up`.
- **GPU**: por defecto usa renderizado por software (Mesa/llvmpipe, forzado con `LIBGL_ALWAYS_SOFTWARE=1`) — más lento pero portable, y necesario porque sin GPU pasada al contenedor Gazebo no puede renderizar la cámara de otra forma. Si tenés GPU NVIDIA y el toolkit de contenedores instalado, se puede pasar con `--gpus all` en vez de esto.

### Limitación conocida: la cámara no llega a `camera-bridge`

El modelo `x500_mono_cam` trae un plugin propio de PX4 (`GstCameraSystem`) que intercepta el sensor de cámara y lo transmite por **GStreamer/RTP a `127.0.0.1:5600`** (el protocolo que usa QGroundControl para ver video), en vez de publicarlo en el tópico normal de Gazebo (`.../sensor/camera/image`) que `camera-bridge` (`ros_gz_bridge parameter_bridge`) espera escuchar. Por eso ese tópico nunca tiene publisher y el panel de imagen en Foxglove queda vacío — la cámara sí renderiza y sí transmite datos, solo que por otro canal. No es un problema introducido por Docker; es la configuración del modelo en sí. GPS, velocidad y TF no se ven afectados por esto.

---

## Apéndice A: Instalar WSL2 + Ubuntu 24.04 (solo Windows)

Salteá esta sección si ya tenés Ubuntu 24.04 (nativo o en WSL).

1. Windows 10 versión 2004+ o Windows 11. Abrí **PowerShell como Administrador** y corré:
   ```powershell
   wsl --install -d Ubuntu-24.04
   ```
   Esto habilita WSL2, instala el kernel de Linux y descarga Ubuntu 24.04.
2. Reiniciá la PC si te lo pide.
3. Al abrir "Ubuntu 24.04" desde el menú inicio por primera vez, te va a pedir crear un usuario y contraseña de Linux (no tiene por qué coincidir con tu usuario de Windows).
4. Verificá que estás en WSL**2** (no WSL1):
   ```powershell
   wsl -l -v
   ```
   Tiene que decir `VERSION 2` para `Ubuntu-24.04`. Si dice 1: `wsl --set-version Ubuntu-24.04 2`.
5. Actualizá los paquetes base:
   ```sh
   sudo apt update && sudo apt upgrade -y
   ```
6. **(Opcional, recomendado)** Asignale más RAM/CPU a WSL2 si tu PC tiene recursos de sobra. Creá `C:\Users\<tu_usuario>\.wslconfig` desde Windows (Notepad) con:
   ```ini
   [wsl2]
   memory=8GB
   processors=6
   ```
   y reiniciá WSL desde PowerShell: `wsl --shutdown`.
7. Las ventanas gráficas (la GUI de Gazebo) funcionan solas gracias a WSLg, ya integrado en instalaciones modernas de WSL2 — no hay que instalar nada extra para eso.
8. La app de Foxglove la vas a poder correr directo en Windows y conectarse a `ws://localhost:8765` sin configuración extra (WSL2 reenvía `localhost` automáticamente al host).

De acá en adelante, todos los comandos son **dentro** de la terminal de Ubuntu (WSL o nativa).

---

## 0. Instalar ROS2 Jazzy y herramientas base

```sh
# Locale (si no lo tenés configurado)
sudo apt update && sudo apt install -y locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

# Repos necesarios
sudo apt install -y software-properties-common curl
sudo add-apt-repository universe -y

# Repo oficial de paquetes ROS2
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo $VERSION_CODENAME)_all.deb"
sudo apt install -y /tmp/ros2-apt-source.deb

# Instalar ROS2 Jazzy (desktop = incluye rviz, demos, etc.)
sudo apt update && sudo apt upgrade -y
sudo apt install -y ros-jazzy-desktop ros-dev-tools

# Herramientas que usa este proyecto
sudo apt install -y python3-colcon-common-extensions git tmux
```

Probá que quedó bien instalado:
```sh
source /opt/ros/jazzy/setup.bash
ros2 --version
```

> Para no tener que hacer `source /opt/ros/jazzy/setup.bash` en cada terminal nueva, agregalo a tu `~/.bashrc`:
> ```sh
> echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
> ```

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

[`setup_workspace.sh`](setup_workspace.sh) crea `~/Workspace/UAV_lab/dependencias/` y **clona** ahí `PX4-Autopilot` y `Micro-XRCE-DDS-Agent` (las rutas que espera [launch_sim.sh](launch_sim.sh)), y deja inicializado el submódulo `src/px4_msgs`. Es idempotente — correlo de nuevo cuando quieras, no pisa nada que ya esté clonado/sincronizado.

Esto solo **descarga el código** — todavía falta compilarlo todo (pasos 3-6).

## 3. Instalar PX4-Autopilot (firmware + SITL)

```sh
cd ~/Workspace/UAV_lab/dependencias/PX4-Autopilot
bash ./Tools/setup/ubuntu.sh   # instala Gazebo Harmonic y dependencias de build (tarda, descarga bastante)
make px4_sitl                  # build inicial, valida que todo compile (tarda varios minutos)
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

Verificá que quedó en el PATH:
```sh
which MicroXRCEAgent
```

## 5. Sincronizar mensajes de px4_msgs con tu firmware (⚠️ paso obligatorio)

`src/px4_msgs` es un submódulo que apunta a la rama `release/1.15` oficial de [PX4/px4_msgs](https://github.com/PX4/px4_msgs). Si tu `PX4-Autopilot` está en una versión distinta (por ejemplo `main`, como en el paso 3), **las definiciones de mensaje no van a coincidir con el firmware** y vas a ver mensajes descartados silenciosamente por DDS — el síntoma típico es que un tópico existe (`ros2 topic list` lo muestra) pero nunca llegan datos, y en los logs del nodo bridge correspondiente aparece:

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

> ⚠️ Una vez sincronizado, **no vuelvas a correr `git submodule update`** sobre `src/px4_msgs` (ni manualmente ni vía `setup_workspace.sh` en un repo ya inicializado) — te va a pisar la sincronización y volver al commit pineado por el submódulo. Si te pasa, `cd src/px4_msgs && git log --oneline` para encontrar tu commit de sync y `git checkout <sha>`.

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

Abrí la app de Foxglove (ver [Apéndice B](#apéndice-b-instalar-foxglove)) y conectate a `ws://localhost:8765` para ver GPS, velocidad, cámara y TF del dron.

### Si PX4 se crashea al arrancar

Si ves en la ventana `infra` un error tipo:
```
Fatal glibc error: pthread_mutex_lock.c / tpp.c ... assertion failed
```
es un problema conocido de prioridad real-time bajo carga de CPU alta (más frecuente con el mundo `forest`, que es pesado). El script ya intenta mitigarlo con `sudo prlimit --rtprio=99:99`, pero es intermitente bajo carga. Si pasa seguido, probá:
- Cambiar `PX4_GZ_WORLD=forest` a `PX4_GZ_WORLD=default` en `launch_sim.sh` (mundo mucho más liviano).
- Reintentar `./launch_sim.sh` — no es determinístico, a veces simplemente arranca bien al segundo intento.
- Cerrar otros programas pesados mientras corre la simulación.

## Notas para quien actualice PX4-Autopilot

Si hacés `git pull` en tu `PX4-Autopilot` y cambia de versión (o le agregás/modificás mensajes uORB custom), tenés que **repetir el paso 5** — cualquier tópico `/fmu/*` cuyo mensaje haya cambiado de tamaño en el firmware se va a romper igual que le pasó al GPS.

---

## Apéndice B: Instalar Foxglove

Foxglove es la app donde se visualizan los datos (GPS, cámara, velocidad, TF) que publica la simulación. Se instala aparte, no es parte de este repo.

**Opción 1 — App de escritorio (recomendada):**
Descargá el instalador para tu sistema operativo desde [foxglove.dev/download](https://foxglove.dev/download) (Windows, Mac o Linux) e instalala normalmente.

**Opción 2 — Versión web (sin instalar nada):**
Andá a [app.foxglove.dev](https://app.foxglove.dev/) desde el navegador.

**Conectarse a la simulación** (con `./launch_sim.sh` ya corriendo):
1. Abrí Foxglove.
2. `Open connection` → `Foxglove WebSocket`.
3. URL: `ws://localhost:8765` (dejalo por defecto si no lo cambiaste).
4. `Open`.
5. Agregá paneles: `Map` para el GPS (tópico `/fmu/out/gps_navsatfix`), `Image` para la cámara (tópico `/camera`), `Raw Messages` para `/drone/speed`, `3D` para ver el modelo del dron con TF.

Si estás en WSL2 y corrés Foxglove en Windows (no dentro de WSL), `ws://localhost:8765` funciona igual gracias al reenvío automático de `localhost` de WSL2 — no hace falta usar la IP de WSL.
