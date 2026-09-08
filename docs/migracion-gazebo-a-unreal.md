# Migración de Gazebo a Unreal Engine (Cosys-AirSim)

Guía paso a paso para reemplazar Gazebo Harmonic por Unreal Engine 5.8 + Cosys-AirSim
como simulador visual del stack de drones, partiendo de un setup de Gazebo que ya
funciona (commit `c711911` o anterior).

El objetivo es tener **dos scripts de lanzamiento separados** — `launch_sim.sh` para
Gazebo y `launch_sim_unreal.sh` para Unreal — y poder elegir cuál usar sin tocar nada
más.

---

## 1. Qué cambia y qué no

Lo primero es entender el alcance: **el cambio es más chico de lo que parece.**

| Componente | ¿Cambia? |
|---|---|
| PX4 SITL | Solo el target de compilación |
| Micro XRCE-DDS Agent | No |
| ROS2 Jazzy | No |
| `foxglove_bridge` | No |
| `odom_tf_broadcaster`, `gps_bridge`, `speed_bridge` | **No** |
| `robot_state_publisher` / URDF | No |
| QGroundControl | No |
| Simulador visual | Gazebo Harmonic → Unreal 5.8 + Cosys-AirSim |
| Puente de cámara | `ros_gz_bridge` → `airsim_ros_pkgs` |

Los tres nodos propios (`odom_tf_broadcaster`, `gps_bridge`, `speed_bridge`) **no
requieren ningún cambio**. Se suscriben directamente a los tópicos `/fmu/out/...` que
publica el puente uXRCE-DDS desde PX4, así que son agnósticos a qué simulador visual
esté corriendo. Esto está verificado leyendo el código, no asumido.

El único puente que sí cambia es el de la cámara, porque la imagen ahora la produce
Unreal en vez de Gazebo.

---

## 2. Prerrequisitos en Windows

Unreal Engine corre **nativo en Windows**, no dentro de WSL2. WSL2 no sirve para
renderizado pesado con GPU.

### 2.1 Unreal Engine 5.8

Instalalo desde el Epic Games Launcher.

### 2.2 Visual Studio Build Tools 2022

Este paso confunde a mucha gente. El tooling de Unreal (UAT) busca específicamente
**"Visual Studio 2022"** y falla si solo tenés una versión más nueva instalada (por
ejemplo VS2026). Las dos pueden convivir sin problema.

Instalá **"Build Tools for Visual Studio 2022"** (la versión liviana, sin el IDE
completo) con el workload **"Desarrollo para el escritorio con C++"**.

### 2.3 Plugin de Cosys-AirSim

Descargá desde los releases de [`Cosys-Lab/Cosys-AirSim`](https://github.com/Cosys-Lab/Cosys-AirSim)
los assets correspondientes a tu versión de Unreal. Para UE 5.8, build 341:

- `AirSim_plugin_Windows_58_341.zip`
- `Blocks_packaged_Windows_58_341.zip` (opcional, proyecto de ejemplo para probar)

---

## 3. Prerrequisitos en WSL2

Del lado de WSL2 hay que compilar el wrapper ROS2 de Cosys-AirSim.

```bash
sudo apt-get install -y clang-18 libc++-dev libc++abi-dev
```

`libc++-dev` y `libc++abi-dev` **no vienen por defecto** y son obligatorios. Sin ellos
la compilación con clang falla con un error poco descriptivo:

```
'atomic' file not found
```

---

## 4. Compilar Cosys-AirSim

Cloná el repo al lado de las otras dependencias:

```bash
cd ~/Workspace/UAV_lab/dependencias
git clone https://github.com/Cosys-Lab/Cosys-AirSim.git
```

Y compilá **desde la raíz del repo**, no solo desde `ros2/`:

```bash
cd ~/Workspace/UAV_lab/dependencias/Cosys-AirSim
./setup.sh    # descarga Eigen y rpclib -- no vienen con el git clone
./build.sh    # compila rpclib para Linux, tarda varios minutos
```

> **No uses `./build.sh --gcc`.** Esa versión del script tiene un bug de loop infinito
> en el parseo de argumentos. Usá el default (clang), que es lo que funciona una vez
> que instalaste `libc++-dev` y `libc++abi-dev`.

Después compilá el wrapper ROS2:

```bash
cd ~/Workspace/UAV_lab/dependencias/Cosys-AirSim/ros2
rosdep install --from-paths src -y --ignore-src \
  --skip-keys pcl --skip-keys message_runtime --skip-keys message_generation
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

Los `--skip-keys` son necesarios porque `rosdep` no resuelve esas claves en Jazzy y
el paquete igual compila sin ellas.

---

## 5. Crear el proyecto de Unreal

1. Creá un proyecto nuevo de Unreal (en esta guía se llama `DronUAV`). Tiene que ser
   un proyecto **C++**, no Blueprint-only.
2. Copiá el plugin descomprimido a `DronUAV/Plugins/AirSim/`.
3. Abrí el proyecto. Unreal va a pedir recompilar el módulo — aceptá.
4. Verificá en **Editar → Plugins** que AirSim aparezca activo.

### 5.1 El paso que no se puede saltear: GameMode Override

En **Ventanas → World Settings**, poné:

```
GameMode Override = AirSimGameMode
```

**Sin esto no funciona nada.** Aunque el plugin esté activo, Unreal nunca crea el
vehículo ni abre el puerto TCP, y PX4 se queda reintentando la conexión para siempre
sin ningún mensaje de error útil. Es el error más común al hacer esta migración.

### 5.2 Ajustes recomendados

**PlayerStart apenas sobre el suelo.** Si queda muy alto, el dron cae al hacer Play y
puede confundir la calibración inicial de PX4.

**Desactivar el ahorro de CPU en segundo plano.** En
`Editar → Preferencias del editor → buscar "CPU"`, desmarcá
**"Use Less CPU when in Background"**. Sin esto, PX4 y QGroundControl se sienten
laggeados cada vez que Unreal pierde el foco de la ventana, por el `LockStep: true`.

---

## 6. Configurar `settings.json`

Cosys-AirSim lee su configuración de:

```
C:\Users\<usuario>\Documents\AirSim\settings.json
```

Contenido mínimo para este stack:

```json
{
    "SeeDocsAt": "https://cosys-lab.github.io/Cosys-AirSim/settings/",
    "SettingsVersion": 2.0,
    "SimMode": "Multirotor",
    "ClockType": "SteppableClock",
    "Vehicles": {
        "PX4": {
            "VehicleType": "PX4Multirotor",
            "UseSerial": false,
            "LockStep": true,
            "UseTcp": true,
            "TcpPort": 4560,
            "ControlPortLocal": 14540,
            "ControlPortRemote": 14580,
            "Sensors": {
                "Barometer": {
                    "SensorType": 1,
                    "Enabled": true,
                    "PressureFactorSigma": 0.0001825
                },
                "Imu":          { "SensorType": 2, "Enabled": true },
                "Gps":          { "SensorType": 3, "Enabled": true },
                "Magnetometer": { "SensorType": 4, "Enabled": true }
            },
            "Parameters": {
                "NAV_RCL_ACT": 0,
                "NAV_DLL_ACT": 0
            },
            "Cameras": {
                "front_cam": {
                    "CaptureSettings": [
                        { "ImageType": 0, "Width": 640, "Height": 360, "FOV_Degrees": 90 }
                    ],
                    "X": 0.30, "Y": 0.0, "Z": -0.10,
                    "Pitch": 0.0, "Roll": 0.0, "Yaw": 0.0
                }
            }
        }
    }
}
```

Notas:

- **El bloque `Sensors` reemplaza a los sensores por defecto, no se suma a ellos.** Sin
  ese bloque, AirSim le da al vehículo `Gps`, `Imu`, `Magnetometer` y `Barometer`. En
  cuanto declarás uno solo, los otros desaparecen — y sin GPS ni IMU el EKF de PX4 no
  estima posición y el dron no arma nunca. Por eso los cuatro van explícitos arriba.
  Verificalo en el log de `airsim_node`: lista uno por uno los sensores que publica.
- **No agregues `COM_OBL_ACT`** en `Parameters`. Con el target `none_iris`
  (`SYS_AUTOSTART=10016`) tira `Unknown param name`. No es bloqueante, pero mejor sin él.
- La resolución de cámara impacta fuerte en el rendimiento. AirSim captura por RPC y el
  costo escala con los píxeles: 1280×720 da unos 6-7 fps reales aunque pidas 20.
  640×360 es un punto de partida razonable.
- Este archivo vive en Windows y **no está versionado en el repo**. En una máquina
  nueva hay que recrearlo.
- El home lat/lon del dron ahora se define acá (`OriginGeopoint`), no con las variables
  de entorno `PX4_HOME_*`.

---

## 7. Cambios en el script de lanzamiento

Copiá `launch_sim.sh` a `launch_sim_unreal.sh` y aplicá estos cambios.

### 7.1 Rutas

Agregá la ruta al wrapper ROS2:

```bash
AIRSIM_ROS_DIR="$UAV_LAB_DIR/dependencias/Cosys-AirSim/ros2"
```

### 7.2 Panel de PX4

**Antes (Gazebo):**

```bash
cd $PX4_DIR && export PX4_HOME_LAT=$PX4_LAT && export PX4_HOME_LON=$PX4_LON \
  && export PX4_HOME_ALT=$PX4_ALT && export PX4_GZ_WORLD=default \
  && make px4_sitl gz_x500_mono_cam
```

**Después (Unreal):**

```bash
cd $PX4_DIR && make px4_sitl_default none_iris
```

El target `none_iris` le dice a PX4 que el simulador es externo y se conecta por TCP.
Las variables `PX4_HOME_*` y `PX4_GZ_WORLD` ya no aplican.

No hace falta configurar `LocalHostIp` ni IPs manuales si WSL2 está en
`networkingMode=mirrored`: `localhost` resuelve solo.

### 7.3 Panel de cámara

**Antes (Gazebo):**

```bash
source /opt/ros/jazzy/setup.bash && sleep 8 && ros2 run ros_gz_bridge parameter_bridge \
  /camera@sensor_msgs/msg/Image[gz.msgs.Image \
  /camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo
```

**Después (Unreal):**

```bash
AIRSIM_PARAMS="-p host_ip:=localhost -p host_port:=41451 -p is_vulkan:=true -p publish_clock:=false -p enable_api_control:=false -p enable_object_transforms_list:=true -p update_airsim_control_every_n_sec:=0.01 -p update_airsim_img_response_every_n_sec:=0.05 -p update_lidar_every_n_sec:=0.01 -p update_gpulidar_every_n_sec:=0.01 -p update_echo_every_n_sec:=0.01"
AIRSIM_REMAPS="-r /airsim_node/PX4/front_cam_Scene/image:=/camera -r /airsim_node/PX4/front_cam_Scene/camera_info:=/camera_info"

cd $AIRSIM_ROS_DIR && source install/setup.bash && sleep 5 \
  && ros2 run airsim_ros_pkgs airsim_node --ros-args $AIRSIM_PARAMS $AIRSIM_REMAPS
```

**Por qué `ros2 run` y no `ros2 launch`:** el `airsim_node.launch.py` de upstream no
expone `remappings=`, y necesitamos remapear los tópicos de cámara para no romper los
layouts de Foxglove que esperan `/camera` y `/camera_info`.

**Por qué hay que pasar todos los parámetros a mano:** ver sección 9.2. Es obligatorio,
no opcional.

### 7.4 Limpieza de procesos

En la sección de `pkill`, sacá las líneas de Gazebo y agregá la de AirSim:

```bash
# quitar:
pkill -9 -f "gz sim"
pkill -9 -f "gz-sim"
pkill -9 -f "parameter_bridge"

# agregar:
pkill -9 -f "airsim_node"
```

Hacé lo mismo en `stop_sim.sh` — agregale `pkill -9 -f "airsim_node"`.

### 7.5 Gate manual antes de arrancar

Unreal corre fuera de WSL2, así que el script no puede lanzarlo. Agregá una pausa
antes de crear la sesión de tmux:

```bash
echo "⚠️  Abrí el proyecto en Unreal Editor (Windows) y presioná Play."
read -p "Presiona Enter cuando Unreal esté abierto y en Play... " _
```

Esto es importante: si PX4 o `airsim_node` arrancan antes de que Unreal esté en Play,
PX4 se queda reintentando y `airsim_node` puede colgarse 60 segundos hasta un
`rpc::timeout`.

---

## 8. Dos bugs del script original que conviene arreglar

Estos **ya existían en `launch_sim.sh`** y afectan a las dos versiones. Si venís de
Gazebo, probablemente los estuviste sufriendo sin saberlo.

### 8.1 tmux renumera los índices de los paneles

El script original direcciona paneles por índice (`send-keys -t $SESSION:infra.3`).
Pero **tmux renumera los índices cada vez que hacés un split**: al partir el panel 0 al
final, el panel nuevo pasa a ser el índice 1 y todos los siguientes se corren un lugar.

Resultado: el último `send-keys` de cada ventana aterriza en el panel equivocado. El
comando del bridge de cámara terminaba en el panel de `foxglove_bridge`, donde quedaba
buffereado en stdin y **nunca se ejecutaba**. Por eso la cámara nunca aparecía en
Foxglove, ni siquiera con Gazebo.

**Solución:** capturar los pane IDs, que son estables de por vida:

```bash
PANE_PX4=$(tmux new-session -d -s $SESSION -n infra -P -F '#{pane_id}')
tmux send-keys -t "$PANE_PX4" "..." C-m

PANE_AGENT=$(tmux split-window -h -t "$PANE_PX4" -P -F '#{pane_id}')
tmux send-keys -t "$PANE_AGENT" "..." C-m
```

Aplicalo a las dos ventanas (`infra` y `nodos`).

### 8.2 El límite de rtprio no llega a los paneles

El script hace `sudo prlimit --pid=$$ --rtprio=99:99` para evitar que PX4 muera con un
error de glibc. Pero `$$` es el PID **del script**, y los paneles de tmux son hijos del
**servidor de tmux**, no del script.

Si ya había un servidor de tmux corriendo (cualquier otra sesión abierta), los paneles
heredan el límite viejo y PX4 aborta:

```
Fatal glibc error: tpp.c:83 (__pthread_tpp_change_priority): assertion failed
```

Es intermitente: funciona si arrancás sin ningún tmux vivo, falla si ya tenías uno
abierto.

**Solución:** subir el límite también en el servidor, antes de crear los paneles. Los
rlimits se heredan en el fork, así que los paneles nuevos lo toman:

```bash
sudo prlimit --pid=$$ --rtprio=99:99 2>/dev/null || echo "⚠️  No se pudo ajustar rtprio de este script"
TMUX_SERVER_PID=$(tmux display-message -p '#{pid}' 2>/dev/null || true)
if [ -n "$TMUX_SERVER_PID" ]; then
  sudo prlimit --pid="$TMUX_SERVER_PID" --rtprio=99:99 2>/dev/null \
    || echo "⚠️  No se pudo ajustar rtprio del servidor tmux (PID $TMUX_SERVER_PID)"
fi
```

---

## 9. Diferencias de tópicos

### 9.1 Nombres

Cosys-AirSim publica todo bajo el prefijo `/airsim_node/<vehículo>/`:

```
/airsim_node/PX4/front_cam_Scene/camera_info
/airsim_node/PX4/front_cam_Scene/image          ← cámara RGB principal
/airsim_node/PX4/front_cam_Scene/image/compressed
/airsim_node/PX4/altimeter/Barometer
/airsim_node/PX4/imu/imu
/airsim_node/PX4/gps/gps
/airsim_node/PX4/global_gps
/airsim_node/PX4/magnetometer/magnetometer
/airsim_node/PX4/odom_local
/airsim_node/PX4/environment
/airsim_node/PX4/vel_cmd_body_frame
/airsim_node/PX4/vel_cmd_world_frame
```

**Ojo con el sufijo del tópico de cámara:** es `front_cam_Scene`, **no** `front_cam_0`.
El sufijo depende del tipo de imagen, no de un índice — `Scene` corresponde a
`ImageType: 0` (RGB normal). Si cambiás el `ImageType` en `settings.json`, cambia el
nombre del tópico y hay que actualizar el remap del script.

### 9.2 El nodo hay que arrancarlo con todos los parámetros

`airsim_node` usa `automatically_declare_parameters_from_overrides(true)`: un parámetro
que no le pasás **nunca se declara**, y `get_parameter()` deja la variable destino sin
tocar. El problema es que varias de esas variables están **sin inicializar** en
`airsim_ros_wrapper.cpp`:

- `update_airsim_control_every_n_sec` (~línea 127, usada en un timer en ~141, siempre)
- `update_airsim_img_response_every_n_sec` (~línea 416, solo si hay cámaras)
- `is_vulkan_` y `publish_clock_` (miembros sin inicializar en el header)

Esos valores basura del stack van directo a `std::chrono::duration<double>` y de ahí a
`create_wall_timer()`. El resultado es un segfault **no determinista** justo después de
`AirsimROSWrapper Initialized!` — el mismo comando puede andar una vez y crashear la
siguiente.

Es un bug de upstream. La mitigación es pasar todos los parámetros explícitamente, con
los mismos valores que usa el `airsim_node.launch.py` de upstream (ver sección 7.3).

### 9.3 Frames de referencia

El wrapper de Cosys-AirSim publica **su propio árbol de TF**, con raíz en `world`, más
su propia odometría. Si ya tenés un `odom_tf_broadcaster` publicando `odom → base_link`
desde PX4, vas a terminar con **dos árboles paralelos sin conexión entre ellos**.

Mientras solo uses la cámara no molesta. Pero apenas agregues un sensor que cuelgue del
árbol de AirSim (un lidar, por ejemplo) y quieras transformar sus datos a `odom`, tf2 te
va a decir que no hay camino entre los frames.

Hay que decidir cuál de los dos árboles es la fuente de verdad. No hay una respuesta
única: depende de si confiás más en la odometría de PX4 o en la del simulador.

---

## 10. Verificación

Levantá todo con `./launch_sim_unreal.sh` (con Unreal ya en Play) y comprobá:

1. **Los 8 paneles tienen un proceso corriendo.** Si alguno volvió al prompt de bash,
   algo falló:

   ```bash
   tmux list-panes -a -t uav_sim -F '#{window_name}.#{pane_index} #{pane_current_command}'
   ```

   Un panel en `bash` significa que el comando terminó o nunca arrancó.

2. **PX4 conectó.** En el panel de PX4 no debe aparecer ningún `Fatal glibc error`.

3. **Los tópicos existen.** Ejecutalo **dentro de la misma sesión de tmux** (ver
   sección 11.5):

   ```bash
   ros2 topic list | grep airsim
   ```

4. **Foxglove conecta** a `ws://localhost:8765` sin "Connection failed".

5. **La cámara publica.** En el panel Image de Foxglove hay que **seleccionar el tópico
   `/camera` a mano** — no se autoselecciona.

Para ver la tasa real de imágenes:

```bash
ros2 topic hz /camera --window 40
```

---

## 11. Problemas frecuentes

### 11.1 PX4 aborta con `Fatal glibc error: tpp.c:83`

El límite de rtprio no llegó a los paneles de tmux. Ver sección 8.2.

### 11.2 `[ros2run]: Segmentation fault` justo después de `AirsimROSWrapper Initialized!`

Faltan parámetros al arrancar `airsim_node`. Ver sección 9.2. Es no determinista: que
haya andado una vez no significa que esté bien configurado.

### 11.3 `rpc::timeout: Timeout of 60000ms while calling RPC function 'simGetImages'`

Unreal no está en Play, o se le hizo Stop mientras el nodo corría.

Importante: **hacer Stop en Unreal también mata a PX4**, porque con `none_iris` PX4
depende del simulador y aborta al perder la conexión TCP. Después de cualquier Stop hay
que relanzar todo, no alcanza con reiniciar un nodo suelto. Lo mismo aplica a cualquier
cambio en `settings.json`, que solo se lee al arrancar el sim.

### 11.4 `-bash: install/setup.bash: No such file or directory`

El workspace no está compilado (o `install/` quedó incompleto). Como cada comando del
script es una cadena `&&`, ese `source` fallido **aborta todo lo que viene después**:
Foxglove y los tres nodos propios ni siquiera llegan a ejecutarse.

```bash
cd ~/Workspace/UAV_lab/Code/UAV_ros2-beta && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install
```

### 11.5 `ros2 topic list` vuelve vacío desde otra terminal

En WSL2 con `networkingMode=mirrored`, el multicast de Fast-DDS no se une correctamente
a la interfaz (`ip maddr show eth0 | grep 224.0` no muestra el grupo `239.255.0.1`), así
que los nodos no se descubren entre terminales distintas.

Workaround: correr todas las consultas ROS2 **dentro de la misma sesión de tmux** que
lanzó los nodos (un panel nuevo sirve). Es lo que hace el script por diseño, así que en
uso normal no molesta.

Se probaron sin éxito un perfil XML de Fast-DDS forzando unicast y `ROS_DISCOVERY_SERVER`
(este último falla por un bug conocido: `eProsima/Fast-DDS#2031`,
`ros2/rmw_fastrtps#545`).

### 11.6 La cámara va a pocos FPS

AirSim captura por RPC con readback de GPU a CPU, y el costo escala con los píxeles.
Con 1280×720 se miden ~6-7 Hz aunque se pidan 20, con picos y frenos de medio segundo.

En orden de impacto:

1. **Bajar la resolución** en `settings.json` (640×360 son 4× menos píxeles).
2. **Probar `LockStep: false`** — desacopla el sim de PX4 y suaviza los frenos, a costa
   de que la física deje de ser determinista.
3. **Correr un build empaquetado** en vez del Editor, que tiene overhead considerable.
4. **`"ViewMode": "NoDisplay"`** apaga el render del viewport principal. Ganancia fuerte,
   pero perdés la vista en Unreal.

Antes de tocar nada conviene medir dónde está el cuello de botella con `ros2 topic hz`:
si el publisher ya va lento, el problema es la captura y no el transporte a Foxglove.

### 11.7 La cámara no aparece en Foxglove

Tres causas posibles, en orden de probabilidad:

1. El comando del bridge nunca se ejecutó por el renumerado de paneles (sección 8.1).
2. El tópico no está seleccionado en el panel Image de Foxglove.
3. El nombre del tópico no coincide con el remap (`front_cam_Scene`, no `front_cam_0`).

Para descartar la primera, mirá qué quedó realmente en cada panel:

```bash
for p in $(tmux list-panes -a -t uav_sim -F '#{window_name}.#{pane_index}'); do
  echo "===== $p ====="
  tmux capture-pane -p -t "uav_sim:$p" -S -30 | grep -v '^[[:space:]]*$' | tail -15
done
```

Este comando es la herramienta de diagnóstico más útil de todo el proceso: muestra el
error real de cada panel en vez de obligarte a adivinar.

### 11.8 Los colores de la cámara se ven invertidos

Es el parámetro `is_vulkan`. Controla si la imagen se codifica como BGR o RGB. Unreal en
Windows suele renderizar con DirectX, así que si ves el rojo y el azul intercambiados,
cambialo a `false` en `AIRSIM_PARAMS`. No causa crashes, solo invierte canales.

---

## 12. Resumen de archivos tocados

| Archivo | Acción |
|---|---|
| `launch_sim_unreal.sh` | Nuevo |
| `launch_sim.sh` | Fixes de pane IDs y rtprio (secciones 8.1 y 8.2) |
| `stop_sim.sh` | Agregar `pkill -9 -f "airsim_node"` |
| `settings.json` (Windows) | Nuevo, fuera del repo |
| Proyecto Unreal | Nuevo, fuera del repo |
| Nodos de `bridge_foxglove` | **Sin cambios** |
