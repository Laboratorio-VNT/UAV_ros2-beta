# Misión autónoma y esquive de obstáculos

Dos paquetes nuevos:

- **`uav_msgs`** — el mensaje `MissionStatus`, pensado para graficar en Foxglove.
- **`uav_mission`** — `mission_node`, que vuela una lista de waypoints en modo OFFBOARD
  de PX4, se puede pausar/cancelar/abortar, y esquiva obstáculos usando los sensores
  `Distance` de Cosys-AirSim.

Los tres nodos de `bridge_foxglove` no se tocaron: siguen haciendo lo mismo.

---

## 1. Qué hace exactamente

```
IDLE ──/mission/start──> ARMING ──> TAKEOFF ──> NAVIGATE ⇄ AVOID
                                                    │
                     /mission/pause ──> HOLD ───────┤
                     /mission/cancel ──> RETURN ────┤
                     /mission/abort  ──> ABORTED    │
                                                    v
                                          RETURN ──> LAND ──> DONE
```

En vez de mandarle a PX4 el waypoint lejano como setpoint, el nodo publica una
**zanahoria**: un punto que avanza a `cruise_speed` y nunca se aleja más de `max_lead`
metros del dron. Tres consecuencias prácticas:

- la velocidad la decide este nodo, no los límites internos de PX4;
- el esquive puede desviar la trayectoria de forma continua, sin saltos de setpoint;
- `tracking_error` (la distancia entre la zanahoria y el dron) mide algo real: cuánto le
  cuesta al dron seguir la referencia. Es la señal más útil para tunear.

### Los estados que importan

- **PREEMPTED** — si alguien saca el dron de OFFBOARD desde QGC, el nodo deja de mandar
  setpoints en vez de pelear por el control.
- **HOLD** — posición mantenida. Se llega por `/mission/pause`, o porque el esquive no
  encontró salida, o porque se cortaron los sensores de distancia.
- **Ctrl-C** — si el dron está armado, el nodo manda `NAV_LAND` antes de morir. Si
  simplemente desapareciera, PX4 dispararía su propio failsafe por pérdida de offboard,
  que según la configuración puede ser un RTL inesperado.

---

## 2. Los sensores de distancia en `settings.json`

El esquive necesita sensores `Distance` (`SensorType: 5`) declarados del lado de Unreal.
Van adentro del vehículo `PX4`, junto a `Barometer`:

```json
"Sensors": {
    "Barometer": {
        "SensorType": 1, "Enabled": true, "PressureFactorSigma": 0.0001825
    },
    "Imu":          { "SensorType": 2, "Enabled": true },
    "Gps":          { "SensorType": 3, "Enabled": true },
    "Magnetometer": { "SensorType": 4, "Enabled": true },
    "front": {
        "SensorType": 5, "Enabled": true, "ExternalController": false,
        "X": 0.5, "Y": 0.0, "Z": 0.0, "Yaw": 0,
        "MinDistance": 0.2, "MaxDistance": 25, "DrawDebugPoints": true
    },
    "front_left": {
        "SensorType": 5, "Enabled": true, "ExternalController": false,
        "X": 0.5, "Y": 0.0, "Z": 0.0, "Yaw": -30,
        "MinDistance": 0.2, "MaxDistance": 25
    },
    "front_right": {
        "SensorType": 5, "Enabled": true, "ExternalController": false,
        "X": 0.5, "Y": 0.0, "Z": 0.0, "Yaw": 30,
        "MinDistance": 0.2, "MaxDistance": 25
    },
    "left": {
        "SensorType": 5, "Enabled": true, "ExternalController": false,
        "X": 0.0, "Y": -0.5, "Z": 0.0, "Yaw": -90,
        "MinDistance": 0.2, "MaxDistance": 25
    },
    "right": {
        "SensorType": 5, "Enabled": true, "ExternalController": false,
        "X": 0.0, "Y": 0.5, "Z": 0.0, "Yaw": 90,
        "MinDistance": 0.2, "MaxDistance": 25
    }
}
```

Cinco detalles que no son obvios y cuestan una tarde cada uno:

**Los offsets `X`/`Y` tienen que sacar el sensor de encima del propio cuerpo del dron.**
`UnrealDistanceSensor::getRayLength` llama a `UAirBlueprintLib::GetObstacle(actor_, start,
end, dist_hit)` — un vistazo a `AirBlueprintLib.cpp` muestra que esa función **nunca
agrega el vehículo a los actores ignorados del raycast** (a diferencia de
`GetLastObstaclePosition`, unas líneas más abajo en el mismo archivo, que sí hace
`trace_params.AddIgnoredActor(actor)`). Con un offset chico (0.2 m, el que trae cualquier
plantilla vieja) el rayo nace adentro o al ras del propio casco del dron — sobre todo con
mallas de rotor grandes — y el sensor se ve a sí mismo: lecturas pegadas a 0 m, a veces
incluso **negativas**, de forma persistente en cuanto el dron se mueve, no sólo al spawnear.
El síntoma en `mission_node` es inconfundible: entra a `AVOID` casi al instante y se rinde
enseguida con *"evasión sin salida (obstáculos a ambos lados)"* — porque los sensores
laterales están en la misma trampa. La solución de este lado, sin tocar el plugin de
Unreal, es alejar el origen del sensor: 0.5 m alcanza para el cuerpo default de este
proyecto, pero si tu malla es más grande hace falta más.

**Declarar `Sensors` REEMPLAZA los sensores por defecto, no los agrega.** Sin este bloque
AirSim le da al vehículo `Gps`, `Imu`, `Magnetometer` y `Barometer` solo. En cuanto
declarás uno, los demás **dejan de existir**: si ponés únicamente el barómetro y los
`Distance`, te quedás sin GPS ni IMU, el EKF de PX4 no tiene con qué estimar posición y el
dron nunca arma. Por eso los cuatro por defecto van explícitos arriba. El síntoma es
confuso: los tópicos `/fmu/out/*` existen, pero `gps_bridge` se queda para siempre en
"esperando /fmu/out/vehicle_gps_position...". Comprobalo en el log de `airsim_node`, que
lista uno por uno los sensores que publica:

```
[airsim_node]: Publishing Gps sensor 'gps'
[airsim_node]: Publishing Imu sensor 'imu'
```


**`"ExternalController": false` en todos.** Con `true` (el default), AirSim reenvía la
lectura a PX4 como un mensaje MAVLink `DISTANCE_SENSOR`, o sea que se la ofrece al EKF.
Un rangefinder que en realidad mira hacia adelante no es lo que el estimador espera. Y
además AirSim sólo reenvía **el primero** de los sensores `Distance`
(`sensors_->getByType()` devuelve uno solo), así que ni siquiera queda claro cuál se le
cuela. Con `false` las lecturas siguen llegando por RPC al nodo de ROS2, que es lo único
que necesitamos.

**El haz sale por el +X del sensor**, o sea el "adelante" del cuerpo, y después se le
aplica el `Yaw`/`Pitch`/`Roll` relativo. En FRD, un `Yaw` positivo apunta a la derecha.
Los `range_bearings_deg` del YAML tienen que coincidir con estos `Yaw`.

**Cuando el rayo no choca contra nada, AirSim devuelve exactamente `MaxDistance`**, no
infinito. El nodo trata una lectura pegada al máximo como "no hay nada"; sin esa
distinción el dron creería tener siempre una pared adelante, a `MaxDistance` metros.

Los tópicos quedan en `/airsim_node/PX4/distance/<nombre>` como `sensor_msgs/Range`.
Verificalos con `ros2 topic list | grep distance` **dentro de la sesión de tmux**
(ver la sección 11.5 de [migracion-gazebo-a-unreal.md](migracion-gazebo-a-unreal.md)).

---

## 3. Compilar y correr

```bash
cd ~/Workspace/UAV_lab/Code/UAV_ros2-beta
source /opt/ros/jazzy/setup.bash
colcon build --packages-select uav_msgs uav_mission
source install/setup.bash
```

Con la simulación ya levantada (`./launch_sim_unreal.sh`), en un panel nuevo de la misma
sesión de tmux:

```bash
ros2 launch uav_mission mission.launch.py
```

El dron **no despega solo**. Para arrancar:

```bash
ros2 service call /mission/start std_srvs/srv/Trigger
```

Para usar otra lista de waypoints sin tocar el paquete:

```bash
ros2 launch uav_mission mission.launch.py config:=/ruta/a/mi_mision.yaml
```

---

## 4. Control de la misión

| Servicio | Qué hace |
|---|---|
| `/mission/start` | Arma, entra en OFFBOARD, despega y arranca los waypoints |
| `/mission/pause` | Mantiene la posición actual |
| `/mission/resume` | Sigue desde donde quedó |
| `/mission/cancel` | Vuelve al punto de despegue y aterriza |
| `/mission/abort` | Aterriza inmediatamente, donde esté |

Todos son `std_srvs/srv/Trigger` y devuelven un `message` explicando qué pasó (o por qué
no se pudo). Desde Foxglove se llaman con el panel **Call Service**; desde la terminal:

```bash
ros2 service call /mission/cancel std_srvs/srv/Trigger
```

---

## 5. Graficar en Foxglove

Todo sale por `/mission/status`, con un `header.stamp` común a todos los campos: un panel
**Plot** puede superponer varias series sobre el mismo eje de tiempo.

Series que valen la pena:

| Ruta en el mensaje | Para qué sirve |
|---|---|
| `distance_to_waypoint` | Progreso hacia el waypoint actual: tiene que bajar monótonamente |
| `obstacle_distance` | Lo que ven los sensores frontales. Se cruza con `trigger_distance` justo cuando arranca el esquive |
| `tracking_error` | Cuánto le cuesta al dron seguir la referencia. Si crece, bajá `cruise_speed` |
| `distance_to_home` | Cuán lejos está del punto de retorno |
| `distance_traveled` | Recorrido acumulado: sirve para comparar rutas con y sin esquive |
| `detour_lateral` | Cuánto se desplazó de costado en la maniobra actual, contra `max_detour` |
| `ground_speed` | Velocidad real vs. la `cruise_speed` pedida |

Un detalle a favor del gráfico: cuando no hay nada a la vista, `obstacle_distance` viaja
como **NaN** y no como infinito. Foxglove dibuja un hueco en la serie, mientras que un
infinito le rompe el autoescalado del eje Y y aplasta el resto del gráfico.

Para el estado de la máquina conviene un panel **Raw Messages** o **State Transitions**
sobre `state_name`, y un **Indicator** sobre `avoiding`.

---

## 6. Probarlo sin Unreal

El paquete trae un PX4 de mentira que simula el dron, las respuestas de armado y los
sensores haciendo ray-cast contra una pared. Sirve para validar una misión en un minuto,
sin GPU:

```bash
ros2 run uav_mission fake_px4
```

En otra terminal, `mission_node` + `/mission/start` como siempre. La pared por defecto
está a 20 m al norte y va de -30 a +5 en el este, o sea que deja una salida por el este.
Se puede mover:

```bash
ros2 run uav_mission fake_px4 --ros-args -p wall_north:=30.0 -p wall_east_max:=0.0
```

Lo que **no** simula: la física real, la latencia del uXRCE-DDS y los preflight checks de
PX4. Que una misión ande acá no garantiza que ande en la simulación completa; que se
rompa acá sí garantiza que se va a romper allá.

---

## 7. Cómo esquiva

Es un algoritmo tipo *bug*: no arma un mapa, reacciona a lo que ve.

1. **`trigger_distance` (5 m por defecto)** — aparece algo adelante. Se congela el rumbo
   con el que se chocó y se elige un lado, **una sola vez** (elegir cada ciclo haría
   oscilar al dron).
2. **Bordear** — el dron se mueve de costado, perpendicular al rumbo al waypoint,
   manteniendo el yaw apuntando a la pared. Eso es clave: con sensores fijos al cuerpo,
   si girara hacia donde va dejaría de ver el obstáculo que está bordeando.
3. **`clear_distance` (7 m)** — el frente quedó libre. Se exige que siga libre
   `clear_hold` segundos: un solo ciclo bueno puede ser el hueco entre dos cajas, no el
   final de la pared.
4. **`bypass_distance` (3 m)** — se avanza en el rumbo original para pasar el borde del
   obstáculo, y recién ahí se vuelve a apuntar al waypoint. Si en el medio reaparece
   pared (muro largo), se vuelve a bordear sin reiniciar el contador lateral.
5. **`max_detour` (25 m)** — si el rodeo acumulado supera esto, la maniobra se declara
   fracasada. Según `on_failure`, el dron vuelve al despegue o se queda en HOLD. Este
   límite es lo que evita quedar dando vueltas para siempre en una esquina cóncava.

### Por qué lado bordea

Con cinco haces fijos la decisión es local y puede errar, así que se encadenan cuatro
criterios de más a menos informado:

1. **Espacio lateral** (sensores a ±90°): ¿hay lugar para derrapar? Es evidencia directa.
2. **Asimetría del cono frontal** (±30°): ¿para qué lado se aleja la pared? Ahí suele
   estar el borde. El haz central se excluye del cálculo: contarlo en una de las dos
   mitades sesgaría la comparación y el dron elegiría siempre el mismo lado ante una
   pared simétrica.
3. **Memoria de la última salida**, en coordenadas del mundo. En una misión de ida y
   vuelta, el hueco por el que se pasó a la ida sigue estando en el mismo lugar a la
   vuelta, aunque el dron llegue por el otro costado. Sin esto, una pared simétrica hace
   que el dron elija bien a la ida y mal a la vuelta.
4. **`preferred_side`**, cuando no hay ninguna información.

---

## 8. Limitaciones

Vale la pena tenerlas presentes antes de confiarle un vuelo largo:

- **Los sensores miran sólo en el plano horizontal del dron.** No hay nada mirando
  arriba ni abajo. Un cable, una rama o un desnivel del terreno no se detectan. Por eso
  el retorno vuelve a la vertical del despegue manteniendo la altura, y baja recién al
  final, en vez de cruzar en diagonal hacia el piso.
- **Cinco haces son cinco haces.** Un poste finito entre dos sensores puede pasar
  desapercibido. Si querés cobertura real, el camino es un lidar (`SensorType: 6`) y
  procesar sectores del `PointCloud2` en vez de lecturas sueltas — la interfaz de
  `ObstacleMonitor` está pensada para poder alimentarse de ahí sin tocar el planificador.
- **No hay memoria del entorno.** Un algoritmo *bug* puede fracasar en formas cóncavas;
  `max_detour` acota el daño pero no lo resuelve. Para eso hace falta un mapa
  (`nav2`, o el módulo de collision prevention de PX4).
- **El árbol de TF sigue partido en dos.** Como está documentado en la sección 9.3 de
  [migracion-gazebo-a-unreal.md](migracion-gazebo-a-unreal.md), el wrapper de
  Cosys-AirSim publica su propio árbol con raíz en `world`, sin conexión con el `odom`
  que publica `odom_tf_broadcaster`. Este nodo no depende de TF (trabaja directo en el
  NED de PX4), así que no le afecta; pero si querés dibujar los rayos de los sensores en
  el panel 3D de Foxglove, ahí sí vas a tener que unificar los frames.
