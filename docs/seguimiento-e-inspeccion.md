# Seguimiento de objetivos e inspección orbital

Cómo hacer que el dron **busque personas u objetos** en el mapa de Unreal, se
acerque a cada uno y lo **rodee parando en sus cuatro caras** para verlo de todos
los lados, y después salga a buscar el siguiente sin repetir ninguno.

Dos piezas nuevas:

- **`target_tracker`** (en `uav_perception`) — convierte las cajas 2D de YOLO en
  objetivos con posición en el mundo, y los recuerda.
- **Tres estados nuevos en `mission_node`** — `SEARCH`, `APPROACH` y `ORBIT`, más
  el servicio `/mission/inspect`.

`mission_node` sigue siendo el único nodo que le manda setpoints a PX4. Es
deliberado: dos nodos publicando en `/fmu/in/trajectory_setpoint` se pelean por
el control del dron.

---

## 1. Cómo encaja en el stack

```
/camera ──> yolo_detector ──> /yolo/detections     (vision_msgs, en PÍXELES)
                                     │
/camera_info ────────────────────────┤
/fmu/out/vehicle_local_position ─────┤
/fmu/out/vehicle_attitude ───────────┤
                                     ▼
                              target_tracker
                     desproyecta a NED, asocia, recuerda
                                     │
                                     ▼
                     /tracking/targets  (uav_msgs/TargetArray, en METROS)
                                     │
                                     ▼
                              mission_node
                                     │
                                     ▼
                     /fmu/in/trajectory_setpoint  (20 Hz, sin cambios)
```

La inferencia de YOLO nunca toca el lazo de control: los dos nodos hablan por
tópicos y nada más. Si el tracker se cae, `mission_node` deja de ver objetivos
pero sigue volando y sosteniendo el flujo de setpoints.

---

## 2. De una caja 2D a un punto en el mundo

Una caja 2D dice **dónde en la imagen** está el objeto, no a cuántos metros. La
distancia sale del **alto de la caja** contra la altura real del objeto, con el
modelo pinhole:

```
distancia = fy * altura_real / alto_de_la_caja_en_px
```

Con la cámara de `settings.json` (640×360, `FOV_Degrees: 90` → fy = 320) una
persona de 1,70 m que ocupa 60 px de alto está a 320 × 1,70 / 60 = **9,1 m**.

Eso hace que la tabla clase→altura de
[`config/tracker.yaml`](../src/uav_perception/config/tracker.yaml) sea el corazón
del nodo — y también su **lista blanca**:

```yaml
class_names:   [person, car, chair]
class_heights: [ 1.70,  1.50,  0.90]
```

> Una clase que no esté en la tabla **se descarta entera**. No hay altura por
> defecto a propósito: una altura inventada no da un error, da un punto 3D
> perfectamente plausible pero falso, y el dron saldría a orbitar una silla
> creyendo que está a 12 m cuando está a 4. Es el peor modo de falla posible, así
> que se prefiere no ver nada antes que ver mal.

Agregá a la tabla las clases que hayas puesto en el mapa.

### Los tres filtros que rechazan una detección

| Filtro | Por qué |
|---|---|
| `min_bbox_px` (30) | El error crece como `Z/h`: con 20 px de alto, **cada píxel vale más de un metro**. Debajo de ~30 px la distancia es ruido, no medición. |
| `edge_margin_px` (4) | Una caja cortada por el borde del cuadro tiene el alto recortado, y como la distancia es inversamente proporcional al alto, sale **sobreestimada**: el dron creería que el objetivo está más lejos y se le acercaría de más. |
| `min_score` (0.4) | Confianza mínima de YOLO. |

`min_bbox_px` es el que fija el **alcance real**: una persona de 1,70 m a 30 px
está a 320 × 1,70 / 30 = 18 m. Más lejos que eso el tracker no reporta nada, así
que separá los puntos de búsqueda pensando en ese número, no en 40 m.

### Por qué la asociación no usa un radio

El error de esta cámara no es redondo. El **rumbo** es muy bueno (2 px son 0,36°)
y el **rango** es malo (±10% de la altura asumida, o sea ±1,5 m a 15 m). Un radio
único lo bastante grande para no partir a una persona en dos pistas termina
fusionando a dos personas separadas tres metros. Por eso el portón es
anisótropo: `assoc_bearing_deg` para el rumbo y `assoc_range_frac` para el rango.

### Por qué se usa la pose del instante de la foto

La inferencia tarda 30-150 ms. Con el dron girando a 20 °/s durante un barrido de
búsqueda, eso son hasta 3° de yaw viejo — medio metro de error lateral a 9 m,
suficiente para partir a una persona en dos pistas. El tracker guarda un buffer
de ~2 s de poses y busca la que corresponde al `header.stamp` de la detección,
que `yolo_detector` copia del header de la imagen.

---

## 3. La máquina de estados

```
IDLE ──/mission/inspect──> ARMING ──> TAKEOFF ──> NAVIGATE ──┐
                                                             │
                          ┌──────────────────────────────────┘
                          ▼
                       SEARCH ───(nada tras la vuelta)──> NAVIGATE (próximo punto)
                          │                                      │
              (objetivo pendiente)                    (no quedan puntos)
                          ▼                                      ▼
                      APPROACH ──> ORBIT ──> SEARCH           RETURN ──> LAND
```

- **NAVIGATE** — va al punto de búsqueda. Si en el camino aparece un objetivo, lo
  atiende ahí mismo: no hace falta llegar.
- **SEARCH** — gira 360° en el lugar barriendo con la cámara. Antes de empezar a
  girar consulta al tracker: si ya hay algo pendiente, no gira. Así N objetivos en
  un mismo punto cuestan **un** barrido y no N.
- **APPROACH** — vuela al punto de la órbita, del lado del objetivo en el que ya
  está (no lo cruza por encima). El yaw apunta siempre al objetivo, no al punto
  de destino.
- **ORBIT** — lo rodea parando en cada cara.

Con `/mission/start` nada de esto pasa: los waypoints siguen siendo waypoints y
la misión es la de siempre. La diferencia la hace el servicio con el que arrancás.

### Cómo sale redonda la órbita

Tres decisiones que no son obvias:

**El centro se latchea al entrar.** Un tracker que tiembla un metro movería el
círculo bajo el dron veinte veces por segundo. Como efecto secundario, **perder
el objetivo a mitad de maniobra deja de importar**: la geometría se termina igual.
Sólo el yaw sigue al objetivo vivo, y si la pista se enfría vuelve al centro
latcheado.

**Se avanza un ángulo, no una recta.** Es la diferencia entre bordear al objetivo
y pasarle por encima: una recta entre dos puntos opuestos del círculo cruza justo
por el centro, que es donde está la persona.

**El ángulo sólo avanza si el dron viene siguiendo la referencia.** Si el dron se
traba y `theta` siguiera integrando en lazo abierto, el recorte de `max_lead`
terminaría poniendo la zanahoria sobre una cuerda del círculo — y con suficiente
atraso, sobre el objetivo. Con el freno, la zanahoria lo espera.

**El hold arranca cuando llegó el dron, no cuando llegó el ángulo.** Se exige
estar a menos de `face_tolerance` de la cara **y** estar quieto (`settle_speed`).
Si se contara sólo el ángulo, el dron estaría todavía hasta `max_lead` atrás y las
"4 caras a 90°" saldrían a 60° y 120°, con las fotos sacadas en movimiento.

### Por qué el esquive se apaga durante la órbita

El `DetourPlanner` es un algoritmo tipo *bug*: congela el rumbo con el que chocó
y después avanza `bypass_distance` sobre ese mismo rumbo para pasar el borde del
obstáculo. Sobre un círculo eso significa derrapar perpendicular a una recta que
no tiene nada que ver, y después **cruzar tres metros justo por encima del
objetivo**. En `ORBIT` y `SEARCH` queda sólo el freno de emergencia frontal. En
`APPROACH`, que es un tramo recto largo, el planificador sí corresponde.

### El objetivo no se repite

Se marca como inspeccionado **al entrar** a la órbita, no al salir. Una órbita
dura más de un minuto; si la pista muriera en el medio, al salir el id ya no
existiría y el dron volvería a empezar con la misma persona, para siempre.
Marcando a la entrada, una órbita interrumpida es un salteo.

Además del id hay una deduplicación por posición (`dedupe_radius`), por si el
tracker se reinicia y los ids arrancan de cero. **Ojo: dos personas a menos de
`dedupe_radius` se cuentan como una sola.** Cada salteo se loguea en WARN, que es
la única forma de distinguir "no repite objetivos" de "descartó en silencio uno
de verdad".

---

## 4. Correrlo

Con la simulación levantada, `launch_sim_unreal.sh` ya arranca `yolo_detector` y
`target_tracker` solos. Falta la misión, en un panel nuevo **de la misma sesión de
tmux**:

```bash
ros2 launch uav_mission mission.launch.py
ros2 service call /mission/inspect std_srvs/srv/Trigger
```

Los `waypoints` de [`mission.yaml`](../src/uav_mission/config/mission.yaml) pasan
a ser **puntos de búsqueda**: el dron va a cada uno y barre desde ahí. Ponelos a
menos del alcance de detección entre sí (~18 m para una persona).

Para arrancar sin el tracker: `TRACKER=0 ./launch_sim_unreal.sh`.

Los cinco servicios de control siguen funcionando igual, incluidos los estados
nuevos: `/mission/pause`, `/mission/resume`, `/mission/cancel`, `/mission/abort`.
Al reanudar una órbita, el ángulo se recalcula contra la posición real — si se
restaurara el ángulo viejo, el setpoint pegaría un salto lateral.

### Probarlo sin Unreal

`fake_px4` simula también la cámara: proyecta objetivos parados en el mapa y
publica `/yolo/detections` como si YOLO los estuviera viendo. Toda la máquina de
estados se valida en dos minutos, sin GPU:

```bash
ros2 run uav_mission fake_px4 --ros-args \
  -p targets:="[14.0, 0.0, -0.85, 4.0, 15.0, -0.85]" -p wall_north:=200.0
ros2 run uav_perception target_tracker
ros2 launch uav_mission mission.launch.py --ros-args -p "waypoints:=[9.0, 6.0, 5.0]"
ros2 service call /mission/inspect std_srvs/srv/Trigger
```

La `d` de cada objetivo es la de su **centro**: una persona de 1,70 m parada en el
piso tiene el centro a 0,85 m, o sea `d = -0.85`.

> La cámara de `fake_px4` calcula la proyección mundo→píxel por su cuenta, sin
> importar `uav_perception.projection`, aunque sea la operación inversa exacta.
> Es duplicación **a propósito**: si el sensor falso y el consumidor compartieran
> el código, un error de signo en el intercambio de ejes óptico↔FRD se cancelaría
> solo y la prueba pasaría con el sistema real roto.

---

## 5. Parámetros

En [`config/tracker.yaml`](../src/uav_perception/config/tracker.yaml) y en la
sección `inspect:` de [`config/mission.yaml`](../src/uav_mission/config/mission.yaml).

### Tracker

| Parámetro | Default | Para qué sirve |
|---|---|---|
| `class_names` / `class_heights` | person 1.70, car 1.50, chair 0.90 | Tabla clase→altura **y lista blanca** |
| `camera.fx/fy/cx/cy` | 320/320/320/180 | Respaldo si no llega `/camera_info` |
| `camera.offset_frd` | `[0.30, 0.0, -0.10]` | Montaje de la cámara; tiene que coincidir con `settings.json` |
| `min_bbox_px` | 30 | Alto mínimo de caja: fija el alcance real |
| `edge_margin_px` | 4 | Descarta cajas truncadas por el borde |
| `assoc_bearing_deg` | 5.0 | Portón de asociación en rumbo |
| `assoc_range_frac` | 0.35 | Portón de asociación en rango |
| `ema_alpha` | 0.25 | Suavizado de la posición |
| `min_hits` | 5 | Observaciones antes de reportar (0,5 s a 10 Hz) |
| `forget_timeout` | 180 | Cuánto se recuerda un objetivo perdido de vista |

### Inspección

| Parámetro | Default | Para qué sirve |
|---|---|---|
| `inspect.altitude` | 3.0 | Una sola altura para toda la misión |
| `inspect.orbit_radius` | 9.0 | Radio de la órbita |
| `inspect.orbit_speed` | 1.0 | m/s sobre el arco. Un cuarto de vuelta a r=9 son 14 s |
| `inspect.faces` | 4 | Las "cuatro caras" |
| `inspect.hold_sec` | 3.0 | Quieto en cada cara: 3 s a 10 Hz son 30 frames |
| `inspect.face_tolerance` | 0.6 | Cuándo se da por llegada una cara |
| `inspect.max_lead` | 2.0 | Freno del avance angular |
| `inspect.min_standoff` | 6.0 | Piso duro de acercamiento |
| `inspect.dedupe_radius` | 3.0 | No repetir objetivos cercanos a uno ya hecho |
| `search.yaw_rate` | 0.35 rad/s | 20 °/s: una vuelta en 18 s |

Una órbita completa con estos valores tarda **unos 55 s**: tres cuartos de arco de
14 s (la primera cara es donde ya llegó el dron) más cuatro holds de 3 s.

### El radio no se elige libre

Tres restricciones lo atan, y el nodo **avisa al arrancar** si no se cumplen:

| Restricción | Con los defaults | Qué pasa si no |
|---|---|---|
| `> inspect.min_standoff` | 9 > 6 ✓ | El piso de seguridad recorta la órbita |
| `> avoid.clear_distance` | 9 > 7 ✓ | El esquive se enreda con el propio objetivo |
| `> altitude / tan(vfov/2)` | 9 > 5,33 ✓ | Al objetivo se le cortan los pies en el cuadro |

La tercera es la menos evidente y la más cara: a 3 m de altura con la cámara de
58,7° de FOV vertical, un objeto en el piso se sale del cuadro por abajo si te
acercás a menos de 5,33 m — y una caja cortada da una distancia **sobreestimada**,
que hace que el dron se acerque todavía más. Por eso además existe
`min_standoff`, que es un piso independiente de lo que diga la visión.

Verificación con los defaults: a 9 m, una persona de 1,70 m ocupa 60 px de alto
(de 360), con el centro a 13,4° de depresión contra un semi-FOV de 29,4° — entra
entera y con margen.

---

## 6. Verlo en Foxglove

Todo sale por `/mission/status` y `/tracking/targets`.

| Panel | Tópico / ruta | Para qué |
|---|---|---|
| **Plot** | `/mission/status.target_distance` | Durante ORBIT tiene que quedarse clavada en `orbit_radius`. Es **la** serie que dice si la órbita sale redonda |
| **Plot** | `/mission/status.tracking_error` | Si crece durante la órbita, bajá `orbit_speed` |
| **State Transitions** | `/mission/status.state_name` | La secuencia SEARCH → APPROACH → ORBIT |
| **Raw Messages** | `/mission/status.message` | Dice qué cara y cuánto lleva del hold |
| **Plot** | `/mission/status.targets_inspected` | Escalera que sube de a uno y nunca baja |
| **Raw Messages** | `/tracking/targets` | Las pistas con su id, posición, rango y `position_stddev` |
| **Image** | `/yolo/image_annotated/compressed` | Para ver lo que el dron está mirando en cada cara |

`target_distance` viaja como **NaN** cuando no hay objetivo activo, y no como
cero: un cero sería una distancia válida y Foxglove lo dibujaría como si el dron
estuviera encima de algo.

---

## 7. Limitaciones

- **La distancia es una estimación, no una medición.** Depende de que la altura
  real del objeto coincida con la de la tabla. Una persona agachada, sentada o
  parcialmente tapada se ve más baja y por lo tanto **más lejos** de lo que está.
  Todos los modos de falla empujan para el mismo lado, y por eso existe
  `min_standoff` como piso independiente de la visión. Si necesitás distancia de
  verdad, el camino es la cámara de profundidad (`ImageType: 2` en
  `settings.json`), y el tracker está armado para poder alimentarse de ahí sin
  tocar `mission_node`.

- **Dos objetivos a menos de `dedupe_radius` (3 m) cuentan como uno.** Es el
  precio de que no se repitan cuando el tracker reinicia. Queda logueado en WARN
  cada vez que pasa.

- **No hay memoria entre misiones.** `inspected_ids` se limpia en cada
  `/mission/inspect`, y las pistas del tracker se olvidan a los
  `forget_timeout` segundos.

- **El barrido de búsqueda es en el plano horizontal.** Un objetivo mucho más
  alto o más bajo que la altura de vuelo se sale del cuadro por arriba o por
  abajo y no se detecta nunca, por más vueltas que dé el dron.

- **La cámara no cabecea.** Está fija mirando al frente (`Pitch: 0` en
  `settings.json`). Es lo que ata el radio a la altura de vuelo. Si le ponés
  `"Pitch": -10` a la cámara, podés bajar el radio o subir la altura — pero
  acordate de actualizar `inspect.camera_vfov_deg` si además cambiás el FOV.

- **Un solo objetivo a la vez.** No hay planificación de rutas entre objetivos:
  se va siempre al más cercano que falte. Con muchos objetivos dispersos el
  recorrido no es óptimo, sólo razonable.
