# Detección de objetos con YOLO sobre la cámara del dron

Cómo agregarle visión por computadora al stack: correr YOLO sobre la imagen que
produce Unreal Engine (Cosys-AirSim), detectar personas / objetos / formas, y ver
el resultado en vivo en Foxglove.

El nodo vive en el paquete nuevo `uav_perception` y **no toca nada de lo que ya
funciona**: se suscribe a `/camera` (el mismo tópico que ya mirás en Foxglove) y
publica en tópicos nuevos bajo `/yolo/`. Si el nodo se cae, la simulación sigue
volando igual.

---

## 1. Cómo encaja en el stack

```
Unreal Engine 5.8 + Cosys-AirSim   (Windows)
        │  RPC (simGetImages)
        ▼
airsim_node                         (WSL2)
        │  sensor_msgs/Image  ->  /camera
        ▼
yolo_detector  ← nodo nuevo (uav_perception)
        │
        ├── /yolo/image_annotated             sensor_msgs/Image
        ├── /yolo/image_annotated/compressed  sensor_msgs/CompressedImage
        ├── /yolo/detections                  vision_msgs/Detection2DArray
        └── /yolo/detected_classes            std_msgs/String (JSON)
                │
                ▼
        foxglove_bridge  ->  ws://localhost:8765  ->  app de Foxglove
```

Como la entrada es un `sensor_msgs/Image` genérico, el mismo nodo sirve para
Gazebo (`launch_sim.sh`), para Unreal (`launch_sim_unreal.sh`) o para un rosbag
grabado. No sabe ni le importa quién genera la imagen.

---

## 2. Instalar las dependencias de Python

`ultralytics` (la implementación de YOLOv8/v11) y `torch` **no** se instalan con
`rosdep`: no están empaquetados para ROS. Hay que instalarlos con pip.

Ubuntu 24.04 protege el Python del sistema (PEP 668), así que tenés dos caminos.

### Opción A — instalar en el Python del sistema (más simple)

```bash
pip install --break-system-packages ultralytics
```

`--break-system-packages` suena feo pero acá es lo pragmático: los nodos ROS2 de
Python corren con el intérprete del sistema, así que el paquete tiene que estar
visible ahí. `ultralytics` arrastra `torch` (~2.5 GB de descarga la primera vez,
tomate un café).

### Opción B — venv con acceso a los paquetes del sistema

Si preferís no tocar el Python del sistema:

```bash
python3 -m venv --system-site-packages ~/.venvs/yolo
source ~/.venvs/yolo/bin/activate
pip install ultralytics
```

`--system-site-packages` es **obligatorio**: sin eso el venv no ve `rclpy` ni
`cv_bridge` y el nodo no arranca. Y acordate de activar el venv en la terminal
antes de lanzar el nodo (o antes de correr `launch_sim_unreal.sh`).

### GPU en WSL2

Con una NVIDIA y el driver de Windows al día, CUDA funciona dentro de WSL2 sin
instalar drivers en Linux. Verificalo:

```bash
python3 -c "import torch; print(torch.cuda.is_available(), torch.cuda.get_device_name(0))"
```

Si dice `False`, el nodo cae solo a CPU y te lo avisa en el log. Anda igual, pero
en vez de ~5 ms por frame vas a ver ~80-150 ms con `yolov8n`.

---

## 3. Compilar y probar

```bash
cd ~/Workspace/UAV_lab/Code/UAV_ros2-beta
source /opt/ros/jazzy/setup.bash
colcon build --packages-select uav_perception
source install/setup.bash
```

Con la simulación ya corriendo (Unreal en Play + `./launch_sim_unreal.sh`),
en un panel nuevo **de la misma sesión de tmux** (ver sección 11.5 de
[migracion-gazebo-a-unreal.md](migracion-gazebo-a-unreal.md)):

```bash
ros2 launch uav_perception yolo.launch.py
```

La primera vez ultralytics descarga `yolov8n.pt` (~6 MB) al directorio actual.

Cada 5 segundos el nodo loguea cómo va:

```
[yolo_detector]: cámara 14.9 Hz | inferencia 9.9 Hz | 7 ms/frame (cuda:0)
```

`launch_sim_unreal.sh` ya levanta el nodo solo, en un panel de la ventana
`nodos`. Para arrancar la simulación sin YOLO:

```bash
YOLO=0 ./launch_sim_unreal.sh
```

---

## 4. Verlo en Foxglove

1. Conectate a `ws://localhost:8765` como siempre.
2. Agregá un panel **Image** y seleccioná el tópico a mano — Foxglove no lo
   autoselecciona:
   - `/yolo/image_annotated/compressed` → recomendado (JPEG, mucho menos ancho de
     banda, sobre todo si Foxglove corre en Windows contra WSL2).
   - `/yolo/image_annotated` → la misma imagen sin comprimir.
   - `/camera` sigue disponible sin anotar, por si querés comparar lado a lado.
3. Agregá un panel **Raw Messages** con `/yolo/detected_classes` para ver la
   lista de lo detectado en texto:

   ```json
   {"count": 2, "objects": [{"class": "person", "score": 0.87},
                            {"class": "car", "score": 0.61}]}
   ```

4. Para graficar cuántos objetos hay a lo largo del tiempo: panel **Plot** con la
   ruta de mensaje `/yolo/detected_classes.count`… no funciona, porque el campo
   es un JSON dentro de un string. Si querés graficarlo, lo más limpio es agregar
   un publisher de `std_msgs/Int32` al nodo — son cinco líneas.

`/yolo/detections` (`vision_msgs/Detection2DArray`) es el tópico "de máquina":
Foxglove no lo dibuja encima de la imagen, pero es el formato estándar de ROS2
para que **otro nodo** consuma las detecciones (por ejemplo, para que la misión
reaccione a lo que ve).

---

## 5. Parámetros

Todos viven en [`src/uav_perception/config/yolo.yaml`](../src/uav_perception/config/yolo.yaml)
y se pueden pisar en caliente desde la línea de comandos:

```bash
ros2 run uav_perception yolo_detector --ros-args -p conf:=0.5 -p model:=yolov8s.pt
```

| Parámetro | Default | Para qué sirve |
|---|---|---|
| `image_topic` | `/camera` | De dónde sale la imagen |
| `model` | `yolov8n.pt` | Modelo preentrenado o ruta a un `.pt` propio |
| `device` | `auto` | `auto`, `cpu`, `cuda:0` |
| `imgsz` | `640` | Resolución de inferencia; bajarla acelera y pierde objetos chicos |
| `conf` | `0.35` | Confianza mínima. Subilo si ves falsos positivos |
| `iou` | `0.45` | Umbral de non-max suppression |
| `half` | `true` | fp16 en GPU (más rápido); se ignora en CPU |
| `classes` | `[]` | Filtro por id COCO. `[0]` = sólo personas |
| `max_rate_hz` | `10.0` | Techo de inferencias por segundo. `0.0` = todos los frames |
| `publish_annotated` | `true` | Publicar la imagen con las cajas dibujadas |
| `publish_compressed` | `true` | Publicar además la versión JPEG |
| `jpeg_quality` | `80` | Calidad del JPEG |
| `log_period_sec` | `5.0` | Cada cuánto loguear FPS; `0` = nunca |

### Sobre el descarte de frames

El nodo se suscribe con QoS `BEST_EFFORT` y `depth=1`, y además respeta
`max_rate_hz`. Es a propósito: si la inferencia tarda más que el período de la
cámara, preferimos **perder frames viejos** antes que acumular una cola y ver en
Foxglove una imagen atrasada varios segundos respecto de lo que muestra Unreal.
En un dron, una detección vieja es peor que ninguna.

---

## 6. Detectar formas (círculos, triángulos, cuadrados)

Acá hay que ser claro: **el modelo preentrenado no detecta formas geométricas.**
`yolov8n.pt` viene entrenado con COCO, que tiene 80 clases de objetos cotidianos
(`person`, `car`, `chair`, `dog`, `sports ball`…) y ninguna clase de forma. Si
ponés un triángulo rojo en el mapa de Unreal, YOLO no va a decir "triangle" — en
el mejor caso lo va a ignorar.

Hay dos caminos:

### 6.1 Entrenar un modelo propio (lo correcto para formas)

Unreal es una ventaja enorme acá: podés generar el dataset **desde el propio
simulador**, con etiquetas perfectas y gratis.

1. Poné en el mapa los objetos que querés detectar (formas, aros, marcadores...).
2. Volá el dron grabando `/camera`, variando altura, ángulo, luz y distancia.
   Apuntá a unas cuantas cientos de imágenes por clase como piso.
3. Etiquetá (Roboflow, CVAT, o `labelImg`). Cosys-AirSim también expone
   segmentación por instancia, que sirve para autoetiquetar — es más trabajo de
   setup pero elimina el etiquetado a mano.
4. Entrená:

   ```bash
   yolo detect train data=formas.yaml model=yolov8n.pt epochs=100 imgsz=640
   ```

5. Apuntá el nodo al resultado:

   ```bash
   ros2 run uav_perception yolo_detector --ros-args \
     -p model:=/home/matias/models/formas/weights/best.pt
   ```

   El nodo lee las clases del propio `.pt`, así que no hay que tocar código.

> Cuidado con el *domain gap*: un modelo entrenado sólo con imágenes de Unreal
> anda perfecto en Unreal y bastante peor con una cámara real. Si el objetivo
> final es volar de verdad, variá mucho las condiciones del simulador
> (iluminación, texturas, clima) o mezclá imágenes reales en el dataset.

### 6.2 OpenCV clásico (sin entrenar nada)

Para formas geométricas de color plano sobre fondo simple, un
`cv2.findContours` + `cv2.approxPolyDP` (contar vértices: 3 = triángulo, 4 =
cuadrado, muchos = círculo) resuelve el problema en 30 líneas, sin dataset, sin
entrenamiento y con menos costo de CPU que YOLO. Si tu caso es "aterrizar sobre
la H del helipuerto", este camino es más simple y más robusto que entrenar.

Usá YOLO cuando lo que buscás son objetos con variedad visual real (personas,
vehículos, animales); usá OpenCV cuando son marcadores geométricos que vos mismo
diseñaste.

---

## 7. Conectar las detecciones con la misión

Hoy `mission_node` esquiva obstáculos con los sensores `Distance` de AirSim, sin
mirar la cámara. Para que la misión reaccione a lo que YOLO ve (ej: "si detectás
una persona, mantené posición y avisá"), el camino natural es suscribir
`mission_node` a `/yolo/detections` y usarlo como una condición más de la máquina
de estados.

Dos advertencias antes de intentarlo:

- **Una caja 2D no da distancia.** `Detection2DArray` dice *dónde en la imagen*
  está el objeto, no a cuántos metros. Para actuar sobre eso hace falta cruzarlo
  con la cámara de profundidad (`ImageType: 2` en `settings.json`) o con los
  sensores `Distance`.
- **No metas la inferencia dentro del lazo de control.** `mission_node` publica
  setpoints a 20 Hz y PX4 saca al dron de OFFBOARD si el flujo se corta. YOLO
  tiene que quedar en su propio nodo (como está ahora) y comunicarse por tópicos,
  nunca bloquear el timer de control.

---

## 8. Problemas frecuentes

### `ModuleNotFoundError: No module named 'ultralytics'`

No se instaló, o se instaló dentro de un venv que no está activado en esa
terminal. Ver sección 2.

### `ImportError: numpy.core.multiarray failed to import` o `cv_bridge` con `KeyError: 16`

⚠️ **El problema más importante de esta guía.** Al instalar `ultralytics` con pip, se
arrastran versiones nuevas de `numpy` y `opencv-python` que se instalan en
`~/.local/lib/python3.12/site-packages/` y **tapan a las del sistema**. Como ROS2 en
Ubuntu viene compilado contra las de apt, todo lo que sea una extensión en C se rompe:

| Paquete | apt (contra el que compiló ROS2) | lo que instala pip | Qué rompe |
|---|---|---|---|
| numpy | 1.26.4 | 2.x | `matplotlib`, `cv_bridge`: `numpy.core.multiarray failed to import` |
| opencv-python | 4.6.0 | 5.x | `cv_bridge`: `KeyError: 16` al convertir una imagen |

Lo confuso es que `import cv2` y `import ultralytics` funcionan perfecto — el que se
rompe es `cv_bridge`, o sea justo el puente entre ROS2 y OpenCV que usa este nodo.

**Solución:** sacar las versiones de pip y dejar que ROS2 use las del sistema.

```bash
pip uninstall -y --break-system-packages numpy opencv-python
```

No hace falta reinstalar nada: `ultralytics` funciona igual con numpy 1.26 y OpenCV
4.6, que son las que quedan (las del sistema). Verificá que todo importe junto:

```bash
python3 -c "
import numpy, torch, cv2
from cv_bridge import CvBridge
from ultralytics import YOLO
print(numpy.__version__, cv2.__version__, torch.cuda.is_available())"
```

Tiene que decir `1.26.4 4.6.0 True`.

> Si algún día actualizás `ultralytics`, pip puede volver a subir numpy/opencv y
> romper esto de nuevo. El síntoma siempre es el mismo: el nodo arranca y muere
> antes del primer frame.

### El nodo arranca pero nunca detecta nada

Comprobá primero que le esté llegando la imagen:

```bash
ros2 topic hz /camera
ros2 topic hz /yolo/image_annotated
```

Si `/camera` publica y `/yolo/image_annotated` no, el problema es el nodo. Si
`/camera` tampoco publica, el problema es `airsim_node` o Unreal — nada que ver
con YOLO (ver sección 11.7 de la guía de migración).

Si las dos publican y las cajas no aparecen: el modelo probablemente no tenga
esas clases (sección 6), o `conf` esté demasiado alto.

### Detecta, pero muchos menos frames por segundo que `max_rate_hz`

Si el log dice `cámara 12 Hz | inferencia 6 Hz` con `max_rate_hz: 10`, es aliasing: el
limitador descarta un frame de cada dos porque llegan apenas antes del período mínimo.
El nodo ya deja un 10% de margen para evitarlo. Si aun así ves la mitad de la tasa,
significa que el callback completo (inferencia + anotado + JPEG) tarda más que el
período de la cámara — bajá `imgsz` o poné `publish_annotated: false`.

### Va muy lento / se traba la simulación

YOLO, Unreal y PX4 pelean por la misma máquina. En orden de impacto:

1. Bajá `max_rate_hz` (5 Hz suele alcanzar de sobra para ver qué hay).
2. Bajá `imgsz` a 416 o 320.
3. Usá `yolov8n.pt`, no modelos más grandes.
4. Poné `publish_annotated: false` y quedate sólo con el JPEG comprimido.

Antes de tocar nada, mirá el log del nodo: te dice si el cuello de botella es la
cámara (`cámara 6 Hz`) o la inferencia (`120 ms/frame`). Si la cámara ya viene
lenta, optimizar YOLO no cambia nada — el problema es la captura de AirSim
(sección 11.6 de la guía de migración).

### Los colores se ven invertidos en la imagen anotada

Es el mismo problema de `is_vulkan` de `airsim_node`: si `/camera` ya viene con
el rojo y el azul cambiados, YOLO recibe lo mismo. Se arregla en el parámetro
`is_vulkan` de `AIRSIM_PARAMS`, no en este nodo.

### `cv_bridge` tira error de encoding

El nodo pide `bgr8`. Si el simulador publica en otro encoding raro, va a fallar
en la conversión y loguear el error una vez por frame. `rgb8`, `bgra8` y
`mono8` los convierte `cv_bridge` solo.

---

## 9. Archivos del paquete

| Archivo | Qué es |
|---|---|
| `src/uav_perception/uav_perception/yolo_detector.py` | El nodo |
| `src/uav_perception/config/yolo.yaml` | Parámetros por defecto |
| `src/uav_perception/launch/yolo.launch.py` | Launch del nodo con el YAML |
| `launch_sim_unreal.sh` | Panel nuevo que lo levanta (desactivable con `YOLO=0`) |
| `stop_sim.sh` | `pkill` del nodo |
