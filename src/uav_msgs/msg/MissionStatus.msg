# Estado de la misión autónoma publicado por uav_mission/mission_node.
#
# Pensado para graficar directo en Foxglove: todos los campos comparten el
# mismo header.stamp, así que un panel Plot puede superponer varias series
# (ej: distance_to_waypoint vs obstacle_distance) sobre el mismo eje de tiempo.

std_msgs/Header header

# --- Máquina de estados -------------------------------------------------
uint8 STATE_IDLE      = 0   # esperando /mission/start
uint8 STATE_ARMING    = 1   # mandando setpoints y pidiendo OFFBOARD + ARM
uint8 STATE_TAKEOFF   = 2   # subiendo a takeoff_altitude
uint8 STATE_NAVIGATE  = 3   # volando hacia el waypoint actual
uint8 STATE_AVOID     = 4   # esquivando un obstáculo
uint8 STATE_HOLD      = 5   # posición mantenida (/mission/pause o fallo de evasión)
uint8 STATE_RETURN    = 6   # volviendo al punto de despegue (/mission/cancel)
uint8 STATE_LAND      = 7   # aterrizando
uint8 STATE_DONE      = 8   # misión completada
uint8 STATE_ABORTED   = 9   # /mission/abort: aterrizaje inmediato
uint8 STATE_PREEMPTED = 10  # el piloto sacó al dron de OFFBOARD desde QGC
uint8 STATE_FAILED    = 11  # no se pudo armar / entrar en OFFBOARD
uint8 STATE_SEARCH    = 12  # girando en el lugar buscando objetivos con la cámara
uint8 STATE_APPROACH  = 13  # yendo al punto de órbita de un objetivo detectado
uint8 STATE_ORBIT     = 14  # rodeando el objetivo, parando en cada cara

uint8 state
string state_name

# --- Progreso de la misión ----------------------------------------------
uint16 waypoint_index
uint16 waypoint_count

# --- Distancias (metros) -------------------------------------------------
float32 distance_to_waypoint   # 3D hasta el waypoint actual
float32 distance_horizontal    # componente horizontal
float32 distance_vertical      # componente vertical (positiva = el waypoint está más arriba)
float32 distance_to_home       # 3D hasta el punto de despegue
float32 distance_traveled      # recorrido acumulado desde el armado
float32 tracking_error         # |setpoint publicado - posición real|: cuánto le cuesta seguir la referencia
float32 altitude               # altura sobre el punto de despegue
float32 ground_speed           # módulo de la velocidad horizontal

# --- Evasión de obstáculos ----------------------------------------------
bool avoiding
float32 obstacle_distance      # mínima de los sensores frontales; inf si no hay nada a la vista
float32 obstacle_bearing       # rumbo relativo (rad, + a la derecha) del sensor que la mide
float32 detour_lateral         # cuánto nos desplazamos de costado en la maniobra actual
string avoid_reason

# --- Inspección de objetivos ---------------------------------------------
int32 target_id                # id de la pista que se está inspeccionando; -1 si ninguna
string target_class            # clase del objetivo activo ("person", "car", ...)
float32 target_distance        # distancia horizontal al objetivo activo. Durante ORBIT
                               # tiene que quedarse pegada a orbit.radius: es la serie
                               # que dice si la órbita está saliendo redonda
uint8 orbit_face               # cara actual, 0..orbit_faces-1
uint8 orbit_faces              # cuántas caras tiene la órbita configurada
uint16 targets_known           # pistas confirmadas que conoce el tracker
uint16 targets_inspected       # cuántas se inspeccionaron en esta misión

string message
