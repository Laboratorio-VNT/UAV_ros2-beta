# Un objetivo detectado por la cámara y desproyectado a coordenadas del mundo.
#
# Lo publica uav_perception/target_tracker a partir de las cajas 2D de YOLO. La
# posición ya viene en el NED local de PX4, o sea el mismo marco en el que
# trabaja mission_node: se puede volar hacia acá sin pasar por TF.

uint32 id                    # id de pista. Se mantiene mientras la pista viva; si el
                             # tracker se reinicia, los ids arrancan de nuevo desde 0.
string class_id              # nombre de clase de YOLO ("person", "car", ...)
float32 score                # confianza de la última detección

geometry_msgs/Point position # NED local de PX4 (x=Norte, y=Este, z=Abajo), metros

float32 range                # distancia 3D del dron al objetivo cuando se lo vio.
                             # Es |(X,Y,Z)|, NO la profundidad sobre el eje óptico.
float32 bearing_ned          # rumbo ABSOLUTO NED del dron al objetivo (rad, 0 = Norte,
                             # positivo hacia el Este). Ojo: no es el bearing relativo
                             # al morro que usan los sensores Distance en avoidance.py.

float32 position_stddev      # dispersión de las últimas desproyecciones, en metros.
                             # Es la señal para decidir si la pista es lo bastante
                             # confiable como para volar hacia ella.

bool visible                 # detectado en el último ciclo (si no, es una pista recordada)
uint16 hits                  # cuántas veces se lo detectó: confianza de la pista
builtin_interfaces/Time last_seen
