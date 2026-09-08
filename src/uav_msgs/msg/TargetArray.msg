# Todas las pistas que el tracker tiene vivas en este momento.
#
# Incluye las que ya no se ven: una pista se recuerda `forget_timeout` segundos
# después de salir del cuadro, que es justo lo que permite saber que un objetivo
# ya fue inspeccionado. El campo `visible` de cada Target distingue una cosa de
# la otra.
#
# frame_id va como 'px4_local_ned' y no como 'odom' a propósito: en ROS el frame
# odom implica ENU/FLU, y acá las posiciones son NED.

std_msgs/Header header
Target[] targets
