# syntax=docker/dockerfile:1
# Imagen compartida por foxglove-bridge, camera-bridge, y los nodos de
# bridge_foxglove (odom_tf_broadcaster, gps_bridge, speed_bridge, rsp).
# El contexto "firmware" tiene que apuntar a tu checkout de PX4-Autopilot,
# se usa solo para sincronizar los mensajes de px4_msgs -- ver
# docker-compose.yml (additional_contexts) y la sección "Sincronizar
# mensajes" del README para el porqué de este paso.

FROM ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive
ENV LANG=en_US.UTF-8

RUN apt-get update && apt-get install -y --no-install-recommends \
        locales software-properties-common curl gnupg2 ca-certificates git \
    && locale-gen en_US en_US.UTF-8 \
    && rm -rf /var/lib/apt/lists/*

RUN add-apt-repository universe -y && \
    apt-get update && \
    ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}') && \
    curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.noble_all.deb" && \
    apt-get install -y /tmp/ros2-apt-source.deb && \
    rm /tmp/ros2-apt-source.deb

RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-ros-base \
        ros-jazzy-foxglove-bridge \
        ros-jazzy-ros-gz-bridge \
        ros-jazzy-robot-state-publisher \
        python3-colcon-common-extensions \
        build-essential \
        cmake \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /workspace

# Código propio de este repo
COPY src/bridge_foxglove src/bridge_foxglove
COPY src/px4_msgs src/px4_msgs

# Sincronizar px4_msgs con el firmware real (mismo procedimiento manual que
# el README, pero automatizado acá porque en build time sí tenemos ambos
# árboles de fuente disponibles como contextos separados).
COPY --from=firmware /msg /tmp/firmware/msg
COPY --from=firmware /msg/versioned /tmp/firmware/msg/versioned
COPY --from=firmware /srv /tmp/firmware/srv
RUN rm -f src/px4_msgs/msg/*.msg src/px4_msgs/srv/*.srv && \
    cp /tmp/firmware/msg/*.msg /tmp/firmware/msg/versioned/*.msg src/px4_msgs/msg/ && \
    cp /tmp/firmware/srv/*.srv src/px4_msgs/srv/ && \
    rm -rf /tmp/firmware

RUN . /opt/ros/jazzy/setup.sh && colcon build --symlink-install

COPY docker/entrypoint.sh /workspace/docker/entrypoint.sh
RUN chmod +x /workspace/docker/entrypoint.sh

ENTRYPOINT ["/workspace/docker/entrypoint.sh"]
CMD ["bash"]
