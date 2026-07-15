# syntax=docker/dockerfile:1
# PX4 SITL + Gazebo (headless). El contexto "firmware" tiene que apuntar a tu
# checkout de PX4-Autopilot -- ver additional_contexts en docker-compose.yml.

FROM ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive
ENV TZ=Etc/UTC

WORKDIR /px4
COPY --from=firmware . .

# Instala toolchain de build + Gazebo Harmonic. --no-nuttx: no hace falta el
# toolchain de ARM embebido, solo compilamos SITL (simulación).
RUN bash ./Tools/setup/ubuntu.sh --no-nuttx || bash ./Tools/setup/ubuntu.sh

# Solo compila (sin el target gz_*, que lanza la simulación y colgaría el build
# esperando indefinidamente). El lanzamiento real pasa en el CMD, en runtime.
RUN make px4_sitl_default

ENV HEADLESS=1
ENV PX4_GZ_WORLD=default
ENV PX4_HOME_LAT=-33.4489
ENV PX4_HOME_LON=-70.6693
ENV PX4_HOME_ALT=520

EXPOSE 8888/udp

CMD ["make", "px4_sitl_default", "gz_x500_mono_cam"]
