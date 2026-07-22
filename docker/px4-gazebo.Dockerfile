# syntax=docker/dockerfile:1
# PX4 SITL + Gazebo (headless). El contexto "firmware" tiene que apuntar a tu
# checkout de PX4-Autopilot -- ver additional_contexts en docker-compose.yml.

FROM ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive
ENV TZ=Etc/UTC

WORKDIR /px4
COPY --from=firmware . .

# La imagen base ubuntu:24.04 es minimal: no trae sudo, lsb_release, git, etc.
# que Tools/setup/ubuntu.sh asume que ya existen (los usa para detectar la
# distro e instalar el resto de las dependencias vía apt).
RUN apt-get update && apt-get install -y --no-install-recommends \
        sudo lsb-release ca-certificates git wget curl gnupg \
    && rm -rf /var/lib/apt/lists/*

# Sin GPU pasada al contenedor, el sensor de cámara de Gazebo necesita un
# rasterizador por software (Mesa/llvmpipe) para poder renderizar igual.
# Sin esto, Gazebo puede quedar reintentando adquirir un contexto GL que
# nunca va a existir, consumiendo CPU sin parar y sin publicar imagen.
RUN apt-get update && apt-get install -y --no-install-recommends \
        libgl1-mesa-dri libglx-mesa0 mesa-utils \
    && rm -rf /var/lib/apt/lists/*

# Instala toolchain de build + Gazebo Harmonic. --no-nuttx: no hace falta el
# toolchain de ARM embebido, solo compilamos SITL (simulación).
RUN bash ./Tools/setup/ubuntu.sh --no-nuttx || bash ./Tools/setup/ubuntu.sh

# Solo compila (sin el target gz_*, que lanza la simulación y colgaría el build
# esperando indefinidamente). El lanzamiento real pasa en el CMD, en runtime.
RUN make px4_sitl_default

ENV HEADLESS=1
ENV LIBGL_ALWAYS_SOFTWARE=1
ENV GALLIUM_DRIVER=llvmpipe
ENV PX4_GZ_WORLD=default
ENV PX4_HOME_LAT=-33.4489
ENV PX4_HOME_LON=-70.6693
ENV PX4_HOME_ALT=520

COPY docker/px4-entrypoint.sh /px4-entrypoint.sh
RUN chmod +x /px4-entrypoint.sh

EXPOSE 8888/udp

CMD ["/px4-entrypoint.sh"]
