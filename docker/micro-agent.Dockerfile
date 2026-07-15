# syntax=docker/dockerfile:1
# Micro XRCE-DDS Agent -- bridge entre PX4 (uXRCE-DDS) y el DDS de ROS2.

FROM ubuntu:24.04 AS build

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        git cmake build-essential ca-certificates libssl-dev \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /src
RUN git clone --depth 1 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git .
RUN mkdir build && cd build \
    && cmake .. -DCMAKE_BUILD_TYPE=Release \
    && make -j"$(nproc)" \
    && make install \
    && ldconfig

FROM ubuntu:24.04
RUN apt-get update && apt-get install -y --no-install-recommends ca-certificates \
    && rm -rf /var/lib/apt/lists/*
COPY --from=build /usr/local/lib /usr/local/lib
COPY --from=build /usr/local/bin/MicroXRCEAgent /usr/local/bin/MicroXRCEAgent
RUN ldconfig

EXPOSE 8888/udp
ENTRYPOINT ["MicroXRCEAgent"]
CMD ["udp4", "-p", "8888"]
