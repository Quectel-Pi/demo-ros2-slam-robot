FROM --platform=$BUILDPLATFORM node:22-bookworm-slim AS operator-web
WORKDIR /build/frontend
COPY frontend/package*.json ./
RUN npm ci --no-audit --no-fund
COPY frontend/ ./
RUN npm run build

FROM ros:humble-ros-base-jammy@sha256:d9f14e84747bea639a65e00cf871d2c68ae55385d2acf6239614de0cadb41dcc AS runtime-base

ENV DEBIAN_FRONTEND=noninteractive

RUN test "$(dpkg --print-architecture)" = arm64

RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-pip \
        ros-humble-nav2-amcl \
        ros-humble-nav2-behaviors \
        ros-humble-nav2-bt-navigator \
        ros-humble-nav2-controller \
        ros-humble-nav2-dwb-controller \
        ros-humble-nav2-lifecycle-manager \
        ros-humble-nav2-map-server \
        ros-humble-nav2-navfn-planner \
        ros-humble-nav2-planner \
        ros-humble-nav2-velocity-smoother \
        ros-humble-robot-localization \
        ros-humble-slam-toolbox \
        ros-humble-usb-cam \
    && rm -rf /var/lib/apt/lists/*

FROM runtime-base AS ros-builder

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential \
        git \
        libboost-dev \
        libeigen3-dev \
        ros-humble-eigen3-cmake-module \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /opt/rover_ws/src

RUN git init sllidar_ros2 \
    && git -C sllidar_ros2 remote add origin https://github.com/Slamtec/sllidar_ros2.git \
    && git -C sllidar_ros2 fetch --depth 1 origin 34300099fadfc772965962dec837bf436706188f \
    && git -C sllidar_ros2 checkout --detach FETCH_HEAD \
    && git init rf2o_laser_odometry \
    && git -C rf2o_laser_odometry remote add origin https://github.com/MAPIRlab/rf2o_laser_odometry.git \
    && git -C rf2o_laser_odometry fetch --depth 1 origin b38c68e46387b98845ecbfeb6660292f967a00d3 \
    && git -C rf2o_laser_odometry checkout --detach FETCH_HEAD

WORKDIR /opt/rover_ws

RUN . /opt/ros/humble/setup.sh \
    && colcon build --merge-install --cmake-args -DCMAKE_BUILD_TYPE=Release

FROM runtime-base AS application
WORKDIR /opt/demo-ros2-slam-robot
COPY pyproject.toml ./
COPY src/ src/
RUN python3 -m pip install --no-cache-dir --upgrade "pip>=24" "setuptools>=68,<80" "packaging>=24" \
    && python3 -m pip install --no-cache-dir --no-build-isolation -e ".[hardware,web]" \
    && python3 -m compileall -b -q src \
    && find src -name '*.py' -delete

FROM runtime-base
COPY --from=ros-builder /opt/rover_ws/install /opt/rover_ws/install
COPY --from=application /usr/local/ /usr/local/
COPY --from=application /opt/demo-ros2-slam-robot/src/ /opt/demo-ros2-slam-robot/src/
COPY config/ /opt/demo-ros2-slam-robot/config/
COPY launch/ /opt/demo-ros2-slam-robot/launch/
COPY config.json imu_config.json rf2o_config.json forward_stop_guard.json /opt/demo-ros2-slam-robot/
COPY web/ /opt/demo-ros2-slam-robot/web/
COPY --from=operator-web /build/web/operator-dist /opt/demo-ros2-slam-robot/web/operator-dist
COPY docker/entrypoint.sh /opt/rover/entrypoint.sh

ENTRYPOINT ["/opt/rover/entrypoint.sh"]
CMD ["rover-web-ros-state"]
