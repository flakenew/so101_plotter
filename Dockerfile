FROM ros:jazzy-ros-base-noble

RUN apt-get -o Acquire::Retries=4 update \
    && apt-get -o Acquire::Retries=4 install -y --no-install-recommends \
    python3-colcon-common-extensions ros-jazzy-ament-cmake ros-jazzy-ros-gz \
    ros-jazzy-robot-state-publisher ros-jazzy-tf2-ros \
    xvfb x11vnc x11-utils openbox novnc websockify libgl1-mesa-dri libglx-mesa0 \
    && rm -rf /var/lib/apt/lists/* \
    && useradd --create-home --uid 10001 gazebo

ENV HOME=/home/gazebo
USER gazebo
