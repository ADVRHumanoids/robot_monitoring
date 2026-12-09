# syntax=docker/dockerfile:1
FROM ros:jazzy-ros-core
SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
    openssh-server openssh-client tmux moreutils procps iproute2 python3-venv python3-pip \
    python3-colcon-common-extensions ros-jazzy-rosidl-default-generators \
    ros-jazzy-sensor-msgs ros-jazzy-geometry-msgs ros-jazzy-diagnostic-msgs \
    ros-jazzy-std-srvs build-essential \
    && rm -rf /var/lib/apt/lists/* /etc/ssh/ssh_host_*
COPY mock/interfaces /opt/mock_ws/src
RUN source /opt/ros/jazzy/setup.bash && cd /opt/mock_ws \
    && colcon build --merge-install --cmake-args -DCMAKE_BUILD_TYPE=Release \
    && rm -rf build log
RUN python3 -m venv --system-site-packages /opt/venv
ENV PATH=/opt/venv/bin:$PATH
COPY --from=concert_source . /opt/concert
COPY server /opt/gui
RUN rm -rf /opt/concert/build /opt/concert/dist /opt/gui/build /opt/gui/dist
RUN pip install --no-cache-dir 'setuptools<81' wheel \
    && pip install --no-cache-dir /opt/concert /opt/gui urdf-parser-py pyyaml scipy pyzmq
COPY mock /opt/mock
RUN useradd -m -s /bin/bash mock && echo 'mock:unused-disabled-password' | chpasswd \
    && mkdir -p /run/sshd /home/mock/.ssh /home/mock/runtime \
    && chown -R mock:mock /home/mock && chmod 700 /home/mock/.ssh \
    && chmod +x /opt/mock/entrypoint.sh
ENV PYTHONPATH=/opt/gui/src:/opt/gui/src/xbot2_gui_server/proto:/opt/mock \
    ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=0 PYTHONUNBUFFERED=1
ENTRYPOINT ["/opt/mock/entrypoint.sh"]
