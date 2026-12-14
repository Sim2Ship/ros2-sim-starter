# Sim2Ship ROS 2 Sim Starter: ROS 2 Jazzy + MuJoCo, headless, no GPU required.
ARG BASE_IMAGE=ros:jazzy-ros-base
FROM ${BASE_IMAGE}

ENV DEBIAN_FRONTEND=noninteractive \
    PYTHONUNBUFFERED=1

RUN apt-get update \
 && apt-get install -y --no-install-recommends python3-pip python3-pytest \
 && rm -rf /var/lib/apt/lists/*

# MuJoCo ships as a self-contained wheel; pin it so results are reproducible.
RUN pip3 install --no-cache-dir --break-system-packages mujoco==4.1.0

WORKDIR /ws
COPY src/ src/
RUN . /opt/ros/jazzy/setup.sh \
 && colcon build --event-handlers console_direct- \
 && echo 'source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash' >> /root/.bashrc

COPY docker/entrypoint.sh /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
