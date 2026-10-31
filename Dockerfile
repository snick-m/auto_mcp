# syntax=docker/dockerfile:1
FROM ros:jazzy-ros-base AS ros
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ENV PYTHONUNBUFFERED=1 PYTHONDONTWRITEBYTECODE=1
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-jazzy-rmw-cyclonedds-cpp \
    ros-jazzy-geometry-msgs ros-jazzy-nav-msgs ros-jazzy-sensor-msgs \
    ros-jazzy-rosgraph-msgs ros-jazzy-tf2-msgs \
    && rm -rf /var/lib/apt/lists/*
COPY docker/entrypoint.sh /entrypoint.sh
COPY docker/wait_for_topics.py /opt/container/wait_for_topics.py
RUN chmod +x /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]

FROM ros AS sim
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-jazzy-ros-gz libegl1 libgl1-mesa-dri libopengl0 \
    && rm -rf /var/lib/apt/lists/*
COPY sim/ /opt/auto_mcp_sim/
CMD ["ros2", "launch", "/opt/auto_mcp_sim/sim.launch.py"]

FROM ros AS mcp-base
RUN apt-get update && apt-get install -y --no-install-recommends python3-venv \
    && rm -rf /var/lib/apt/lists/* \
    && python3 -m venv --system-site-packages /opt/venv
ENV PATH="/opt/venv/bin:${PATH}"
COPY docker/requirements.txt /opt/container/requirements.txt
RUN python3 -m pip install --no-cache-dir -r /opt/container/requirements.txt

FROM mcp-base AS builder
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential python3-colcon-common-extensions \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /build
COPY setup.py setup.cfg package.xml src/auto_mcp/
COPY resource/ src/auto_mcp/resource/
COPY auto_mcp/ src/auto_mcp/auto_mcp/
RUN source /opt/ros/jazzy/setup.bash && python3 /usr/bin/colcon build \
    --merge-install --install-base /opt/auto_mcp --packages-select auto_mcp

FROM mcp-base AS runtime
COPY --from=builder /opt/auto_mcp /opt/auto_mcp
EXPOSE 5000
CMD ["ros2", "run", "auto_mcp", "server"]

FROM mcp-base AS dev
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential git python3-colcon-common-extensions python3-pytest \
    ros-jazzy-ament-flake8 ros-jazzy-ament-pep257 ros-jazzy-ament-copyright \
    && rm -rf /var/lib/apt/lists/*
ARG DEV_UID=1000
ARG DEV_GID=1000
RUN test "${DEV_UID}" -gt 0 && test "${DEV_GID}" -gt 0 \
    && (getent group "${DEV_GID}" || groupadd --gid "${DEV_GID}" developer) \
    && if getent passwd "${DEV_UID}" >/dev/null; then \
         existing_user=$(getent passwd "${DEV_UID}" | cut -d: -f1); \
         usermod --login developer --home /home/developer --move-home "${existing_user}"; \
         usermod --gid "${DEV_GID}" developer; \
       else \
         useradd --uid "${DEV_UID}" --gid "${DEV_GID}" --create-home --shell /bin/bash developer; \
       fi \
    && mkdir -p /workspaces/ros_ws/{src,build,install,log} \
    && chown -R "${DEV_UID}:${DEV_GID}" /workspaces/ros_ws /opt/venv \
    && printf '\nsource /opt/ros/jazzy/setup.bash\nif [ -f /workspaces/ros_ws/install/setup.bash ]; then source /workspaces/ros_ws/install/setup.bash; fi\n' >> /home/developer/.bashrc
COPY docker/build-workspace.sh /usr/local/bin/build-workspace
RUN chmod +x /usr/local/bin/build-workspace
USER developer
WORKDIR /workspaces/ros_ws
CMD ["sleep", "infinity"]
