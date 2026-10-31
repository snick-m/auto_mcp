# Docker development and simulation

This environment uses ROS 2 Jazzy (Ubuntu 24.04), Gazebo Harmonic, and the v1 MCP
Python SDK. The host only needs Docker Engine and Compose v2.24 or newer (v2.30+
for `compose.gpu.yaml`). ROS and Python dependencies live inside the images.

## Services

| Service | Purpose | Enabled by default |
| --- | --- | --- |
| `sim` | Gazebo physics, rover, lidar, and ROS/Gazebo bridge | Yes |
| `runtime` | Built Auto MCP package and HTTP/SSE server | Yes |
| `dev` | Source workspace, compiler, colcon, Git, pytest, and ROS linters | No; `dev` profile |

`sim` and `runtime` contain their files inside their images. They have no source
mounts or dependency on `dev`. Development has a writable repository mount and
separate named volumes for its build, install, and log directories. Removing
development containers or volumes does not remove the runtime's installation.

The included world is a physics-based differential-drive rover, a ground plane,
two walls, and an obstacle. It provides `/cmd_vel`, `/odom`, `/scan`, `/tf`, and
`/clock`. This is a starting robot model, not a model of your physical rover or
a navigation stack. All world assets are local; startup needs no model downloads.

## Start and stop

From the repository root:

```bash
# Full physics and lidar, with headless software rendering.
docker compose up -d --build --wait

# Include the optional development workspace.
docker compose --profile dev up -d --build --wait
docker compose exec dev bash

# Stop only development; simulation and MCP keep running.
docker compose stop dev

# Stop and remove all services. Build volumes are retained.
docker compose --profile dev down
```

The MCP endpoint is [http://localhost:5000/sse](http://localhost:5000/sse).
Readiness is at [http://localhost:5000/health](http://localhost:5000/health).
The port binds to the host's loopback interface because the server has no
authentication and can publish ROS messages.

`sim` is healthy only after receiving actual clock, odometry, and lidar messages.
Compose starts `runtime` after this check succeeds. The runtime then allows DDS
discovery to settle before taking its topic snapshot. New topics still require
restarting `runtime`; this does not implement continuous discovery.

Both persistent services use `restart: unless-stopped`. Docker must be enabled at
boot for them to resume after reboot. `docker compose down` removes them, so run
`up` again when needed.

## Development and publishing changes

```bash
docker compose --profile dev up -d --build dev
docker compose exec dev build-workspace
docker compose exec dev bash
# The new interactive shell sources the built workspace automatically.
ros2 pkg executables auto_mcp
```

The developer account defaults to UID/GID 1000. On a different account, copy
`.env.example` to `.env`, set `LOCAL_UID` and `LOCAL_GID` to `id -u` and `id -g`,
then rebuild `dev`. Changing an existing volume's owner is a separate step;
alternatively, remove only the disposable development volumes and rebuild.

Development changes become active in the persistent runtime after rebuilding it:

```bash
docker compose up -d --build --wait runtime
```

The development virtual environment is writable, so additional Python packages
can be installed there. Add durable dependencies to `docker/requirements.txt` or
the Dockerfile and rebuild rather than relying on changes inside a container.

## End-to-end verification

```bash
docker compose --profile dev up -d --build --wait
docker compose exec dev python3 /workspaces/ros_ws/src/auto_mcp/docker/smoke_test.py
docker compose stop dev
curl --fail http://localhost:5000/health
docker compose exec runtime /entrypoint.sh python3 /opt/container/wait_for_topics.py \
  --timeout 10 /clock /odom /scan
```

The smoke test connects through MCP, reads the topic resource and lidar, commands
forward motion, verifies changing odometry, and sends a zero velocity command in
a `finally` block. It moves the simulated robot. The Gazebo drive controller holds
the last velocity command, so send zero velocity explicitly when stopping it.

For ROS commands through `docker compose exec`, use `/entrypoint.sh` to load the
ROS environment, or use the development container's interactive Bash shell.

```bash
docker compose exec runtime /entrypoint.sh ros2 topic list
docker compose exec runtime /entrypoint.sh ros2 topic pub --once /cmd_vel \
  geometry_msgs/msg/Twist '{linear: {x: 0.0}, angular: {z: 0.0}}'
```

## NVIDIA GPU acceleration

Software rendering is the portable default and still runs full simulation. On
an NVIDIA host with working drivers, install the NVIDIA Container Toolkit once.
The included host script adds NVIDIA's signed production apt repository,
installs the toolkit, registers its Docker runtime, and restarts Docker. It
refuses to run while containers are active and backs up an existing Docker
daemon configuration before modifying it.

```bash
docker compose --profile dev down
sudo bash docker/install-nvidia-toolkit.sh
docker compose -f compose.yaml -f compose.gpu.yaml up -d --build --wait
```

Use the same `-f` options for subsequent `up` commands to retain GPU requests.
No privileged container or Docker socket mount is required. To verify access:

```bash
docker compose -f compose.yaml -f compose.gpu.yaml exec sim nvidia-smi
docker compose -f compose.yaml -f compose.gpu.yaml exec sim \
  sh -c 'grep -E "GL_VENDOR =|GL_RENDERER =" /root/.gz/rendering/ogre2.log'
```

The renderer should name NVIDIA and your GPU. GPU visibility through
`nvidia-smi` alone does not confirm hardware rendering. The GPU override selects
the registered `nvidia` runtime explicitly so the toolkit also supplies the EGL
vendor files needed by Gazebo.

Installation follows [NVIDIA's official instructions](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html).
The ROS/Gazebo pairing follows [Gazebo's compatibility guidance](https://gazebosim.org/docs/harmonic/ros_installation/).

## Optional Gazebo window (Linux X11/XWayland)

The GUI runs in `sim` and remains independent of `dev`. Set `DISPLAY` and
`XAUTHORITY` to the values used by your graphical session, then run:

```bash
docker compose -f compose.yaml -f compose.gui.yaml up -d --wait

# With NVIDIA acceleration:
docker compose -f compose.yaml -f compose.gpu.yaml -f compose.gui.yaml up -d --wait
```

The override mounts only the X11 socket and your authority file, using the
existing authorization cookie. If `XAUTHORITY` is unset, find the authority file
for your session (often under `/run/user/<uid>/`) and export its path. It must be
a readable file. No broad `xhost +` authorization is needed. This override targets
local Linux graphical sessions; remote/headless hosts can use the default mode.

## Configuration and troubleshooting

Optional settings in `.env`: `MCP_PORT` (default 5000), `ROS_DOMAIN_ID` (42),
`AUTOMCP_DISCOVERY_SECONDS` (3), `LOCAL_UID`, and `LOCAL_GID`.

All services share a Docker bridge and Cyclone DDS. DDS uses UDP here rather than
cross-container shared memory, so no host IPC namespace is needed. This network
is intended for the included simulator. Connecting to a physical robot on the
host or LAN requires deliberate network/domain configuration; publishing only
the HTTP port does not expose DDS discovery to the LAN.

```bash
docker compose ps
docker compose logs --tail 100 sim runtime
docker compose exec sim /entrypoint.sh python3 /opt/container/wait_for_topics.py \
  --timeout 20 /clock /odom /scan
```

If lidar readiness fails, check the Gazebo log for EGL/Ogre rendering errors.
Headless mode uses EGL; NVIDIA mode needs the toolkit and graphics driver
capabilities enabled by `compose.gpu.yaml`. First builds download the ROS/Gazebo
packages and can take several minutes and multiple gigabytes of disk space.

The SDK is pinned to v1 because this project uses `FastMCP` and SSE. Upgrading to
MCP SDK v2 is a separate application migration. The runtime includes fixes for
ASGI app construction, Python asyncio startup, discovery timing, sensor QoS,
ROS message conversion, and text serialization needed by this environment.
