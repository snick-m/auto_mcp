# Changelog

## Unreleased

### Added

- Docker Compose environment with separate `sim`, `runtime`, and optional `dev`
  services. Simulation and MCP continue running when development is stopped.
- Multi-stage Docker images based on ROS 2 Jazzy, with a built runtime package
  and a development workspace containing colcon, Git, pytest, and ROS linters.
- Gazebo Harmonic world with a differential-drive rover, wheel physics,
  obstacles, lidar, odometry, transforms, and simulation time. World assets are
  included locally and do not require model downloads.
- ROS/Gazebo bridges for `/cmd_vel`, `/odom`, `/scan`, `/tf`, and `/clock`.
- Optional NVIDIA GPU and Linux X11/XWayland GUI Compose overrides, plus a host
  NVIDIA Container Toolkit installation script.
- Simulation readiness checks that wait for actual sensor messages, and a
  `/health` HTTP endpoint for the MCP runtime.
- Development source mounting, persistent build/install/log volumes, configurable
  developer UID/GID, and a `build-workspace` command.
- Configuration examples and a Docker guide covering startup, development,
  GPU acceleration, GUI access, and troubleshooting.
- An end-to-end MCP smoke test covering topic discovery, lidar reads, velocity
  commands, simulated motion, and an explicit stop command.

### Changed

- Reuse one ROS node for discovery and message handling, with explicit cleanup
  during shutdown.
- Allow DDS discovery to settle before taking the topic snapshot. The delay
  defaults to three seconds and is configurable with
  `AUTOMCP_DISCOVERY_SECONDS`.
- Register publishing tools and create ROS endpoints before serving HTTP.
- Serialize the topic resource explicitly as JSON and return cached ROS messages
  as YAML text.
- Replace handwritten message conversion with ROS's `set_message_fields()` for
  nested messages, arrays, and numeric conversion.
- Accept topic arguments with or without a leading slash and use absolute ROS
  topic names when creating publishers and subscriptions.
- Use sensor-data QoS for subscriptions to receive best-effort sensor streams.
- Reduce server logging from debug to info and simplify repetitive logging and
  docstrings.
- Pin container dependencies to MCP SDK 1.26.0 and Uvicorn 0.34.3, preserving the
  existing FastMCP/SSE interface.
- Bind the container's published MCP port to host loopback by default and allow
  localhost and the internal runtime hostname through DNS-rebinding checks.

### Fixed

- Construct the SSE ASGI application before passing it to Uvicorn.
- Replace raw coroutine arguments to `asyncio.wait()` with an explicit listener
  task, including cancellation when HTTP serving ends.
- Support zero-valued numeric fields without instructing clients to omit them.
- Select NVIDIA's container runtime in the GPU override so Gazebo receives EGL
  vendor configuration as well as GPU devices.

### Compatibility notes

- `get_topic_message` now returns YAML text rather than a raw ROS Python object.
- Unknown fields in published messages now raise conversion errors instead of
  being silently ignored.
- Best-effort subscriptions may drop messages under load; the cache continues
  to retain only the latest received message per topic.
- Topic discovery remains a startup snapshot. Restart the runtime to discover
  topics introduced later.

### Verified

- Built all three images and compiled the mounted development workspace.
- Validated the Gazebo world and Compose configurations.
- Passed MCP topic/resource, lidar, numeric conversion, and motion checks with
  both software rendering and NVIDIA rendering on an RTX 5060 Ti.
- Confirmed live simulation data and MCP readiness after stopping development.
- Validated the GUI override configuration; interactive GUI operation has not
  been verified.
