#!/usr/bin/env bash
# Host setup, following NVIDIA's signed production apt repository instructions.
# Run once with sudo; this restarts Docker. It does not install GPU drivers.
set -euo pipefail
if [ "$(id -u)" -ne 0 ]; then
    echo 'Run this host setup script with sudo.' >&2
    exit 1
fi
command -v nvidia-smi >/dev/null
command -v docker >/dev/null
architecture=$(dpkg --print-architecture)
case "${architecture}" in
    amd64|arm64) ;;
    *) echo "Unsupported NVIDIA toolkit architecture: ${architecture}" >&2; exit 1 ;;
esac
if [ -n "$(docker ps -q)" ]; then
    echo 'Stop running Docker containers before installing GPU support.' >&2
    exit 1
fi
apt-get install -y --no-install-recommends ca-certificates curl gnupg
install -d -m 0755 /etc/apt/keyrings
curl --fail --silent --show-error --location \
    https://nvidia.github.io/libnvidia-container/gpgkey \
    | gpg --dearmor --yes --output /etc/apt/keyrings/nvidia-container-toolkit.gpg
chmod 0644 /etc/apt/keyrings/nvidia-container-toolkit.gpg
cat > /etc/apt/sources.list.d/nvidia-container-toolkit.sources <<EOF
Types: deb
URIs: https://nvidia.github.io/libnvidia-container/stable/deb/${architecture}
Suites: /
Signed-By: /etc/apt/keyrings/nvidia-container-toolkit.gpg
EOF
apt-get update
apt-get install -y nvidia-container-toolkit
if [ -f /etc/docker/daemon.json ]; then
    cp -a --no-clobber /etc/docker/daemon.json /etc/docker/daemon.json.pre-auto-mcp
fi
nvidia-ctk runtime configure --runtime=docker
systemctl restart docker.service
echo 'NVIDIA Container Toolkit configured. Use compose.gpu.yaml for GPU acceleration.'
