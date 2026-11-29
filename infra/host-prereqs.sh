#!/usr/bin/env bash
# One-time host setup for nvkind + OSMO quick-start. Run as root:  sudo bash infra/host-prereqs.sh
# Undo: see docs/GUIDE.md "Cleanup".
set -euo pipefail

# 1. nvkind prerequisites: NVIDIA runtime as Docker's default, and let the runtime accept the
#    "GPU list as a volume mount" trick nvkind uses to hand the GPU to one KIND node.
nvidia-ctk runtime configure --runtime=docker --set-as-default
nvidia-ctk config --set accept-nvidia-visible-devices-as-volume-mounts=true --in-place

# 2. KIND runs many containers, each with inotify watchers. Default limits cause "too many open files".
cat >/etc/sysctl.d/99-kind-osmo.conf <<'EOF'
fs.inotify.max_user_watches=1048576
fs.inotify.max_user_instances=512
EOF
sysctl --system >/dev/null

# 3. OSMO quick-start is served at http://quick-start.osmo (KIND maps host :80 to the gateway).
grep -q 'quick-start.osmo' /etc/hosts || echo '127.0.0.1 quick-start.osmo' >>/etc/hosts

# 4. LocalStack S3 data dir mounted into the data node.
mkdir -p /tmp/localstack-s3 && chmod 777 /tmp/localstack-s3

# 5. Apply the Docker runtime change.
systemctl restart docker

echo "--- verify ---"
docker info 2>/dev/null | grep 'Default Runtime'
grep '^accept-nvidia-visible-devices-as-volume-mounts' /etc/nvidia-container-runtime/config.toml
sysctl fs.inotify.max_user_watches fs.inotify.max_user_instances
grep quick-start.osmo /etc/hosts
