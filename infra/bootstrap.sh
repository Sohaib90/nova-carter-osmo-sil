#!/usr/bin/env bash
# Phase 1, end to end: a local OSMO 6.3.1 with one GPU node, ready to run osmo/nova_carter_sil.yaml.
# Every command here was run on the reference machine (Quadro RTX 4000 8 GB, Ubuntu, driver 595).
# Prerequisites: docker, kind >= 0.29, kubectl, helm, jq, nvkind (go install github.com/NVIDIA/nvkind/cmd/nvkind@latest),
# the osmo CLI 6.3.1, a clone of github.com/NVIDIA/OSMO at $OSMO_SRC, and `sudo bash infra/host-prereqs.sh` done once.
set -euo pipefail
cd "$(dirname "$(readlink -f "$0")")/.."
OSMO_SRC="${OSMO_SRC:-$HOME/OSMO}"
WORK="${WORK:-$HOME/osmo-local}"
export PATH="$HOME/go/bin:$PATH"

step() { echo; echo "=== $* ==="; }

step "1. KIND cluster with the GPU passed into the compute node (nvkind)"
nvkind cluster create --config-template=infra/kind-osmo-gpu.yaml
nvkind cluster print-gpus
kubectl config use-context kind-osmo

step "2. NVIDIA GPU Operator (device plugin + feature discovery; driver/toolkit come from the host)"
helm fetch https://helm.ngc.nvidia.com/nvidia/charts/gpu-operator-v25.10.1.tgz -d "$WORK"
helm upgrade --install gpu-operator "$WORK/gpu-operator-v25.10.1.tgz" -n gpu-operator --create-namespace \
  --set driver.enabled=false --set toolkit.enabled=false --set nfd.enabled=true --wait --timeout 10m

step "3. KAI scheduler (gang scheduling for task groups)"
helm upgrade --install kai-scheduler oci://ghcr.io/nvidia/kai-scheduler/kai-scheduler --version v0.12.10 \
  -n kai-scheduler --create-namespace --set global.nodeSelector.node_group=kai-scheduler \
  --set "scheduler.additionalArgs[0]=--default-staleness-grace-period=-1s" \
  --set "scheduler.additionalArgs[1]=--update-pod-eviction-condition=true" --wait --timeout 10m

step "4. OSMO quick-start 6.3.1 from source (chart 1.3.1 is not published on NGC) + token-URL patch"
mkdir -p "$WORK/osmo-6.3"
git -C "$OSMO_SRC" fetch origin release/6.3
git -C "$OSMO_SRC" archive origin/release/6.3 deployments/charts | tar -x -C "$WORK/osmo-6.3"
patch -d "$WORK/osmo-6.3" -p1 < infra/osmo-quickstart-6.3.1-token-url.patch
helm dependency build "$WORK/osmo-6.3/deployments/charts/quick-start"
helm upgrade --install osmo "$WORK/osmo-6.3/deployments/charts/quick-start" --set global.osmoImageTag=6.3.1 \
  -n osmo --create-namespace --wait --timeout 20m

step "5. Log in, then fix outputs to LocalStack + persist Isaac caches (pod template)"
osmo login http://quick-start.osmo --method=dev --username=testuser
docker exec osmo-worker5 sh -c 'mkdir -p /var/cache/isaac/kit /var/cache/isaac/ov && chmod -R 777 /var/cache/isaac'
osmo config update POD_TEMPLATE default_compute --file infra/osmo-config/pod_template_default_compute.json \
  --description "LocalStack outputs + Isaac cache"

step "6. Pre-load the big images onto the GPU node (only that node: the Isaac image is ~20 GB)"
docker pull nvcr.io/nvidia/isaac-sim:6.2.0
docker pull ros:jazzy-ros-base
kind load docker-image nvcr.io/nvidia/isaac-sim:6.2.0 ros:jazzy-ros-base --name osmo --nodes osmo-worker5

step "7. Smoke tests through the same gate CI uses"
OSMO_LOCAL_S3=1 ci/osmo_gate.sh infra/smoke/hello_world.yaml --lead hello --out /tmp/osmo-smoke/hello
OSMO_LOCAL_S3=1 ci/osmo_gate.sh infra/smoke/gpu_isaac_boot.yaml --lead isaac-boot --out /tmp/osmo-smoke/gpu --gpu-lock
osmo pool list && osmo resource list
