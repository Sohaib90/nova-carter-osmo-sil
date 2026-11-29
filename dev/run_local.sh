#!/usr/bin/env bash
# Inner dev loop: run the SAME images and entrypoints as the OSMO workflow, but with plain docker on this
# machine (--network host). Use it to iterate on the sim / robot stack / tests before pushing.
#
#   dev/run_local.sh sil [nav_params.yaml]   full SIL: dds-discovery + isaac-sim + robot-stack + sil-runner
#   dev/run_local.sh kit SCRIPT.py [args]    run one Kit python script in the Isaac Sim image (probes)
#
# Outputs land in dev/out/<timestamp>/ (frames, metrics.json, junit.xml, logs).
# GPU safety: the Isaac Sim container holds /tmp/sim-harness-gpu.lock, the same lock sim-harness gates use,
# so a local run never overlaps a gate. (Don't run this while an OSMO GPU workflow is RUNNING: same GPU.)
set -euo pipefail
REPO="$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)"
ISAAC_IMAGE="${ISAAC_IMAGE:-nvcr.io/nvidia/isaac-sim:6.2.0}"
ROS_IMAGE="${ROS_IMAGE:-ros:jazzy-ros-base}"
LOCK=/tmp/sim-harness-gpu.lock
CACHE="${XDG_CACHE_HOME:-$HOME/.cache}/nova-carter-sil"     # persistent Kit/shader caches between local runs
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
# Containers on --network host look like one host to Fast DDS, which then tries shared memory across
# containers that do not share /dev/shm -> silent data loss. UDP only (same as the OSMO pods).
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
DDS_PORT=11811

mkdir -p "$CACHE/ov" "$CACHE/nv" "$CACHE/kit" && chmod -R 777 "$CACHE" 2>/dev/null || true

isaac_run() {  # isaac_run NAME OUTDIR -- cmd...
  local name="$1" out="$2"; shift 2
  # --group-add: the image runs as uid 1234; join the host user's group so it can read a 0770 checkout
  flock -w 900 "$LOCK" docker run --rm --name "$name" --gpus all --network host --group-add "$(id -g)" \
    -e ACCEPT_EULA=Y -e PRIVACY_CONSENT=Y -e OMNI_KIT_ACCEPT_EULA=YES -e NVIDIA_DRIVER_CAPABILITIES=all \
    -e ROS_DOMAIN_ID -e ROS_DISCOVERY_SERVER="127.0.0.1:$DDS_PORT" -e FASTDDS_BUILTIN_TRANSPORTS \
    -v "$CACHE/ov:/isaac-sim/.cache" -v "$CACHE/nv:/isaac-sim/.nv" -v "$CACHE/kit:/isaac-sim/kit/cache" \
    -v "$REPO:/repo:ro" -v "$out:/out" \
    --entrypoint bash "$ISAAC_IMAGE" -c "$*"
}

ros_run() {  # ros_run NAME OUTDIR -- cmd...   (detached unless FOREGROUND=1)
  local name="$1" out="$2" det="-d"; shift 2
  [ -n "${FOREGROUND:-}" ] && det=""
  docker run --rm $det --name "$name" --network host \
    -e ROS_DOMAIN_ID -e ROS_DISCOVERY_SERVER="127.0.0.1:$DDS_PORT" -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp -e FASTDDS_BUILTIN_TRANSPORTS -e ROS_SUPER_CLIENT \
    -v "$REPO:/repo:ro" -v "$out:/out" "$ROS_IMAGE" bash -c "source /opt/ros/jazzy/setup.bash && $*"
}

cleanup() { docker rm -f sil-dds sil-stack sil-runner sil-sim >/dev/null 2>&1 || true; }

case "${1:-}" in
  kit)
    shift; script="$1"; shift
    out="$REPO/dev/out/kit-$(date +%Y%m%d-%H%M%S)"; mkdir -p "$out"; chmod 777 "$out"
    isaac_run sil-kit "$out" "/isaac-sim/python.sh /repo/$script $* 2>&1 | tee /out/kit.log"
    echo "outputs: $out"
    ;;
  sil)
    params="${2:-robot_stack/config/nav_params.yaml}"
    out="$REPO/dev/out/sil-$(date +%Y%m%d-%H%M%S)"; mkdir -p "$out"/{sim,runner}; chmod -R 777 "$out"
    trap cleanup EXIT; cleanup
    # 1. DDS discovery server (the rendezvous point every ROS node registers with)
    ros_run sil-dds "$out" "fastdds discovery -i 0 -l 127.0.0.1 -p $DDS_PORT" >/dev/null
    # 2. robot stack: the software under test
    ros_run sil-stack "$out" "python3 /repo/robot_stack/carter_nav/node.py --ros-args --params-file /repo/$params -p use_sim_time:=true" >/dev/null
    # 3. Isaac Sim (background, holds the GPU lock)
    ( isaac_run sil-sim "$out/sim" "/isaac-sim/python.sh /repo/sim/carter_sil_sim.py --scene /repo/sim/scene.yaml --out /out" \
        >"$out/sim.log" 2>&1 ) &
    sim_pid=$!
    # 4. test runner (foreground): its exit code is the verdict
    set +e
    FOREGROUND=1 ros_run sil-runner "$out/runner" "python3 /repo/tests/sil/sil_runner.py --scenarios /repo/tests/sil/scenarios.yaml --scene /repo/sim/scene.yaml --out /out"
    rc=$?
    wait $sim_pid
    docker logs sil-stack >"$out/stack.log" 2>&1 || true
    echo "SIL verdict exit=$rc   outputs: $out"
    exit $rc
    ;;
  *) sed -n 2,10p "$0"; exit 2 ;;
esac
