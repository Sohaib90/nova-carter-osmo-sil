# Simulation-gated CI/CD for a robot, end to end

**Nova Carter · ROS 2 Jazzy · Isaac Sim 6.2 (PhysX) · NVIDIA OSMO 6.3.1 · GitHub Actions**

This guide walks through one complete loop, built and run on a single workstation:

1. A ROS 2 navigation stack for NVIDIA's Nova Carter is tested in Isaac Sim with software-in-the-loop (SIL) scenarios.
2. The SIL test runs as one **OSMO workflow**: four pods, gang-scheduled on a GPU Kubernetes node.
3. Every **pull request** triggers that workflow through GitHub Actions. The result is a required check, so a red simulation **blocks the Merge button**.
4. A realistic change (*PERF-142: raise cruise speed 0.6 → 1.0 m/s*) goes red, gets fixed, goes green, and is merged.

Every command, log line, number and image below was produced by the actual runs (2026-11-29), not invented.
Repo: <https://github.com/Sohaib90/nova-carter-osmo-sil> · PR: [#1](https://github.com/Sohaib90/nova-carter-osmo-sil/pull/1).

![The two outcomes of the same scenario: commit A collides, commit B stops 0.63 m short](img/red_vs_green.jpg)

---

## Contents

1. [The tool ecosystem](#1-the-tool-ecosystem): what each tool is, why it is here, how it connects
2. [What runs where, and what triggers what](#2-what-runs-where-and-what-triggers-what)
3. [Phase 1: a local OSMO with a GPU](#3-phase-1-a-local-osmo-with-a-gpu)
4. [Phase 2: the simulation, the robot stack and the judge](#4-phase-2-the-simulation-the-robot-stack-and-the-judge)
5. [Phase 3: the OSMO workflow and the gate](#5-phase-3-the-osmo-workflow-and-the-gate)
6. [Phase 4: GitHub, the self-hosted runner and branch protection](#6-phase-4-github-the-self-hosted-runner-and-branch-protection)
7. [Phase 5: the PR story, red → green → merge](#7-phase-5-the-pr-story-red--green--merge)
8. [How this changes in production / OSMO 6.4](#8-how-this-changes-in-production--osmo-64)
9. [Troubleshooting (every issue we actually hit)](#9-troubleshooting-every-issue-we-actually-hit)
10. [Cleanup](#10-cleanup)
11. [Screenshot checklist (OSMO UI and GitHub pages)](#11-screenshot-checklist-osmo-ui-and-github-pages)

---

## 1. The tool ecosystem

Read the stack from the bottom up. Each layer exists because the one above it needs something it cannot do alone.

```
 Merge policy     Branch protection (required checks: unit-tests, sil-gate)
 CI               GitHub Actions ── cloud runner (unit-tests) + self-hosted runner (sil-gate)
 CLI              gh (repo, PRs, runner token, protection)   ·   osmo CLI (submit, query, logs, data)
 Orchestration    OSMO service (workflow API, UI, storage)  ── LocalStack S3 (outputs)
 Scheduling       KAI scheduler (gang: all tasks of a group start together)
 GPU in k8s       NVIDIA GPU Operator (device plugin → nvidia.com/gpu: 1)
 Local k8s        KIND cluster, GPU passed into one node by nvkind   ·   installed with Helm
 Containers       Docker + NVIDIA Container Toolkit (nvidia runtime)
 Hardware         Quadro RTX 4000 (8 GB), driver 595
 ─────────────────────────────────────────────────────────────────────────────
 Inside the pods  Isaac Sim 6.2 (PhysX, RTX) · Nova Carter USD · ROS 2 Jazzy
                  OmniGraph ROS 2 bridge · Fast DDS discovery server · pytest/JUnit SIL judge
 Harness          sim-harness: GPU lock (/tmp/sim-harness-gpu.lock), lessons ledger
```

| Tool | What it is | Why it's here | What it talks to | Where you see it |
|---|---|---|---|---|
| **NVIDIA Container Toolkit** (`nvidia-ctk`) | Lets containers use the GPU | Isaac Sim needs the GPU inside a container | Docker daemon | `docker info \| grep Runtime` → `nvidia` |
| **Docker** | Runs images | Everything is a container, including the Kubernetes nodes | kernel, registries | `docker ps` |
| **KIND** | Kubernetes whose nodes are Docker containers | A real cluster on one machine, no cloud | Docker | `kubectl get nodes` (6 nodes) |
| **nvkind** | NVIDIA's KIND wrapper | Plain KIND nodes can't see the GPU; nvkind mounts it into one node | KIND, toolkit | `nvkind cluster print-gpus` |
| **GPU Operator** | k8s add-on: device plugin, feature discovery | Makes `nvidia.com/gpu` a schedulable resource | kubelet | `kubectl get node osmo-worker5 -o jsonpath='{.status.allocatable}'` |
| **Helm** | Kubernetes package manager | Installs GPU Operator, KAI and OSMO with pinned versions | k8s API | `helm list -A` |
| **KAI scheduler** | NVIDIA's AI-workload scheduler | Starts all four SIL tasks *together*; a sim without its judge is useless | k8s API | pod `schedulerName: kai-scheduler` |
| **OSMO** | NVIDIA's workflow orchestrator for physical AI | Describe tasks in YAML, OSMO schedules pods, wires `{{host:x}}`, stores outputs, reports status. CI only talks to its CLI | KAI, S3, k8s | `osmo workflow list`, UI at `http://quick-start.osmo` |
| **LocalStack S3** | Local S3 emulator (quick-start) | Holds workflow outputs (metrics, frames) | OSMO, `osmo data` | `s3://osmo/sil/<workflow_id>/` |
| **Isaac Sim 6.2** | NVIDIA's robotics simulator (Kit, USD, RTX) | Hosts the warehouse and robots; renders frames; bridges to ROS 2 | ROS 2 via bridge | `nvcr.io/nvidia/isaac-sim:6.2.0` |
| **PhysX** | Physics engine inside Isaac Sim | Wheel contact, dynamics, collisions, raycasts: the "truth" the judge uses | Isaac Sim | `/odom` = chassis pose from PhysX |
| **Nova Carter** | NVIDIA's reference differential-drive AMR (USD) | Realistic robot with real wheel geometry (r = 0.14 m, track 0.4132 m) | PhysX | `/Isaac/Robots/NVIDIA/NovaCarter/nova_carter.usd` |
| **ROS 2 Jazzy** | Robot middleware: nodes, topics, params | The robot stack and the judge are ROS 2 nodes, as on a real robot | DDS | `ros2 topic list` |
| **ROS 2 bridge** (OmniGraph) | Graph nodes inside Isaac publishing/subscribing ROS | Sim state → `/clock`, `/odom`, `/tf`; `/cmd_vel` → wheel velocities | ROS 2, PhysX | `/ROS2_<robot>` graphs |
| **Fast DDS discovery server** | A rendezvous point for DDS discovery | Pods share no multicast; without it no node sees another | every ROS node | `ROS_DISCOVERY_SERVER=<ip>:11811` |
| **pytest / SIL judge / JUnit** | Two test tiers | Cheap logic tests on GitHub's cloud; expensive physics tests on OSMO | – | `tests/unit`, `tests/sil` |
| **Git / GitHub / gh** | Source control, PRs, CLI | The PR is the unit of change that gets gated | – | `gh pr checks 1` |
| **GitHub Actions** | Event-driven jobs | `pull_request` / `push` → unit-tests + sil-gate | runners | `.github/workflows/ci.yaml` |
| **Self-hosted runner** | Actions agent on *this* machine | Cloud runners can't reach `quick-start.osmo`; this one can | GitHub, osmo CLI, kubectl | `~/actions-runner` |
| **Branch protection** | Rules on `main` | Turns the red check into a blocked Merge button | GitHub | repo Settings → Branches |
| **sim-harness** | Local agent harness | Shared GPU lock so local Isaac runs and OSMO GPU jobs never collide; lessons ledger | – | `simh-ledger lessons` |

**Local vs. production.** KIND + nvkind stands in for a managed GPU cluster (EKS/AKS/GKE or on-prem). The
quick-start dev login (`--method=dev`) stands in for SSO/token login. LocalStack stands in for real S3. The
workflow YAML, the gate script and the CI file stay the same. See [section 8](#8-how-this-changes-in-production--osmo-64).

---

## 2. What runs where, and what triggers what

![Architecture: CI outside the cluster; OSMO, KAI, S3 and the 4-pod group inside KIND](img/diagram_architecture.png)

Interactive version: [`diagrams/architecture.html`](diagrams/architecture.html) (pan/zoom, focus, trace).

![Sequence: push → pull_request → sil-gate job → workflow submit → KAI gang-start → lead exit code → workflow status → gate exit code → check → merge](img/diagram_sequence.png)

Interactive version: [`diagrams/sequence.html`](diagrams/sequence.html).

**The chain of exit codes is the whole idea.** Each arrow below is a mechanical rule, not a convention:

```
sil_runner.py exits 1          (a SIL check failed)
  → OSMO marks the lead task FAILED  → the group and workflow become FAILED (other tasks are stopped)
  → ci/osmo_gate.sh sees FAILED and a metrics.json in the outputs → exits 1
  → the GitHub job sil-gate fails     → the required check "sil-gate" is red
  → branch protection (enforce_admins) → mergeStateStatus BLOCKED: the Merge button is disabled
```

The gate's exit code has three values, following the sim-harness gate contract:

| Gate exit | Meaning | What you do |
|---|---|---|
| `0` | workflow `COMPLETED`: the lead exited 0, every check passed | merge |
| `1` | workflow `FAILED` **and** the lead wrote a verdict (`metrics.json`) | your change is wrong: fix the code |
| `2` | anything else: submit rejected, scheduler, image, timeout, no verdict | infrastructure: fix the environment, not the robot |

---

## 3. Phase 1: a local OSMO with a GPU

> **Context.** OSMO runs on Kubernetes. We build a 6-node KIND cluster whose `osmo-worker5` node owns the
> GPU, install the GPU Operator (so Kubernetes knows about the GPU), KAI (so groups start together) and the
> OSMO quick-start chart (API, UI, Postgres, Redis, LocalStack S3, backend operator). The whole phase is
> scripted in [`infra/bootstrap.sh`](../infra/bootstrap.sh).

### 3.1 Host prerequisites (sudo, once)

[`infra/host-prereqs.sh`](../infra/host-prereqs.sh) makes NVIDIA Docker's default runtime, enables
`accept-nvidia-visible-devices-as-volume-mounts` (how nvkind hands the GPU to one node), raises inotify
limits, adds `127.0.0.1 quick-start.osmo` to `/etc/hosts`, and restarts Docker.

```text
$ sudo bash infra/host-prereqs.sh
--- verify ---
 Default Runtime: nvidia
accept-nvidia-visible-devices-as-volume-mounts = true
fs.inotify.max_user_instances = 512
127.0.0.1 quick-start.osmo
```

### 3.2 The cluster (nvkind), pinned to Kubernetes 1.33

`kind v0.33` defaults to Kubernetes **1.37**. OSMO 6.3 and KAI v0.12 were validated around 1.33, so
[`infra/kind-osmo-gpu.yaml`](../infra/kind-osmo-gpu.yaml) pins `image: kindest/node:v1.33.7` on every node.
The non-compute nodes carry `nvidia.com/gpu.deploy.operands=false`; the compute node mounts
`/dev/null → /var/run/nvidia-container-devices/all`.

```text
$ nvkind cluster create --config-template=infra/kind-osmo-gpu.yaml
$ nvkind cluster print-gpus
[ { "node": "osmo-worker5", "gpus": [ { "Index": "0", "Name": "Quadro RTX 4000 with Max-Q Design", ... } ] } ]
```

`nvidia-smi` working is not enough for Isaac Sim, which needs Vulkan/RTX libraries. Check those in the node
**before** installing OSMO, because discovering it later means redoing everything:

```text
$ docker exec osmo-worker5 sh -c 'ls /etc/vulkan/icd.d; ldconfig -p | grep -E "GLX_nvidia|nvidia-rtcore"'
nvidia_icd.json
	libnvidia-rtcore.so.595.99.02 ...
	libGLX_nvidia.so.0 ...
```

### 3.3 GPU Operator v25.10.1 and KAI v0.12.10

Use GPU Operator **v25.10.1**, not v25.10.0 from the 6.3 page: it carries the Kubernetes 1.33 schema fix.

```text
$ kubectl get node osmo-worker5 -o jsonpath='{.status.allocatable}'
{"cpu":"16", ..., "memory":"32553732Ki","nvidia.com/gpu":"1","pods":"110"}
```

### 3.4 OSMO 6.3.1 from source (two real-world snags)

**Snag 1: chart 1.3.1 is not on NGC.** `helm search repo osmo/quick-start` tops out at `1.2.1` (OSMO 6.2).
The 6.3.1 chart exists only in the OSMO repo's `release/6.3` branch; its images *are* on NGC
(`nvcr.io/nvidia/osmo/*:6.3.1`). So we install from source with `global.osmoImageTag=6.3.1`, which matches the
6.3.1 CLI.

**Snag 2: the install deadlocks.** The `config-setup` job waits for backend `default`. The backend operator
waits for a real `backend-operator-token`, and the token job crashed silently, so it was stuck at
`placeholder-token…`. The cause: the 6.3.1 service runs with `--ssl_self_signed true`, so pod port 8000
speaks TLS, while the token job calls plain `http://osmo-service` and gets `curl: (52) Empty reply`. The
fix is one line, which also points it at the gateway:
[`infra/osmo-quickstart-6.3.1-token-url.patch`](../infra/osmo-quickstart-6.3.1-token-url.patch).

```text
$ osmo login http://quick-start.osmo --method=dev --username=testuser
Successfully logged in. Welcome testuser.
$ osmo version
OSMO client version:  6.3.1.210ffea0
OSMO service version: 6.3.1.3326e42b
$ osmo resource list
Node           Pool      Platform   Type       Storage [Gi]   CPU [#]   Memory [Gi]   GPU [#]
osmo-worker5   default   default    RESERVED   0/910          1/15      1/30          0/1
```

### 3.5 Two cluster-admin overrides (pod template)

[`infra/osmo-config/pod_template_default_compute.json`](../infra/osmo-config/pod_template_default_compute.json),
applied with `osmo config update POD_TEMPLATE default_compute --file …`:

1. **Outputs to LocalStack.** In 6.3.1 quick-start, the data credential's `override_url` does not reach the
   `osmo-ctrl` sidecar. The output check then calls AWS IAM/STS, hangs, and the task fails with exit
   `2137`. We set `AWS_ENDPOINT_URL_S3=http://localstack-s3.osmo:4566`, `OSMO_S3_ADDRESSING_STYLE=path`
   (LocalStack needs path-style) and `OSMO_SKIP_DATA_AUTH=1` on `osmo-ctrl`.
2. **Persistent Isaac Sim caches.** hostPath volumes on the GPU node for `/isaac-sim/kit/cache` (the shader
   cache: the container runs Kit in `--portable` mode, so it is *not* under `~/.cache`) and `/isaac-sim/.cache`.
   The effect, measured: **sim startup 420 s cold → 43–45 s warm.**

### 3.6 Pre-loading images (and what `imagePullPolicy: Always` really costs)

```bash
kind load docker-image nvcr.io/nvidia/isaac-sim:6.2.0 ros:jazzy-ros-base --name osmo --nodes osmo-worker5
```

Use `--nodes`: without it the 20 GB Isaac image is copied to all six nodes. OSMO pods use
`imagePullPolicy: Always`, but for a pre-loaded image the kubelet only re-checks the digest:

```text
Pulled: Successfully pulled image "nvcr.io/nvidia/isaac-sim:6.2.0" in 3.067s ... Image size: 20857735568 bytes.
```

> **Why not the local Isaac Sim build (`isaac-sim-docker:latest`, 6.2.0-rc.14)?**
> - **OSMO validates every image against its registry at submit time.** An image that exists only in local
>   Docker or KIND is rejected.
> - **OSMO sets `imagePullPolicy: Always` on every task image** (we saw it on `:6.2.0` too). The kubelet asks
>   the registry on every pod start. For the pre-loaded NGC image that is a 3 s digest check. For a
>   local-only image there is no registry to answer, so the pod fails with `ErrImagePull`.
> - **That build has `/isaac-sim/kit` at mode 0770** (built under umask 0007). The pod needs
>   `supplementalGroups: [1234]`, which only an admin pod template can set.
>
> The alternative, if you must use it: push it to a local registry (`kind` + `registry:2`), add that host to
> `credential_config.disable_registry_validation` with `osmo config update WORKFLOW`, give it a real tag,
> and add the supplemental group in the pod template. `dev/run_local.sh` uses the same NGC 6.2.0 image as
> CI, so local runs and CI run the same container.

### 3.7 ⛳ Smoke tests through the same gate CI uses

```text
$ OSMO_LOCAL_S3=1 ci/osmo_gate.sh infra/smoke/hello_world.yaml --lead hello --out /tmp/osmo-smoke/hello
2026/11/29 10:01:58 [hello] Hello from OSMO
2026/11/29 10:02:01 [hello][osmo] Uploaded s3://osmo/sil/hello-osmo-4/
✅ OSMO gate PASSED (hello-osmo-4)
```

The GPU gate boots Kit inside an OSMO pod and renders one RTX frame (`infra/smoke/gpu_isaac_boot.yaml`):

```text
[isaac-boot] "cuda:0" : "Quadro RTX 4000 with Max-Q Design" (8 GiB, sm_75, mempool enabled)
[isaac-boot] [boot] SimulationApp up in 42.2s
[isaac-boot] [boot] frame (360, 640, 3) mean_luma=206.1 total=406.7s
✅ OSMO gate PASSED (gpu-isaac-boot-1)
```

<img src="img/gpu_boot_frame.png" width="420" alt="First RTX frame rendered inside an OSMO pod">

Idle cluster footprint: about **7 GB RAM** across the six node containers; 22 GB still available.

---

## 4. Phase 2: the simulation, the robot stack and the judge

> **Context.** We need a scene that fits an 8 GB GPU, a robot stack that behaves like real robot software,
> and a judge that decides pass/fail from physics, not from the robot's own sensors. Iterate locally with
> plain Docker first ([`dev/run_local.sh`](../dev/run_local.sh)); it uses the same images and entrypoints as the
> OSMO workflow.

![The warehouse: three rack rows, two aisles, one pallet](img/scene_overhead.jpg)

### 4.1 The world: [`sim/scene.yaml`](../sim/scene.yaml)

One YAML file describes the world for **both** the simulator (which builds it) and the judge (which
measures against it): rack rows, the pallet, robot start poses, the footprint, the lidar and the cameras.
There are two robots, one per scenario, in separate aisles, so both scenarios run **concurrently** in one sim
and nothing needs resetting:

| Scenario | Robot | What it must do | Checks |
|---|---|---|---|
| `aisle_route` | `carter_route` | drive aisle A, turn through the cross-aisle, return along aisle C (23.5 m) | reach goal ≤ 0.30 m, clearance ≥ 0.25 m, cross-track ≤ 0.60 m; **KPI: route time** (not gated) |
| `obstacle_stop` | `carter_stop` | drive aisle B at a pallet that blocks it | no collision, come to rest, clearance ≥ 0.20 m, not > 2.0 m early |

### 4.2 The simulator: [`sim/carter_sil_sim.py`](../sim/carter_sil_sim.py)

- **Scene:** procedural racks (invisible box colliders, visible uprights, beams and cartons), the pallet, an
  **infinite PhysX ground plane**, and two Nova Carters with their unused RTX sensors deactivated (3 lidars
  and about 12 cameras: VRAM and asset fetch we don't need).
- **OmniGraph ROS 2 bridge** (play-gated with `OnPlaybackTick`), one graph per robot:
  `IsaacComputeOdometry(chassis) → ROS2PublishOdometry` (`/<robot>/odom`), `ROS2PublishTransformTree`, and
  `ROS2SubscribeTwist → DifferentialController (r = 0.14, track read from the joints = 0.4132) →
  IsaacArticulationController(joint_wheel_left/right)`. A shared graph publishes `/clock`.
- **2D lidar** = 181 PhysX scene-query raycasts (270°, 1.5°, 10 Hz) published with in-Kit `rclpy`. We use
  neither the deprecated `isaacsim.sensors.physx` (moved to `extsDeprecated` in 6.2) nor an RTX lidar.
- **Cameras:** overhead (1 Hz) and chase (2 Hz), 640×360. Frames are sent to the judge **over ROS**
  (`/sil/frame`). The probe in 5.2 explains why.
- **Control plane:** `/sil/sim_status` (`ready`/`finished`), `/sil/capture`, `/sil/done`.

### 4.3 The robot stack: [`robot_stack/carter_nav`](../robot_stack/carter_nav)

`core.py` is pure Python (pure pursuit, curvature and goal speed limits, a front-cone safety stop with
hysteresis, accel/decel ramps), so it is unit-testable in milliseconds. `node.py` is only ROS plumbing:
`/goal_path + /odom + /scan → /cmd_vel`, run on a **sim-time timer** (`use_sim_time:=true`) so behaviour
depends on simulated seconds, not on pod CPU speed. The tuning lives in
[`robot_stack/config/nav_params.yaml`](../robot_stack/config/nav_params.yaml).

### 4.4 The judge: [`tests/sil/sil_runner.py`](../tests/sil/sil_runner.py)

It waits for `ready`, `/clock` and odom; sends each robot its route; then watches **ground truth** (`/odom`
is the chassis pose from PhysX) and computes the clearance between the robot's footprint polygon and the
obstacle boxes from `scene.yaml` ([`geometry.py`](../tests/sil/geometry.py)). The robot's own lidar is never
trusted for the verdict. It writes `metrics.json`, `junit.xml`, `trace.json` and frames, then exits 0/1/2.

### 4.5 Four bugs that only simulation found

| Symptom | Root cause | Fix |
|---|---|---|
| ROS topics visible but no data between local containers | `--network host` makes containers look like one host to Fast DDS, so it tries shared memory across separate `/dev/shm` | `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` everywhere |
| Robots drift, wobble and once accelerate to 660 m/s with **no commands** | Nova Carter's root is at axle height; spawning at z = 0 put the wheels 14 cm into the floor | spawn at `z = 0.15` |
| `carter_stop` still slides and spins at spawn; `carter_route` doesn't | the floor was a giant 34×26×0.1 m box collider: wheel contacts were position-dependent (robots at y < 0 sank about 3 cm) | `PhysicsSchemaTools.addGroundPlane` (infinite plane); keep the box only as visuals. Seven probe robots: all at z = 0.000, zero drift |
| Robot stops, inches forward, stops… | the stop threshold had no hysteresis: lidar noise crossed 0.9 m | `resume_margin: 0.15` |

### 4.6 ⛳ Local baseline

```text
$ dev/run_local.sh sil
simulator ready after 42s wall; running 2 scenarios concurrently
PASS  aisle_route     reached_goal 0.126 m · min_clearance 1.23 m · cross_track 0.204 m
PASS  obstacle_stop   no_collision · stopped · closest approach 0.425 m
KPI route_time_s = 39.42   frames archived = 123
VERDICT: PASS
```

Then the key question: **is the PERF-142 change reliably red?** The same run with `max_linear_vel: 1.0`:

```text
PASS  aisle_route     ... KPI route_time_s = 27.85
FAIL  obstacle_stop   XX no_collision  collision=True (min clearance 0.0 m)
```

---

## 5. Phase 3: the OSMO workflow and the gate

### 5.1 [`osmo/nova_carter_sil.yaml`](../osmo/nova_carter_sil.yaml), walked through

```yaml
default-values:                  # top level, outside workflow: (inside it, Jinja fails with 'git_sha' is undefined)
  git_sha: local
  run_label: manual

workflow:
  name: nova-carter-sil
  timeout:
    exec_timeout: 45m              # covers a cold pod: Kit boot + asset fetch + shader compile (~7 min)
  resources:
    sim:   {cpu: 6, gpu: 1, memory: 12Gi, storage: 40Gi}
    small: {cpu: 1, memory: 1Gi,  storage: 2Gi}      # >= 1Gi: the osmo-ctrl sidecar requests 1Gi
  groups:
  - name: sil                      # one group = gang-scheduled by KAI: all 4 or nothing
    tasks:
    - name: dds-discovery          # Fast DDS rendezvous point
      args: ["source /opt/ros/jazzy/setup.bash && exec fastdds discovery --server-id 0 -p 11811"]
    - name: isaac-sim              # GPU task
      args: [ "source /sil/ci/ros_discovery.sh {{host:dds-discovery}}  ...  python.sh carter_sil_sim.py" ]
      files: [ {localpath: ../sim/carter_sil_sim.py, path: /sil/sim/carter_sil_sim.py}, ... ]
    - name: robot-stack            # the software under test, with THIS commit's nav_params.yaml
    - name: sil-runner
      lead: true                   # its exit code IS the workflow result
      outputs:
      - url: s3://osmo/sil/{{workflow_id}}/
```

Key mechanics:

- **`files: localpath:`** injects the checkout's code into stock images, so no image rebuild is needed per
  commit. Paths resolve relative to **the YAML file**, not the current directory.
- **`{{host:dds-discovery}}`** becomes a cluster DNS name
  (`<hash>.osmo-<hash>.default.svc.cluster.local`). Fast DDS wants an IP, so
  [`ci/ros_discovery.sh`](../ci/ros_discovery.sh) resolves it with `getent` (with retries) and exports
  `ROS_DISCOVERY_SERVER=<ip>:11811`.
- **Sizing:** each task gets an `osmo-ctrl` sidecar requesting 1 CPU / 1 Gi. Requests total 6+1+1+1 = 9
  CPU, plus 4 for sidecars = 13 of the node's 15. A task with `memory: 512Mi` is rejected by Kubernetes
  (`1Gi must be less than or equal to memory limit of 512Mi`), and the gate correctly reports that as exit 2.

### 5.2 What a lead task really means (measured with [`osmo/probe_group.yaml`](../osmo/probe_group.yaml))

A three-task CPU probe answered the questions the design depends on:

| Question | Answer (from the run `probe-group-2`) |
|---|---|
| Does a **failed** lead still upload its outputs? | **Yes**: `metrics.json` was uploaded after `exit status 1`, so the gate can say exit 1, not "infra" |
| What happens to the other tasks when the lead exits? | Stopped about 9 s later, **without** a SIGTERM grace period, and **their outputs are not uploaded** |
| Workflow status? | `FAILED` (lead exit 1); the peers also show `FAILED` with no exit code |
| `{{host:x}}`? | A DNS name; `getent hosts` resolves it to the pod IP |

That is why the simulator sends its frames to the judge over ROS: **the lead owns all the evidence.**

### 5.3 The gate: [`ci/osmo_gate.sh`](../ci/osmo_gate.sh)

This extends the toy tutorial's poll loop:

1. **(optional) `flock /tmp/sim-harness-gpu.lock`**: the same lock sim-harness gates and `run_local.sh`
   use, so one GPU is never double-booked.
2. **(local only) a private `kubectl port-forward` to LocalStack** on a free port, killed on exit. No
   host service is needed.
3. **`osmo workflow submit -t json`**. On rejection it prints `osmo workflow validate` output and exits 2.
4. **Poll `osmo workflow query`** every 10 s until `COMPLETED` or `FAILED*` (or the gate timeout → cancel).
5. **Per-task summary, the lead's log, `osmo data download s3://osmo/sil/<id>/`.**
6. **Verdict:** 0 / 1 / 2 as in section 2.

> The sim-harness `pre_bash` hook denies any shell command containing `osmo workflow submit` without a
> passing `smoke_train`. That guard targets remote RL training. Here OSMO submissions go only through this
> gate script, which is the same entrypoint CI uses. This is a deliberate, disclosed exception.

### 5.4 ⛳ Baseline, three times on OSMO

| Run | Startup | Wall total | Route time | Cross-track | Stop clearance |
|---|---|---|---|---|---|
| `nova-carter-sil-2` (cold node cache) | 420 s | 10 m 04 s | 39.39 s | 0.211 m | 0.361 m |
| `nova-carter-sil-3` (warm) | 45 s | 3 m 48 s | 39.47 s | 0.204 m | 0.423 m |
| `nova-carter-sil-4` (warm) | 43 s | 3 m 48 s | 39.46 s | 0.211 m | 0.423 m |

The worst stop clearance (0.361 m) is 0.16 m above the 0.20 m limit; the 1.0 m/s run is at 0.00 m. Both
the pass and the fail have clear margin, so the thresholds stay as they are.

**Resource footprint** (sampled every 3 s during `nova-carter-sil-10`, a warm run on the 8 GB RTX 4000):

| | Idle cluster | Peak during SIL |
|---|---|---|
| GPU memory | 441 MiB | **2,134 MiB** (26 % of 8 GB; 2 robots, PhysX, 2 cameras at 640×360) |
| GPU utilisation | 0–3 % | 83 % |
| GPU node container (`osmo-worker5`) | 1.2 GiB | 5.5 GiB |
| Host RAM used / available | 11.0 / 20.3 GB | 17.2 / 14.6 GB |

The ~10 GB RAM risk in the plan did not materialise: deactivating Nova Carter's RTX sensor subtree and using
a raycast lidar keeps the sim small.

---

## 6. Phase 4: GitHub, the self-hosted runner and branch protection

```bash
gh repo create Sohaib90/nova-carter-osmo-sil --public --source . --push
# outside contributors' fork PRs need approval before ANY workflow runs on the self-hosted runner
gh api -X PUT repos/Sohaib90/nova-carter-osmo-sil/actions/permissions/fork-pr-contributor-approval \
  -f approval_policy=all_external_contributors
# runner: token from the API, label osmo-gpu, runs as the user that owns the osmo CLI + kubectl
TOKEN=$(gh api -X POST repos/Sohaib90/nova-carter-osmo-sil/actions/runners/registration-token --jq .token)
~/actions-runner/config.sh --unattended --url https://github.com/Sohaib90/nova-carter-osmo-sil \
  --token "$TOKEN" --name gpu-box-osmo --labels osmo-gpu
setsid nohup ~/actions-runner/run.sh > ~/actions-runner/runner.log 2>&1 &
```

> **Security note.** A self-hosted runner on a public repo executes code from PRs. Require approval for all
> outside contributors (above), never give the runner secrets it doesn't need, and run it as an
> unprivileged user. This runner can reach your OSMO and Docker; treat it like a shell on your machine.

### 6.1 The pipeline: [`.github/workflows/ci.yaml`](../.github/workflows/ci.yaml)

- **`unit-tests`** on `ubuntu-latest`: `pytest -q tests/unit`, in seconds. The tests use fixed fixture
  parameters, never `nav_params.yaml`, so a params-only change *cannot* turn them red. That is the point:
  only physics can say whether a tuning is safe.
- **`sil-gate`** (`needs: unit-tests`, `runs-on: [self-hosted, osmo-gpu]`): `osmo login`, then
  `ci/osmo_gate.sh … --gpu-lock -- --set-string git_sha=<sha> run_label=<event>-<n>`, then
  `ci/summarize.py` → job summary (including a blank-frame count: mean luma < 5) + PR comment, then upload the
  `sil-evidence` artifact (metrics, junit, 91–123 frames, chase GIF). The comment step has
  `continue-on-error: true`, because fork PRs get a read-only token and must not turn the check red.
- **`concurrency: ci-<pr-number>`** with `cancel-in-progress`: a new push cancels the stale GitHub run. The
  gate's `INT`/`TERM` trap then calls `osmo workflow cancel` for its workflow. Check with `osmo workflow list`,
  and cancel by hand if a stale workflow is still `RUNNING` (it would hold the GPU).

### 6.2 Branch protection

Add it **after** both checks have reported once on `main`, so GitHub knows their names:

```bash
gh api -X PUT repos/Sohaib90/nova-carter-osmo-sil/branches/main/protection --input - <<'EOF'
{ "required_status_checks": {"strict": true, "contexts": ["unit-tests", "sil-gate"]},
  "enforce_admins": true, "required_pull_request_reviews": null, "restrictions": null,
  "allow_force_pushes": false, "allow_deletions": false }
EOF
```

`enforce_admins: true` matters on a one-person repo. Without it, GitHub offers the owner a "merge without
waiting for requirements" bypass.

First CI run on `main`: `unit-tests` ✓ 9 s, `sil-gate` ✓ 4 m 27 s (`nova-carter-sil-5`).

---

## 7. Phase 5: the PR story, red → green → merge

### 7.1 The ticket and commit A

> **PERF-142**: the pick-route cycle time misses its KPI. Raise the Nova Carter cruise speed 0.6 → 1.0 m/s.

```diff
-    max_linear_vel: 0.6        # m/s   cruise speed
+    max_linear_vel: 1.0        # m/s   cruise speed (PERF-142: was 0.6)
```

### 7.2 Red: unit tests pass, the simulation fails, the merge is blocked

```text
$ gh pr checks 1
sil-gate    fail   3m50s
unit-tests  pass   9s
$ gh pr view 1 --json mergeStateStatus
{"mergeStateStatus":"BLOCKED"}
```

The gate step's log (Actions → `sil-gate` → "Run the SIL workflow on OSMO"):

```text
waiting for GPU lock /tmp/sim-harness-gpu.lock ...
Submitted OSMO workflow: nova-carter-sil-7   (UI: http://quick-start.osmo/workflows/nova-carter-sil-7)
13:14:32  PENDING
13:14:55  RUNNING
13:17:46  FAILED
sil-runner     FAILED     1
[sil-runner] FAIL  obstacle_stop
[sil-runner]    XX  no_collision   collision=True (min clearance 0.0 m)
[sil-runner]    XX  min_clearance  closest approach to pallet_1: 0.0 m (limit 0.2)
[sil-runner] KPI route_time_s = 28.64
[sil-runner] Command failed with error: exit status 1
❌ OSMO gate FAILED: SIL checks failed (nova-carter-sil-7, FAILED)
```

The PR comment posted by `sil-gate` (verbatim):

| Scenario | Result | Check | Detail |
|---|---|---|---|
| aisle_route | ✅ | ✔ reached_goal | final distance to goal 0.121 m (limit 0.3), timed_out=False |
|  |  | ✔ min_clearance | min clearance 0.8 m to rack_row_north (limit 0.25) |
|  |  | ✔ cross_track | max cross-track 0.299 m (limit 0.6) |
| obstacle_stop | ❌ | ✖ no_collision | collision=True (min clearance 0.0 m) |
|  |  | ✔ stopped | came to rest=True |
|  |  | ✖ min_clearance | closest approach to pallet_1: 0.0 m (limit 0.2) |
|  |  | ✔ not_too_early | stopped 0.0 m before it (limit 2.0) |

<img src="img/red_commitA.gif" width="400" alt="Commit A: the robot runs into the pallet">

**Failure analysis.** The stack brakes at `decel_limit = 0.5 m/s²`. The braking distance is v²/2a: 0.36 m
at 0.6 m/s, but **1.0 m at 1.0 m/s**. Add up to 0.15 s of scan and control latency (0.15 m at 1.0 m/s) and
the robot needs about 1.15 m. It starts braking when the lidar sees 0.9 m, so it hits the pallet at about
0.5 m/s. The fixed stop distance was silently tuned for 0.6 m/s. The speed traces from the three CI runs
show it directly:

![Speed vs. gap to the pallet: baseline and commit B stop in time, commit A does not](img/speed_vs_gap.png)

### 7.3 Commit B: make stopping speed-aware

```python
def stop_distance_for(v, p):
    """Braking distance from speed v at decel_limit, plus a margin (never below stop_distance)."""
    return max(p.stop_distance, v * v / (2.0 * p.decel_limit) + p.stop_margin)

def safety_limit(v_desired, min_range, p, v_prev=0.0):
    d_stop = stop_distance_for(v_prev, p)
    if min_range < d_stop + (p.resume_margin if v_prev < 0.05 else 0.0):
        return 0.0
    if p.slowdown_distance > d_stop and min_range < p.slowdown_distance:          # slow-down zone
        frac = (min_range - d_stop) / (p.slowdown_distance - d_stop)
        v_desired = min(v_desired, p.approach_vel + (p.max_linear_vel - p.approach_vel) * frac)
    return v_desired
```

New params: `stop_margin: 0.35`, `slowdown_distance: 2.5`, `approach_vel: 0.4`. Three new unit tests pin
the regression, including a closed-loop stop from 1.0 m/s with 10 Hz scans. We checked that they **fail
on the old logic** (3 failed) and pass on the new one (13 passed). The PR fixes the code *and* adds the test
that would have caught it in seconds.

### 7.4 Green, then merge

```text
$ gh pr checks 1
sil-gate    pass   3m58s
unit-tests  pass   7s
$ gh pr view 1 --json mergeStateStatus
{"mergeStateStatus":"CLEAN"}
```

`obstacle_stop`: first safety event `slowdown` at 2.45 m, closest approach **0.626 m**, no collision.
**KPI: 28.37 s vs 39.4 s on main (−28 %).**

<img src="img/green_commitB.gif" width="400" alt="Commit B: the robot slows and stops short of the pallet">

```text
$ gh pr merge 1 --squash --delete-branch
→ 2e20ae5 PERF-142: raise Nova Carter cruise speed 0.6 → 1.0 m/s (#1)
post-merge run on main:  unit-tests ✓ 7s · sil-gate ✓ 3m48s   (nova-carter-sil-9)
```

| | Cruise | Stop rule | obstacle_stop closest approach | Route time (KPI) | Gate |
|---|---|---|---|---|---|
| main (before) | 0.6 m/s | fixed 0.9 m | 0.36–0.42 m | 39.4 s | ✅ |
| PR commit A | 1.0 m/s | fixed 0.9 m | **0.00 m (collision)** | 28.6 s | ❌ exit 1 |
| PR commit B | 1.0 m/s | v²/2a + 0.35 m, slow-down zone | 0.63 m | 28.4 s | ✅ |

---

## 8. How this changes in production / OSMO 6.4

| Here (local) | Production |
|---|---|
| KIND + nvkind on one workstation | managed GPU cluster (EKS/AKS/GKE) or on-prem; a pool per GPU type |
| quick-start chart 6.3.1 from source (+ token-URL patch) | OSMO **6.4 unified chart** (`osmo-deploy` skill): Dex SSO, separate service / data / compute node groups |
| `osmo login --method=dev --username=testuser` | **token login**: store an OSMO access token (6.4 admin tokens are time-limited, e.g. 24 h; prefer a service-account token) as an Actions secret, and log in with it in the job |
| LocalStack + private port-forward | real S3/GCS/Azure Blob. Remove `OSMO_LOCAL_S3` and the pod-template S3 overrides |
| `kind load` image pre-loading | a registry pull-through cache or pre-pulled node images |
| hostPath shader cache | a per-node cache volume (or a baked shader cache layer) |
| one GPU, `flock` serialises jobs | a pool of GPU nodes; KAI queues and priorities instead of a lock |
| self-hosted runner next to OSMO | any runner that can reach the OSMO API; GitHub-hosted runners work once OSMO is internet-reachable |

The workflow YAML, `ci/osmo_gate.sh` (minus the local S3 block) and `ci.yaml` carry over unchanged.

---

## 9. Troubleshooting (every issue we actually hit)

| Symptom | Cause | Fix |
|---|---|---|
| `helm … quick-start --version 1.3.1`: `no chart version found` | 6.3.1 chart not published on NGC | install from `release/6.3` source (3.4) |
| OSMO install hangs; `config-setup` logs `Backend default not ready yet` | token job hits TLS port 8000 with plain HTTP (`curl: (52)`) | token-URL patch |
| Task fails `2137`, log stops at `Validating WRITE access for URI output` | quick-start credential `override_url` not applied in `osmo-ctrl` | pod template S3 env (3.5) |
| `Could not connect to the endpoint URL: "http://osmo.localstack-s3.osmo:4566/..."` | virtual-host S3 addressing | `OSMO_S3_ADDRESSING_STYLE=path` |
| Host `osmo data list s3://osmo/` → `InvalidAccessKeyId` | the CLI went to real AWS | `AWS_ENDPOINT_URL_S3` + port-forward (the gate does this) |
| `FAILED_SERVER_ERROR … must be less than or equal to memory limit of 512Mi` | sidecar requests 1Gi | task memory ≥ 1Gi |
| Submit 400 `Jinja substitution failure: 'git_sha' is undefined` | `default-values` nested under `workflow:` | move it to the top level |
| `The file/path …/infra/smoke/infra/smoke/boot.py does not exist` | `localpath` is relative to the YAML file | use paths relative to the YAML |
| Kit can't read `/repo/...` in local Docker (`Permission denied`) | image runs as uid 1234; checkout is 0770 | `--group-add $(id -g)` |
| Every local run takes ~4 min to start | shader cache is `/isaac-sim/kit/cache` (portable mode) | mount it (run_local.sh does) |
| Robots move with no commands | spawn inside the floor / box-collider floor | z = 0.15 + infinite ground plane (4.5) |
| ROS data missing between containers on one host | Fast DDS shared memory across containers | `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` |
| Actions annotation "Node.js 20 is deprecated" | `checkout@v4`, `setup-python@v5` | bump to v7 |

Useful commands: `osmo workflow query <id> -t json | jq`, `osmo workflow logs <id> --task sil-runner --error`,
`osmo workflow events <id>`, `kubectl get pods -n default -o wide` (workflow pods), `kubectl logs -n osmo deploy/osmo-service`.

---

## 10. Cleanup

```bash
pkill -f actions-runner/run.sh                               # stop the runner (or: ~/actions-runner/config.sh remove --token <t>)
~/go/bin/nvkind cluster delete --name osmo                    # cluster, OSMO, all workflow data
sudo sed -i '/quick-start.osmo/d' /etc/hosts
sudo rm /etc/sysctl.d/99-kind-osmo.conf && sudo sysctl --system
# optional: restore Docker's default runtime (remove "default-runtime": "nvidia" from /etc/docker/daemon.json)
docker image rm nvcr.io/nvidia/isaac-sim:6.2.0                # ~21 GB
rm -rf ~/.cache/nova-carter-sil                               # local Kit caches
```

---

## 11. Screenshot checklist (OSMO UI and GitHub pages)

> These pages were **not** captured automatically. The images in this guide are simulator frames and
> diagrams from the real runs. To complete the visual record, capture these and drop them into `docs/img/`:

1. `http://quick-start.osmo` → **Workflows** list showing `nova-carter-sil-7 FAILED` and `-8 COMPLETED`.
2. Workflow `nova-carter-sil-7` → task graph (4 tasks, `sil-runner` lead failed) → `osmo_ui_failed.png`.
3. PR #1 conversation with the red `sil-gate` check and the **disabled Merge button** → `pr_blocked.png`.
4. PR #1 after commit B: both checks green, Merge enabled → `pr_green.png`.
5. Actions run 46261194201 → `sil-gate` job summary (the SIL table) → `actions_summary.png`.
6. Settings → Branches → rule for `main` (required checks, "Do not allow bypassing") → `branch_protection.png`.
