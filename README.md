# Nova Carter SIL on OSMO

A complete, runnable example of **simulation-gated CI/CD for a robot**:

- a ROS 2 Jazzy navigation stack for NVIDIA **Nova Carter** (`robot_stack/`)
- tested in **Isaac Sim 6.2 + PhysX** (`sim/`) by a software-in-the-loop judge (`tests/sil/`)
- orchestrated as one **OSMO** workflow (`osmo/nova_carter_sil.yaml`) on a GPU Kubernetes cluster
- gating every pull request through **GitHub Actions** + branch protection (`.github/workflows/ci.yaml`)

```
PR ──► GitHub Actions ──► unit-tests (cloud runner, seconds)
                     └──► sil-gate (self-hosted runner) ──► ci/osmo_gate.sh ──► OSMO ──► KAI ──► pods:
                                                    dds-discovery · isaac-sim (GPU) · robot-stack · sil-runner (lead)
                          exit code ◄── workflow status ◄── lead task exit code ◄── metrics.json / junit.xml
                          required check red/green ──► Merge button blocked / allowed
```

**Read the full walkthrough: [docs/GUIDE.md](docs/GUIDE.md).**

| Path | What |
|---|---|
| `sim/carter_sil_sim.py`, `sim/scene.yaml` | Isaac Sim headless: warehouse, 2x Nova Carter, ROS 2 bridge, raycast lidar, cameras |
| `robot_stack/carter_nav/` | `core.py` pure-Python pure pursuit + safety stop, `node.py` ROS 2 node |
| `robot_stack/config/nav_params.yaml` | the tuning the team changes |
| `tests/unit/` | fast logic tests (GitHub-hosted runner) |
| `tests/sil/` | scenarios + the SIL judge (OSMO lead task) |
| `osmo/nova_carter_sil.yaml` | the OSMO workflow (4 tasks, one group) |
| `ci/osmo_gate.sh` | submit → wait → logs → outputs → exit 0/1/2 |
| `dev/run_local.sh` | same images and entrypoints with plain Docker, for the inner dev loop |
| `infra/` | local OSMO 6.3.1 on KIND + GPU (nvkind) bootstrap, smoke tests, config overrides |

Quick start (after `infra/bootstrap.sh`):

```bash
pytest -q tests/unit                                   # seconds
dev/run_local.sh sil                                   # local SIL, ~2 min warm
OSMO_LOCAL_S3=1 ci/osmo_gate.sh osmo/nova_carter_sil.yaml --lead sil-runner --out sil-out --gpu-lock
```
