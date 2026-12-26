# RecoverGraph — Long-Horizon Robot Recovery

[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

[![CI](https://github.com/devansh1012007/Long_Horizon_robotics/actions/workflows/ci.yml/badge.svg)](https://github.com/devansh1012007/Long_Horizon_robotics/actions/workflows/ci.yml)
[![Release workflow](https://github.com/devansh1012007/Long_Horizon_robotics/actions/workflows/.github/workflows/release.yml/badge.svg)](https://github.com/devansh1012007/Long_Horizon_robotics/actions/workflows/.github/workflows/release.yml)

RecoverGraph is a research system and multi-user simulation console for **detecting, diagnosing, and recovering from failures during long-horizon robot manipulation tasks**.

When an action produces an unexpected effect, RecoverGraph evaluates whether the observed state diverged from the expected outcome, estimates the likely fault mechanism, and selects a constrained recovery action. The repository contains both the research/evaluation core and the web application used to run and inspect experiments.

## Operator console preview

Captured from the locally running RecoverGraph app after registering a disposable synthetic operator and running the built-in **96-episode kinematic demo comparison** through the Python engine. **All operator details and simulator episodes are generated for this CI screenshot only.** They are not real users, physical-robot trials, or hardware-validation results.

### Control Room — completed evaluation batch

![RecoverGraph Control Room with a completed synthetic evaluation batch](docs/screenshots/recovergraph-control-room.png)

### Leaderboard — system comparison

![RecoverGraph synthetic simulation leaderboard and system scoreboard](docs/screenshots/recovergraph-leaderboard.png)

### Episodes — persisted episode database

![RecoverGraph episode explorer populated by the synthetic evaluation](docs/screenshots/recovergraph-episodes.png)

### Operations — engine and gateway status

![RecoverGraph operations view showing the local engine and gateway](docs/screenshots/recovergraph-ops.png)


## Research question

Can a robot recover from manipulation failures more reliably by combining uncertainty-aware diagnosis with task-aware, cost-sensitive repair selection—rather than relying on retries or replanning alone?

The pipeline has three stages:

1. **Detect:** compare observed and expected action effects using Mahalanobis-based divergence detection and calibrated thresholds.
2. **Diagnose:** infer one of seven modeled fault mechanisms with Bayesian diagnosis and calibrated uncertainty.
3. **Recover:** choose a low-cost repair from affordance-filtered candidates, invalidate affected task-graph state, and enforce loop guards and an independent safety supervisor.

## Evaluation snapshot

The README's pre-registered formal test split reports 2,016 simulation episodes per system, pooled across the two evaluated backends.

| System | Episodes | Task success | Wilson 95% CI |
|---|---:|---:|---:|
| **RecoverGraph** | 2,016 | **78.8%** | 76.9–80.5% |
| Strongest listed baseline (B5) | 2,016 | 61.5% | 59.3–63.6% |
| Full replan (B3) | 2,016 | 47.3% | 45.2–49.5% |
| Verification orchestrator (B4) | 2,016 | 38.0% | 35.8–40.1% |
| Fixed retry (B2) | 2,016 | 37.4% | 35.4–39.6% |
| No recovery (B1) | 2,016 | 9.6% | 8.4–10.9% |

Additional reported simulation metrics include a 0.74% false-alarm rate on fault-free steps and 0.89–0.91 diagnosis macro-F1. Full result tables, ablations, backend comparisons, and analysis are maintained under [`recovergraph/experiments/results/`](recovergraph/experiments/results/) and [`recovergraph/docs/`](recovergraph/docs/).

**Interpretation:** these are results from the repository's formal simulation evaluation. They are not evidence of validation on physical robots, and they do not establish real-world safety or deployment readiness.

## System architecture

```mermaid
flowchart LR
    U["Operator / browser"] --> N["Next.js console"]
    N --> A["FastAPI engine"]
    A --> Q["Persistent job registry"]
    A --> W["Bounded worker pool"]
    W --> R["RecoverGraph core"]
    R --> S["Simulation backends"]
    A --> T["Live job and episode telemetry"]
    T --> N
```

### Repository map

| Path | Role |
|---|---|
| `src/`, `prisma/` | Next.js operator console, authentication, quotas, job controls, episode browser, and telemetry UI |
| `engine/` | FastAPI service, job registry, worker pool, metrics endpoint, and engine tests |
| `recovergraph/` | Detection, diagnosis, recovery, simulation backends, experiment systems, results, research documentation, and ROS 2 packages |
| `deploy/` | Dashboard container and Nginx configuration |
| `docker-compose.yml` | Multi-service local stack |
| `scripts/` | Engine smoke check and full-stack end-to-end workflow |
| `firmware/` | Reference ESP32 controller firmware (protocol skeleton, Milestone 2) |
| `apps/robot-studio/` | Dedicated Robot Studio operator application and frontend features (Milestone 4) |

## Robotics platform

The robotics platform is being built alongside the research console, without
changing the published recovery algorithms or evaluation path. The work is
tracked against the [platform spec v0.1](recovergraph/docs/specs/robotics-platform-v0.1.md)
and [ADRs 007–016](recovergraph/docs/adr/).

The separate **Robot Studio** operator workspace is available at
[`/studio`](http://localhost:3000/studio) when the local gateway and an
authorized runtime are configured. It provides account-scoped robot
inspection, camera/perception status, planar calibration, profile-derived
articulated visualization, exclusive control leases and short, safety-reviewed
joint jog requests. See the [Robot Studio setup and safety guide](apps/robot-studio/README.md).

Robot Studio does not fabricate telemetry or claim hardware validation.
Physical jog requires the local runtime's commissioning, telemetry, feedback,
camera and safety interlocks to pass. Open-loop physical control without
measured joint feedback is blocked. Tasks, autonomous execution, Cartesian
motion and gripper actuation remain planned work.

| Package | Role |
|---|---|
| `recovergraph/rg_robot/` | Adapter contracts, capability manifests, robot profiles, URDF FK/IK, trajectories, ESP32 protocol + simulation adapters |
| `recovergraph/rg_motion/` | Motion planner, skill library, grasp synthesis, trajectory validation |
| `recovergraph/rg_perception/` | USB/ESP32-CAM/RTSP capture, versioned calibration, observation persistence, geometric detection, tracking, RGB-D projection and outcome verification |
| `recovergraph/rg_runtime/` | Independent safety supervisor, control leases, execution ledger, state machine |
| `recovergraph/docs/robotics/` | [IRobots absorption plan](recovergraph/docs/robotics/irobots-absorption-plan.md) and the [ESP32 protocol](recovergraph/docs/robotics/esp32-protocol.md) |

New tests run with the existing suites: `python3 -m pytest recovergraph/tests -q`.

The camera and perception workflow, calibration approval gates, supported
camera sources and observation archive are documented in
[`recovergraph/docs/robotics/camera-perception.md`](recovergraph/docs/robotics/camera-perception.md).
The implementation milestone and CI state are tracked in
[`progress.md`](progress.md).

## Run locally

Prerequisites: Python 3.11+, Bun (or Node.js 20+), and curl.

```bash
# Install the web dependencies and generate Prisma artifacts.
make install

# Initialize the local dashboard database.
make db

# Install the engine and research-core dependencies.
pip install -r engine/requirements.txt mujoco
pip install -e "recovergraph[dev]" httpx

# Start the dashboard and engine.
make dev
```

Open [http://localhost:3000](http://localhost:3000). For the containerized stack:

```bash
docker compose up -d --build
```

See [`docs/PRODUCTION.md`](docs/PRODUCTION.md) for deployment topology, worker sizing, HTTPS, sticky-session considerations, monitoring, and the Postgres migration path. See [`docs/API.md`](docs/API.md) for the API reference.

## Reproduce the repository's checks

The project documents the following validation commands:

```bash
python3 -m pytest recovergraph/tests
python3 -m pytest engine/tests
bun run build
make smoke
bash scripts/e2e.sh
```

The current README verification snapshot records 231 research-core tests, 10 engine tests, a successful dashboard build, an engine smoke run, and a full-stack registration-to-job end-to-end run. Re-run these checks on the current commit before treating that snapshot as release evidence.

## Safety and research scope

The safety supervisor constrains actions within the modeled system and simulator. That is an important software control, but it is **not a formal guarantee of physical robot safety**. Hardware experiments are outside the stated scope of this repository. Do not connect this research implementation to physical equipment or operational workflows without an independent safety case, hardware validation, and review.

The research novelty and contribution boundaries are documented in [the specification](recovergraph/docs/spec.md) and [the literature audit](recovergraph/docs/literature_audit.md).

## Project governance

- [Contributing guidelines](CONTRIBUTING.md)
- [Security policy and private vulnerability reporting](SECURITY.md)

## License

This project is licensed under the **MIT License**. You may use, modify, distribute, and sublicense the project in accordance with the terms in [`LICENSE`](LICENSE).

Third-party dependencies, model weights, datasets, and other bundled assets may be governed by separate licenses. See their respective notices and terms.

## Repository metadata, releases, and deployment

- [GitHub About description and topic tags](.github/REPOSITORY_METADATA.md)
- [Release process](RELEASE.md) · [Changelog](CHANGELOG.md)
- [Deployment guide](DEPLOYMENT.md)
- [CI workflow](.github/workflows/)
- [Dependency update automation](.github/dependabot.yml)
