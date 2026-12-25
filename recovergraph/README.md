# RecoverGraph

Causal, uncertainty-aware recovery for long-horizon robot manipulation —
**research milestone 1 implementation** of the RecoverGraph research spec
(v0.1). When a manipulation action diverges from its expected effect, the
system localizes which action and cause produced the divergence, marks which
downstream task assumptions are corrupted, and selects the lowest-cost safe
recovery — with an independent safety supervisor and a verified state update.

> Honesty constraint (research spec 1, 14): the novelty claim is a proposed
> research wedge, not an established result. Smoke-run numbers below are reduced-N
> sanity checks, not the pre-registered test results (see pre-registration).

## What is implemented (research pipeline)

| Spec element | Where | State |
|---|---|---|
| Divergence detection (6.2) | rg_core/divergence.py | Mahalanobis D, chi2 thresholds, Bonferroni per step; FA < 2% on fault-free steps measured 0.7% |
| Bayes diagnosis + probes (6.3) | rg_core/diagnosis.py | Likelihood table, skill priors, entropy/top-2-gate, information-gain probes |
| Recovery optimization (6.4-6.6) | rg_core/recovery.py | Affordances, cost model, loop guard, escalation reports |
| Dependency invalidation (6.5) | rg_core/task_graph.py | Carried-variable DAG traversal, conservative fixpoint, invariant checks |
| Verified state update (6.7) | rgsim/pipeline.py | Camera-only confidence gate and divergence handling |
| Independent research safety supervisor (6.8) | rg_core/safety.py + ROS node | Workspace/speed/collision-margin vetoes for the research end-effector model |
| Fault injection (10.1) | rgsim/fault_injector.py | Seeded mechanisms, stratified labels |
| Systems B1-B5, RG, ablations | systems/ | Reproducible baseline and ablation implementations |
| Statistics (10.6) | experiments/stats.py | Paired bootstrap, McNemar, Wilcoxon, Holm-Bonferroni, Wilson CIs |
| Episode DB (5.5) | rg_core/episode_db.py | SQLite episode/event/ledger/diagnosis/recovery records |

## Robotics platform progress

The hardware-agnostic platform is additive to the research pipeline. The
current implementation status is tracked in the repository-root progress.md.

| Platform milestone | Scope | Status |
|---|---|---|
| 0 | Interfaces, profiles, capability manifests, safety/runtime boundaries | Implemented (ADRs 007-016) |
| 1 | URDF-driven articulated simulation, joint-state animation frames | Implemented in rgsim.articulated; mesh fidelity remains limited to generated capsules |
| 2 | Local runtime and ESP32 physical integration | Deferred; firmware is a reference skeleton |
| 3 | Camera capture/calibration wizard and real observations | Deferred |
| 4 | Dedicated Robot Studio frontend and 3D viewer | Deferred |
| 5 | Physical/simulated end-to-end manipulation | Deferred |
| 6 | Second-arm and vendor adapter conformance validation | Deferred |

### Articulated simulation quickstart

Install the research development and simulation extras:

    pip install -e ".[dev,simulation]"

Load the bundled six-axis reference arm. The profile resolves its URDF path
relative to the YAML file:

    from rgsim.articulated import ArticulatedRobotWorld

    world = ArticulatedRobotWorld.from_profile_file(
        "rg_robot/profiles/examples/desktop_arm_001.yaml"
    )
    frame = world.frame()
    world.move_to_joint_positions(
        {name: 0.1 for name in world.joint_order},
        duration_s=0.5,
    )
    animated_frame = world.frame()

Frames contain profile-ordered joint positions/velocities, per-link world
transforms, tool pose, simulation time and an explicit
mujoco_simulation environment label. Generated links are capsule
approximations inferred from URDF joint offsets. This is not a physical
robot model or a certified collision model, and the articulated simulator
does not replace the independent safety supervisor.

## Research quickstart

    pip install -e ".[dev]"
    python -m pytest tests
    python scripts/demo.py
    python scripts/check_ros_scaffold.py

For the physics-based recovery benchmark, install MuJoCo and run the
existing backend tests. The articulated platform simulator is separate
from the mocap-hand recovery benchmark so formal research results remain
reproducible.

## Repository map

rg_core/ contains the recovery algorithms; rgsim/ contains the research
simulators, fault injection and episode runner; rgsim/articulated/ contains
the profile-driven articulated MuJoCo platform simulator; rg_robot/
contains adapters, profiles, URDF kinematics and trajectories;
rg_motion/, rg_perception/ and rg_runtime/ contain the robotics
platform subsystems; ros2_ws/src/ contains ROS 2 message definitions and
node scaffolding; experiments/ contains reproducible runs and analysis.

## Research evidence and safety boundary

Formal results in experiments/results/ are simulation evidence for the
research pipeline, not physical robot trials. Safety checks in this
repository are software controls for their modeled environments. They are
not proof of physical robot safety. Do not connect this research
implementation to physical equipment without a separately validated
hardware integration and safety case.
