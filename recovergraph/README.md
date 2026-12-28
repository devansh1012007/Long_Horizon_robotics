# RecoverGraph

Causal, uncertainty-aware recovery for long-horizon robot manipulation —
**milestone 1 implementation** of the [RecoverGraph spec](docs/spec.md)
(v0.1). When a manipulation action diverges from its expected effect, the
system localizes *which action and cause* produced the divergence, marks
*which downstream task assumptions are corrupted*, and selects the
*lowest-cost safe recovery* — with an independent safety supervisor and a
verified state update.

> **Honesty constraint (spec 1, 14):** the novelty claim is a proposed
> research wedge, not an established result. No novelty claim is made until
> the [literature audit](docs/literature_audit.md) is complete. Smoke-run
> numbers below are reduced-N sanity checks, **not** the pre-registered test
> results (see [pre-registration](docs/pre_registration.md)).

## What is implemented (milestone 1)

| Spec element | Where | State |
|---|---|---|
| Divergence detection (6.2) | `rg_core/divergence.py` | Mahalanobis D, chi2 thresholds (stdlib impl, scipy-verified), Bonferroni per step; FA < 2% on fault-free steps measured 0.7% |
| Bayes diagnosis + probes (6.3) | `rg_core/diagnosis.py` | Likelihood table verbatim from spec (test-guarded), skill priors, entropy/top-2-gate, information-gain probes |
| Recovery optimization (6.4-6.6) | `rg_core/recovery.py` | Affordances, cost model (alpha/beta/gamma/delta/epsilon), loop guard, Section 9 escalation reports |
| Dependency invalidation (6.5) | `rg_core/task_graph.py` | Carried-variable DAG traversal, conservative fixpoint, invariant checks |
| Verified state update (6.7) | `rgsim/pipeline.py` | camera-only confidence = chi2_sf(D_tol, k) >= 0.9, one re-observe, then divergence handling |
| Independent safety supervisor (6.8) | `rg_core/safety.py` + ROS node | workspace/speed/collision-margin vetoes; vetoed motions never execute; unsafe executions = 0 by construction and test |
| Fault injection (10.1) | `rgsim/fault_injector.py` | 7 mechanisms, seeded + stratified, skill-compatibility, labels follow injected mechanism |
| Systems B1-B5, RG, A1-A5 (10.3-10.4) | `systems/` | B4 = LADDER-style verification orchestrator (per spec description); A5 loader falls back honestly if no learned artifact |
| Statistics (10.6) | `experiments/stats.py` | paired bootstrap 10k, McNemar exact, Wilcoxon, Holm-Bonferroni, Wilson CIs |
| Episode DB (5.5) | `rg_core/episode_db.py` | SQLite: episodes/events/ledger/diagnoses/recoveries |
| ROS 2 Jazzy scaffold (7) | `ros2_ws/src/` | 6 packages, 21 typed interfaces, nodes wrapping rg_core, bringup launch; **runs on your machine** (`docker/Dockerfile.ros`), validated structurally here |

**Completed since milestone 1 (later phases of the same spec):** MuJoCo contact
sim behind an interface-preserving backend factory (`rgsim/backends.py`, ADR-001),
frozen-parameter calibration + pre-registered formal evaluation on both backends
(`scripts/calibrate.py`, `scripts/formal_eval.py`), LADDER-aligned external-validity
study (`scripts/ladder_study.py`), learned-likelihood artifact with honest fallback
(`rg_core/learning.py`, A5), G2/G3 quality gates, and the multi-user production
dashboard + engine service living at the repository root (see the root README).
**Still out of scope:** human study (Phase 7), hardware (ADR-006).

## Quickstart

```bash
pip install -e ".[dev]"
python -m pytest tests                    # 231 tests
python scripts/demo.py                    # 4-scenario demo + escalation JSON
python scripts/check_ros_scaffold.py      # structural ROS validation

# smoke batch (10 systems x 4 horizons x 3 conditions x 12 seeds = 1440 eps, ~5 s)
python -m experiments.run_episodes --systems B1 B2 B3 B4 B5 RG A1 A2 A3 A4 \
    --horizons 1 2 3 5 --conditions single none compound --episodes 12 \
    --out experiments/results/smoke
python -m experiments.analysis --results experiments/results/smoke
```

### ROS 2 (on a machine with ROS 2 Jazzy, or via Docker)

```bash
docker build -f docker/Dockerfile.ros -t recovergraph-ros .
docker run --rm -it recovergraph-ros        # brings up all nodes
# or locally:
. /opt/ros/jazzy/setup.sh && cd ros2_ws && colcon build && \
  . install/setup.sh && ros2 launch rg_sim bringup.launch.py
```

## Repository map (spec 13, milestone-1 realisation)

```
rg_core/      pure-Python algorithms: types, task graph, forward models,
              divergence, diagnosis+probes, recovery optimizer, safety, DB,
              learning (A5 artifact)
rgsim/        world (kinematic), mujoco_world (physics), backends.py factory,
              skills, noise, 7-fault injector, pipeline
rg_robot/     robotics platform: adapter contracts + capability manifests,
              robot profiles, URDF FK/IK, trajectories, ESP32 protocol
              and simulation adapters (spec ADR-007..010)
rg_motion/    motion planner, skill library, grasp synthesis, validation
rg_perception/ camera sources, calibration, detection, tracking, outcome
              verification (ADR-011)
rg_runtime/   independent articulated safety supervisor, control leases,
              execution ledger, safety state machine (ADR-009, 013)
systems/      B1-B5, RG, ablations A1-A6 (registry)
experiments/  batch runner, statistics, analysis, plots, results/
tests/        346 unit/integration tests (divergence + Bayes tests written
              FIRST, per spec 17.5; + robotics-platform suites for
              rg_robot/rg_motion/rg_perception/rg_runtime, spec 17.1)
ros2_ws/src/  rg_msgs + rg_task + rg_exec + rg_perception + rg_recovery + rg_sim
scripts/      demo, formal_eval, calibrate, ladder_study, g2_gate, ros_e2e, ...
docker/       Dockerfile.core, Dockerfile.ros, docker-compose.yml
docs/         spec.md (committed verbatim), pre_registration.md, adr/,
              literature_audit.md, paper_draft.md
```

## Milestone-1 smoke results (reduced N; NOT the test set)

From `experiments/results/smoke/summary.md` (1,440 episodes, paired seeds):

- RG vs B1/B2/B3/B4: **+0.73 / +0.31 / +0.33 / +0.38** success (paired
  bootstrap CIs exclude 0; McNemar p <= 1.5e-3).
- RG vs B5: +0.04 (CI touches 0) — the classic threshold pipeline is a strong
  baseline; RG's edge shows on compound faults (8/12 vs 7/12) and in
  diagnosis/calibration/regret, which B5 does not provide.
- Diagnosis accuracy **1.00** on 246 scored manifesting episodes (smoke seeds);
  false-alarm rate **0.7%** (< 2% target); mean recovery regret 1.64 cost units.
- Ablation deltas at this N are small (A1 +0.08 n.s.) — the full pre-registered
  suite (>= 30 episodes/cell) is required before any claim.

Known simplifications (documented in code): naive-Bayes likelihoods are the
hand-set spec tables; recovery macro costs are profiled nominal values;
`stale_dependency` faults are excluded from diagnosis scoring; escalations
are rare under milestone-1 parameters (the demo forces the loop-guard
exhaustion to exercise the Section 9 path).

## Reproducibility

Every episode is a function of `(system, seed, task template, condition)`:
same seed -> identical metrics (enforced by `tests/test_pipeline_smoke.py::TestDeterminism`).
Runs write `run_meta.json` (config + wall time) next to `results.csv` and the
SQLite DB. CI (`.github/workflows/ci.yml`) runs the unit suite, the ROS
scaffold check, and a 20-episode smoke batch on every push.

## Milestone mapping to spec Section 17 ("first 7 days")

| Step | Status |
|---|---|
| 1. Repo + Docker + ROS 2 Jazzy env; spec committed under docs/ | done (`docker/`, `docs/spec.md`) |
| 2. Clone LADDER, task format + adapter interface | **open** — Phase 0 gate; B4 implements the spec's description of a verification orchestrator as a stand-in |
| 3. Literature-audit table skeleton + first 15 papers | done via web search (`docs/literature_audit.md`) — LADDER verification status recorded honestly there |
| 4. rg_msgs (TaskGraph, LedgerEntry, BeliefState, Posterior, RecoveryDecision) | done (`ros2_ws/src/rg_msgs/`) |
| 5. rg_core unit tests for divergence statistic + Bayes update BEFORE implementation | done (tests-first, red→green) |
| 6. Pre-registration document | done (`docs/pre_registration.md`) |


## Program completion (M2-M7, 2026-11-18)

All six stages of the full-application plan completed; 242-test suite green.

- **M2 Phase 0 gate (G1)**: LADDER audited (`docs/LADDER_ADAPTER.md`,
  fallback + structural adoption); ADR-001 **Accepted** (MuJoCo 4.1 CPU-only);
  tuning frozen (`configs/tuning_freeze_v1.json`, tag `v1.0.0-m1`).
- **M3 physics backend (G2 PASS)**: `rgsim/mujoco_world.py` +
  `mujoco_skills.py` behind the same interface; 7 mechanisms relocated to
  contact level; fault-free 1.00 / FA 0.74% / detection 0.985
  manifest-conditioned; safety adversarial tests at contact level.
- **M4 ROS 2 end-to-end**: in-process rclpy/rg_msgs bus shim
  (`ros2_ws/shim/`); six packages wired (scripts/ros_e2e.py); 100-episode
  reconciliation vs the in-process harness; bag replay determinism 6/6;
  safety veto on the live message flow; decision-path latency p95 0.41 ms.
- **M5 learning + calibration (G3 PASS)**: `rg_core/learning.py` episode-DB
  fitting with selection-bias fixes; learned artifact v1
  (`configs/learned_artifact_v1.json`); validation tuning frozen
  (`configs/tuning_v2.json`: alpha 0.002, delta 40); macro-F1 0.893 / ECE
  0.062 on validation (calibrated).
- **M6 formal pre-registered evaluation (4/5 criteria)**: test split touched
  once on frozen tag `v1.4.0-m6-freeze`; 30,240 rows on both backends;
  RG 0.788 vs B5 0.615 / B3 0.473 / B2 0.374 (all paired CIs exclude 0,
  including +0.173 over B5); H2 slope CIs exclude zero; zero unsafe; A1 drop
  +0.168 (Holm p~0); criterion 3 (extra actions <= B2) FAILED honestly.
  Archive: `experiments/results/formal/` (go_no_go.json, tables.md,
  archive.json, figures).
- **M7**: paper draft `docs/paper_draft.md`; LADDER-aligned external
  validity (`scripts/ladder_study.py`); this package.

Gates: G1 PASS, G2 PASS, G3 PASS, G4 4-of-5 (criterion 3 failed as
measured; the pre-registered fallback for *vanishing gains* does not apply).


## Robotics platform: Milestone 1 articulated simulation

The robotics-platform work is additive to the research pipeline described
above. Platform Milestone 1 now includes a profile-driven articulated MuJoCo
preview under rgsim/articulated/. It does not replace the mocap-hand
research backend or change the archived experiment results.

Install the optional simulator dependency:

    pip install -e ".[dev,simulation]"

Load the bundled six-axis arm. The URDF path is resolved relative to the
profile YAML file:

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

Frames expose profile-ordered joint positions and velocities, link world
transforms, tool pose, simulation time and the mujoco_simulation
environment label. Link geometry is currently approximated with capsules
inferred from URDF joint offsets; URDF meshes and calibrated collision
geometry are not imported yet. The preview is not a physical-robot model or
a safety certification.

The next platform milestones remain separate: Milestone 2 (local runtime
and ESP32 bring-up), Milestone 3 (real camera capture and calibration),
Milestone 4 (Robot Studio frontend and visual viewer), Milestone 5
(end-to-end manipulation) and Milestone 6 (second-arm compatibility).


## Execution ledger verification and read-only replay

Newly appended runtime JSONL records use a SHA-256 hash chain. Verify a ledger
without opening a robot adapter or issuing commands:

    recovergraph-ledger verify recovergraph-execution.jsonl --expected-chain-tip SHA256_TIP
    recovergraph-ledger replay recovergraph-execution.jsonl --execution-id EXECUTION_ID

Replay is a chronological, read-only inspection of recorded events. It does
not re-run trajectories or connect to hardware. Exit code 0 means the file is
sealed and verified (or empty), 2 means readable legacy rows are present but
are not cryptographically sealed, and 1 means the file is invalid or cannot be
read. Existing legacy JSONL remains readable. New writes use integrity version 2,
whose rolling digest commits to the entire raw legacy prefix. The verifier
also reads both version-1 draft layouts that appeared on the unmerged M7
branch. Legacy data is still explicitly reported as unsealed.

The hash chain detects modified rows, deletion or reordering within a sealed
chain, and partial final-line truncation. Without an independently stored
expected tip, deleting complete trailing rows leaves a valid prefix and cannot
be detected. Supply a previously exported tip with --expected-chain-tip to
detect that case. This is not a digital signature or remote trust anchor: an
attacker able to rewrite the entire file can construct a new chain. Keep the
expected tip in an independently controlled system for external tamper
evidence.


## Signed execution-ledger checkpoints (M8)

M8 adds optional Ed25519 signatures over an exact, fully sealed ledger
snapshot. Generate keys outside the repository, then create and verify a
checkpoint:

    recovergraph-ledger checkpoint create execution.jsonl --private-key ledger-signing-private.pem --output execution.checkpoint.json
    recovergraph-ledger checkpoint verify execution.jsonl --checkpoint execution.checkpoint.json --public-key ledger-signing-public.pem

Install the signing dependency with
\`pip install -e "recovergraph[audit-signing]"\`. A checkpoint binds the ledger
chain tip and row count. Keep the checkpoint and public key independently from
the ledger host; storing all three together provides no protection against
replacement by the same attacker. See
[the M8 security and operations guide](docs/robotics/signed-ledger-checkpoints.md)
for key custody and trust boundaries.


## Crash-safe Robot Studio task persistence (M9)

When a per-robot execution ledger path is configured, Robot Studio now uses a
separate SQLite task journal for task definitions, state snapshots and
revisioned transition events. The journal is not a motion queue: after a
process restart, in-flight steps are marked \`recovery_required\` and
previously verified effects in unfinished tasks become \`stale\`. Operators
must obtain fresh camera/robot observations and explicitly revalidate before
continuing. No task is automatically resumed. See
[the M9 persistence and recovery design](docs/robotics/crash-safe-task-persistence.md).


## Exclusive local hardware runtime ownership (M10)

Hardware runtimes acquire a non-blocking OS advisory lock keyed by robot ID
before opening the adapter. A second process using the same robot lock path is
rejected before its adapter's \`connect()\` is called. The lock remains held for
the adapter session and is released only after successful teardown. If
disconnect cannot be confirmed, the lock is retained and diagnostics expose
the owner metadata.

On Linux, the default lock is under \`$XDG_RUNTIME_DIR/recovergraph/robot-locks\`
or a per-user directory below the system temporary directory. Run hardware
runtime processes under one dedicated service account, or provide the same
explicit \`instance_lock_path\` to every cooperating process. The lock is a
same-host process-coordination mechanism, not a distributed lock, a hardware
safety interlock, or a replacement for the physical emergency stop. Direct
controller access by a program that ignores the lock is outside its scope.



## Link-level self-collision review (M11)

The articulated safety supervisor can inspect URDF link collision primitives
over a densified trajectory. Sphere, cylinder and box primitives are currently
checked using conservative enclosing spheres; directly adjacent links are
excluded from self-collision pairs. Resolved STL/OBJ assets use vertex-derived
enclosing spheres; unresolved mesh geometry and trajectories that exceed the
bounded sampling budget are rejected. A model with no collision geometry is blocked by default; the
explicit legacy-fixture opt-out leaves a visible `not_evaluated` warning and
is not suitable for physical motion.

This is a conservative software check, not mesh-accurate collision detection,
continuous-time proof or safety-rated robot protection. See
[the M11 collision geometry and verification boundary](docs/robotics/self-collision.md).



## Link-volume scene clearance (M12)

The safety supervisor now checks each URDF link collision volume against
spherical scene obstacles along the sampled trajectory, instead of measuring
only joint-frame points. The current geometry model uses conservative enclosing spheres for
URDF primitives and resolved STL/OBJ meshes. Missing, incomplete or unresolved
mesh geometry and malformed obstacle records block motion. The currently held
object remains excluded from external-obstacle checks. See
[the M12 scene-clearance boundary](docs/robotics/scene-clearance.md) and
[the M13 mesh-resource boundary](docs/robotics/mesh-collision.md).


## URDF mesh collision assets (M13)

URDF collision meshes can be loaded from local STL and OBJ assets. Relative
paths from a URDF file stay beneath that file's directory; XML strings require
an explicit mesh root, and ROS-style `package://` URIs require an explicit
package allow-list. Resolved files are checked for path traversal and symlink
escapes and are bounded by file-size, vertex and face limits. Network mesh
fetching is not supported.

The loader applies URDF scale and computes a conservative sphere around the
mesh's actual vertices, including an off-origin proxy centre transformed by
the collision origin. This is not triangle-accurate collision detection; long
and concave components may be conservatively rejected. See
[the M13 mesh-resource and collision boundary](docs/robotics/mesh-collision.md).
