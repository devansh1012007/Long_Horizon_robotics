"use client";

import { useCallback, useEffect, useMemo, useRef, useState } from "react";
import {
  AlertTriangle,
  CheckCircle2,
  ChevronDown,
  CircleDot,
  FileJson,
  Play,
  RefreshCw,
  ShieldAlert,
  ShieldCheck,
  Waypoints,
} from "lucide-react";
import { toast } from "sonner";
import { robotStudioApi } from "../../lib/api";
import type {
  ManipulationTask,
  ManipulationTaskStep,
  RobotDetail,
} from "../../lib/types";

type Props = {
  robot: RobotDetail;
  connected: boolean;
  leaseSession: string | null;
  calibrationActive: boolean;
  cameraAvailable: boolean;
  jointControlAvailable: boolean;
  measuredFeedbackAvailable: boolean;
  estopInputAvailable: boolean;
  hardwareEnvironment: boolean;
  gripperAvailable: boolean;
  onAcquireLease: () => void;
};

type Confirmation =
  | { kind: "execute"; taskId: string; stepId: string }
  | { kind: "recover"; taskId: string; stepId: string; action: string }
  | null;

function statusTone(status: string) {
  if (status === "verified" || status === "completed") return "text-emerald-300 border-emerald-500/30 bg-emerald-500/10";
  if (status === "recovery_required" || status === "stale" || status === "blocked") return "text-amber-200 border-amber-500/30 bg-amber-500/10";
  if (status === "executing" || status === "running") return "text-cyan-200 border-cyan-500/30 bg-cyan-500/10";
  return "text-slate-300 border-slate-700 bg-slate-800/60";
}

function proposedActions(step: ManipulationTaskStep): string[] {
  const decision = step.last_outcome?.recovery_decision;
  if (!decision) return [];
  const actions = new Set<string>();
  for (const item of decision.feasible ?? []) {
    if (Array.isArray(item) && typeof item[0] === "string") {
      actions.add(item[0]);
    } else if (!Array.isArray(item) && typeof item.action === "string") {
      actions.add(item.action);
    }
  }
  if (decision.chosen && decision.chosen !== "escalate") actions.add(decision.chosen);
  return [...actions];
}

function examplePlan(robot: RobotDetail): string {
  const names = robot.profile.kinematics.joint_order;
  const start = names.map((name) => {
    const joint = robot.joints.find((item) => item.name === name);
    return joint?.measured ?? joint?.commanded ?? 0;
  });
  const target = start.map((value, index) => value + (index === 0 ? 0.02 : 0));
  const plan = {
    task_graph: {
      task_id: "pick-red-cube",
      goal: "Pick the red cube",
      subgoals: [{
        id: "pick-red",
        skill: "pick",
        args: { obj: "red_cube" },
        pre: ["reachable(red_cube)", "gripper_empty"],
        eff: ["holding(red_cube)"],
      }],
      depends_on: [],
      invariants: [],
    },
    step_plans: {
      "pick-red": {
        skill: "pick",
        trajectory: {
          joint_names: names,
          times: [0.0, 1.0],
          positions: [start, target],
        },
        gripper_command: { open: false },
        post_gripper_trajectory: {
          joint_names: names,
          times: [0.0, 1.0],
          positions: [target, target.map((value, index) => value + (index === 0 ? 0.02 : 0))],
        },
        expected_effect: {
          object_id: "red-0",
          predicate: "object_lifted",
          target_pose: [0.1, 0.0, 0.02, 0.0],
          lift_height_m: 0.05,
        },
        recovery_trajectories: {},
      },
    },
  };
  return JSON.stringify(plan, null, 2);
}

function StepCard({
  step,
  canExecute,
  gripperAvailable,
  busy,
  onReview,
  onRevalidate,
  onRecoverReview,
}: {
  step: ManipulationTaskStep;
  canExecute: boolean;
  gripperAvailable: boolean;
  busy: boolean;
  onReview: () => void;
  onRevalidate: () => void;
  onRecoverReview: (action: string) => void;
}) {
  const proposed = proposedActions(step);
  const decision = step.last_outcome?.recovery_decision;
  const verification = step.last_outcome?.verification;
  const diagnosis = step.last_outcome?.diagnosis;
  const invariantViolations = step.last_outcome?.invariant_violations
    ?? verification?.invariant_violations
    ?? [];
  const canRevalidate = step.status === "stale" || step.status === "recovery_required";
  const runnableRecovery = step.recovery_options.filter((action) => proposed.includes(action));
  const needsGripper = step.skill === "pick" || step.skill === "place";
  const stepCanExecute = canExecute && (!needsGripper || gripperAvailable);

  return (
    <article className="rounded-xl border border-slate-800 bg-slate-950/60 p-4">
      <div className="flex flex-wrap items-start justify-between gap-3">
        <div className="min-w-0">
          <div className="flex flex-wrap items-center gap-2">
            <span className="font-mono text-[10px] text-slate-500">{step.step_id}</span>
            <span className={`rounded-full border px-2 py-0.5 text-[9px] font-semibold uppercase tracking-wide ${statusTone(step.status)}`}>
              {step.status.replaceAll("_", " ")}
            </span>
          </div>
          <h4 className="mt-2 text-sm font-semibold text-slate-100">{step.skill}</h4>
          <p className="mt-1 text-[11px] text-slate-500">
            Dependencies: {step.dependencies.length ? step.dependencies.join(", ") : "none"} · Attempts: {step.attempts}
          </p>
          <p className="mt-1 text-[11px] text-slate-500">
            Preconditions: {step.preconditions.length ? step.preconditions.join(" · ") : "none"} 
          </p>
          <p className="mt-1 text-[11px] text-slate-500">
            Expected effects: {step.effects.length ? step.effects.join(" · ") : "not declared"}
          </p>
        </div>
        {step.status === "pending" && (
          <button
            type="button"
            onClick={onReview}
            disabled={!stepCanExecute || busy}
            className="inline-flex items-center gap-2 rounded-md bg-cyan-400 px-3 py-2 text-[11px] font-semibold text-slate-950 hover:bg-cyan-300 disabled:cursor-not-allowed disabled:opacity-40"
          >
            <Play className="h-3.5 w-3.5" /> Review step
          </button>
        )}
      </div>

      {verification && (
        <div className="mt-3 rounded-lg border border-slate-800 bg-slate-900/70 p-3">
          <div className="flex items-center gap-2 text-[10px] font-semibold uppercase tracking-wide text-slate-400">
            {verification.verified
              ? <CheckCircle2 className="h-3.5 w-3.5 text-emerald-300" />
              : <AlertTriangle className="h-3.5 w-3.5 text-amber-300" />}
            Camera outcome
          </div>
          <div className="mt-2 grid gap-2 sm:grid-cols-3">
            <div><p className="text-[9px] text-slate-600">Confidence</p><p className="font-mono text-xs text-slate-200">{verification.confidence == null ? "—" : `${(verification.confidence * 100).toFixed(1)}%`}</p></div>
            <div><p className="text-[9px] text-slate-600">Observation age</p><p className="font-mono text-xs text-slate-200">{verification.observation_age_s == null ? "—" : `${(verification.observation_age_s * 1000).toFixed(0)} ms`}</p></div>
            <div><p className="text-[9px] text-slate-600">Reason</p><p className="text-xs text-slate-200">{verification.reason ?? (verification.verified ? "expected effect confirmed" : "not verified")}</p></div>
          </div>
        </div>
      )}

      {invariantViolations.length > 0 && (
        <div className="mt-3 rounded-lg border border-rose-500/25 bg-rose-500/5 p-3">
          <div className="flex items-center gap-2 text-[10px] font-semibold uppercase tracking-wide text-rose-200">
            <ShieldAlert className="h-3.5 w-3.5" /> Task invariant broken
          </div>
          <ul className="mt-2 space-y-1">
            {invariantViolations.map((invariant) => (
              <li key={invariant} className="font-mono text-[10px] leading-relaxed text-rose-100">
                {invariant}
              </li>
            ))}
          </ul>
          <p className="mt-2 text-[10px] text-slate-500">
            Dependent steps are stale. Reobserve and revalidate before continuing.
          </p>
        </div>
      )}

      {diagnosis && (
        <div className="mt-3 rounded-lg border border-amber-500/20 bg-amber-500/5 p-3">
          <div className="flex items-center gap-2 text-[10px] font-semibold uppercase tracking-wide text-amber-200">
            <ShieldAlert className="h-3.5 w-3.5" /> Diagnosis
          </div>
          <p className="mt-1 text-xs text-slate-200">
            {diagnosis.argmax ?? "Unknown fault"}
          </p>
          {decision && (
            <p className="mt-1 text-[11px] text-slate-500">
              Recovery proposal: <span className="font-mono text-amber-100">{decision.chosen}</span>
              {decision.escalate ? " · operator escalation required" : ""}
            </p>
          )}
        </div>
      )}

      {step.last_outcome?.observation_record_id && (
        <p className="mt-2 font-mono text-[9px] text-slate-600">
          Evidence record: {step.last_outcome.observation_record_id}
        </p>
      )}

      {canRevalidate && (
        <div className="mt-3 flex flex-wrap items-center gap-2">
          <button
            type="button"
            onClick={onRevalidate}
            disabled={busy}
            className="inline-flex items-center gap-2 rounded-md border border-slate-700 px-3 py-2 text-[10px] font-semibold text-slate-200 hover:border-cyan-500/50 disabled:opacity-40"
          >
            <RefreshCw className="h-3 w-3" /> Reobserve and revalidate
          </button>
          {runnableRecovery.map((action) => (
            <button
              key={action}
              type="button"
              onClick={() => onRecoverReview(action)}
              disabled={!stepCanExecute || busy}
              className="rounded-md border border-amber-500/30 bg-amber-500/10 px-3 py-2 text-[10px] font-semibold text-amber-100 hover:bg-amber-500/15 disabled:opacity-40"
            >
              Review recovery: {action}
            </button>
          ))}
          {!runnableRecovery.length && proposed.length > 0 && (
            <p className="text-[10px] text-slate-500">
              No matching operator-authored recovery trajectory is configured. Reobserve or escalate; no automatic motion will be generated.
            </p>
          )}
        </div>
      )}
    </article>
  );
}

export function TasksWorkspace({
  robot,
  connected,
  leaseSession,
  calibrationActive,
  cameraAvailable,
  jointControlAvailable,
  measuredFeedbackAvailable,
  estopInputAvailable,
  hardwareEnvironment,
  gripperAvailable,
  onAcquireLease,
}: Props) {
  const [tasks, setTasks] = useState<ManipulationTask[]>([]);
  const [draft, setDraft] = useState("");
  const [busy, setBusy] = useState(false);
  const [loading, setLoading] = useState(false);
  const [confirmation, setConfirmation] = useState<Confirmation>(null);
  const inFlight = useRef(false);
  const robotId = robot.robot.id;

  const physicalSafetyReady = !hardwareEnvironment
    || (measuredFeedbackAvailable && estopInputAvailable);
  const canExecute = connected && Boolean(leaseSession) && calibrationActive
    && cameraAvailable && jointControlAvailable && physicalSafetyReady;
  const prerequisites: Array<[string, boolean]> = [
    ["Local robot connected", connected],
    ["Active operator control lease", Boolean(leaseSession)],
    ["Approved calibration loaded by runtime", calibrationActive],
    ["Fresh camera preview available", cameraAvailable],
    ["Joint-control capability", jointControlAvailable],
    ["Measured feedback (required on hardware)", !hardwareEnvironment || measuredFeedbackAvailable],
    ["Fresh physical e-stop input (required on hardware)", !hardwareEnvironment || estopInputAvailable],
  ];

  const refresh = useCallback(async (quiet = false) => {
    if (inFlight.current) return;
    inFlight.current = true;
    if (!quiet) setLoading(true);
    try {
      const response = await robotStudioApi.tasks(robotId);
      setTasks(response.tasks);
    } catch (error) {
      if (!quiet) toast.error(error instanceof Error ? error.message : "Task list unavailable.");
    } finally {
      inFlight.current = false;
      setLoading(false);
    }
  }, [robotId]);

  useEffect(() => {
    void refresh();
    const timer = window.setInterval(() => {
      if (document.visibilityState === "visible") void refresh(true);
    }, 4000);
    return () => window.clearInterval(timer);
  }, [refresh]);

  const example = useMemo(() => examplePlan(robot), [robot]);

  const createTask = async () => {
    try {
      const parsed = JSON.parse(draft) as {
        task_graph?: Record<string, unknown>;
        step_plans?: Record<string, Record<string, unknown>>;
      };
      if (!parsed.task_graph || !parsed.step_plans) {
        throw new Error("JSON must include task_graph and step_plans.");
      }
      setBusy(true);
      await robotStudioApi.createTask(robotId, {
        task_graph: parsed.task_graph,
        step_plans: parsed.step_plans,
      });
      setDraft("");
      toast.success("Task plan registered. No motion has been started.");
      await refresh(true);
    } catch (error) {
      toast.error(error instanceof Error ? error.message : "Task plan could not be created.");
    } finally {
      setBusy(false);
    }
  };

  const revalidate = async (taskId: string, stepId: string) => {
    setBusy(true);
    try {
      await robotStudioApi.revalidateTaskStep(robotId, taskId, stepId);
      toast.success("Fresh observation processed. Review the new step status.");
      await refresh(true);
    } catch (error) {
      toast.error(error instanceof Error ? error.message : "Revalidation failed.");
    } finally {
      setBusy(false);
    }
  };

  const confirmMotion = async () => {
    if (!confirmation || !leaseSession) return;
    setBusy(true);
    try {
      if (confirmation.kind === "execute") {
        await robotStudioApi.executeTaskStep(
          robotId, confirmation.taskId, confirmation.stepId, leaseSession,
        );
      } else {
        await robotStudioApi.recoverTaskStep(
          robotId, confirmation.taskId, confirmation.stepId, leaseSession, confirmation.action,
        );
      }
      setConfirmation(null);
      toast.success("Step request completed. Check the persisted camera outcome below.");
      await refresh(true);
    } catch (error) {
      toast.error(error instanceof Error ? error.message : "Task step was rejected.");
    } finally {
      setBusy(false);
    }
  };

  return (
    <div className="space-y-4">
      <div className="grid gap-3 lg:grid-cols-[1.3fr_0.7fr]">
        <section className="rounded-xl border border-slate-800 bg-slate-950/60 p-4">
          <div className="flex items-center justify-between gap-3">
            <div className="flex items-center gap-2">
              <Waypoints className="h-4 w-4 text-cyan-300" />
              <h3 className="text-sm font-semibold text-slate-100">Task graph intake</h3>
            </div>
            <span className="rounded-full border border-slate-700 px-2 py-1 text-[9px] font-mono uppercase text-slate-500">Plan only</span>
          </div>
          <p className="mt-2 text-xs leading-relaxed text-slate-400">
            Submit a DAG with an operator-authored approach trajectory, explicit gripper action, optional post-gripper lift trajectory, and expected camera effect per step. Creating a task does not arm the robot or start motion.
          </p>
          <textarea
            value={draft}
            onChange={(event) => setDraft(event.target.value)}
            rows={10}
            spellCheck={false}
            placeholder="Paste task_graph and step_plans JSON here..."
            className="mt-3 w-full rounded-lg border border-slate-800 bg-slate-900 p-3 font-mono text-[10px] leading-relaxed text-slate-200 outline-none focus:border-cyan-500/60"
          />
          <div className="mt-3 flex flex-wrap items-center justify-between gap-2">
            <p className="text-[10px] text-slate-500">No IK or automatic trajectory generation is performed by this workspace. Gripper support is required only for pick/place steps.</p>
            <button
              type="button"
              onClick={() => void createTask()}
              disabled={busy || !draft.trim()}
              className="inline-flex items-center gap-2 rounded-md bg-cyan-400 px-3 py-2 text-[11px] font-semibold text-slate-950 hover:bg-cyan-300 disabled:cursor-not-allowed disabled:opacity-40"
            >
              <FileJson className="h-3.5 w-3.5" /> Register task plan
            </button>
          </div>
          <details className="mt-3 rounded-lg border border-slate-800 bg-slate-900/60 p-3">
            <summary className="flex cursor-pointer items-center gap-2 text-[10px] font-semibold text-slate-400">
              <ChevronDown className="h-3 w-3" /> Show structure example (not a validated trajectory)
            </summary>
            <pre className="mt-3 max-h-64 overflow-auto whitespace-pre-wrap break-all text-[9px] leading-relaxed text-slate-500">{example}</pre>
          </details>
        </section>

        <section className="rounded-xl border border-slate-800 bg-slate-950/60 p-4">
          <div className="flex items-center gap-2">
            <ShieldCheck className="h-4 w-4 text-emerald-300" />
            <h3 className="text-sm font-semibold text-slate-100">Motion prerequisites</h3>
          </div>
          <div className="mt-3 space-y-2">
            {prerequisites.map(([label, ok]) => (
              <div key={String(label)} className="flex items-center justify-between gap-2 text-[11px]">
                <span className="text-slate-400">{label}</span>
                <span className={ok ? "text-emerald-300" : "text-amber-200"}>{ok ? "READY" : "REQUIRED"}</span>
              </div>
            ))}
          </div>
          <div className="mt-3 flex items-center justify-between gap-2 border-t border-slate-800 pt-3 text-[10px]">
            <span className="text-slate-500">Gripper capability</span>
            <span className={gripperAvailable ? "text-emerald-300" : "text-slate-500"}>
              {gripperAvailable ? "Available" : "Not configured · pick/place disabled"}
            </span>
          </div>
          {!leaseSession && (
            <button
              type="button"
              onClick={onAcquireLease}
              disabled={!connected}
              className="mt-4 w-full rounded-md border border-cyan-500/30 bg-cyan-500/10 px-3 py-2 text-[11px] font-semibold text-cyan-100 hover:bg-cyan-500/15 disabled:opacity-40"
            >
              Acquire control lease in Live Control
            </button>
          )}
          <p className="mt-3 text-[10px] leading-relaxed text-slate-500">
            Each step is checked by the local safety supervisor. Every step and recovery requires a separate explicit confirmation. Recovery proposals never execute automatically.
          </p>
        </section>
      </div>

      <section className="rounded-xl border border-slate-800 bg-slate-950/60 p-4">
        <div className="flex flex-wrap items-center justify-between gap-3">
          <div>
            <h3 className="text-sm font-semibold text-slate-100">Registered manipulation tasks</h3>
            <p className="mt-1 text-[10px] text-slate-500">{tasks.length} task(s) · state is held by this local gateway process; execution evidence is appended to the runtime ledger.</p>
          </div>
          <button
            type="button"
            onClick={() => void refresh()}
            disabled={loading}
            className="inline-flex items-center gap-2 rounded-md border border-slate-700 px-3 py-2 text-[10px] text-slate-300 hover:border-slate-500 disabled:opacity-40"
          >
            <RefreshCw className={`h-3 w-3 ${loading ? "animate-spin" : ""}`} /> Refresh
          </button>
        </div>

        {tasks.length === 0 ? (
          <div className="mt-4 rounded-lg border border-dashed border-slate-800 p-6 text-center">
            <CircleDot className="mx-auto h-5 w-5 text-slate-600" />
            <p className="mt-2 text-xs text-slate-400">No task plans are registered for this robot.</p>
            <p className="mt-1 text-[10px] text-slate-600">Create a plan above. Registration itself never moves the robot.</p>
          </div>
        ) : (
          <div className="mt-4 space-y-3">
            {tasks.map((task) => (
              <article key={task.task_id} className="rounded-xl border border-slate-800 bg-slate-900/50 p-4">
                <div className="flex flex-wrap items-start justify-between gap-3">
                  <div>
                    <p className="font-mono text-[9px] text-slate-600">{task.task_id}</p>
                    <h4 className="mt-1 text-sm font-semibold text-slate-100">{task.label}</h4>
                    <p className="mt-1 text-[10px] text-slate-500">{task.verified_steps.length} verified · {task.stale_steps.length} stale</p>
                  </div>
                  <span className={`rounded-full border px-2 py-1 text-[9px] font-semibold uppercase ${statusTone(task.status)}`}>{task.status.replaceAll("_", " ")}</span>
                </div>
                {task.invariants.length > 0 && (
                  <div className="mt-3 rounded-lg border border-slate-800 bg-slate-950/50 p-3">
                    <div className="flex items-center gap-2 text-[10px] font-semibold uppercase tracking-wide text-slate-400">
                      <ShieldCheck className="h-3.5 w-3.5 text-cyan-300" />
                      Task invariants
                    </div>
                    <div className="mt-2 flex flex-wrap gap-2">
                      {task.invariants.map((invariant) => {
                        const active = task.active_invariants.includes(invariant);
                        const violated = task.violated_invariants.includes(invariant);
                        return (
                          <span
                            key={invariant}
                            className={violated
                              ? "rounded-full border border-rose-500/40 bg-rose-500/10 px-2 py-1 text-[9px] text-rose-200"
                              : active
                                ? "rounded-full border border-emerald-500/30 bg-emerald-500/10 px-2 py-1 text-[9px] text-emerald-200"
                                : "rounded-full border border-slate-700 bg-slate-900 px-2 py-1 text-[9px] text-slate-400"}
                          >
                            {violated ? "BROKEN · " : active ? "ACTIVE · " : "PENDING · "}{invariant}
                          </span>
                        );
                      })}
                    </div>
                  </div>
                )}
                <div className="mt-3 space-y-2">
                  {task.steps.map((step) => (
                    <StepCard
                      key={step.step_id}
                      step={step}
                      canExecute={
                        canExecute && (
                          !["pick", "place"].includes(step.skill) || gripperAvailable
                        )
                      }
                      gripperAvailable={gripperAvailable}
                      busy={busy}
                      onReview={() => setConfirmation({ kind: "execute", taskId: task.task_id, stepId: step.step_id })}
                      onRevalidate={() => void revalidate(task.task_id, step.step_id)}
                      onRecoverReview={(action) => setConfirmation({ kind: "recover", taskId: task.task_id, stepId: step.step_id, action })}
                    />
                  ))}
                </div>
              </article>
            ))}
          </div>
        )}
      </section>

      {confirmation && (
        <div className="rounded-xl border border-amber-500/30 bg-amber-500/5 p-4">
          <div className="flex items-start gap-3">
            <AlertTriangle className="mt-0.5 h-4 w-4 shrink-0 text-amber-200" />
            <div className="min-w-0 flex-1">
              <h3 className="text-sm font-semibold text-amber-100">Confirm robot motion</h3>
              <p className="mt-1 text-xs leading-relaxed text-slate-300">
                {confirmation.kind === "execute"
                  ? `You are authorizing step ${confirmation.stepId} to execute its supplied joint-space trajectory.`
                  : `You are authorizing recovery action ${confirmation.action} for step ${confirmation.stepId}. The trajectory was supplied in the task plan and passed the same local safety checks.`}
                {" "}The local runtime will re-check lease ownership, measured joint state, camera freshness and the independent safety verdict.
              </p>
              <div className="mt-3 flex flex-wrap gap-2">
                <button
                  type="button"
                  onClick={() => void confirmMotion()}
                  disabled={busy || !canExecute}
                  className="rounded-md bg-amber-300 px-3 py-2 text-[11px] font-semibold text-slate-950 disabled:opacity-40"
                >
                  Confirm and execute
                </button>
                <button
                  type="button"
                  onClick={() => setConfirmation(null)}
                  disabled={busy}
                  className="rounded-md border border-slate-700 px-3 py-2 text-[11px] text-slate-300"
                >
                  Cancel
                </button>
              </div>
            </div>
          </div>
        </div>
      )}
    </div>
  );
}
