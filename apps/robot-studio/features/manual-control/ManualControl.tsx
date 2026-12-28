"use client";

import { useCallback, useEffect, useRef, useState } from "react";
import { LockKeyhole, PauseCircle, PlayCircle, ShieldCheck, Square, Zap } from "lucide-react";
import type { RobotDetail } from "../../lib/types";

type Props = {
  robot: RobotDetail | null;
  sessionId: string | null;
  leaseLoading?: boolean;
  actionLoading?: boolean;
  onAcquireLease: () => Promise<void>;
  onReleaseLease: () => Promise<void>;
  onArm: () => Promise<void>;
  onJogStep: (joint: string, direction: -1 | 1) => Promise<boolean>;
  onStop: () => Promise<void>;
};

export function ManualControl({
  robot,
  sessionId,
  leaseLoading = false,
  actionLoading = false,
  onAcquireLease,
  onReleaseLease,
  onArm,
  onJogStep,
  onStop,
}: Props) {
  const [armingAcknowledged, setArmingAcknowledged] = useState(false);
  const [joggingJoint, setJoggingJoint] = useState<string | null>(null);
  const activeRef = useRef(false);
  const mountedRef = useRef(true);
  const stopRequestRef = useRef<Promise<void> | null>(null);

  const lease = robot?.lease;
  const connected = Boolean(robot?.diagnostics.connected);
  const emergencyStop = Boolean(robot?.state?.emergency_stop);
  const faulted = Boolean(robot?.state?.fault_active || robot?.diagnostics.fault_active);
  const feedback = Boolean(robot?.capabilities?.joint_feedback);
  const hardwareEnvironment = robot?.diagnostics.environment === "hardware";
  const hardwareWithoutFeedback = hardwareEnvironment && !feedback;
  const hardwareWithoutEstop = hardwareEnvironment
    && !robot?.capabilities?.emergency_stop_input;
  const jointControlUnavailable = !robot?.capabilities?.joint_control;
  const canJog = Boolean(
    robot &&
    sessionId &&
    robot.manual_control.armed &&
    connected &&
    !emergencyStop &&
    !faulted &&
    !hardwareWithoutFeedback &&
    !hardwareWithoutEstop &&
    !jointControlUnavailable &&
    robot.capabilities?.joint_control,
  );

  const stopJog = useCallback(async () => {
    const wasActive = activeRef.current;
    activeRef.current = false;
    setJoggingJoint(null);
    if (!wasActive) return stopRequestRef.current ?? Promise.resolve();
    const request = onStop().catch(() => undefined);
    stopRequestRef.current = request;
    await request;
    stopRequestRef.current = null;
  }, [onStop]);

  useEffect(() => {
    mountedRef.current = true;
    const onBlur = () => void stopJog();
    const onVisibility = () => {
      if (document.visibilityState !== "visible") void stopJog();
    };
    window.addEventListener("blur", onBlur);
    document.addEventListener("visibilitychange", onVisibility);
    return () => {
      mountedRef.current = false;
      window.removeEventListener("blur", onBlur);
      document.removeEventListener("visibilitychange", onVisibility);
      const wasActive = activeRef.current;
      activeRef.current = false;
      if (wasActive) void onStop().catch(() => undefined);
    };
  }, [onStop, stopJog]);

  const beginJog = useCallback((joint: string, direction: -1 | 1) => {
    if (!canJog || activeRef.current) return;
    activeRef.current = true;
    setJoggingJoint(joint);

    const run = async () => {
      while (activeRef.current && mountedRef.current) {
        const accepted = await onJogStep(joint, direction);
        if (!accepted) {
          activeRef.current = false;
          if (mountedRef.current) setJoggingJoint(null);
          break;
        }
        if (!activeRef.current) break;
        // Short bounded motion slices are issued one at a time. Releasing
        // the pointer stops the loop and sends a software-stop request.
        await new Promise((resolve) => window.setTimeout(resolve, 160));
      }
    };
    void run();
  }, [canJog, onJogStep]);

  useEffect(() => {
    if (!sessionId || !canJog) void stopJog();
  }, [sessionId, canJog, stopJog]);

  return (
    <section className="rounded-xl border border-slate-700/70 bg-[#101c22]">
      <div className="flex flex-wrap items-center justify-between gap-3 border-b border-slate-700/70 px-4 py-3">
        <div>
          <h2 className="text-sm font-semibold text-slate-100">Joint-space manual control</h2>
          <p className="mt-0.5 text-[11px] text-slate-500">Hold a direction to request bounded jog slices · radians</p>
        </div>
        <span className={sessionId
          ? "rounded-md border border-cyan-500/30 bg-cyan-500/10 px-2 py-1 font-mono text-[10px] text-cyan-200"
          : "rounded-md border border-slate-700 bg-slate-800/60 px-2 py-1 font-mono text-[10px] text-slate-500"
        }>
          {sessionId ? "CONTROL LEASE ACTIVE" : "OBSERVE ONLY"}
        </span>
      </div>

      {!robot ? (
        <div className="px-4 py-8 text-sm text-slate-500">Select a registered robot to inspect its controls.</div>
      ) : (
        <div className="space-y-4 p-4">
          <div className="flex flex-wrap items-center justify-between gap-3 rounded-lg border border-slate-700/70 bg-[#0b151a] p-3">
            <div className="min-w-0">
              <div className="flex items-center gap-2 text-xs font-medium text-slate-200">
                {sessionId ? <ShieldCheck className="h-4 w-4 text-cyan-300" /> : <LockKeyhole className="h-4 w-4 text-slate-500" />}
                {sessionId ? "Single-operator lease held by this session" : lease ? "Another operator holds the lease" : "No operator control lease"}
              </div>
              <p className="mt-1 text-[11px] text-slate-500">
                {lease
                  ? `Expires ${new Date(lease.expires_at * 1000).toLocaleTimeString()}`
                  : "Observers can inspect status and camera without a lease."}
              </p>
            </div>
            {sessionId ? (
              <button
                type="button"
                onClick={() => void onReleaseLease()}
                disabled={leaseLoading || actionLoading}
                className="rounded-md border border-slate-600 px-3 py-2 text-xs text-slate-300 hover:border-slate-400 disabled:opacity-40"
              >
                Release lease
              </button>
            ) : (
              <button
                type="button"
                onClick={() => void onAcquireLease()}
                disabled={!connected || Boolean(lease) || leaseLoading || actionLoading}
                className="rounded-md bg-cyan-500 px-3 py-2 text-xs font-semibold text-slate-950 hover:bg-cyan-300 disabled:cursor-not-allowed disabled:opacity-40"
              >
                {leaseLoading ? "Requesting…" : "Request control"}
              </button>
            )}
          </div>

          {sessionId && !robot.manual_control.armed && (
            <div className="rounded-lg border border-amber-500/25 bg-amber-500/5 p-3">
              <label className="flex items-start gap-2 text-xs leading-relaxed text-amber-100/90">
                <input
                  type="checkbox"
                  checked={armingAcknowledged}
                  onChange={(event) => setArmingAcknowledged(event.target.checked)}
                  className="mt-0.5 accent-cyan-400"
                />
                I have checked the robot's workspace, confirmed that a physical emergency-stop is accessible where required, and understand this enables manual motion requests.
              </label>
              <button
                type="button"
                onClick={async () => {
                  await onArm();
                  setArmingAcknowledged(false);
                }}
                disabled={!armingAcknowledged || actionLoading || !connected
                  || emergencyStop || faulted || hardwareWithoutFeedback
                  || hardwareWithoutEstop || jointControlUnavailable}
                className="mt-3 inline-flex items-center gap-2 rounded-md bg-amber-400 px-3 py-2 text-xs font-semibold text-slate-950 hover:bg-amber-300 disabled:cursor-not-allowed disabled:opacity-35"
              >
                <PlayCircle className="h-3.5 w-3.5" /> Arm manual control
              </button>
            </div>
          )}

          {hardwareWithoutFeedback && (
            <div className="rounded-lg border border-amber-500/30 bg-amber-500/5 p-3 text-xs leading-relaxed text-amber-100">
              This hardware adapter does not declare measured joint feedback. Physical jog is disabled rather than treating commanded servo angles as the robot's actual pose.
            </div>
          )}

          {hardwareWithoutEstop && (
            <div className="rounded-lg border border-amber-500/30 bg-amber-500/5 p-3 text-xs leading-relaxed text-amber-100">
              This hardware adapter does not report a fresh, configured physical e-stop input. Arming and jog are disabled until the local safety input is integrated and reporting.
            </div>
          )}

          {jointControlUnavailable && (
            <div className="rounded-lg border border-amber-500/30 bg-amber-500/5 p-3 text-xs leading-relaxed text-amber-100">
              This adapter does not declare joint-control capability. Manual joint motion is unavailable; no command will be emulated through another interface.
            </div>
          )}

          {emergencyStop && (
            <div className="rounded-lg border border-rose-500/40 bg-rose-500/10 p-3 text-xs text-rose-200">
              Physical emergency stop is asserted. Do not attempt a remote reset. Inspect the physical circuit and use the locally approved reset procedure.
            </div>
          )}

          <div className="space-y-2">
            {robot.joints.map((joint) => {
              const value = feedback ? joint.measured : joint.commanded;
              const range = joint.lower !== null && joint.upper !== null
                ? joint.upper - joint.lower : 0;
              const percent = value !== null && range > 0 && joint.lower !== null
                ? Math.max(0, Math.min(100, ((value - joint.lower) / range) * 100))
                : 0;
              return (
                <div key={joint.name} className="grid grid-cols-[minmax(0,1fr)_auto] gap-3 rounded-lg border border-slate-800 bg-[#0b151a] p-3 sm:grid-cols-[minmax(0,1fr)_auto_auto] sm:items-center">
                  <div className="min-w-0">
                    <div className="flex items-center justify-between gap-2">
                      <span className="truncate text-xs font-medium text-slate-200">{joint.name}</span>
                      <span className="font-mono text-xs tabular-nums text-slate-300">
                        {value === null ? "—" : value.toFixed(3)} rad
                      </span>
                    </div>
                    <div className="mt-2 h-1.5 overflow-hidden rounded-full bg-slate-800">
                      <div className="h-full rounded-full bg-cyan-400" style={{ width: `${percent}%` }} />
                    </div>
                    <div className="mt-1 flex justify-between font-mono text-[10px] text-slate-600">
                      <span>{joint.lower === null ? "min —" : `min ${joint.lower.toFixed(2)}`}</span>
                      <span>{joint.upper === null ? "max —" : `max ${joint.upper.toFixed(2)}`}</span>
                    </div>
                  </div>
                  <div className="col-span-2 flex items-center justify-between gap-2 sm:col-span-1">
                    <button
                      type="button"
                      aria-label={`Jog ${joint.name} negative`}
                      disabled={!canJog || actionLoading}
                      onPointerDown={(event) => {
                        event.preventDefault();
                        event.currentTarget.setPointerCapture(event.pointerId);
                        beginJog(joint.name, -1);
                      }}
                      onPointerUp={() => void stopJog()}
                      onPointerCancel={() => void stopJog()}
                      onLostPointerCapture={() => void stopJog()}
                      onKeyDown={(event) => {
                        if (event.key === " " || event.key === "Enter") {
                          event.preventDefault();
                          beginJog(joint.name, -1);
                        }
                      }}
                      onKeyUp={(event) => {
                        if (event.key === " " || event.key === "Enter") {
                          event.preventDefault();
                          void stopJog();
                        }
                      }}
                      onBlur={() => void stopJog()}
                      className="h-9 w-12 touch-none rounded-md border border-slate-600 bg-slate-800 text-lg text-slate-200 hover:border-cyan-500 hover:text-cyan-200 focus-visible:outline focus-visible:outline-2 focus-visible:outline-cyan-300 disabled:cursor-not-allowed disabled:opacity-30"
                    >−</button>
                    <span className="flex items-center gap-1.5 text-[10px] text-slate-500">
                      <Zap className="h-3 w-3" /> HOLD TO RUN
                    </span>
                    <button
                      type="button"
                      aria-label={`Jog ${joint.name} positive`}
                      disabled={!canJog || actionLoading}
                      onPointerDown={(event) => {
                        event.preventDefault();
                        event.currentTarget.setPointerCapture(event.pointerId);
                        beginJog(joint.name, 1);
                      }}
                      onPointerUp={() => void stopJog()}
                      onPointerCancel={() => void stopJog()}
                      onLostPointerCapture={() => void stopJog()}
                      onKeyDown={(event) => {
                        if (event.key === " " || event.key === "Enter") {
                          event.preventDefault();
                          beginJog(joint.name, 1);
                        }
                      }}
                      onKeyUp={(event) => {
                        if (event.key === " " || event.key === "Enter") {
                          event.preventDefault();
                          void stopJog();
                        }
                      }}
                      onBlur={() => void stopJog()}
                      className="h-9 w-12 touch-none rounded-md border border-slate-600 bg-slate-800 text-lg text-slate-200 hover:border-cyan-500 hover:text-cyan-200 focus-visible:outline focus-visible:outline-2 focus-visible:outline-cyan-300 disabled:cursor-not-allowed disabled:opacity-30"
                    >+</button>
                  </div>
                </div>
              );
            })}
            {!robot.joints.length && (
              <div className="rounded-lg border border-dashed border-slate-700 p-5 text-center text-xs text-slate-500">
                Joint telemetry is unavailable. Controls remain disabled until a current device state is reported.
              </div>
            )}
          </div>

          <div className="flex flex-wrap items-center justify-between gap-3 border-t border-slate-800 pt-3">
            <div className="text-[11px] text-slate-500">
              {feedback ? "Measured joint feedback" : "Commanded setpoints only"} · 0.12 rad/s · 120 ms slices
            </div>
            <button
              type="button"
              onClick={() => void onStop()}
              className="inline-flex items-center gap-2 rounded-md border border-rose-500/50 bg-rose-500/10 px-3 py-2 text-xs font-semibold text-rose-200 hover:bg-rose-500/20"
            >
              <Square className="h-3 w-3 fill-current" /> Software stop
            </button>
          </div>
          {robot.last_safety_verdict && (
            <div className="rounded-lg border border-slate-700/70 bg-[#0b151a] px-3 py-2 text-xs">
              <div className="flex items-center gap-2">
                <PauseCircle className="h-3.5 w-3.5 text-slate-400" />
                <span className="font-medium text-slate-300">Last safety verdict</span>
                <span className={robot.last_safety_verdict.accepted ? "ml-auto font-mono text-emerald-300" : "ml-auto font-mono text-rose-300"}>
                  {robot.last_safety_verdict.reason ?? "unknown"}
                </span>
              </div>
              {robot.last_safety_verdict.violations.length > 0 && (
                <p className="mt-1 text-slate-500">
                  {robot.last_safety_verdict.violations.length} supervisor finding(s) recorded.
                </p>
              )}
            </div>
          )}
        </div>
      )}
    </section>
  );
}
