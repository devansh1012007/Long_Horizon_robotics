"use client";

import {
  Activity, AlertTriangle, ArrowUpRight, Bot, Boxes, Camera, CheckCircle2,
  ChevronDown, ChevronRight, Crosshair, Cpu, Gauge, Home,
  LayoutDashboard, LockKeyhole, LogOut, Menu, MonitorCog, Radio,
  RefreshCw, ShieldAlert, ShieldCheck, SlidersHorizontal, Sparkles,
  Waypoints, Workflow, X,
} from "lucide-react";
import Link from "next/link";
import { useCallback, useEffect, useMemo, useRef, useState } from "react";
import { toast } from "sonner";
import { robotStudioApi, RobotStudioApiError } from "../lib/api";
import type {
  CalibrationStatus, CameraSnapshot, RobotDetail,
} from "../lib/types";
import { RobotViewer } from "../features/robot-viewer/RobotViewer";
import { CameraPanel } from "../features/camera-view/CameraPanel";
import { CalibrationWorkspace } from "../features/calibration/CalibrationWorkspace";
import { ManualControl } from "../features/manual-control/ManualControl";
import { TasksWorkspace } from "../features/tasks/TasksWorkspace";
import { ProfileWorkspace } from "../features/profile/ProfileWorkspace";

type StudioTab =
  | "overview" | "robots" | "control" | "calibration" | "tasks"
  | "automation" | "executions" | "recovery" | "settings" | "operations";

const NAV: Array<{ id: StudioTab; label: string; icon: typeof Home; group: string }> = [
  { id: "overview", label: "Overview", icon: LayoutDashboard, group: "Workspace" },
  { id: "robots", label: "Robots", icon: Bot, group: "Workspace" },
  { id: "control", label: "Live Control", icon: Waypoints, group: "Workspace" },
  { id: "calibration", label: "Calibration", icon: Crosshair, group: "Workspace" },
  { id: "tasks", label: "Tasks", icon: Workflow, group: "Execution" },
  { id: "automation", label: "Automation", icon: Sparkles, group: "Execution" },
  { id: "executions", label: "Executions", icon: Activity, group: "Execution" },
  { id: "recovery", label: "Recovery History", icon: ShieldAlert, group: "Execution" },
  { id: "settings", label: "Device Settings", icon: SlidersHorizontal, group: "System" },
  { id: "operations", label: "System Operations", icon: MonitorCog, group: "System" },
];

const formatAge = (age: number | null | undefined) =>
  age === null || age === undefined || !Number.isFinite(age) ? "—" : `${age.toFixed(2)} s`;

export default function RobotStudioApp() {
  const [tab, setTab] = useState<StudioTab>("overview");
  const [robots, setRobots] = useState<RobotDetail[]>([]);
  const [selectedRobotId, setSelectedRobotId] = useState<string | null>(null);
  const [camera, setCamera] = useState<CameraSnapshot | null>(null);
  const [calibration, setCalibration] = useState<CalibrationStatus | null>(null);
  const [user, setUser] = useState<{ id: string; name: string; email: string } | null>(null);
  const [loading, setLoading] = useState(true);
  const [refreshing, setRefreshing] = useState(false);
  const [cameraLoading, setCameraLoading] = useState(false);
  const [leaseLoading, setLeaseLoading] = useState(false);
  const [actionLoading, setActionLoading] = useState(false);
  const [serviceError, setServiceError] = useState<string | null>(null);
  const [mobileNav, setMobileNav] = useState(false);
  const selectedIdRef = useRef<string | null>(null);
  const sessionIdRef = useRef<string | null>(null);
  const robotsRequestInFlightRef = useRef(false);
  const cameraRequestsInFlightRef = useRef<Set<string>>(new Set());

  const selected = useMemo(
    () => robots.find((robot) => robot.robot.id === selectedRobotId) ?? null,
    [robots, selectedRobotId],
  );

  const ownLeaseSession = selected?.lease && user?.id === selected.lease.user_id
    ? selected.lease.session_id
    : null;

  const shouldPreviewCamera = tab === "overview" || tab === "control" || tab === "calibration" || tab === "tasks";

  useEffect(() => { selectedIdRef.current = selectedRobotId; }, [selectedRobotId]);
  useEffect(() => { sessionIdRef.current = ownLeaseSession; }, [ownLeaseSession]);

  const loadRobots = useCallback(async (quiet = false) => {
    if (robotsRequestInFlightRef.current) return;
    robotsRequestInFlightRef.current = true;
    if (!quiet) setRefreshing(true);
    try {
      const sessionResponse = await fetch("/api/auth/me", { cache: "no-store" });
      const sessionData = await sessionResponse.json().catch(() => ({}));
      const current = sessionData.user ?? null;
      setUser(current);
      if (!current) {
        setServiceError("Sign in is required to open the local robot registry.");
        setRobots([]);
        return;
      }
      const data = await robotStudioApi.robots();
      const next = data.robots;
      setRobots(next);
      setSelectedRobotId((currentId) =>
        currentId && next.some((robot) => robot.robot.id === currentId)
          ? currentId
          : next[0]?.robot.id ?? null,
      );
      setServiceError(null);
    } catch (error) {
      const message = error instanceof RobotStudioApiError
        ? error.message
        : "Local Robot Studio gateway is not available.";
      setServiceError(message);
      if (!quiet) toast.error(message);
    } finally {
      robotsRequestInFlightRef.current = false;
      setLoading(false);
      setRefreshing(false);
    }
  }, []);

  const loadCamera = useCallback(async (robotId: string, quiet = false) => {
    if (cameraRequestsInFlightRef.current.has(robotId)) return;
    cameraRequestsInFlightRef.current.add(robotId);
    if (!quiet) setCameraLoading(true);
    try {
      const snapshot = await robotStudioApi.camera(robotId);
      if (selectedIdRef.current === robotId) setCamera(snapshot);
    } catch (error) {
      if (selectedIdRef.current === robotId) {
        setCamera({
          available: false,
          frozen: true,
          reason: error instanceof Error ? error.message : "Camera request failed.",
          camera_health: null,
          frame: null,
          image_data_url: null,
          objects: [],
        });
      }
    } finally {
      cameraRequestsInFlightRef.current.delete(robotId);
      if (!quiet) setCameraLoading(false);
    }
  }, []);

  const loadCalibration = useCallback(async (robotId: string) => {
    try {
      const status = await robotStudioApi.calibration(robotId);
      if (selectedIdRef.current === robotId) setCalibration(status);
    } catch (error) {
      if (selectedIdRef.current === robotId) {
        setCalibration({
          available: false,
          reason: error instanceof Error ? error.message : "Calibration status unavailable.",
        });
      }
    }
  }, []);

  useEffect(() => {
    void loadRobots();
    const timer = window.setInterval(() => {
      if (document.visibilityState === "visible") void loadRobots(true);
    }, 1800);
    return () => window.clearInterval(timer);
  }, [loadRobots]);

  useEffect(() => {
    setCamera(null);
    setCalibration(null);
    if (!selectedRobotId || !shouldPreviewCamera) return;
    void loadCamera(selectedRobotId);
    void loadCalibration(selectedRobotId);
    const cameraTimer = window.setInterval(() => {
      if (document.visibilityState === "visible"
          && selectedIdRef.current === selectedRobotId) {
        void loadCamera(selectedRobotId, true);
      }
    }, 1200);
    const calibrationTimer = window.setInterval(() => {
      if (selectedIdRef.current === selectedRobotId && tab === "calibration") {
        void loadCalibration(selectedRobotId);
      }
    }, 5000);
    return () => {
      window.clearInterval(cameraTimer);
      window.clearInterval(calibrationTimer);
    };
  }, [selectedRobotId, loadCamera, loadCalibration, shouldPreviewCamera]);

  useEffect(() => {
    if (!selectedRobotId || !ownLeaseSession) return;
    const heartbeat = window.setInterval(async () => {
      const id = selectedIdRef.current;
      const sessionId = sessionIdRef.current;
      if (!id || !sessionId) return;
      try {
        await robotStudioApi.heartbeatLease(id, sessionId);
        await loadRobots(true);
      } catch {
        sessionIdRef.current = null;
        toast.error("Control lease expired or was revoked. Manual control is disabled.");
        await loadRobots(true);
      }
    }, 4500);
    return () => window.clearInterval(heartbeat);
  }, [selectedRobotId, ownLeaseSession, loadRobots]);

  useEffect(() => {
    const onPageHide = () => {
      const id = selectedIdRef.current;
      const sessionId = sessionIdRef.current;
      if (!id) return;
      // A server-side, authenticated stop is attempted on page exit. The
      // runtime's bounded command duration and lease expiry remain the
      // independent backstops if the browser process is killed.
      void robotStudioApi.stop(id, sessionId ?? undefined).catch(() => undefined);
      if (sessionId) {
        void fetch(`/api/robot-studio/robots/${encodeURIComponent(id)}/control-lease`, {
          method: "DELETE",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify({ session_id: sessionId }),
          keepalive: true,
        }).catch(() => undefined);
      }
    };
    window.addEventListener("pagehide", onPageHide);
    return () => window.removeEventListener("pagehide", onPageHide);
  }, []);

  const mutate = useCallback(async (action: () => Promise<unknown>, success?: string) => {
    setActionLoading(true);
    try {
      await action();
      if (success) toast.success(success);
      await loadRobots(true);
      return true;
    } catch (error) {
      const message = error instanceof Error ? error.message : "Robot operation failed.";
      toast.error(message);
      return false;
    } finally {
      setActionLoading(false);
    }
  }, [loadRobots]);

  const acquireLease = useCallback(async () => {
    if (!selectedRobotId) return;
    setLeaseLoading(true);
    try {
      const response = await robotStudioApi.acquireLease(selectedRobotId);
      sessionIdRef.current = response.lease.session_id;
      await loadRobots(true);
      toast.success("Control lease granted. Review the workspace before arming.");
    } catch (error) {
      toast.error(error instanceof Error ? error.message : "Control lease request failed.");
    } finally {
      setLeaseLoading(false);
    }
  }, [selectedRobotId, loadRobots]);

  const releaseLease = useCallback(async () => {
    if (!selectedRobotId || !ownLeaseSession) return;
    const released = await mutate(
      () => robotStudioApi.releaseLease(selectedRobotId, ownLeaseSession),
      "Control lease released and software stop requested.",
    );
    if (released) sessionIdRef.current = null;
  }, [selectedRobotId, ownLeaseSession, mutate]);

  const arm = useCallback(async () => {
    if (!selectedRobotId || !ownLeaseSession) return;
    await mutate(
      () => robotStudioApi.arm(selectedRobotId, ownLeaseSession),
      "Manual control armed.",
    );
  }, [selectedRobotId, ownLeaseSession, mutate]);

  const jogStep = useCallback(async (joint: string, direction: -1 | 1) => {
    if (!selectedRobotId || !ownLeaseSession) return false;
    try {
      // The regular telemetry poll refreshes the UI. Avoid a registry GET
      // after every 120 ms jog slice; it would compete with the bounded
      // control requests and needlessly reload all robot profiles.
      await robotStudioApi.jogStep(selectedRobotId, ownLeaseSession, joint, direction);
      return true;
    } catch (error) {
      toast.error(error instanceof Error ? error.message : "Jog request rejected.");
      await loadRobots(true);
      return false;
    }
  }, [selectedRobotId, ownLeaseSession, loadRobots]);

  const stop = useCallback(async () => {
    if (!selectedRobotId) return;
    try {
      const result = await robotStudioApi.stop(selectedRobotId, ownLeaseSession ?? undefined);
      if (result.physical_estop) {
        toast.error(result.reason ?? "Physical emergency stop is asserted.");
      }
      await loadRobots(true);
    } catch (error) {
      toast.error(error instanceof Error ? error.message : "Software stop failed.");
    }
  }, [selectedRobotId, ownLeaseSession, loadRobots]);

  const connect = useCallback(async (robotId: string) => {
    await mutate(() => robotStudioApi.connect(robotId), "Local runtime connected.");
  }, [mutate]);

  const disconnect = useCallback(async (robotId: string) => {
    const disconnected = await mutate(() => robotStudioApi.disconnect(robotId), "Robot disconnected.");
    if (disconnected && robotId === selectedRobotId) sessionIdRef.current = null;
  }, [mutate, selectedRobotId]);

  const fitCalibration = useCallback(async (payload: {
    image_points: number[][];
    world_points: number[][];
    image_width: number;
    image_height: number;
    table_z: number;
  }) => {
    if (!selectedRobotId) return;
    setActionLoading(true);
    try {
      const result = await robotStudioApi.fitPlanarCalibration(selectedRobotId, payload);
      toast.success(`Calibration v${result.version} fitted · RMS ${(result.rms_m * 1000).toFixed(2)} mm · awaiting approval`);
      await loadCalibration(selectedRobotId);
    } finally {
      setActionLoading(false);
    }
  }, [selectedRobotId, loadCalibration]);

  const approveCalibration = useCallback(async () => {
    if (!selectedRobotId) return;
    setActionLoading(true);
    try {
      const result = await robotStudioApi.approveCalibration(selectedRobotId);
      toast.success(`Calibration v${result.version} approved`);
      await loadCalibration(selectedRobotId);
      await loadRobots(true);
    } catch (error) {
      toast.error(error instanceof Error ? error.message : "Calibration approval failed.");
    } finally {
      setActionLoading(false);
    }
  }, [selectedRobotId, loadCalibration, loadRobots]);

  const state = selected?.diagnostics.state ?? "unregistered";
  const connected = Boolean(selected?.diagnostics.connected);
  const faulted = Boolean(selected?.diagnostics.fault_active || selected?.state?.fault_active);
  const estop = Boolean(selected?.diagnostics.emergency_stop || selected?.state?.emergency_stop);
  const cameraOk = Boolean(camera?.available && !camera.frozen);
  const calibrationApproved = Boolean(calibration?.available && calibration.approved);
  const calibrationOk = Boolean(
    calibrationApproved && calibration?.active_for_runtime,
  );

  if (loading) {
    return (
      <div className="studio-root flex min-h-screen items-center justify-center bg-[#091318] text-slate-300">
        <div className="flex items-center gap-3 text-sm"><RefreshCw className="h-4 w-4 animate-spin text-cyan-300" /> Opening Robot Studio…</div>
      </div>
    );
  }

  if (serviceError && !user) {
    return (
      <div className="studio-root flex min-h-screen items-center justify-center bg-[#091318] px-4 text-slate-100">
        <div className="max-w-lg rounded-2xl border border-slate-700 bg-[#101c22] p-7 text-center">
          <div className="mx-auto mb-4 flex h-12 w-12 items-center justify-center rounded-xl bg-cyan-400/10 text-cyan-300"><Waypoints className="h-6 w-6" /></div>
          <h1 className="text-xl font-semibold">Sign in to Robot Studio</h1>
          <p className="mt-2 text-sm leading-relaxed text-slate-400">Robot access is mediated by the authenticated RecoverGraph session. Sign in first, then open this operator workspace again.</p>
          <Link href="/" className="mt-5 inline-flex items-center gap-2 rounded-md bg-cyan-500 px-4 py-2.5 text-sm font-semibold text-slate-950">Open RecoverGraph sign in <ArrowUpRight className="h-4 w-4" /></Link>
        </div>
      </div>
    );
  }

  const groups = ["Workspace", "Execution", "System"];

  return (
    <div className="studio-root min-h-screen bg-[#091318] text-slate-100">
      <div className="flex min-h-screen">
        {mobileNav && (
          <button
            type="button"
            aria-label="Close navigation"
            className="fixed inset-0 z-40 bg-black/60 lg:hidden"
            onClick={() => setMobileNav(false)}
          />
        )}
        <aside className={`fixed inset-y-0 left-0 z-50 flex w-[252px] flex-col border-r border-slate-800 bg-[#0d181e] transition-transform lg:static lg:translate-x-0 ${mobileNav ? "translate-x-0" : "-translate-x-full"}`}>
          <div className="flex h-[74px] items-center gap-3 border-b border-slate-800 px-5">
            <div className="flex h-10 w-10 items-center justify-center rounded-xl border border-cyan-400/20 bg-cyan-400/10 text-cyan-300"><Waypoints className="h-5 w-5" /></div>
            <div>
              <p className="text-[14px] font-semibold tracking-wide text-slate-100">RecoverGraph</p>
              <p className="mt-0.5 text-[10px] uppercase tracking-[0.2em] text-cyan-300/70">Robot Studio</p>
            </div>
            <button type="button" onClick={() => setMobileNav(false)} aria-label="Close menu" className="ml-auto rounded p-1 text-slate-500 lg:hidden"><X className="h-4 w-4" /></button>
          </div>

          <div className="border-b border-slate-800 px-4 py-4">
            <label htmlFor="robot-select" className="mb-2 block text-[10px] font-semibold uppercase tracking-[0.16em] text-slate-600">Active robot</label>
            <div className="relative">
              <select
                id="robot-select"
                value={selectedRobotId ?? ""}
                onChange={(event) => {
                  setSelectedRobotId(event.target.value || null);
                  setMobileNav(false);
                }}
                className="w-full appearance-none rounded-lg border border-slate-700 bg-[#111f26] px-3 py-2.5 pr-9 text-xs text-slate-200 outline-none focus:border-cyan-500"
              >
                <option value="">No robot selected</option>
                {robots.map((robot) => <option key={robot.robot.id} value={robot.robot.id}>{robot.robot.name}</option>)}
              </select>
              <ChevronDown className="pointer-events-none absolute right-3 top-3 h-3.5 w-3.5 text-slate-500" />
            </div>
            <div className="mt-3 flex items-center gap-2">
              <span className={`h-1.5 w-1.5 rounded-full ${connected ? "bg-emerald-400" : "bg-slate-600"}`} />
              <span className="text-[11px] text-slate-500">{connected ? "Local runtime connected" : "No active runtime"}</span>
            </div>
          </div>

          <nav className="min-h-0 flex-1 overflow-y-auto px-3 py-4" aria-label="Robot Studio navigation">
            {groups.map((group) => (
              <div key={group} className="mb-5">
                <p className="mb-2 px-3 text-[9px] font-semibold uppercase tracking-[0.22em] text-slate-600">{group}</p>
                <div className="space-y-1">
                  {NAV.filter((item) => item.group === group).map((item) => {
                    const Icon = item.icon;
                    const active = tab === item.id;
                    return (
                      <button
                        key={item.id}
                        type="button"
                        onClick={() => { setTab(item.id); setMobileNav(false); }}
                        className={`group flex w-full items-center gap-3 rounded-lg px-3 py-2.5 text-left text-xs transition ${active ? "border border-cyan-400/15 bg-cyan-400/10 font-semibold text-cyan-200" : "border border-transparent text-slate-500 hover:bg-slate-800/60 hover:text-slate-200"}`}
                      >
                        <Icon className={`h-4 w-4 ${active ? "text-cyan-300" : "text-slate-600 group-hover:text-slate-300"}`} />
                        {item.label}
                        {item.id === "control" && connected && (
                          <span className="ml-auto h-1.5 w-1.5 rounded-full bg-emerald-400" />
                        )}
                      </button>
                    );
                  })}
                </div>
              </div>
            ))}
          </nav>

          <div className="border-t border-slate-800 p-4">
            <div className="flex items-center gap-2.5">
              <div className="flex h-8 w-8 items-center justify-center rounded-full border border-slate-700 bg-slate-800 text-xs font-semibold text-slate-300">{user?.name.slice(0, 1).toUpperCase() ?? "O"}</div>
              <div className="min-w-0 flex-1">
                <p className="truncate text-xs font-medium text-slate-200">{user?.name ?? "Operator"}</p>
                <p className="truncate text-[10px] text-slate-600">{user?.email ?? "Authenticated session"}</p>
              </div>
              <Link href="/" title="Return to Research Console" className="rounded-md border border-slate-700 p-2 text-slate-500 hover:text-cyan-300"><LogOut className="h-3.5 w-3.5" /></Link>
            </div>
          </div>
        </aside>

        <div className="min-w-0 flex-1">
          <header className="sticky top-0 z-30 border-b border-slate-800/90 bg-[#0a151a]/95 backdrop-blur">
            <div className="flex min-h-[74px] flex-wrap items-center gap-3 px-4 py-3 sm:px-6 xl:px-8">
              <button type="button" onClick={() => setMobileNav(true)} className="rounded-md border border-slate-700 p-2 text-slate-400 lg:hidden" aria-label="Open navigation"><Menu className="h-4 w-4" /></button>
              <div className="min-w-0">
                <div className="flex items-center gap-2 text-[10px] uppercase tracking-[0.18em] text-slate-600">
                  <span>RecoverGraph</span><ChevronRight className="h-3 w-3" /><span className="text-cyan-300/80">Robot Studio</span>
                </div>
                <h1 className="mt-1 text-base font-semibold tracking-tight text-slate-100">{NAV.find((item) => item.id === tab)?.label ?? "Robot Studio"}</h1>
              </div>
              <div className="ml-auto flex flex-wrap items-center gap-2">
                <StatusPill label={connected ? "CONNECTED" : "DISCONNECTED"} tone={connected ? "green" : "muted"} />
                <StatusPill label={cameraOk ? "CAMERA LIVE" : "CAMERA OFFLINE"} tone={cameraOk ? "green" : "amber"} />
                <StatusPill
                  label={calibrationOk ? "CALIBRATED" : calibrationApproved ? "APPROVED · NOT ACTIVE" : "CALIBRATION REQUIRED"}
                  tone={calibrationOk ? "green" : "amber"}
                />
                <button type="button" onClick={() => void loadRobots()} disabled={refreshing} aria-label="Refresh robot state" className="ml-1 rounded-md border border-slate-700 p-2 text-slate-400 hover:border-slate-500 hover:text-slate-100 disabled:opacity-50"><RefreshCw className={`h-3.5 w-3.5 ${refreshing ? "animate-spin" : ""}`} /></button>
                {estop && <span className="flex items-center gap-1 rounded-md border border-rose-500/40 bg-rose-500/10 px-2.5 py-2 text-[10px] font-semibold text-rose-300"><ShieldAlert className="h-3 w-3" /> E-STOP ASSERTED</span>}
                {faulted && <span className="flex items-center gap-1 rounded-md border border-rose-500/30 bg-rose-500/10 px-2.5 py-2 text-[10px] text-rose-300"><AlertTriangle className="h-3 w-3" /> FAULT</span>}
              </div>
            </div>
          </header>

          <main className="mx-auto max-w-[1760px] p-4 sm:p-6 xl:p-8">
            {serviceError && (
              <div className="mb-5 flex items-start gap-3 rounded-xl border border-amber-500/25 bg-amber-500/5 px-4 py-3 text-xs text-amber-100/80">
                <AlertTriangle className="mt-0.5 h-4 w-4 shrink-0 text-amber-300" />
                <div><b className="font-semibold text-amber-100">Local gateway unavailable.</b> {serviceError} The workspace remains in observe-only mode.</div>
              </div>
            )}
            {robots.length === 0 ? (
              <NoRobots error={serviceError} onRefresh={() => void loadRobots()} />
            ) : (
              <>
                {tab === "overview" && (
                  <Overview
                    robots={robots}
                    selected={selected}
                    camera={camera}
                    calibration={calibration}
                    onSelect={(id) => { setSelectedRobotId(id); setTab("control"); }}
                    onManage={() => setTab("robots")}
                  />
                )}
                {tab === "robots" && (
                  <RobotManagement
                    robots={robots}
                    selectedId={selectedRobotId}
                    loading={actionLoading}
                    onSelect={setSelectedRobotId}
                    onConnect={connect}
                    onDisconnect={disconnect}
                    onOpenControl={() => setTab("control")}
                  />
                )}
                {tab === "control" && selected && (
                  <div className="space-y-4">
                    <div className="flex flex-wrap items-center justify-between gap-3">
                      <div>
                        <div className="flex flex-wrap items-center gap-2">
                          <h2 className="text-lg font-semibold text-slate-100">{selected.robot.name}</h2>
                          <StatusPill label={selected.diagnostics.environment.toUpperCase()} tone={selected.diagnostics.environment.includes("simulation") ? "blue" : "muted"} />
                          {selected.manual_control.armed && <StatusPill label="ARMED" tone="amber" />}
                        </div>
                        <p className="mt-1 text-xs text-slate-500">{selected.robot.manufacturer} {selected.robot.model} · adapter {selected.robot.adapter} · profile v{selected.profile.version}</p>
                      </div>
                      <div className="flex items-center gap-2">
                        <button type="button" onClick={() => void stop()} className="inline-flex items-center gap-2 rounded-md border border-rose-500/40 bg-rose-500/10 px-3 py-2 text-xs font-semibold text-rose-200 hover:bg-rose-500/20"><ShieldAlert className="h-3.5 w-3.5" /> Software stop</button>
                        {!connected && <button type="button" onClick={() => void connect(selected.robot.id)} disabled={actionLoading} className="rounded-md bg-cyan-500 px-3 py-2 text-xs font-semibold text-slate-950 disabled:opacity-40">Connect runtime</button>}
                      </div>
                    </div>
                    <div className="grid gap-4 2xl:grid-cols-[minmax(0,1.45fr)_minmax(360px,0.75fr)]">
                      <div className="space-y-4">
                        <RobotViewer robot={selected} />
                        <ManualControl
                          robot={selected}
                          sessionId={ownLeaseSession}
                          leaseLoading={leaseLoading}
                          actionLoading={actionLoading}
                          onAcquireLease={acquireLease}
                          onReleaseLease={releaseLease}
                          onArm={arm}
                          onJogStep={jogStep}
                          onStop={stop}
                        />
                      </div>
                      <div className="space-y-4">
                        <CameraPanel snapshot={camera} loading={cameraLoading} />
                        <TelemetryPanel robot={selected} />
                        <SafetyPanel robot={selected} />
                      </div>
                    </div>
                  </div>
                )}
                {tab === "calibration" && (
                  <div className="space-y-4">
                    <PageIntro eyebrow="Perception · calibration" title="Camera and workspace calibration" description="Fit a planar workspace mapping from measured image-to-robot correspondences, inspect the residual, then approve a new immutable calibration version." />
                    <CalibrationWorkspace
                      robot={selected}
                      camera={camera}
                      calibration={calibration}
                      busy={actionLoading}
                      onFit={fitCalibration}
                      onApprove={approveCalibration}
                    />
                  </div>
                )}
                {tab === "tasks" && selected && (
                  <div className="space-y-4">
                    <PageIntro
                      eyebrow="Execution · verified manipulation"
                      title="Task planning and outcome verification"
                      description="Register an operator-authored task DAG, execute one safety-checked trajectory at a time, then advance only when a fresh persisted camera observation verifies the declared effect."
                    />
                    <TasksWorkspace
                      robot={selected}
                      connected={selected.diagnostics.connected}
                      leaseSession={ownLeaseSession}
                      calibrationActive={Boolean(calibration?.active_for_runtime)}
                      cameraAvailable={Boolean(camera?.available && !camera.frozen)}
                      jointControlAvailable={Boolean(selected.capabilities?.joint_control)}
                      measuredFeedbackAvailable={Boolean(selected.capabilities?.joint_feedback)}
                      estopInputAvailable={Boolean(selected.capabilities?.emergency_stop_input)}
                      hardwareEnvironment={selected.diagnostics.environment === "hardware"}
                      gripperAvailable={Boolean(selected.capabilities?.gripper && selected.profile.gripper)}
                      onAcquireLease={() => void acquireLease()}
                    />
                  </div>
                )}
                {tab === "tasks" && !selected && (
                  <NotReady title="Select a robot" description="Choose a registered robot before creating or executing task plans." />
                )}
                {tab === "automation" && <NotReady title="Automation" description="Automation will be enabled once task execution, local approval and outcome verification are connected end to end." />}
                {tab === "executions" && <NotReady title="Execution monitor" description="This workspace will show planned, accepted, driver-acknowledged and measured stages from the local execution ledger. No execution history is attached to this runtime yet." />}
                {tab === "recovery" && <NotReady title="Recovery history" description="Diagnosis, recovery candidates and operator escalations will appear here once the end-to-end manipulation milestone is implemented." />}
                {tab === "settings" && selected && (
                  <div className="space-y-5">
                    <RobotSettings robot={selected} />
                    <ProfileWorkspace robot={selected} />
                  </div>
                )}
                {tab === "operations" && <Operations robots={robots} selected={selected} serviceError={serviceError} />}
              </>
            )}
          </main>

          <footer className="border-t border-slate-800 px-4 py-4 text-[10px] text-slate-600 sm:px-6 xl:px-8">
            <div className="mx-auto flex max-w-[1760px] flex-wrap items-center justify-between gap-2">
              <span>RecoverGraph Robot Studio · platform spec v0.1 · Milestone 6</span>
              <span>Browser → authenticated gateway → local runtime → adapter · never direct-to-motor</span>
            </div>
          </footer>
        </div>
      </div>
    </div>
  );
}

function StatusPill({ label, tone }: { label: string; tone: "green" | "amber" | "muted" | "blue" }) {
  const styles = {
    green: "border-emerald-500/25 bg-emerald-500/10 text-emerald-300",
    amber: "border-amber-500/25 bg-amber-500/10 text-amber-200",
    muted: "border-slate-700 bg-slate-800/60 text-slate-500",
    blue: "border-sky-500/25 bg-sky-500/10 text-sky-200",
  };
  const dot = tone === "green" ? "bg-emerald-400" : tone === "amber" ? "bg-amber-400" : tone === "blue" ? "bg-sky-400" : "bg-slate-600";
  return <span className={`inline-flex items-center gap-1.5 rounded-md border px-2 py-1.5 font-mono text-[9px] tracking-[0.1em] ${styles[tone]}`}><span className={`h-1 w-1 rounded-full ${dot}`} />{label}</span>;
}

function PageIntro({ eyebrow, title, description }: { eyebrow: string; title: string; description: string }) {
  return <div className="mb-5"><p className="text-[10px] font-semibold uppercase tracking-[0.2em] text-cyan-300/70">{eyebrow}</p><h2 className="mt-2 text-xl font-semibold tracking-tight text-slate-100">{title}</h2><p className="mt-2 max-w-3xl text-sm leading-relaxed text-slate-500">{description}</p></div>;
}

function NoRobots({ error, onRefresh }: { error: string | null; onRefresh: () => void }) {
  return (
    <div className="flex min-h-[62vh] items-center justify-center">
      <div className="max-w-xl text-center">
        <div className="mx-auto mb-5 flex h-16 w-16 items-center justify-center rounded-2xl border border-slate-700 bg-slate-800/50 text-slate-500"><Bot className="h-8 w-8" /></div>
        <p className="text-[10px] font-semibold uppercase tracking-[0.22em] text-cyan-300/70">Local device registry</p>
        <h2 className="mt-3 text-2xl font-semibold tracking-tight">No robots registered</h2>
        <p className="mx-auto mt-3 max-w-lg text-sm leading-relaxed text-slate-500">{error ?? "The local Robot Studio gateway is running, but no robot runtime has been explicitly registered for this account. Attach a configured LocalRobotRuntime and camera service through the host bootstrap module."}</p>
        <div className="mt-6 flex flex-wrap justify-center gap-2">
          <button type="button" onClick={onRefresh} className="inline-flex items-center gap-2 rounded-md border border-slate-700 px-4 py-2.5 text-xs text-slate-300 hover:border-slate-500"><RefreshCw className="h-3.5 w-3.5" /> Refresh registry</button>
          <Link href="https://github.com/devansh1012007/Long_Horizon_robotics/blob/main/apps/robot-studio/README.md" target="_blank" className="inline-flex items-center gap-2 rounded-md border border-slate-700 px-4 py-2.5 text-xs text-slate-300 hover:border-slate-500">Platform guide <ArrowUpRight className="h-3.5 w-3.5" /></Link>
        </div>
      </div>
    </div>
  );
}

function Overview({
  robots, selected, camera, calibration, onSelect, onManage,
}: {
  robots: RobotDetail[];
  selected: RobotDetail | null;
  camera: CameraSnapshot | null;
  calibration: CalibrationStatus | null;
  onSelect: (id: string) => void;
  onManage: () => void;
}) {
  const online = robots.filter((robot) => robot.diagnostics.connected).length;
  const faults = robots.filter((robot) => robot.diagnostics.fault_active || robot.diagnostics.emergency_stop).length;
  return (
    <div className="space-y-6">
      <div className="flex flex-wrap items-end justify-between gap-3">
        <PageIntro eyebrow="Operational overview" title="Robotics workspace" description="An at-a-glance view of registered local runtimes, camera availability, calibration and safety state. Only device-reported values are shown." />
        <button type="button" onClick={onManage} className="mb-5 inline-flex items-center gap-2 rounded-md border border-slate-700 px-3 py-2 text-xs text-slate-300 hover:border-cyan-500/50 hover:text-cyan-200">Manage robots <ArrowUpRight className="h-3.5 w-3.5" /></button>
      </div>

      <div className="grid gap-3 sm:grid-cols-2 2xl:grid-cols-4">
        <StatCard label="Registered robots" value={String(robots.length).padStart(2, "0")} note="Authorized local profiles" icon={Bot} />
        <StatCard label="Runtime connected" value={String(online).padStart(2, "0")} note="Successful adapter handshake" icon={Radio} tone={online ? "green" : "muted"} />
        <StatCard label="Active faults" value={String(faults).padStart(2, "0")} note="Device fault / e-stop signals" icon={ShieldAlert} tone={faults ? "red" : "green"} />
        <StatCard label="Current lease" value={selected?.lease ? "HELD" : "FREE"} note={selected?.lease ? `Operator ${selected.lease.user_id.slice(0, 8)}…` : "No active controller"} icon={LockKeyhole} tone={selected?.lease ? "amber" : "muted"} />
      </div>

      <div className="grid gap-4 2xl:grid-cols-[minmax(0,1.25fr)_minmax(380px,0.75fr)]">
        <section className="rounded-xl border border-slate-700/70 bg-[#101c22]">
          <div className="flex items-center justify-between border-b border-slate-700/70 px-4 py-3">
            <div><h3 className="text-sm font-semibold text-slate-100">Registered devices</h3><p className="mt-0.5 text-[11px] text-slate-500">Local runtimes attached to this account</p></div>
            <span className="font-mono text-[10px] text-slate-600">{robots.length} PROFILE(S)</span>
          </div>
          <div className="divide-y divide-slate-800">
            {robots.map((robot) => (
              <button key={robot.robot.id} type="button" onClick={() => onSelect(robot.robot.id)} className={`flex w-full flex-wrap items-center gap-3 px-4 py-4 text-left transition hover:bg-slate-800/35 ${selected?.robot.id === robot.robot.id ? "bg-cyan-400/[0.04]" : ""}`}>
                <div className="flex h-10 w-10 items-center justify-center rounded-lg border border-slate-700 bg-[#0b151a] text-cyan-300"><Bot className="h-5 w-5" /></div>
                <div className="min-w-0 flex-1">
                  <p className="truncate text-sm font-medium text-slate-200">{robot.robot.name}</p>
                  <p className="mt-1 truncate text-[11px] text-slate-600">{robot.robot.manufacturer} {robot.robot.model} · {robot.robot.adapter}</p>
                </div>
                <div className="flex items-center gap-2">
                  <StatusPill label={robot.diagnostics.connected ? "ONLINE" : "OFFLINE"} tone={robot.diagnostics.connected ? "green" : "muted"} />
                  <ChevronRight className="h-4 w-4 text-slate-600" />
                </div>
              </button>
            ))}
          </div>
        </section>

        <div className="space-y-4">
          <section className="rounded-xl border border-slate-700/70 bg-[#101c22] p-4">
            <div className="flex items-center gap-2"><Cpu className="h-4 w-4 text-cyan-300" /><h3 className="text-sm font-semibold text-slate-100">Selected robot status</h3></div>
            {selected ? (
              <div className="mt-4 space-y-3">
                <div className="flex items-center justify-between text-xs"><span className="text-slate-500">Runtime state</span><span className="font-mono text-slate-200">{selected.diagnostics.state}</span></div>
                <div className="flex items-center justify-between text-xs"><span className="text-slate-500">Environment</span><span className="font-mono text-slate-200">{selected.diagnostics.environment}</span></div>
                <div className="flex items-center justify-between text-xs"><span className="text-slate-500">Telemetry age</span><span className="font-mono text-slate-200">{formatAge(selected.diagnostics.telemetry_age_s)}</span></div>
                <div className="flex items-center justify-between text-xs"><span className="text-slate-500">Camera</span><span className={camera?.available ? "font-mono text-emerald-300" : "font-mono text-slate-500"}>{camera?.available ? "FRAME ACCEPTED" : "UNAVAILABLE"}</span></div>
                <div className="flex items-center justify-between text-xs"><span className="text-slate-500">Calibration</span><span className={calibration?.approved ? "font-mono text-emerald-300" : "font-mono text-amber-300"}>{calibration?.active_for_runtime ? `ACTIVE v${calibration.version}` : calibration?.approved ? `APPROVED v${calibration.version} · NOT ACTIVE` : "NOT APPROVED"}</span></div>
                <button type="button" onClick={() => onSelect(selected.robot.id)} className="mt-2 inline-flex w-full items-center justify-center gap-2 rounded-md bg-cyan-500 px-3 py-2.5 text-xs font-semibold text-slate-950 hover:bg-cyan-300">Open live workspace <ArrowUpRight className="h-3.5 w-3.5" /></button>
              </div>
            ) : <p className="mt-4 text-xs text-slate-500">Select a registered robot.</p>}
          </section>
          <section className="rounded-xl border border-slate-700/70 bg-[#101c22] p-4">
            <div className="flex items-center gap-2"><ShieldCheck className="h-4 w-4 text-cyan-300" /><h3 className="text-sm font-semibold text-slate-100">Safety envelope</h3></div>
            <ul className="mt-3 space-y-2 text-[11px] text-slate-500">
              <li className="flex items-center gap-2"><CheckCircle2 className="h-3.5 w-3.5 text-emerald-400" /> Manual motion uses an exclusive operator lease.</li>
              <li className="flex items-center gap-2"><CheckCircle2 className="h-3.5 w-3.5 text-emerald-400" /> Every jog is a short bounded runtime trajectory.</li>
              <li className="flex items-center gap-2"><CheckCircle2 className="h-3.5 w-3.5 text-emerald-400" /> The local supervisor remains authoritative.</li>
              <li className="flex items-center gap-2"><AlertTriangle className="h-3.5 w-3.5 text-amber-400" /> Browser stop is not a physical emergency stop.</li>
            </ul>
          </section>
        </div>
      </div>
    </div>
  );
}

function StatCard({ label, value, note, icon: Icon, tone = "muted" }: {
  label: string; value: string; note: string; icon: typeof Activity; tone?: "green" | "amber" | "red" | "muted";
}) {
  const color = tone === "green" ? "text-emerald-300" : tone === "amber" ? "text-amber-300" : tone === "red" ? "text-rose-300" : "text-slate-300";
  return <div className="rounded-xl border border-slate-700/70 bg-[#101c22] p-4"><div className="flex items-center justify-between"><p className="text-[10px] font-semibold uppercase tracking-[0.17em] text-slate-600">{label}</p><Icon className="h-4 w-4 text-slate-600" /></div><p className={`mt-4 font-mono text-2xl ${color}`}>{value}</p><p className="mt-1 text-[11px] text-slate-600">{note}</p></div>;
}

function RobotManagement({
  robots, selectedId, loading, onSelect, onConnect, onDisconnect, onOpenControl,
}: {
  robots: RobotDetail[]; selectedId: string | null; loading: boolean;
  onSelect: (id: string) => void;
  onConnect: (id: string) => void;
  onDisconnect: (id: string) => void;
  onOpenControl: () => void;
}) {
  const selected = robots.find((robot) => robot.robot.id === selectedId) ?? null;
  return (
    <div className="space-y-5">
      <PageIntro eyebrow="Device registry" title="Robot fleet" description="Profiles are loaded from trusted local runtime registrations. Robot identity, adapter capabilities and joint ordering come from the selected profile, not from browser-supplied serial-port settings." />
      <div className="grid gap-4 xl:grid-cols-[minmax(0,1fr)_minmax(340px,0.85fr)]">
        <section className="rounded-xl border border-slate-700/70 bg-[#101c22]">
          <div className="border-b border-slate-700/70 px-4 py-3"><h3 className="text-sm font-semibold">Robot profiles</h3></div>
          <div className="divide-y divide-slate-800">
            {robots.map((robot) => (
              <button key={robot.robot.id} type="button" onClick={() => onSelect(robot.robot.id)} className={`flex w-full items-center gap-3 p-4 text-left hover:bg-slate-800/30 ${selectedId === robot.robot.id ? "bg-cyan-400/[0.04]" : ""}`}>
                <div className="flex h-10 w-10 items-center justify-center rounded-lg bg-slate-800 text-cyan-300"><Bot className="h-5 w-5" /></div>
                <div className="min-w-0 flex-1"><p className="truncate text-sm font-medium">{robot.robot.name}</p><p className="mt-1 text-[11px] text-slate-600">{robot.robot.id} · {robot.robot.adapter}</p></div>
                <StatusPill label={robot.diagnostics.connected ? "CONNECTED" : "DISCONNECTED"} tone={robot.diagnostics.connected ? "green" : "muted"} />
              </button>
            ))}
          </div>
        </section>
        {selected && (
          <section className="rounded-xl border border-slate-700/70 bg-[#101c22] p-4">
            <div className="flex items-start justify-between gap-3"><div><p className="text-[10px] uppercase tracking-[0.17em] text-slate-600">Selected profile</p><h3 className="mt-1 text-base font-semibold">{selected.robot.name}</h3><p className="mt-1 text-xs text-slate-500">{selected.robot.manufacturer} · {selected.robot.model}</p></div><StatusPill label={selected.diagnostics.state.toUpperCase()} tone={selected.diagnostics.connected ? "green" : "muted"} /></div>
            <div className="mt-5 grid grid-cols-2 gap-2">
              <Metric label="Adapter" value={selected.robot.adapter} />
              <Metric label="Joint count" value={String(selected.profile.kinematics.joint_order.length)} />
              <Metric label="Profile version" value={`v${selected.profile.version}`} />
              <Metric label="Calibration" value={`v${selected.profile.calibration_version}`} />
            </div>
            <div className="mt-4 space-y-2">
              <p className="text-[10px] font-semibold uppercase tracking-[0.16em] text-slate-600">Declared capabilities</p>
              <div className="flex flex-wrap gap-1.5">
                {Object.entries(selected.capabilities ?? {}).filter(([, value]) => value === true).map(([key]) => <span key={key} className="rounded border border-slate-700 bg-slate-800/50 px-2 py-1 text-[10px] text-slate-400">{key.replaceAll("_", " ")}</span>)}
                {!selected.capabilities && <span className="text-xs text-slate-600">No live capability manifest.</span>}
              </div>
            </div>
            {selected.diagnostics.commissioning_blockers?.length ? <div className="mt-4 rounded-lg border border-amber-500/25 bg-amber-500/5 p-3"><p className="text-xs font-semibold text-amber-200">Commissioning blockers</p><ul className="mt-2 list-disc space-y-1 pl-4 text-[11px] text-amber-100/70">{selected.diagnostics.commissioning_blockers.map((item) => <li key={item}>{item}</li>)}</ul></div> : null}
            <div className="mt-5 flex flex-wrap gap-2">
              {selected.diagnostics.connected ? <button type="button" onClick={() => onDisconnect(selected.robot.id)} disabled={loading} className="rounded-md border border-rose-500/35 bg-rose-500/10 px-3 py-2 text-xs text-rose-200 disabled:opacity-40">Disconnect</button> : <button type="button" onClick={() => onConnect(selected.robot.id)} disabled={loading} className="rounded-md bg-cyan-500 px-3 py-2 text-xs font-semibold text-slate-950 disabled:opacity-40">Connect local runtime</button>}
              <button type="button" onClick={onOpenControl} className="rounded-md border border-slate-700 px-3 py-2 text-xs text-slate-300 hover:border-cyan-500/50">Open live control</button>
            </div>
          </section>
        )}
      </div>
    </div>
  );
}

function TelemetryPanel({ robot }: { robot: RobotDetail }) {
  const age = robot.telemetry?.age_s;
  const stale = age === null || age === undefined || age > 1;
  return (
    <section className="rounded-xl border border-slate-700/70 bg-[#101c22]">
      <div className="flex items-center justify-between border-b border-slate-700/70 px-4 py-3"><div className="flex items-center gap-2"><Gauge className="h-4 w-4 text-cyan-300" /><h3 className="text-sm font-semibold">Joint telemetry</h3></div><span className={`font-mono text-[10px] ${stale ? "text-amber-300" : "text-emerald-300"}`}>{stale ? "STALE / NONE" : `AGE ${formatAge(age)}`}</span></div>
      <div className="divide-y divide-slate-800">
        {robot.joints.map((joint) => {
          const reading = robot.capabilities?.joint_feedback ? joint.measured : joint.commanded;
          return <div key={joint.name} className="flex items-center justify-between gap-3 px-4 py-2.5"><span className="truncate text-xs text-slate-400">{joint.name}</span><div className="text-right"><p className="font-mono text-xs text-slate-200">{reading === null ? "—" : reading.toFixed(4)} <span className="text-slate-600">rad</span></p><p className="mt-0.5 text-[9px] uppercase text-slate-600">{joint.measured !== null ? "measured" : joint.commanded !== null ? "commanded only" : "no reading"}</p></div></div>;
        })}
        {!robot.joints.length && <p className="px-4 py-5 text-center text-xs text-slate-600">No joint state reported by the adapter.</p>}
      </div>
      <div className="border-t border-slate-800 px-4 py-2.5 text-[10px] text-slate-600">Sequence {robot.telemetry?.sequence ?? "—"} · no inferred feedback</div>
    </section>
  );
}

function SafetyPanel({ robot }: { robot: RobotDetail }) {
  const verdict = robot.last_safety_verdict;
  const blocked = !robot.diagnostics.connected || Boolean(robot.state?.fault_active || robot.state?.emergency_stop);
  const checks = [
    ["Runtime connection", robot.diagnostics.connected, robot.diagnostics.connected ? "Connected" : "Disconnected"],
    ["Fault state", !robot.state?.fault_active, robot.state?.fault_active ? robot.state.fault_reason ?? "Fault" : "No active fault"],
    ["Physical e-stop", !robot.state?.emergency_stop, robot.state?.emergency_stop ? "Asserted" : "Not asserted"],
    ["Camera requirement", !robot.profile.safety.require_camera || robot.camera_configured, robot.camera_configured ? "Service registered" : robot.profile.safety.require_camera ? "Not configured" : "Optional"],
  ];
  return (
    <section className="rounded-xl border border-slate-700/70 bg-[#101c22] p-4">
      <div className="flex items-center gap-2"><ShieldCheck className="h-4 w-4 text-cyan-300" /><h3 className="text-sm font-semibold">Runtime interlocks</h3></div>
      <div className="mt-3 space-y-2.5">
        {checks.map(([label, ok, detail]) => <div key={String(label)} className="flex items-center justify-between gap-3 text-xs"><span className="text-slate-500">{label}</span><span className={`flex items-center gap-1.5 text-right ${ok ? "text-emerald-300" : "text-amber-300"}`}><span className={`h-1.5 w-1.5 rounded-full ${ok ? "bg-emerald-400" : "bg-amber-400"}`} />{String(detail)}</span></div>)}
      </div>
      <div className="mt-4 border-t border-slate-800 pt-3">
        <p className="text-[10px] uppercase tracking-[0.15em] text-slate-600">Last motion review</p>
        {verdict ? <div className="mt-2 flex items-center gap-2"><span className={verdict.accepted ? "text-emerald-300" : "text-rose-300"}>{verdict.accepted ? "ACCEPTED" : "REJECTED"}</span><span className="font-mono text-[11px] text-slate-400">{verdict.reason}</span></div> : <p className="mt-2 text-xs text-slate-600">No trajectory verdict has been recorded.</p>}
      </div>
      {blocked && <p className="mt-3 rounded-md border border-amber-500/20 bg-amber-500/5 px-3 py-2 text-[10px] leading-relaxed text-amber-100/70">Manual control remains blocked until the local runtime reports a connected, fault-free device and its other required interlocks pass.</p>}
    </section>
  );
}

function RobotSettings({ robot }: { robot: RobotDetail }) {
  return (
    <div className="space-y-5">
      <PageIntro eyebrow="Profile and limits" title="Device configuration" description="Read-only profile inspection. Profile changes should be performed in the local commissioning workflow and versioned; changing joint order or limits invalidates dependent calibration and trajectories." />
      <div className="grid gap-4 xl:grid-cols-2">
        <section className="rounded-xl border border-slate-700/70 bg-[#101c22] p-4">
          <h3 className="text-sm font-semibold">Robot identity</h3>
          <div className="mt-4 grid gap-3 sm:grid-cols-2">
            <Metric label="Robot ID" value={robot.robot.id} />
            <Metric label="Adapter" value={robot.robot.adapter} />
            <Metric label="Manufacturer" value={robot.robot.manufacturer} />
            <Metric label="Model" value={robot.robot.model} />
            <Metric label="Profile version" value={`v${robot.profile.version}`} />
            <Metric label="Calibration version" value={`v${robot.profile.calibration_version}`} />
          </div>
        </section>
        <section className="rounded-xl border border-slate-700/70 bg-[#101c22] p-4">
          <h3 className="text-sm font-semibold">Workspace boundary (m)</h3>
          <div className="mt-4 grid grid-cols-3 gap-2">
            {["X", "Y", "Z"].map((axis, i) => <div key={axis} className="rounded-lg border border-slate-700 bg-[#0b151a] p-3"><p className="text-[10px] uppercase text-slate-600">{axis} range</p><p className="mt-2 font-mono text-xs text-slate-200">{robot.profile.workspace.min[i]} → {robot.profile.workspace.max[i]}</p></div>)}
          </div>
          <p className="mt-4 text-[11px] leading-relaxed text-slate-500">Illustrative profile values must be validated on the real robot before any actuator output is enabled.</p>
        </section>
        <section className="rounded-xl border border-slate-700/70 bg-[#101c22] p-4 xl:col-span-2">
          <h3 className="text-sm font-semibold">Joint definitions and hard limits</h3>
          <div className="mt-4 overflow-x-auto">
            <table className="w-full min-w-[580px] text-left text-xs">
              <thead className="text-[10px] uppercase tracking-[0.15em] text-slate-600"><tr><th className="pb-3">Joint</th><th className="pb-3">Lower</th><th className="pb-3">Upper</th><th className="pb-3">Max velocity</th><th className="pb-3">Type</th></tr></thead>
              <tbody>{robot.profile.actuators.map((joint) => <tr key={joint.joint} className="border-t border-slate-800"><td className="py-3 text-slate-300">{joint.joint}</td><td className="py-3 font-mono text-slate-400">{joint.min_position.toFixed(3)} rad</td><td className="py-3 font-mono text-slate-400">{joint.max_position.toFixed(3)} rad</td><td className="py-3 font-mono text-slate-400">{joint.max_velocity?.toFixed(3) ?? "—"} rad/s</td><td className="py-3 text-slate-500">{joint.joint}</td></tr>)}</tbody>
            </table>
          </div>
        </section>
      </div>
    </div>
  );
}

function Operations({ robots, selected, serviceError }: { robots: RobotDetail[]; selected: RobotDetail | null; serviceError: string | null }) {
  return (
    <div className="space-y-5">
      <PageIntro eyebrow="System diagnostics" title="Runtime operations" description="Gateway reachability, per-device runtime diagnostics and process health. Camera health is sourced from the perception service, not inferred from a robot connection." />
      <div className="grid gap-3 sm:grid-cols-2 xl:grid-cols-4">
        <StatCard label="Gateway" value={serviceError ? "ERROR" : "AVAILABLE"} note={serviceError ?? "Authenticated app proxy reachable"} icon={MonitorCog} tone={serviceError ? "red" : "green"} />
        <StatCard label="Registered" value={String(robots.length)} note="Visible to current account" icon={Boxes} />
        <StatCard label="Connected" value={String(robots.filter((robot) => robot.diagnostics.connected).length)} note="Adapter handshake passed" icon={Radio} tone="green" />
        <StatCard label="Faulted" value={String(robots.filter((robot) => robot.diagnostics.fault_active || robot.diagnostics.emergency_stop).length)} note="Fault or physical e-stop" icon={AlertTriangle} tone={robots.some((robot) => robot.diagnostics.fault_active || robot.diagnostics.emergency_stop) ? "red" : "green"} />
      </div>
      {selected && (
        <section className="rounded-xl border border-slate-700/70 bg-[#101c22] p-4">
          <h3 className="text-sm font-semibold">Runtime diagnostics · {selected.robot.name}</h3>
          <pre className="mt-3 max-h-[480px] overflow-auto rounded-lg border border-slate-800 bg-[#0b151a] p-3 font-mono text-[10px] leading-relaxed text-slate-400">{JSON.stringify(selected.diagnostics, null, 2)}</pre>
        </section>
      )}
    </div>
  );
}

function NotReady({ title, description }: { title: string; description: string }) {
  return <div className="flex min-h-[55vh] items-center justify-center"><div className="max-w-lg text-center"><div className="mx-auto mb-4 flex h-14 w-14 items-center justify-center rounded-2xl border border-slate-700 bg-slate-800/50 text-slate-500"><Workflow className="h-7 w-7" /></div><p className="text-[10px] uppercase tracking-[0.2em] text-cyan-300/70">Planned workflow</p><h2 className="mt-3 text-xl font-semibold">{title}</h2><p className="mt-2 text-sm leading-relaxed text-slate-500">{description}</p><p className="mt-4 font-mono text-[10px] text-slate-700">NOT IMPLEMENTED · NO SIMULATED ACTIVITY</p></div></div>;
}

function Metric({ label, value }: { label: string; value: string }) {
  return <div className="min-w-0 rounded-lg border border-slate-700 bg-[#0b151a] px-3 py-3"><p className="truncate text-[9px] uppercase tracking-[0.15em] text-slate-600">{label}</p><p className="mt-1 truncate font-mono text-xs text-slate-200">{value}</p></div>;
}
