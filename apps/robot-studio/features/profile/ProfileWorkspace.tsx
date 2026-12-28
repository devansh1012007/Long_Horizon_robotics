"use client";

import { useCallback, useEffect, useState } from "react";
import {
  AlertTriangle,
  CheckCircle2,
  Download,
  FileJson,
  FileText,
  RefreshCw,
  ShieldAlert,
  ShieldCheck,
  Upload,
} from "lucide-react";
import { toast } from "sonner";
import { robotStudioApi } from "../../lib/api";
import type {
  RobotCompatibilityReport,
  RobotDetail,
  RobotProfileExport,
  RobotProfileValidation,
} from "../../lib/types";

type Props = { robot: RobotDetail };
type ProfileFormat = "json" | "yaml";

function downloadText(filename: string, content: string, mime: string) {
  const blob = new Blob([content], { type: mime });
  const url = URL.createObjectURL(blob);
  const anchor = document.createElement("a");
  anchor.href = url;
  anchor.download = filename;
  document.body.appendChild(anchor);
  anchor.click();
  anchor.remove();
  window.setTimeout(() => URL.revokeObjectURL(url), 1000);
}

function CompatibilityPanel({ report }: { report: RobotCompatibilityReport }) {
  const ready = report.status === "ready";
  const blocked = report.status === "blocked";
  const icon = blocked
    ? <ShieldAlert className="h-4 w-4 text-rose-300" />
    : ready
      ? <ShieldCheck className="h-4 w-4 text-emerald-300" />
      : <AlertTriangle className="h-4 w-4 text-amber-300" />;
  const tone = blocked
    ? "border-rose-500/25 bg-rose-500/5"
    : ready
      ? "border-emerald-500/25 bg-emerald-500/5"
      : "border-amber-500/25 bg-amber-500/5";

  return (
    <section className={`rounded-lg border p-3 ${tone}`}>
      <div className="flex flex-wrap items-center justify-between gap-2">
        <div className="flex items-center gap-2">
          {icon}
          <h4 className="text-xs font-semibold text-slate-100">Adapter compatibility</h4>
        </div>
        <span className="rounded-md border border-slate-700 bg-slate-950/60 px-2 py-1 font-mono text-[9px] uppercase text-slate-300">
          {report.status.replaceAll("_", " ")}
        </span>
      </div>
      <div className="mt-3 grid gap-2 sm:grid-cols-3">
        {[
          ["Joint motion", report.motion_ready],
          ["Gripper", report.gripper_ready],
          ["Measured feedback", report.features.joint_feedback],
          ["Physical e-stop input", report.features.emergency_stop_input],
          ["Kinematic model", report.features.kinematics],
          ["Trajectory buffering", report.features.trajectory_buffering],
        ].map(([label, enabled]) => (
          <div key={String(label)} className="flex items-center justify-between gap-2 rounded-md bg-slate-950/50 px-2.5 py-2">
            <span className="text-[10px] text-slate-400">{label}</span>
            <span className={enabled ? "text-emerald-300" : "text-amber-200"}>
              {enabled ? "YES" : "NO"}
            </span>
          </div>
        ))}
      </div>
      {(report.blockers.length > 0 || report.warnings.length > 0) && (
        <div className="mt-3 space-y-2">
          {report.blockers.map((issue) => (
            <div key={issue.code} className="flex gap-2 text-[10px] leading-relaxed text-rose-200">
              <AlertTriangle className="mt-0.5 h-3 w-3 shrink-0" />
              <span><span className="font-mono">{issue.code}</span>: {issue.message}</span>
            </div>
          ))}
          {report.warnings.map((issue) => (
            <div key={issue.code} className="flex gap-2 text-[10px] leading-relaxed text-amber-100">
              <AlertTriangle className="mt-0.5 h-3 w-3 shrink-0" />
              <span><span className="font-mono">{issue.code}</span>: {issue.message}</span>
            </div>
          ))}
        </div>
      )}
      <p className="mt-3 text-[10px] leading-relaxed text-slate-500">
        This report reflects the registered profile and currently connected adapter. It does not commission hardware or replace the independent runtime safety supervisor.
      </p>
    </section>
  );
}

export function ProfileWorkspace({ robot }: Props) {
  const [snapshot, setSnapshot] = useState<RobotProfileExport | null>(null);
  const [format, setFormat] = useState<ProfileFormat>("json");
  const [source, setSource] = useState("");
  const [validation, setValidation] = useState<RobotProfileValidation | null>(null);
  const [loading, setLoading] = useState(false);
  const [validating, setValidating] = useState(false);
  const [error, setError] = useState<string | null>(null);
  const robotId = robot.robot.id;

  const refresh = useCallback(async () => {
    setLoading(true);
    setError(null);
    try {
      const response = await robotStudioApi.profile(robotId);
      setSnapshot(response);
      setSource(response.json);
      setFormat("json");
      setValidation(null);
    } catch (reason) {
      const message = reason instanceof Error ? reason.message : "Registered profile unavailable.";
      setError(message);
    } finally {
      setLoading(false);
    }
  }, [robotId]);

  useEffect(() => {
    void refresh();
  }, [refresh]);

  const importFile = async (file?: File) => {
    if (!file) return;
    const text = await file.text();
    setSource(text);
    setFormat(/\.ya?ml$/i.test(file.name) ? "yaml" : "json");
    setValidation(null);
    toast.success(`Loaded ${file.name} for validation. The live robot profile was not changed.`);
  };

  const validate = async () => {
    setValidating(true);
    setValidation(null);
    try {
      if (source.length > 64 * 1024) {
        throw new Error("Profile document exceeds the 64 KiB validation limit.");
      }
      const payload = format === "yaml"
        ? { profile_yaml: source }
        : { profile: JSON.parse(source) as Record<string, unknown> };
      const result = await robotStudioApi.validateProfile(payload);
      setValidation(result);
      toast.success("Profile structure validated. No live profile was changed.");
    } catch (reason) {
      setValidation(null);
      toast.error(reason instanceof Error ? reason.message : "Profile validation failed.");
    } finally {
      setValidating(false);
    }
  };

  const exportProfile = (kind: ProfileFormat) => {
    if (!snapshot) return;
    const body = kind === "json" ? snapshot.json : snapshot.yaml;
    downloadText(
      `${robotId}.profile.${kind === "json" ? "json" : "yaml"}`,
      body,
      kind === "json" ? "application/json;charset=utf-8" : "text/yaml;charset=utf-8",
    );
  };

  return (
    <section className="rounded-xl border border-slate-700/70 bg-[#101c22] p-4">
      <div className="flex flex-wrap items-start justify-between gap-3">
        <div>
          <p className="text-[10px] font-semibold uppercase tracking-[0.18em] text-cyan-300/70">Profile interchange · read-only activation</p>
          <h3 className="mt-1 text-sm font-semibold text-slate-100">Import, validate and export robot profiles</h3>
          <p className="mt-1 max-w-2xl text-[11px] leading-relaxed text-slate-500">
            JSON and YAML can be exchanged and validated here. Validation never replaces the active profile, changes joint limits, or reuses an old camera calibration.
          </p>
        </div>
        <button
          type="button"
          onClick={() => void refresh()}
          disabled={loading}
          className="inline-flex items-center gap-2 rounded-md border border-slate-700 px-3 py-2 text-[10px] text-slate-300 hover:border-slate-500 disabled:opacity-40"
        >
          <RefreshCw className={`h-3 w-3 ${loading ? "animate-spin" : ""}`} /> Reload registered profile
        </button>
      </div>

      {snapshot && <div className="mt-4"><CompatibilityPanel report={snapshot.compatibility} /></div>}
      {error && (
        <div className="mt-3 rounded-lg border border-rose-500/25 bg-rose-500/5 p-3 text-xs text-rose-200">{error}</div>
      )}

      <div className="mt-4 grid gap-4 xl:grid-cols-[1.25fr_0.75fr]">
        <div className="min-w-0">
          <div className="flex flex-wrap items-center justify-between gap-2">
            <div className="flex items-center gap-2">
              <FileJson className="h-4 w-4 text-cyan-300" />
              <h4 className="text-xs font-semibold text-slate-200">Profile document</h4>
            </div>
            <div className="flex items-center gap-2">
              <button type="button" onClick={() => setFormat("json")} className={format === "json" ? "rounded-md bg-cyan-400 px-2.5 py-1.5 text-[10px] font-semibold text-slate-950" : "rounded-md border border-slate-700 px-2.5 py-1.5 text-[10px] text-slate-400"}>JSON</button>
              <button type="button" onClick={() => setFormat("yaml")} className={format === "yaml" ? "rounded-md bg-cyan-400 px-2.5 py-1.5 text-[10px] font-semibold text-slate-950" : "rounded-md border border-slate-700 px-2.5 py-1.5 text-[10px] text-slate-400"}>YAML</button>
            </div>
          </div>
          <textarea
            value={source}
            onChange={(event) => { setSource(event.target.value); setValidation(null); }}
            rows={18}
            spellCheck={false}
            className="mt-3 w-full rounded-lg border border-slate-800 bg-[#0b151a] p-3 font-mono text-[10px] leading-relaxed text-slate-200 outline-none focus:border-cyan-500/60"
            placeholder={format === "json" ? "{ ...robot profile... }" : "# robot profile YAML"}
          />
          <div className="mt-3 flex flex-wrap items-center justify-between gap-2">
            <label className="inline-flex cursor-pointer items-center gap-2 rounded-md border border-slate-700 px-3 py-2 text-[10px] font-semibold text-slate-300 hover:border-slate-500">
              <Upload className="h-3 w-3" /> Import file
              <input
                type="file"
                accept=".json,.yaml,.yml,application/json,text/yaml"
                className="hidden"
                onChange={(event) => {
                  const file = event.target.files?.[0];
                  void importFile(file).catch((reason) => {
                    toast.error(reason instanceof Error ? reason.message : "Could not read profile file.");
                  });
                  event.target.value = "";
                }}
              />
            </label>
            <button
              type="button"
              onClick={() => void validate()}
              disabled={validating || !source.trim()}
              className="inline-flex items-center gap-2 rounded-md bg-cyan-400 px-3 py-2 text-[10px] font-semibold text-slate-950 disabled:opacity-40"
            >
              <ShieldCheck className="h-3 w-3" /> {validating ? "Validating…" : "Validate imported profile"}
            </button>
          </div>
        </div>

        <div className="space-y-3">
          <section className="rounded-lg border border-slate-800 bg-slate-950/50 p-3">
            <h4 className="text-xs font-semibold text-slate-200">Export registered profile</h4>
            <p className="mt-1 text-[10px] leading-relaxed text-slate-500">Downloads the host-registered profile, not the uncommitted editor contents.</p>
            <div className="mt-3 grid grid-cols-2 gap-2">
              <button
                type="button"
                onClick={() => exportProfile("json")}
                disabled={!snapshot}
                className="inline-flex items-center justify-center gap-2 rounded-md border border-slate-700 px-3 py-2 text-[10px] text-slate-300 hover:border-cyan-500/40 disabled:opacity-40"
              >
                <Download className="h-3 w-3" /> JSON
              </button>
              <button
                type="button"
                onClick={() => exportProfile("yaml")}
                disabled={!snapshot}
                className="inline-flex items-center justify-center gap-2 rounded-md border border-slate-700 px-3 py-2 text-[10px] text-slate-300 hover:border-cyan-500/40 disabled:opacity-40"
              >
                <FileText className="h-3 w-3" /> YAML
              </button>
            </div>
          </section>

          {validation && (
            <section className="rounded-lg border border-emerald-500/25 bg-emerald-500/5 p-3">
              <div className="flex items-center gap-2 text-xs font-semibold text-emerald-200">
                <CheckCircle2 className="h-4 w-4" /> Profile structurally valid
              </div>
              <div className="mt-2 grid grid-cols-2 gap-2 text-[10px]">
                <div><p className="text-slate-600">Profile ID</p><p className="mt-1 font-mono text-slate-200">{validation.profile_id}</p></div>
                <div><p className="text-slate-600">Adapter</p><p className="mt-1 font-mono text-slate-200">{validation.adapter}</p></div>
                <div><p className="text-slate-600">Joints</p><p className="mt-1 font-mono text-slate-200">{validation.joint_count}</p></div>
                <div><p className="text-slate-600">Activation</p><p className="mt-1 font-mono text-amber-200">Host only</p></div>
              </div>
              <p className="mt-3 text-[10px] leading-relaxed text-slate-500">{validation.message}</p>
            </section>
          )}
          <div className="rounded-lg border border-amber-500/20 bg-amber-500/5 p-3 text-[10px] leading-relaxed text-amber-100/90">
            A profile import is never an activation action. The host must review and install it, validate the matching adapter and controller, and repeat commissioning/calibration before hardware motion can be enabled.
          </div>
        </div>
      </div>
    </section>
  );
}
