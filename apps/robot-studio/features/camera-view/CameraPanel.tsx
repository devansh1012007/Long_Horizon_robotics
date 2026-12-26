"use client";

import { Camera, CircleAlert, Crosshair, RadioTower } from "lucide-react";
import { useEffect, useState } from "react";
import type { CameraSnapshot } from "../../lib/types";

type Props = {
  snapshot: CameraSnapshot | null;
  loading?: boolean;
  compact?: boolean;
};

export function CameraPanel({ snapshot, loading = false, compact = false }: Props) {
  const [now, setNow] = useState(Date.now());

  useEffect(() => {
    const timer = window.setInterval(() => setNow(Date.now()), 500);
    return () => window.clearInterval(timer);
  }, []);

  const frame = snapshot?.frame;
  const age = frame ? Math.max(0, now / 1000 - frame.timestamp) : null;
  const frozen = !snapshot?.available || age === null || age > 2.5 || snapshot.frozen;

  return (
    <section className="overflow-hidden rounded-xl border border-slate-700/70 bg-[#101c22]">
      <div className="flex items-center justify-between border-b border-slate-700/70 px-4 py-3">
        <div className="flex items-center gap-2">
          <Camera className="h-4 w-4 text-cyan-300" />
          <div>
            <h2 className="text-sm font-semibold text-slate-100">Camera feed</h2>
            <p className="text-[11px] text-slate-500">
              {frame ? `${frame.camera_id} · ${frame.width} × ${frame.height}` : "No fresh camera frame"}
            </p>
          </div>
        </div>
        <span className={frozen
          ? "flex items-center gap-1.5 rounded-md border border-amber-500/30 bg-amber-500/10 px-2 py-1 font-mono text-[10px] text-amber-300"
          : "flex items-center gap-1.5 rounded-md border border-emerald-500/30 bg-emerald-500/10 px-2 py-1 font-mono text-[10px] text-emerald-300"
        }>
          <span className={`h-1.5 w-1.5 rounded-full ${frozen ? "bg-amber-400" : "animate-pulse bg-emerald-400"}`} />
          {frozen ? "FROZEN / UNAVAILABLE" : snapshot?.preview_only ? "LIVE PREVIEW" : "LIVE"}
        </span>
      </div>

      <div
        className="relative bg-[#071116]"
        style={{ aspectRatio: frame ? `${frame.width} / ${frame.height}` : compact ? "16 / 9" : "16 / 10" }}
      >
        {snapshot?.image_data_url ? (
          // The image is a freshly captured, validated camera frame, not generated imagery.
          // eslint-disable-next-line @next/next/no-img-element
          <img
            src={snapshot.image_data_url}
            alt="Current validated robot camera frame"
            className="h-full w-full object-contain"
          />
        ) : (
          <div className="absolute inset-0 flex flex-col items-center justify-center gap-3 text-center">
            <Camera className="h-8 w-8 text-slate-700" />
            <div>
              <p className="text-sm text-slate-400">
                {loading ? "Requesting a fresh frame…" : "Camera frame unavailable"}
              </p>
              <p className="mt-1 max-w-xs text-xs text-slate-600">
                {snapshot?.reason ?? "Connect a camera source to display actual workspace imagery."}
              </p>
            </div>
          </div>
        )}
        {snapshot?.image_data_url && frozen && (
          <div className="absolute left-3 top-3 flex items-center gap-1.5 rounded-md border border-amber-400/40 bg-[#0b151a]/90 px-2 py-1 font-mono text-[10px] text-amber-200">
            <CircleAlert className="h-3 w-3" /> FROZEN FRAME
          </div>
        )}
        {frame && (
          <div className="absolute bottom-3 left-3 rounded-md border border-slate-700 bg-[#0b151a]/90 px-2 py-1 font-mono text-[10px] text-slate-300">
            FRAME {String(frame.frame_id).padStart(6, "0")} · CAL v{frame.calibration_version} · Q {Math.round(frame.quality * 100)}%
          </div>
        )}
      </div>

      <div className="grid grid-cols-3 divide-x divide-slate-800 border-t border-slate-700/70">
        <div className="px-3 py-3">
          <p className="text-[10px] uppercase tracking-[0.16em] text-slate-600">Frame age</p>
          <p className="mt-1 font-mono text-sm text-slate-200">{age === null ? "—" : `${age.toFixed(2)} s`}</p>
        </div>
        <div className="px-3 py-3">
          <p className="text-[10px] uppercase tracking-[0.16em] text-slate-600">Perception</p>
          <p className="mt-1 font-mono text-sm text-slate-200">{snapshot?.objects.length ?? "—"} objects</p>
        </div>
        <div className="px-3 py-3">
          <p className="text-[10px] uppercase tracking-[0.16em] text-slate-600">Depth</p>
          <p className="mt-1 font-mono text-sm text-slate-200">{frame?.depth_available ? "ALIGNED" : "NOT AVAILABLE"}</p>
        </div>
      </div>

      {!compact && (
        <div className="border-t border-slate-700/70 px-4 py-3">
          <div className="mb-2 flex items-center gap-2 text-[11px] font-semibold uppercase tracking-[0.14em] text-slate-500">
            <RadioTower className="h-3.5 w-3.5" /> Detected objects
          </div>
          {snapshot?.objects.length ? (
            <div className="space-y-2">
              {snapshot.objects.slice(0, 5).map((object) => (
                <div key={object.object_id} className="flex items-center justify-between gap-3 text-xs">
                  <span className="truncate text-slate-300">{object.class_name} <span className="text-slate-600">/{object.object_id}</span></span>
                  <span className="shrink-0 font-mono text-cyan-200">
                    {(object.confidence * 100).toFixed(0)}% · {object.position.slice(0, 3).map((v) => Number(v).toFixed(3)).join(", ")} m
                  </span>
                </div>
              ))}
            </div>
          ) : (
            <p className="text-xs text-slate-600">
              {snapshot?.preview_only
                ? "Preview-only feed. Detection runs on separate persisted perception samples used for motion review."
                : "No object detections in the latest observation."}
            </p>
          )}
        </div>
      )}
    </section>
  );
}
