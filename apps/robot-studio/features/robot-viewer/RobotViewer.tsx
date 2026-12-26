"use client";

import { Box, Crosshair, RotateCcw } from "lucide-react";
import { useMemo, useRef, useState } from "react";
import type { PointerEvent, WheelEvent } from "react";
import type { RobotDetail } from "../../lib/types";

type ViewState = { yaw: number; pitch: number; zoom: number };

function project3d(points: number[][], view: ViewState) {
  const cy = Math.cos(view.yaw);
  const sy = Math.sin(view.yaw);
  const cp = Math.cos(view.pitch);
  const sp = Math.sin(view.pitch);
  const rotated = points.map(([x, y, z]) => {
    const horizontal = cy * x - sy * y;
    const depth = sy * x + cy * y;
    return {
      x: horizontal,
      y: depth * sp - z * cp,
    };
  });
  const xs = rotated.map((p) => p.x);
  const ys = rotated.map((p) => p.y);
  const minX = Math.min(...xs);
  const maxX = Math.max(...xs);
  const minY = Math.min(...ys);
  const maxY = Math.max(...ys);
  const spanX = Math.max(maxX - minX, 0.08);
  const spanY = Math.max(maxY - minY, 0.08);
  const scale = Math.min(430 / spanX, 292 / spanY) * view.zoom;
  return rotated.map((p) => ({
    x: 300 + (p.x - (minX + maxX) / 2) * scale,
    y: 216 - (p.y - (minY + maxY) / 2) * scale,
  }));
}

const WORKSPACE_EDGES = [
  [0, 1], [0, 2], [1, 3], [2, 3],
  [4, 5], [4, 6], [5, 7], [6, 7],
  [0, 4], [1, 5], [2, 6], [3, 7],
] as const;

function workspaceCorners(robot: RobotDetail | null): number[][] {
  if (!robot) return [];
  const min = robot.profile.workspace.min;
  const max = robot.profile.workspace.max;
  if (min.length !== 3 || max.length !== 3) return [];
  if ([...min, ...max].some((v) => !Number.isFinite(v))) return [];
  return [
    [min[0], min[1], min[2]], [max[0], min[1], min[2]],
    [min[0], max[1], min[2]], [max[0], max[1], min[2]],
    [min[0], min[1], max[2]], [max[0], min[1], max[2]],
    [min[0], max[1], max[2]], [max[0], max[1], max[2]],
  ];
}

export function RobotViewer({ robot }: { robot: RobotDetail | null }) {
  const [view, setView] = useState<ViewState>({
    yaw: -0.72,
    pitch: 0.62,
    zoom: 1,
  });
  const drag = useRef<{ pointerId: number; x: number; y: number } | null>(null);

  const geometry = useMemo(() => {
    if (!robot?.viewer.available || robot.viewer.links.length === 0) return null;
    const linkPositions = robot.viewer.links.map((link) => link.position_m);
    const workspace = workspaceCorners(robot);
    const projected = project3d([...linkPositions, ...workspace], view);
    const links = robot.viewer.links.map((link, index) => ({
      ...link,
      point: projected[index],
    }));
    const workspacePoints = projected.slice(linkPositions.length);
    return {
      links,
      workspacePoints,
      polyline: links.map((link) => `${link.point.x},${link.point.y}`).join(" "),
    };
  }, [robot, view]);

  const setPreset = (preset: "top" | "front" | "side" | "reset") => {
    const states: Record<typeof preset, ViewState> = {
      top: { yaw: -0.72, pitch: 0.04, zoom: 1 },
      front: { yaw: 0, pitch: 0.72, zoom: 1 },
      side: { yaw: Math.PI / 2, pitch: 0.72, zoom: 1 },
      reset: { yaw: -0.72, pitch: 0.62, zoom: 1 },
    };
    setView(states[preset]);
  };

  const onPointerDown = (event: PointerEvent<SVGSVGElement>) => {
    drag.current = { pointerId: event.pointerId, x: event.clientX, y: event.clientY };
    event.currentTarget.setPointerCapture(event.pointerId);
  };

  const onPointerMove = (event: PointerEvent<SVGSVGElement>) => {
    if (!drag.current || drag.current.pointerId !== event.pointerId) return;
    const dx = event.clientX - drag.current.x;
    const dy = event.clientY - drag.current.y;
    drag.current = { pointerId: event.pointerId, x: event.clientX, y: event.clientY };
    setView((current) => ({
      ...current,
      yaw: current.yaw + dx * 0.008,
      pitch: Math.max(-0.15, Math.min(1.48, current.pitch - dy * 0.006)),
    }));
  };

  const onPointerUp = (event: PointerEvent<SVGSVGElement>) => {
    if (drag.current?.pointerId !== event.pointerId) return;
    drag.current = null;
    if (event.currentTarget.hasPointerCapture(event.pointerId)) {
      event.currentTarget.releasePointerCapture(event.pointerId);
    }
  };

  const onWheel = (event: WheelEvent<SVGSVGElement>) => {
    event.preventDefault();
    setView((current) => ({
      ...current,
      zoom: Math.max(0.55, Math.min(2.8, current.zoom * (event.deltaY > 0 ? 0.92 : 1.08))),
    }));
  };

  const source = robot?.viewer.state_source ?? "none";
  const sourceLabel = source === "measured"
    ? "MEASURED JOINTS"
    : source === "commanded"
      ? "COMMANDED SETPOINTS"
      : "MODEL UNAVAILABLE";

  return (
    <section className="overflow-hidden rounded-xl border border-slate-700/70 bg-[#101c22]">
      <div className="flex flex-wrap items-center justify-between gap-3 border-b border-slate-700/70 px-4 py-3">
        <div className="flex items-center gap-2">
          <Box className="h-4 w-4 text-cyan-300" />
          <div>
            <h2 className="text-sm font-semibold text-slate-100">Articulated 3D viewer</h2>
            <p className="text-[11px] text-slate-500">
              {robot?.profile.kinematics.model_path ?? "No robot kinematic model configured"}
            </p>
          </div>
        </div>
        <span className={
          source === "measured"
            ? "rounded-md border border-emerald-500/30 bg-emerald-500/10 px-2 py-1 font-mono text-[10px] tracking-wide text-emerald-300"
            : source === "commanded"
              ? "rounded-md border border-amber-500/30 bg-amber-500/10 px-2 py-1 font-mono text-[10px] tracking-wide text-amber-300"
              : "rounded-md border border-slate-700 px-2 py-1 font-mono text-[10px] tracking-wide text-slate-500"
        }>{sourceLabel}</span>
      </div>

      <div className="relative">
        {geometry ? (
          <svg
            viewBox="0 0 600 430"
            role="img"
            aria-label={`Interactive 3D forward-kinematics viewer for ${robot?.robot.name}. Drag to rotate and scroll to zoom.`}
            className="h-[360px] w-full cursor-grab touch-none active:cursor-grabbing"
            onPointerDown={onPointerDown}
            onPointerMove={onPointerMove}
            onPointerUp={onPointerUp}
            onPointerCancel={onPointerUp}
            onLostPointerCapture={() => { drag.current = null; }}
            onWheel={onWheel}
          >
            <defs>
              <pattern id="studio-grid" width="28" height="28" patternUnits="userSpaceOnUse">
                <path d="M 28 0 L 0 0 0 28" fill="none" stroke="#24343b" strokeWidth="0.8" />
              </pattern>
              <linearGradient id="studio-arm" x1="0" y1="0" x2="1" y2="1">
                <stop offset="0" stopColor="#67e8f9" />
                <stop offset="1" stopColor="#0e7490" />
              </linearGradient>
            </defs>
            <rect width="600" height="430" fill="url(#studio-grid)" />
            <path d="M42 348 L558 348" stroke="#33464f" strokeWidth="1" strokeDasharray="5 7" />
            <path d="M300 28 L300 398 M62 216 L538 216" stroke="#263a42" strokeWidth="1" strokeDasharray="3 8" />

            {geometry.workspacePoints.length === 8 && (
              <g fill="none" stroke="#64748b" strokeWidth="1" strokeDasharray="4 5" opacity="0.5">
                {WORKSPACE_EDGES.map(([a, b]) => (
                  <line
                    key={`${a}-${b}`}
                    x1={geometry.workspacePoints[a].x}
                    y1={geometry.workspacePoints[a].y}
                    x2={geometry.workspacePoints[b].x}
                    y2={geometry.workspacePoints[b].y}
                  />
                ))}
              </g>
            )}

            <polyline
              points={geometry.polyline}
              fill="none"
              stroke="#071318"
              strokeWidth="20"
              strokeLinecap="round"
              strokeLinejoin="round"
            />
            <polyline
              points={geometry.polyline}
              fill="none"
              stroke="url(#studio-arm)"
              strokeWidth="10"
              strokeLinecap="round"
              strokeLinejoin="round"
            />
            {geometry.links.map(({ name, point }, index) => (
              <g key={name}>
                <circle cx={point.x} cy={point.y} r={index === 0 ? 11 : 7} fill="#0b1820" stroke="#a5f3fc" strokeWidth="2" />
                <text x={point.x + 11} y={point.y - 12} fill="#cbd5e1" fontSize="10">{name}</text>
              </g>
            ))}
            <g transform="translate(56 355)">
              <path d="M0 0 L48 0" stroke="#fb7185" strokeWidth="2" />
              <path d="M0 0 L-24 -17" stroke="#4ade80" strokeWidth="2" />
              <path d="M0 0 L0 -42" stroke="#60a5fa" strokeWidth="2" />
              <text x="52" y="4" fill="#fb7185" fontSize="10">X</text>
              <text x="-36" y="-22" fill="#4ade80" fontSize="10">Y</text>
              <text x="7" y="-42" fill="#60a5fa" fontSize="10">Z</text>
            </g>
            <text x="18" y="24" fill="#64748b" fontSize="10" letterSpacing="2">PROFILE FK · METRES</text>
            <text x="582" y="408" textAnchor="end" fill="#64748b" fontSize="10">
              {robot?.diagnostics.environment ?? "unavailable"}
            </text>
          </svg>
        ) : (
          <div className="flex h-[360px] flex-col items-center justify-center gap-3 px-6 text-center">
            <div className="rounded-full border border-slate-700 bg-slate-800/70 p-4">
              <Crosshair className="h-7 w-7 text-slate-500" />
            </div>
            <div>
              <p className="text-sm font-medium text-slate-300">No articulated pose available</p>
              <p className="mt-1 max-w-sm text-xs leading-relaxed text-slate-500">
                {robot?.viewer.reason ?? "Select a robot to inspect its model."}
              </p>
            </div>
          </div>
        )}

        <div className="absolute right-3 top-3 flex flex-wrap gap-1.5">
          {(["top", "front", "side", "reset"] as const).map((preset) => (
            <button
              key={preset}
              type="button"
              onClick={() => setPreset(preset)}
              className="rounded border border-slate-700 bg-[#0b151a]/90 px-2 py-1 font-mono text-[9px] uppercase tracking-wide text-slate-400 hover:border-cyan-400/50 hover:text-cyan-200"
            >{preset}</button>
          ))}
        </div>
        <div className="absolute bottom-3 right-3 flex items-center gap-2 rounded-md border border-slate-700/80 bg-[#0b151a]/90 px-2.5 py-1.5 text-[10px] text-slate-400">
          Drag to orbit · scroll to zoom
        </div>
      </div>
      <div className="flex flex-wrap items-center justify-between gap-2 border-t border-slate-700/70 px-4 py-2.5 text-[11px] text-slate-500">
        <span>Base: {robot?.profile.kinematics.base_frame ?? "—"} · Tool: {robot?.profile.kinematics.tool_frame ?? "—"}</span>
        <span className="flex items-center gap-1.5"><RotateCcw className="h-3 w-3" /> Profile FK · source: {source}</span>
      </div>
    </section>
  );
}
