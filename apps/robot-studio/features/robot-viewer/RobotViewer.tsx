"use client";

import { Box, Crosshair, Eye, RotateCcw } from "lucide-react";
import { useMemo } from "react";
import type { RobotDetail } from "../../lib/types";

type Props = { robot: RobotDetail | null };

function project(points: number[][]) {
  const projected = points.map(([x, y, z]) => ({
    x: (x - y) * 1.08,
    y: z * 1.42 - (x + y) * 0.48,
  }));
  const xs = projected.map((p) => p.x);
  const ys = projected.map((p) => p.y);
  const minX = Math.min(...xs);
  const maxX = Math.max(...xs);
  const minY = Math.min(...ys);
  const maxY = Math.max(...ys);
  const spanX = Math.max(maxX - minX, 0.12);
  const spanY = Math.max(maxY - minY, 0.12);
  const scale = Math.min(390 / spanX, 255 / spanY);
  return projected.map((p) => ({
    x: 300 + (p.x - (minX + maxX) / 2) * scale,
    y: 215 - (p.y - (minY + maxY) / 2) * scale,
  }));
}

export function RobotViewer({ robot }: Props) {
  const geometry = useMemo(() => {
    if (!robot?.viewer.available || !robot.viewer.links.length) return null;
    const positions = robot.viewer.links.map((link) => link.position_m);
    const points = project(positions);
    return {
      points,
      polyline: points.map((point) => `${point.x},${point.y}`).join(" "),
      links: robot.viewer.links.map((link, index) => ({
        ...link,
        point: points[index],
      })),
    };
  }, [robot?.viewer]);

  const source = robot?.viewer.state_source ?? "none";
  const sourceLabel = source === "measured"
    ? "MEASURED FK"
    : source === "commanded"
      ? "COMMANDED FK · NOT FEEDBACK"
      : "MODEL NOT AVAILABLE";

  return (
    <section className="overflow-hidden rounded-xl border border-slate-700/70 bg-[#101c22]">
      <div className="flex items-center justify-between border-b border-slate-700/70 px-4 py-3">
        <div className="flex items-center gap-2">
          <Box className="h-4 w-4 text-cyan-300" />
          <div>
            <h2 className="text-sm font-semibold text-slate-100">Articulated model</h2>
            <p className="text-[11px] text-slate-500">
              {robot?.profile.kinematics.model_type === "urdf"
                ? robot.profile.kinematics.model_path
                : "No URDF / kinematic model configured"}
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
            aria-label={`Forward kinematics viewer for ${robot?.robot.name}`}
            className="h-[330px] w-full"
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
            <path d="M300 30 L300 395 M70 215 L530 215" stroke="#263a42" strokeWidth="1" strokeDasharray="3 8" />
            <polyline
              points={geometry.polyline}
              fill="none"
              stroke="#071318"
              strokeWidth="19"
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
            {geometry.points.length > 0 && (
              <g transform="translate(56 355)">
                <path d="M0 0 L48 0" stroke="#fb7185" strokeWidth="2" />
                <path d="M0 0 L-24 -17" stroke="#4ade80" strokeWidth="2" />
                <path d="M0 0 L0 -42" stroke="#60a5fa" strokeWidth="2" />
                <text x="52" y="4" fill="#fb7185" fontSize="10">X</text>
                <text x="-36" y="-22" fill="#4ade80" fontSize="10">Y</text>
                <text x="7" y="-42" fill="#60a5fa" fontSize="10">Z</text>
              </g>
            )}
            <text x="18" y="24" fill="#64748b" fontSize="10" letterSpacing="2">PROFILE FK · METRES</text>
            <text x="582" y="408" textAnchor="end" fill="#64748b" fontSize="10">
              {robot?.diagnostics.environment ?? "unavailable"}
            </text>
          </svg>
        ) : (
          <div className="flex h-[330px] flex-col items-center justify-center gap-3 px-6 text-center">
            <div className="rounded-full border border-slate-700 bg-slate-800/70 p-4">
              <Crosshair className="h-7 w-7 text-slate-500" />
            </div>
            <div>
              <p className="text-sm font-medium text-slate-300">No live articulated pose</p>
              <p className="mt-1 max-w-sm text-xs leading-relaxed text-slate-500">
                {robot?.viewer.reason ?? "Select a robot to inspect its model."}
              </p>
            </div>
          </div>
        )}

        <div className="absolute bottom-3 right-3 flex items-center gap-2 rounded-md border border-slate-700/80 bg-[#0b151a]/90 px-2.5 py-1.5 text-[10px] text-slate-400">
          <Eye className="h-3 w-3" />
          <span>Forward kinematics · profile joint order</span>
        </div>
      </div>
      <div className="flex flex-wrap items-center justify-between gap-2 border-t border-slate-700/70 px-4 py-2.5 text-[11px] text-slate-500">
        <span>Base: {robot?.profile.kinematics.base_frame ?? "—"} · Tool: {robot?.profile.kinematics.tool_frame ?? "—"}</span>
        <span className="flex items-center gap-1.5"><RotateCcw className="h-3 w-3" /> Model refreshes with telemetry</span>
      </div>
    </section>
  );
}
