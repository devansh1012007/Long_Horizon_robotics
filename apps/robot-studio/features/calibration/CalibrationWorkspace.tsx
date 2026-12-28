"use client";

import { useMemo, useState } from "react";
import { AlertTriangle, CheckCircle2, Crosshair, FileCheck2, Ruler, Save } from "lucide-react";
import type { CalibrationStatus, CameraSnapshot, RobotDetail } from "../../lib/types";
import { CameraPanel } from "../camera-view/CameraPanel";

type Pair = { imageX: string; imageY: string; worldX: string; worldY: string };
type Props = {
  robot: RobotDetail | null;
  camera: CameraSnapshot | null;
  calibration: CalibrationStatus | null;
  busy: boolean;
  onFit: (payload: {
    image_points: number[][];
    world_points: number[][];
    image_width: number;
    image_height: number;
    table_z: number;
  }) => Promise<void>;
  onApprove: () => Promise<void>;
};

const emptyPair = (): Pair => ({ imageX: "", imageY: "", worldX: "", worldY: "" });

export function CalibrationWorkspace({
  robot, camera, calibration, busy, onFit, onApprove,
}: Props) {
  const [pairs, setPairs] = useState<Pair[]>([emptyPair(), emptyPair(), emptyPair(), emptyPair()]);
  const [imageWidth, setImageWidth] = useState("");
  const [imageHeight, setImageHeight] = useState("");
  const [tableZ, setTableZ] = useState("0");
  const [localError, setLocalError] = useState<string | null>(null);

  const frameWidth = camera?.frame?.width ?? Number(imageWidth);
  const frameHeight = camera?.frame?.height ?? Number(imageHeight);
  const validPairs = useMemo(() => pairs.filter((pair) =>
    [pair.imageX, pair.imageY, pair.worldX, pair.worldY].every((value) => value.trim() !== "")
  ), [pairs]);

  const updatePair = (index: number, key: keyof Pair, value: string) => {
    setPairs((current) => current.map((pair, i) => i === index ? { ...pair, [key]: value } : pair));
  };

  const submitFit = async () => {
    setLocalError(null);
    if (!robot) return;
    if (validPairs.length < 4) {
      setLocalError("Enter at least four complete measured point pairs.");
      return;
    }
    const numbers = validPairs.map((pair) => [
      Number(pair.imageX), Number(pair.imageY), Number(pair.worldX), Number(pair.worldY),
    ]);
    if (numbers.some((row) => row.some((value) => !Number.isFinite(value)))) {
      setLocalError("All point coordinates must be finite numbers.");
      return;
    }
    const width = Number(imageWidth || frameWidth);
    const height = Number(imageHeight || frameHeight);
    const z = Number(tableZ);
    if (!Number.isInteger(width) || width <= 0 || !Number.isInteger(height) || height <= 0) {
      setLocalError("Use the actual camera image width and height.");
      return;
    }
    if (!Number.isFinite(z)) {
      setLocalError("Table height must be finite.");
      return;
    }
    try {
      await onFit({
        image_points: numbers.map((row) => [row[0], row[1]]),
        world_points: numbers.map((row) => [row[2], row[3]]),
        image_width: width,
        image_height: height,
        table_z: z,
      });
    } catch (error) {
      setLocalError(error instanceof Error ? error.message : "Calibration fit failed.");
    }
  };

  const markers = validPairs.map((pair, index) => ({
    id: index + 1,
    x: Number(pair.imageX),
    y: Number(pair.imageY),
  })).filter((point) => Number.isFinite(point.x) && Number.isFinite(point.y));

  return (
    <div className="grid gap-4 2xl:grid-cols-[minmax(0,1.15fr)_minmax(440px,0.85fr)]">
      <div className="space-y-4">
        <section className="rounded-xl border border-slate-700/70 bg-[#101c22]">
          <div className="border-b border-slate-700/70 px-4 py-3">
            <div className="flex items-center gap-2">
              <Crosshair className="h-4 w-4 text-cyan-300" />
              <h2 className="text-sm font-semibold text-slate-100">Tabletop calibration</h2>
            </div>
            <p className="mt-1 text-xs text-slate-500">
              Pair measured image pixels with measured coordinates on the robot workspace plane.
            </p>
          </div>
          <div className="grid gap-3 p-4 sm:grid-cols-2">
            <label className="text-xs text-slate-400">
              Image width (px)
              <input
                value={imageWidth}
                onChange={(event) => setImageWidth(event.target.value)}
                placeholder={camera?.frame ? String(camera.frame.width) : "actual frame width"}
                inputMode="numeric"
                className="mt-1.5 w-full rounded-md border border-slate-700 bg-[#0b151a] px-3 py-2 font-mono text-sm text-slate-100 outline-none focus:border-cyan-500"
              />
            </label>
            <label className="text-xs text-slate-400">
              Image height (px)
              <input
                value={imageHeight}
                onChange={(event) => setImageHeight(event.target.value)}
                placeholder={camera?.frame ? String(camera.frame.height) : "actual frame height"}
                inputMode="numeric"
                className="mt-1.5 w-full rounded-md border border-slate-700 bg-[#0b151a] px-3 py-2 font-mono text-sm text-slate-100 outline-none focus:border-cyan-500"
              />
            </label>
            <label className="text-xs text-slate-400 sm:col-span-2">
              Table Z in robot base frame (m)
              <input
                value={tableZ}
                onChange={(event) => setTableZ(event.target.value)}
                inputMode="decimal"
                className="mt-1.5 w-full rounded-md border border-slate-700 bg-[#0b151a] px-3 py-2 font-mono text-sm text-slate-100 outline-none focus:border-cyan-500"
              />
            </label>
          </div>

          <div className="overflow-x-auto border-t border-slate-800">
            <table className="w-full min-w-[620px] text-left text-xs">
              <thead className="bg-[#0b151a] text-[10px] uppercase tracking-[0.14em] text-slate-500">
                <tr>
                  <th className="px-4 py-3">Point</th>
                  <th className="px-3 py-3">Image X (px)</th>
                  <th className="px-3 py-3">Image Y (px)</th>
                  <th className="px-3 py-3">Workspace X (m)</th>
                  <th className="px-3 py-3">Workspace Y (m)</th>
                </tr>
              </thead>
              <tbody>
                {pairs.map((pair, index) => (
                  <tr key={index} className="border-t border-slate-800">
                    <td className="px-4 py-2.5 font-mono text-cyan-200">P{index + 1}</td>
                    {(["imageX", "imageY", "worldX", "worldY"] as const).map((key) => (
                      <td key={key} className="px-2 py-2">
                        <input
                          value={pair[key]}
                          onChange={(event) => updatePair(index, key, event.target.value)}
                          inputMode="decimal"
                          aria-label={`Point ${index + 1} ${key}`}
                          className="w-full rounded border border-slate-700 bg-[#0b151a] px-2 py-2 font-mono text-xs text-slate-100 outline-none focus:border-cyan-500"
                        />
                      </td>
                    ))}
                  </tr>
                ))}
              </tbody>
            </table>
          </div>

          <div className="flex flex-wrap items-center justify-between gap-3 border-t border-slate-800 px-4 py-3">
            <button
              type="button"
              onClick={() => setPairs((current) => [...current, emptyPair()])}
              className="text-xs text-cyan-300 hover:text-cyan-100"
            >+ Add correspondence</button>
            <button
              type="button"
              onClick={() => void submitFit()}
              disabled={!robot || busy}
              className="inline-flex items-center gap-2 rounded-md bg-cyan-500 px-3 py-2 text-xs font-semibold text-slate-950 hover:bg-cyan-300 disabled:cursor-not-allowed disabled:opacity-40"
            >
              <Ruler className="h-3.5 w-3.5" /> {busy ? "Fitting…" : "Fit pending calibration"}
            </button>
          </div>
          {localError && <p className="px-4 pb-3 text-xs text-rose-300">{localError}</p>}
        </section>

        <section className="rounded-xl border border-slate-700/70 bg-[#101c22] p-4">
          <div className="flex items-center gap-2">
            {calibration?.approved
              ? <CheckCircle2 className="h-4 w-4 text-emerald-300" />
              : <AlertTriangle className="h-4 w-4 text-amber-300" />}
            <h3 className="text-sm font-semibold text-slate-100">Current calibration</h3>
          </div>
          {calibration?.available ? (
            <div className="mt-3 grid gap-3 sm:grid-cols-2 xl:grid-cols-4">
              <Metric label="Version" value={`v${calibration.version}`} />
              <Metric label="Planar RMS" value={calibration.homography_rms_m == null ? "—" : `${(calibration.homography_rms_m * 1000).toFixed(2)} mm`} />
              <Metric label="Approval" value={calibration.approved ? "APPROVED" : "PENDING"} />
              <Metric label="Runtime state" value={calibration.active_for_runtime ? "ACTIVE" : "NOT LOADED"} />
            </div>
          ) : (
            <p className="mt-2 text-xs text-slate-500">{calibration?.reason ?? "No calibration artifact is registered."}</p>
          )}
          {calibration?.available && !calibration.approved && (
            <div className="mt-4 flex flex-wrap items-center justify-between gap-3 rounded-lg border border-amber-500/25 bg-amber-500/5 p-3">
              <p className="max-w-lg text-xs leading-relaxed text-amber-100/80">
                This fit is stored for inspection only. It does not authorize perception or physical movement until an operator explicitly approves it.
              </p>
              <button
                type="button"
                disabled={
                  busy ||
                  calibration.homography_rms_m == null ||
                  calibration.homography_rms_m > (calibration.max_reprojection_rms_m ?? 0.005)
                }
                onClick={() => void onApprove()}
                className="inline-flex items-center gap-2 rounded-md border border-amber-400/50 px-3 py-2 text-xs font-semibold text-amber-100 hover:bg-amber-400/10 disabled:cursor-not-allowed disabled:opacity-40"
              >
                <FileCheck2 className="h-3.5 w-3.5" /> Approve calibration
              </button>
            </div>
          )}
          {calibration?.approved && (
            <p className={`mt-3 text-xs leading-relaxed ${calibration.active_for_runtime ? "text-emerald-200/80" : "text-amber-200/80"}`}>
              Approved by {calibration.approved_by ?? "operator"} · approval is recorded in the local calibration artifact.
              {calibration.active_for_runtime
                ? " This exact calibration version is loaded by the runtime perception service and matches the robot profile."
                : " It is not active for motion review yet. The trusted local host must load this exact version into PerceptionService and update the robot profile calibration version before using it for motion."}
            </p>
          )}
        </section>
      </div>

      <div className="space-y-4">
        <div className="relative">
          <CameraPanel snapshot={camera} compact />
          {camera?.image_data_url && camera.frame && markers.length > 0 && (
            <div
              className="pointer-events-none absolute left-0 right-0 top-[52px] mx-auto w-full"
              style={{ aspectRatio: `${camera.frame.width} / ${camera.frame.height}` }}
            >
              {markers.map((marker) => (
                <span
                  key={marker.id}
                  className="absolute flex h-6 w-6 -translate-x-1/2 -translate-y-1/2 items-center justify-center rounded-full border border-amber-300 bg-amber-400/90 font-mono text-[10px] font-bold text-slate-950 shadow"
                  style={{
                    left: `${(marker.x / camera.frame!.width) * 100}%`,
                    top: `${(marker.y / camera.frame!.height) * 100}%`,
                  }}
                >{marker.id}</span>
              ))}
            </div>
          )}
        </div>
        <section className="rounded-xl border border-slate-700/70 bg-[#101c22] p-4">
          <div className="flex items-center gap-2 text-sm font-semibold text-slate-100">
            <Save className="h-4 w-4 text-cyan-300" /> Calibration procedure
          </div>
          <ol className="mt-3 space-y-2.5 text-xs leading-relaxed text-slate-400">
            <li><b className="mr-2 font-mono text-cyan-300">01</b> Confirm the camera identity and actual image dimensions.</li>
            <li><b className="mr-2 font-mono text-cyan-300">02</b> Measure four or more non-collinear points on the workspace plane.</li>
            <li><b className="mr-2 font-mono text-cyan-300">03</b> Enter pixel coordinates and corresponding robot-frame metres.</li>
            <li><b className="mr-2 font-mono text-cyan-300">04</b> Fit and inspect the reprojection RMS. The API enforces the 5 mm limit.</li>
            <li><b className="mr-2 font-mono text-cyan-300">05</b> Approve as a separate operator action; old versions remain available.</li>
          </ol>
          <p className="mt-4 rounded-md border border-slate-700 bg-[#0b151a] p-3 text-[11px] text-slate-500">
            This page provides planar tabletop calibration. General 3D RGB-D use still requires calibrated intrinsics and measured camera-to-robot extrinsics.
          </p>
        </section>
      </div>
    </div>
  );
}

function Metric({ label, value }: { label: string; value: string }) {
  return (
    <div className="rounded-lg border border-slate-700 bg-[#0b151a] px-3 py-3">
      <p className="text-[10px] uppercase tracking-[0.14em] text-slate-600">{label}</p>
      <p className="mt-1 font-mono text-sm text-slate-100">{value}</p>
    </div>
  );
}
