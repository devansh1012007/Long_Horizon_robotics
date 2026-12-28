import type {
  CalibrationStatus,
  CameraSnapshot,
  JogResponse,
  LeaseResponse,
  ManipulationTask,
  RobotDetail,
  RobotProfileExport,
  RobotProfileValidation,
  RobotProfileDocument,
} from "./types";

export class RobotStudioApiError extends Error {
  constructor(
    message: string,
    readonly status: number,
  ) {
    super(message);
    this.name = "RobotStudioApiError";
  }
}

async function request<T>(path: string, init?: RequestInit): Promise<T> {
  const response = await fetch(`/api/robot-studio/${path}`, {
    ...init,
    cache: "no-store",
    headers: {
      ...(init?.body ? { "Content-Type": "application/json" } : {}),
      ...init?.headers,
    },
  });
  const payload = await response.json().catch(() => ({}));
  if (!response.ok) {
    const reason = payload.detail ?? payload.error ?? response.statusText;
    throw new RobotStudioApiError(String(reason || "Robot Studio request failed"), response.status);
  }
  return payload as T;
}

export const robotStudioApi = {
  robots: () => request<{ robots: RobotDetail[] }>("robots"),
  robot: (id: string) => request<RobotDetail>(`robots/${encodeURIComponent(id)}`),
  connect: (id: string) =>
    request<RobotDetail>(`robots/${encodeURIComponent(id)}/connect`, { method: "POST" }),
  disconnect: (id: string) =>
    request<RobotDetail>(`robots/${encodeURIComponent(id)}/disconnect`, { method: "POST" }),
  camera: (id: string) =>
    request<CameraSnapshot>(`robots/${encodeURIComponent(id)}/camera`),
  calibration: (id: string) =>
    request<CalibrationStatus>(`robots/${encodeURIComponent(id)}/calibration`),
  acquireLease: (id: string) =>
    request<LeaseResponse>(`robots/${encodeURIComponent(id)}/control-lease`, {
      method: "POST",
      body: JSON.stringify({ mode: "manual", ttl_s: 15 }),
    }),
  heartbeatLease: (id: string, sessionId: string) =>
    request<LeaseResponse>(`robots/${encodeURIComponent(id)}/control-lease/heartbeat`, {
      method: "POST",
      body: JSON.stringify({ session_id: sessionId, ttl_s: 15 }),
    }),
  releaseLease: (id: string, sessionId: string) =>
    request<{ released: boolean }>(`robots/${encodeURIComponent(id)}/control-lease`, {
      method: "DELETE",
      body: JSON.stringify({ session_id: sessionId }),
    }),
  arm: (id: string, sessionId: string) =>
    request<{ armed: boolean }>(`robots/${encodeURIComponent(id)}/arm`, {
      method: "POST",
      body: JSON.stringify({ session_id: sessionId, explicit_confirmation: true }),
    }),
  jogStep: (id: string, sessionId: string, joint: string, direction: -1 | 1) =>
    request<JogResponse>(`robots/${encodeURIComponent(id)}/jog-step`, {
      method: "POST",
      body: JSON.stringify({
        session_id: sessionId,
        joint,
        direction,
        speed_rad_s: 0.12,
        duration_s: 0.12,
      }),
    }),
  stop: (id: string, sessionId?: string) =>
    request<{ stopped: boolean; physical_estop: boolean; reason?: string }>(
      `robots/${encodeURIComponent(id)}/stop`,
      {
        method: "POST",
        body: JSON.stringify(sessionId ? { session_id: sessionId } : {}),
      },
    ),
  fitPlanarCalibration: (
    id: string,
    payload: {
      image_points: number[][];
      world_points: number[][];
      image_width: number;
      image_height: number;
      table_z: number;
    },
  ) =>
    request<{ version: number; rms_m: number; max_rms_m: number; approved: false }>(
      `robots/${encodeURIComponent(id)}/calibration/fit-planar`,
      { method: "POST", body: JSON.stringify(payload) },
    ),
  approveCalibration: (id: string) =>
    request<{ version: number; approved: true; approved_by: string }>(
      `robots/${encodeURIComponent(id)}/calibration/approve`,
      { method: "POST", body: "{}" },
    ),

  profile: (id: string) =>
    request<RobotProfileExport>(`robots/${encodeURIComponent(id)}/profile`),
  validateProfile: (payload: {
    profile?: RobotProfileDocument;
    profile_yaml?: string;
  }) =>
    request<RobotProfileValidation>("profiles/validate", {
      method: "POST",
      body: JSON.stringify(payload),
    }),

  tasks: (id: string) =>
    request<{ tasks: ManipulationTask[] }>(`robots/${encodeURIComponent(id)}/tasks`),
  createTask: (id: string, payload: {
    task_graph: Record<string, unknown>;
    step_plans: Record<string, Record<string, unknown>>;
  }) =>
    request<ManipulationTask>(`robots/${encodeURIComponent(id)}/tasks`, {
      method: "POST",
      body: JSON.stringify(payload),
    }),
  executeTaskStep: (id: string, taskId: string, stepId: string, sessionId: string) =>
    request<ManipulationTask>(
      `robots/${encodeURIComponent(id)}/tasks/${encodeURIComponent(taskId)}/steps/${encodeURIComponent(stepId)}/execute`,
      {
        method: "POST",
        body: JSON.stringify({ session_id: sessionId, explicit_confirmation: true }),
      },
    ),
  recoverTaskStep: (
    id: string,
    taskId: string,
    stepId: string,
    sessionId: string,
    action: string,
  ) =>
    request<ManipulationTask>(
      `robots/${encodeURIComponent(id)}/tasks/${encodeURIComponent(taskId)}/steps/${encodeURIComponent(stepId)}/recover`,
      {
        method: "POST",
        body: JSON.stringify({ session_id: sessionId, explicit_confirmation: true, action }),
      },
    ),
  revalidateTaskStep: (id: string, taskId: string, stepId: string) =>
    request<ManipulationTask>(
      `robots/${encodeURIComponent(id)}/tasks/${encodeURIComponent(taskId)}/steps/${encodeURIComponent(stepId)}/revalidate`,
      { method: "POST", body: "{}" },
    ),

};
