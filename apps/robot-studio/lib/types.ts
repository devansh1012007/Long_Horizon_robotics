export type JointReading = {
  name: string;
  lower: number | null;
  upper: number | null;
  commanded: number | null;
  measured: number | null;
  velocity: number | null;
  fault: boolean;
};

export type RobotDetail = {
  robot: {
    id: string;
    name: string;
    manufacturer: string;
    model: string;
    adapter: string;
  };
  profile: {
    version: number;
    calibration_version: number;
    kinematics: {
      model_type: string;
      model_path: string | null;
      base_frame: string;
      tool_frame: string;
      joint_order: string[];
    };
    workspace: { min: number[]; max: number[] };
    safety: {
      require_calibration: boolean;
      require_camera: boolean;
      maximum_command_age_ms: number;
    };
    actuators: Array<{
      joint: string;
      min_position: number;
      max_position: number;
      max_velocity: number | null;
    }>;
    gripper?: { type: string; max_width: number; min_width: number };
  };
  diagnostics: {
    runtime_id: string;
    robot_id: string;
    environment: string;
    state: string;
    connected: boolean;
    fault_active?: boolean;
    fault_reason?: string | null;
    emergency_stop?: boolean;
    telemetry_age_s?: number | null;
    commissioning_blockers?: string[];
    capabilities?: Record<string, boolean | string | number>;
    diagnostics_error?: string;
  };
  state: {
    connected: boolean;
    fault_active: boolean;
    fault_reason: string | null;
    emergency_stop: boolean;
    timestamp: number;
    joints: Array<{
      name: string;
      commanded: number | null;
      measured: number | null;
      velocity: number | null;
      fault: boolean;
    }>;
    gripper: {
      state: string;
      commanded_width: number | null;
      measured_width: number | null;
      measured_force: number | null;
    } | null;
  } | null;
  capabilities: Record<string, boolean | string | number> | null;
  telemetry: {
    sequence: number | null;
    age_s: number;
    source: "measured" | "commanded";
    extras: Record<string, unknown>;
  } | null;
  joints: JointReading[];
  lease: {
    user_id: string;
    robot_id: string;
    session_id: string;
    mode: string;
    granted_at: number;
    expires_at: number;
    last_heartbeat: number;
  } | null;
  manual_control: {
    armed: boolean;
    feedback_required_for_hardware_jog: boolean;
    jog_step_max_duration_s: number;
    jog_speed_limit_rad_s: number;
  };
  viewer: {
    available: boolean;
    reason: string | null;
    state_source: "measured" | "commanded" | "none";
    links: Array<{ name: string; position_m: number[] }>;
  };
  last_safety_verdict: {
    accepted: boolean;
    reason: string | null;
    violations: Array<Record<string, unknown>>;
    checked_profile_version: number;
    checked_calibration_version: number;
    checked_at: number;
  } | null;
  camera_configured: boolean;
};

export type CameraSnapshot = {
  available: boolean;
  frozen: boolean;
  preview_only?: boolean;
  reason: string | null;
  camera_health: Record<string, unknown> | null;
  frame: {
    camera_id: string;
    frame_id: number;
    timestamp: number;
    width: number;
    height: number;
    calibration_version: number;
    health: string;
    quality: number;
    depth_available: boolean;
  } | null;
  image_data_url: string | null;
  objects: Array<{
    object_id: string;
    class_name: string;
    position: number[];
    dimensions: number[];
    confidence: number;
    covariance: number[];
  }>;
};

export type CalibrationStatus = {
  available: boolean;
  reason?: string;
  camera_id?: string;
  version?: number;
  approved?: boolean;
  active_for_runtime?: boolean;
  approved_by?: string | null;
  created_at?: number;
  image_width?: number;
  image_height?: number;
  usable_for_planar_perception?: boolean;
  usable_for_3d_perception?: boolean;
  homography_rms_m?: number | null;
  max_reprojection_rms_m?: number;
  extrinsics_rms_m?: number | null;
  versions?: number[];
};

export type LeaseResponse = {
  lease: NonNullable<RobotDetail["lease"]>;
};

export type JogResponse = {
  accepted: boolean;
  execution_id: string;
  environment: string;
  joint: string;
  target_rad: number;
  duration_s: number;
  safety_verdict: NonNullable<RobotDetail["last_safety_verdict"]>;
};


export type TaskVerification = {
  matched?: boolean;
  verified?: boolean;
  confidence?: number;
  reason?: string | null;
  observation_age_s?: number | null;
  fault_hypotheses?: string[];
  invariant_violations?: string[];
  observed_pose?: number[] | null;
  delta_m?: number | null;
};

export type TaskRecoveryDecision = {
  chosen: string;
  escalate?: boolean;
  report?: Record<string, unknown> | null;
  feasible?: Array<[string, number] | { action: string; expected_cost?: number }>;
  cost_terms?: Record<string, number>;
};

export type TaskOutcome = {
  verified?: boolean;
  reason?: string;
  verification?: TaskVerification;
  invariant_violations?: string[];
  diagnosis?: { argmax: string; posterior: Record<string, number> };
  recovery_decision?: TaskRecoveryDecision;
  probe_suggestion?: { name: string; expected_information_gain: number } | null;
  observation_record_id?: string | null;
  recovery_required?: boolean;
  revalidated?: boolean;
};

export type ManipulationTaskStep = {
  step_id: string;
  skill: string;
  args: Record<string, unknown>;
  preconditions: string[];
  effects: string[];
  dependencies: string[];
  status: "pending" | "executing" | "verified" | "stale" | "recovery_required" | "blocked" | string;
  attempts: number;
  recovery_attempts: number;
  last_outcome: TaskOutcome | null;
  last_recovery: Record<string, unknown> | null;
  recovery_options: string[];
};

export type ManipulationTask = {
  task_id: string;
  owner_id: string;
  label: string;
  status: "ready" | "running" | "recovery_required" | "completed" | "blocked" | string;
  created_at: number;
  steps: ManipulationTaskStep[];
  verified_steps: string[];
  stale_steps: string[];
  last_failure: Record<string, unknown> | null;
  invariants: string[];
  active_invariants: string[];
  violated_invariants: string[];
  task_graph?: Record<string, unknown>;
};


export type RobotProfileDocument = Record<string, unknown>;

export type CompatibilityIssue = {
  code: string;
  message: string;
  severity: "blocker" | "warning" | string;
};

export type RobotCompatibilityReport = {
  robot_id: string;
  adapter_key: string;
  environment: string;
  status: "ready" | "limited" | "blocked" | "unverified" | string;
  motion_ready: boolean;
  gripper_ready: boolean;
  features: Record<string, boolean>;
  blockers: CompatibilityIssue[];
  warnings: CompatibilityIssue[];
  checks: CompatibilityIssue[];
};

export type RobotProfileExport = {
  profile: RobotProfileDocument;
  json: string;
  yaml: string;
  compatibility: RobotCompatibilityReport;
  read_only: boolean;
};

export type RobotProfileValidation = {
  valid: boolean;
  profile: RobotProfileDocument;
  profile_id: string;
  adapter: string;
  joint_count: number;
  coordinate_convention: Record<string, string>;
  activation: "host_configuration_required" | string;
  message: string;
};
