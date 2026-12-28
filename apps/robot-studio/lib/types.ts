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
