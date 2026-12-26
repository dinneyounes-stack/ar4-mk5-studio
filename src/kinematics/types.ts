/**
 * Shared TypeScript Contracts for AR4-MK5 6-DOF Kinematics & Pick-and-Place Workcell Simulator.
 *
 * Coordinate Convention:
 * - Standard Robotics Z-Up right-handed frame in millimeters (mm) and degrees (deg).
 * - All 3x3 (`Mat3`) and 4x4 (`Mat4`) matrices are stored in ROW-MAJOR order:
 *   Mat4[row * 4 + col], where translation is [m[3], m[7], m[11]].
 */

export type Vec3 = [number, number, number];
export type Vec6 = [number, number, number, number, number, number];

/** 3x3 row-major matrix (9 floats). */
export type Mat3 = [
  number, number, number,
  number, number, number,
  number, number, number,
];

/** 4x4 row-major homogeneous transform matrix (16 floats). */
export type Mat4 = [
  number, number, number, number,
  number, number, number, number,
  number, number, number, number,
  number, number, number, number,
];

/** Unit quaternion { w, x, y, z }. */
export interface Quaternion {
  w: number;
  x: number;
  y: number;
  z: number;
}

/** Intrinsic ZYX Euler angles in degrees: R = Rz(rz) * Ry(ry) * Rx(rx). */
export interface EulerZYX {
  rz: number;
  ry: number;
  rx: number;
}

export interface DHJointParam {
  /** 1-indexed joint number (1..6). */
  joint: number;
  /** Human-readable joint label, e.g. "J1 Base Yaw". */
  name: string;
  /** Standard DH theta offset added to joint variable q_i (deg). */
  thetaOffsetDeg: number;
  /** Standard DH link twist alpha_i (deg). */
  alphaDeg: number;
  /** Standard DH link length a_i (mm). */
  aMm: number;
  /** Standard DH link offset d_i (mm). */
  dMm: number;
  /** Lower joint travel limit (deg). */
  minDeg: number;
  /** Upper joint travel limit (deg). */
  maxDeg: number;
  /** Stepper motor steps per degree. */
  stepsPerDeg: number;
  /** Matching CATIA V5 rigid sub-assembly identifier. */
  subassembly: string;
}

export interface RobotConfig {
  name: string;
  joints: DHJointParam[];
  /** Tool Center Point offset [tx, ty, tz] in mm expressed in Frame 6 (tool flange). */
  tcpOffset: Vec3;
}

export interface FKResult {
  /** Cumulative frames [T0_0, T0_1, T0_2, T0_3, T0_4, T0_5, T0_6] (length 7). */
  frames: Mat4[];
  /** Origins [p0, p1, p2, p3, p4, p5, p6] in mm (length 7). */
  jointPositions: Vec3[];
  /** Flange transform T0_6 (excluding TCP offset). */
  flangeTransform: Mat4;
  /** Tool Center Point transform T0_6 * Translate(tcpOffset). */
  tcpTransform: Mat4;
  /** TCP world position [x, y, z] in mm. */
  position: Vec3;
  /** TCP intrinsic ZYX Euler orientation in degrees. */
  eulerZYX: EulerZYX;
  /** TCP unit quaternion orientation. */
  quaternion: Quaternion;
  /** Rounded motor step counts for J1..J6. */
  stepCounts: Vec6;
}

export interface SingularityFlags {
  /** Wrist singularity: J4 and J6 axes collinear (q5 near 0 deg in Excel DH convention). */
  wrist: boolean;
  /** Elbow singularity: arm near full extension or fold (q3 near -90 deg or +90 deg). */
  elbow: boolean;
  /** Shoulder singularity: wrist center near J1 vertical axis. */
  shoulder: boolean;
  /** True if any singularity condition is active. */
  any: boolean;
  /** 1-indexed joint numbers affected by active singularities. */
  affectedJoints: number[];
  /** Human-readable engineering diagnostic warnings. */
  warnings: string[];
}

export interface JacobianResult {
  /** 6x6 geometric Jacobian in base frame (rows 0..2 linear mm/rad, rows 3..5 angular rad/rad). */
  matrix: number[][];
  /** Descending singular values [s1..s6] computed on length-normalized Jacobian. */
  singularValues: number[];
  /** Yoshikawa manipulability index sqrt(det(J * J^T)) = prod(singularValues). */
  manipulability: number;
  /** Normalized manipulability index clamped to [0, 1] for UI gauges. */
  normalizedManipulability: number;
  /** Condition number sigma_max / max(sigma_min, eps). */
  conditionNumber: number;
  /** Active singularity diagnostics. */
  singularities: SingularityFlags;
}

// ---------------------------------------------------------------------------
// End-of-Arm Tooling (EOAT), Safety & Workcell Contracts
// ---------------------------------------------------------------------------

export type EOATType = 'none' | 'gripper' | 'suction' | 'magnet';

export interface EOATSpec {
  type: EOATType;
  name: string;
  shortName: string;
  description: string;
  /** Default TCP offset [tx, ty, tz] in mm expressed in Frame {6}. */
  tcpOffset: Vec3;
  /** Overall physical tool length from Frame {6} Z=0 to outermost tip (mm). */
  lengthMm: number;
  /** Approximate outer tip/body radius for floor & self-collision capsules (mm). */
  tipRadiusMm: number;
  /** Maximum TCP-to-target capture radius when attempting a grasp (mm). */
  graspToleranceMm: number;
  /** True if this tool can only lift ferrous workpieces (e.g. Electromagnet). */
  ferrousOnly: boolean;
  /** Maximum clear parallel jaw opening in mm (parallel gripper only). */
  maxOpeningMm?: number;
}

export type ToolAction = 'hold' | 'grab' | 'release';

export interface SafetySettings {
  floorLimitEnabled: boolean;
  floorZMm: number;
  floorMarginMm: number;
  selfCollisionEnabled: boolean;
}

export interface FloorViolationInfo {
  violated: boolean;
  minZMm: number;
  lowestPoint: Vec3;
  offendingPart: string;
  floorZMm: number;
  marginMm: number;
}

export interface SelfCollisionPair {
  linkA: string;
  linkB: string;
  jointIndices: number[];
  clearanceMm: number;
  pointA: Vec3;
  pointB: Vec3;
}

export interface CollisionState {
  floor: FloorViolationInfo;
  selfCollision: boolean;
  selfCollisionPairs: SelfCollisionPair[];
  affectedJoints: number[];
}

export type WorkpieceKind = 'steel_cube' | 'aluminum_cylinder' | 'polymer_block';

export interface WorkpieceTemplate {
  kind: WorkpieceKind;
  label: string;
  dimensionsMm: Vec3;
  radiusMm?: number;
  heightMm: number;
  ferrous: boolean;
  color: string;
  metalness: number;
  roughness: number;
}

export interface WorkpieceObject {
  id: string;
  name: string;
  kind: WorkpieceKind;
  dimensionsMm: Vec3;
  radiusMm?: number;
  heightMm: number;
  ferrous: boolean;
  color: string;
  /** World-space center position [x, y, z] in mm (Z-up robotics frame). */
  position: Vec3;
  quaternion: Quaternion;
  /** Vertical velocity in mm/s during gravity drop. */
  velocityZ: number;
  /** True while actively dropping under gravity after release; false once settled or held. */
  isFalling: boolean;
  attachedToTcp: boolean;
  /** Position offset of object center expressed in local TCP frame while attached (mm). */
  attachOffsetLocal: Vec3;
  /** Relative orientation quaternion q_tcp^-1 * q_obj while attached. */
  attachQuatLocal: Quaternion;
  slotId?: string;
  placedInTarget: boolean;
}

export interface FixtureSlot {
  id: string;
  zone: 'pick' | 'place';
  label: string;
  /** Slot pad top surface center [x, y, padHeightMm] in mm. */
  position: Vec3;
  padHeightMm: number;
  pocketSizeMm: [number, number];
}

export interface FixtureZone {
  id: 'pick' | 'place';
  title: string;
  center: Vec3;
  sizeMm: [number, number, number];
  slots: FixtureSlot[];
}

export type DemoMode = 'none' | 'single_pick_place' | 'palletize_3' | 'custom';

export interface CycleStats {
  activeDemo: DemoMode;
  cycleTimeSec: number;
  currentPhase: string;
  partsPlaced: number;
  totalParts: number;
  lastCycleDurationSec: number | null;
  statusNotice: string | null;
}

// ---------------------------------------------------------------------------
// Live Teleop / Teach Pendant Contracts
// ---------------------------------------------------------------------------

export interface TeleopClickTarget {
  /** Clicked world point [x, y, z] in mm. */
  position: Vec3;
  /** Desired TCP hover destination [x, y, hoverZ] in mm. */
  targetTcpPos: Vec3;
  /** Human-readable target label, e.g. "Steel Cube" or "Worktable". */
  label: string;
  workpieceId?: string;
  createdAtMs: number;
}

export type GraspFeedbackState = 'holding' | 'in_range' | 'incompatible' | 'ready';

export interface TeleopGraspFeedback {
  state: GraspFeedbackState;
  objectName?: string;
  reason?: string;
  distanceMm?: number;
}

// ---------------------------------------------------------------------------
// IK, Trajectory & Workspace Contracts
// ---------------------------------------------------------------------------

export type IKStatus = 'converged' | 'near_limit' | 'unreachable';

export interface IKTarget {
  position: Vec3;
  eulerZYX: EulerZYX;
  quaternion?: Quaternion;
}

export interface IKOptions {
  maxIterations?: number;
  posTolMm?: number;
  rotTolRad?: number;
  dampingBase?: number;
  dampingMax?: number;
  randomRestarts?: number;
  seed?: number;
  /** Optional workcell safety constraints (floor clamping / collision avoidance). */
  safety?: SafetySettings;
  /** Active end-effector type for floor envelope calculation. */
  eoatType?: EOATType;
  /** Half-height (mm) of currently held workpiece, if any. */
  heldObjectHalfHeightMm?: number;
}

export interface IKResult {
  joints: Vec6;
  status: IKStatus;
  converged: boolean;
  positionErrorMm: number;
  orientationErrorDeg: number;
  iterations: number;
  /** 1-indexed joint numbers within 2 deg of their travel limits. */
  nearLimitJoints: number[];
}

export type InterpolationMode = 'joint' | 'cartesian';

export interface Waypoint {
  id: string;
  name: string;
  joints: Vec6;
  /** Travel duration in seconds from the previous waypoint to this waypoint. */
  durationSec: number;
  /** Optional EOAT actuation command executed upon reaching this waypoint. */
  toolAction?: ToolAction;
  /** Optional dwell pause duration (seconds) after reaching this waypoint. */
  dwellSec?: number;
  /** Optional phase label displayed in live cycle telemetry. */
  phaseLabel?: string;
}

export interface TrajectorySample {
  timeSec: number;
  joints: Vec6;
  position: Vec3;
  quaternion: Quaternion;
  reachable: boolean;
  segmentIndex: number;
  toolAction?: ToolAction;
  phaseLabel?: string;
  waypointIndex?: number;
  isDwell?: boolean;
}

export interface TrajectoryResult {
  samples: TrajectorySample[];
  totalDurationSec: number;
  hasUnreachable: boolean;
}

export type WorkspaceColorMode = 'z' | 'radius' | 'manipulability';

export interface WorkspaceSliceConfig {
  enabled: boolean;
  xMin: number;
  xMax: number;
  yMin: number;
  yMax: number;
  zMin: number;
  zMax: number;
}

export interface WorkspaceMetrics {
  sampleCount: number;
  maxHorizontalReachMm: number;
  maxVerticalReachMm: number;
  minZMm: number;
  approxVolumeLiters: number;
  bounds: {
    min: Vec3;
    max: Vec3;
  };
}

export interface WorkspaceData {
  /** Interleaved XYZ positions in mm (length = sampleCount * 3). */
  positions: Float32Array;
  /** Z-height in mm per sample (length = sampleCount). */
  zValues: Float32Array;
  /** Radial distance sqrt(x^2 + y^2) in mm per sample (length = sampleCount). */
  radii: Float32Array;
  /** Normalized manipulability [0, 1] per sample (length = sampleCount). */
  manipulabilities: Float32Array;
  metrics: WorkspaceMetrics;
}

export type WorkspaceWorkerRequest =
  | {
      type: 'generate';
      config: RobotConfig;
      sampleCount: number;
      seed?: number;
      batchSize?: number;
    }
  | {
      type: 'cancel';
    };

export type WorkspaceWorkerResponse =
  | {
      type: 'progress';
      completed: number;
      total: number;
      percent: number;
    }
  | {
      type: 'complete';
      data: WorkspaceData;
      durationMs: number;
    }
  | {
      type: 'error';
      message: string;
    };

export type RenderMode = 'cad' | 'procedural';
export type CameraPreset = 'isometric' | 'front' | 'side' | 'top';
export type PosePresetKey = 'home' | 'zero' | 'candle' | 'ready' | 'wrist_singularity';
export type StudioMode = 'control' | 'program' | 'analyze';
export type KeyboardLayout = 'qwerty' | 'azerty';
export type LeftPanelTab = 'fk' | 'ik' | 'tools' | 'dh';
export type RightPanelTab = 'telemetry' | 'singularity' | 'workcell' | 'workspace' | 'dh';
export type IKGizmoMode = 'translate' | 'rotate';

export interface ExportPayload {
  version: string;
  config: RobotConfig;
  joints: Vec6;
  waypoints: Waypoint[];
  interpolationMode: InterpolationMode;
  eoatType?: EOATType;
  safety?: SafetySettings;
  workpieces?: WorkpieceObject[];
}
