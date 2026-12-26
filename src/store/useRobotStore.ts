import { create } from 'zustand';
import {
  AR4_MK5_DEFAULT_CONFIG,
  AR4_PRESET_POSES,
  DEFAULT_SAFETY_SETTINGS,
  DEFAULT_WORKSPACE_SLICE,
  EOAT_CATALOG,
  WORKCELL_FIXTURES,
  WORKPIECE_TEMPLATES,
  canGraspObject,
  clampJoints,
  clampJointsToFloor,
  cloneConfig,
  computeFK,
  computeJacobian,
  computeTeleopCartesianStep,
  computeTeleopJointStep,
  evaluateCollisions,
  getFixtureSlotById,
  getSafeFloorTargetZ,
  mat4InverseRigid,
  normalizeQuaternion,
  planTrajectory,
  quaternionConjugate,
  quaternionMultiply,
  sampleTrajectoryAtTime,
  solveIK,
  type CameraPreset,
  type CollisionState,
  type CycleStats,
  type DHJointParam,
  type DemoMode,
  type EOATType,
  type ExportPayload,
  type FKResult,
  type IKGizmoMode,
  type IKResult,
  type IKTarget,
  type InterpolationMode,
  type JacobianResult,
  type KeyboardLayout,
  type LeftPanelTab,
  type Mat4,
  type PosePresetKey,
  type Quaternion,
  type RenderMode,
  type RightPanelTab,
  type RobotConfig,
  type SafetySettings,
  type StudioMode,
  type TeleopClickTarget,
  type TrajectoryResult,
  type Vec3,
  type Vec6,
  type Waypoint,
  type WorkpieceKind,
  type WorkpieceObject,
  type WorkspaceColorMode,
  type WorkspaceData,
  type WorkspaceSliceConfig,
} from '../kinematics';

import { getSavedKeyboardLayout, saveKeyboardLayout } from '../utils/keyboardLayout';

export type OverlayKey =
  | 'showFrames'
  | 'showLabels'
  | 'showGrid'
  | 'showCots'
  | 'showWorkspace'
  | 'showTrajectoryPath'
  | 'showSafetyPerimeter'
  | 'showWorkcell';

export interface RobotStoreState {
  // Core kinematic state
  config: RobotConfig;
  joints: Vec6;
  fk: FKResult;
  jacobian: JacobianResult;
  activePreset: PosePresetKey | null;

  // Safety & Collision
  safety: SafetySettings;
  collision: CollisionState;
  floorClampActive: boolean;

  // EOAT & Tool Actuation
  eoatType: EOATType;
  gripperClosure: number; // 0 (open) .. 100 (closed)
  toolEnergized: boolean;

  // Workcell & Interactive Workpieces
  workpieces: WorkpieceObject[];
  showWorkcell: boolean;
  showSafetyPerimeter: boolean;
  cycleStats: CycleStats;

  // Live Teleop / Teach Pendant State
  teleopEnabled: boolean;
  teleopSpeed: number;
  teleopPrecision: boolean;
  selectedJogJoint: number;
  clickTarget: TeleopClickTarget | null;
  activeKeys: string[];

  // IK state
  ikTarget: IKTarget;
  ikResult: IKResult | null;
  showIkGizmo: boolean;
  liveIkGizmo: boolean;
  ikGizmoMode: IKGizmoMode;

  // Viewport & visualization
  renderMode: RenderMode;
  showFrames: boolean;
  showLabels: boolean;
  showGrid: boolean;
  showCots: boolean;
  showWorkspace: boolean;
  showTrajectoryPath: boolean;
  cameraPreset: CameraPreset;
  cameraCommandId: number;

  // Workspace point cloud
  workspaceData: WorkspaceData | null;
  workspaceGenerating: boolean;
  workspaceProgress: number;
  workspaceSampleCount: number;
  workspaceColorMode: WorkspaceColorMode;
  workspacePointSize: number;
  workspaceOpacity: number;
  workspaceSlice: WorkspaceSliceConfig;
  workspaceError: string | null;

  // Trajectory planner & playback
  waypoints: Waypoint[];
  interpolationMode: InterpolationMode;
  trajectory: TrajectoryResult | null;
  isPlaying: boolean;
  isLooping: boolean;
  playbackSpeed: number;
  playbackTimeSec: number;

  // Workbench UI layout
  studioMode: StudioMode;
  keyboardLayout: KeyboardLayout;
  quickGuideOpen: boolean;
  leftPanelOpen: boolean;
  rightPanelOpen: boolean;
  bottomPanelOpen: boolean;
  leftTab: LeftPanelTab;
  rightTab: RightPanelTab;

  // Actions — FK & Robot Config
  setJoint: (index: number, valueDeg: number) => void;
  setJoints: (joints: Vec6, syncIkTarget?: boolean) => void;
  applyPreset: (preset: PosePresetKey) => void;
  updateDHParam: (jointIndex: number, patch: Partial<DHJointParam>) => void;
  setTcpOffset: (tcpOffset: Vec3) => void;
  resetConfig: () => void;

  // Actions — Safety & Collision
  setSafety: (patch: Partial<SafetySettings>) => void;
  toggleFloorLimit: () => void;
  toggleSelfCollision: () => void;

  // Actions — EOAT & Workcell Objects
  setEoatType: (type: EOATType) => void;
  setGripperClosure: (pct: number) => void;
  setToolEnergized: (on: boolean) => void;
  spawnWorkpiece: (kind: WorkpieceKind, slotId?: string) => void;
  removeWorkpiece: (id: string) => void;
  resetWorkcell: () => void;
  attemptGrasp: () => boolean;
  releaseHeldObject: () => void;
  stepWorkcellPhysics: (deltaSec: number) => void;

  // Actions — Automated Pick & Place Demos
  clearStatusNotice: () => void;
  loadSinglePickPlaceDemo: () => void;
  loadPalletizeDemo: () => void;

  // Actions — Live Teleop / Teach Pendant
  setTeleopEnabled: (enabled: boolean) => void;
  toggleTeleop: () => void;
  setTeleopSpeed: (speed: number) => void;
  setTeleopPrecision: (active: boolean) => void;
  setSelectedJogJoint: (joint: number) => void;
  setClickTarget: (target: TeleopClickTarget | null) => void;
  clearClickTarget: () => void;
  setActiveKeys: (keys: string[]) => void;
  teleopGrip: () => boolean;
  teleopRelease: () => void;
  applyTeleopCartesianStep: (deltaPosMm: Vec3, deltaRollDeg: number) => boolean;
  applyTeleopJointStep: (jointIndex0to5: number, deltaDeg: number) => boolean;

  // Actions — IK
  setIkTarget: (patch: Partial<IKTarget>) => void;
  syncIkTargetFromFk: () => void;
  runIkSolve: (targetOverride?: IKTarget, applyIfConverged?: boolean) => IKResult;
  setShowIkGizmo: (show: boolean) => void;
  setLiveIkGizmo: (live: boolean) => void;
  setIkGizmoMode: (mode: IKGizmoMode) => void;

  // Actions — Viewport
  setRenderMode: (mode: RenderMode) => void;
  toggleOverlay: (key: OverlayKey) => void;
  setOverlay: (key: OverlayKey, value: boolean) => void;
  triggerCameraPreset: (preset: CameraPreset) => void;

  // Actions — Workspace
  setWorkspaceSampleCount: (count: number) => void;
  setWorkspaceColorMode: (mode: WorkspaceColorMode) => void;
  setWorkspacePointSize: (sizeMm: number) => void;
  setWorkspaceOpacity: (opacity: number) => void;
  setWorkspaceSlice: (patch: Partial<WorkspaceSliceConfig>) => void;
  resetWorkspaceSlice: () => void;
  setWorkspaceGenerating: (generating: boolean, progress?: number) => void;
  setWorkspaceProgress: (percent: number) => void;
  setWorkspaceData: (data: WorkspaceData | null) => void;
  setWorkspaceError: (err: string | null) => void;

  // Actions — Trajectory
  addWaypoint: (name?: string, durationSec?: number) => void;
  updateWaypoint: (id: string, patch: Partial<Omit<Waypoint, 'id'>>) => void;
  removeWaypoint: (id: string) => void;
  reorderWaypoint: (id: string, direction: 'up' | 'down') => void;
  clearWaypoints: () => void;
  jumpToWaypoint: (id: string) => void;
  setInterpolationMode: (mode: InterpolationMode) => void;
  recomputeTrajectory: () => void;
  setPlaying: (playing: boolean) => void;
  setLooping: (looping: boolean) => void;
  setPlaybackSpeed: (speed: number) => void;
  setPlaybackTime: (timeSec: number) => void;
  stepPlayback: (deltaSec: number) => void;

  // Actions — UI Layout
  setStudioMode: (mode: StudioMode) => void;
  setKeyboardLayout: (layout: KeyboardLayout, persist?: boolean) => void;
  setQuickGuideOpen: (open: boolean) => void;
  dismissQuickGuide: () => void;
  setLeftPanelOpen: (open: boolean) => void;
  setRightPanelOpen: (open: boolean) => void;
  setBottomPanelOpen: (open: boolean) => void;
  setLeftTab: (tab: LeftPanelTab) => void;
  setRightTab: (tab: RightPanelTab) => void;

  // Actions — Serialization
  exportPayload: () => ExportPayload;
  importPayload: (payload: ExportPayload) => { ok: boolean; error?: string };
}

// ---------------------------------------------------------------------------
// Internal Math & Workcell Helpers
// ---------------------------------------------------------------------------

const IDENTITY_QUAT: Quaternion = { w: 1, x: 0, y: 0, z: 0 };
const GRAVITY_MM_S2 = 9810;
const DOWNWARD_EULER = { rz: 180, ry: 0, rx: 180 };

let nextWaypointSeq = 10;
let nextWorkpieceSeq = 10;
/** Tracks which waypoint indices have already fired their toolAction during the current playback pass. */
const triggeredWaypointIndices = new Set<number>();

function transformPoint(m: Mat4, p: Vec3): Vec3 {
  return [
    m[0] * p[0] + m[1] * p[1] + m[2] * p[2] + m[3],
    m[4] * p[0] + m[5] * p[1] + m[6] * p[2] + m[7],
    m[8] * p[0] + m[9] * p[1] + m[10] * p[2] + m[11],
  ];
}

function getHeldWorkpiece(workpieces: WorkpieceObject[]): WorkpieceObject | null {
  return workpieces.find((w) => w.attachedToTcp) ?? null;
}

function syncAttachedWorkpieces(workpieces: WorkpieceObject[], fk: FKResult): WorkpieceObject[] {
  let changed = false;
  const next = workpieces.map((obj) => {
    if (!obj.attachedToTcp) return obj;
    changed = true;
    const pos = transformPoint(fk.tcpTransform, obj.attachOffsetLocal);
    const quat = normalizeQuaternion(quaternionMultiply(fk.quaternion, obj.attachQuatLocal));
    return {
      ...obj,
      position: pos,
      quaternion: quat,
      velocityZ: 0,
      isFalling: false,
      slotId: undefined,
      placedInTarget: false,
    };
  });
  return changed ? next : workpieces;
}

function createWorkpieceAtSlot(kind: WorkpieceKind, slotId?: string, customId?: string): WorkpieceObject {
  const tpl = WORKPIECE_TEMPLATES[kind];
  const slot = slotId ? getFixtureSlotById(slotId) : undefined;
  const x = slot ? slot.position[0] : 300;
  const y = slot ? slot.position[1] : 0;
  const baseZ = slot ? slot.padHeightMm : 0;
  return {
    id: customId ?? `wp-obj-${nextWorkpieceSeq++}`,
    name: tpl.label.split(' (')[0],
    kind,
    dimensionsMm: [...tpl.dimensionsMm] as Vec3,
    radiusMm: tpl.radiusMm,
    heightMm: tpl.heightMm,
    ferrous: tpl.ferrous,
    color: tpl.color,
    position: [x, y, baseZ + tpl.heightMm * 0.5],
    quaternion: { ...IDENTITY_QUAT },
    velocityZ: 0,
    isFalling: false,
    attachedToTcp: false,
    attachOffsetLocal: [0, 0, 0],
    attachQuatLocal: { ...IDENTITY_QUAT },
    slotId: slot?.id,
    placedInTarget: slot?.zone === 'place',
  };
}

function makeDefaultWorkpieces(): WorkpieceObject[] {
  return [
    createWorkpieceAtSlot('steel_cube', 'P1', 'obj-steel-1'),
    createWorkpieceAtSlot('aluminum_cylinder', 'P2', 'obj-alu-2'),
    createWorkpieceAtSlot('polymer_block', 'P3', 'obj-poly-3'),
  ];
}

function makeDefaultWaypoints(): Waypoint[] {
  return [
    {
      id: 'wp-1',
      name: 'Home',
      joints: [...AR4_PRESET_POSES.home.joints] as Vec6,
      durationSec: 0,
      phaseLabel: 'Home',
    },
    {
      id: 'wp-2',
      name: 'Pick Approach',
      joints: [-40, 30.2, 30.5, 0, 29.2, -40],
      durationSec: 1.8,
      phaseLabel: 'Approach P1',
    },
    {
      id: 'wp-3',
      name: 'Place Approach',
      joints: [40, 30.2, 30.5, 0, 29.2, 40],
      durationSec: 2.2,
      phaseLabel: 'Approach D1',
    },
  ];
}

function makeInitialCycleStats(totalParts = 3, activeDemo: DemoMode = 'none'): CycleStats {
  return {
    activeDemo,
    cycleTimeSec: 0,
    currentPhase: 'Idle',
    partsPlaced: 0,
    totalParts,
    lastCycleDurationSec: null,
    statusNotice: null,
  };
}

function getWaypointScheduleTimes(waypoints: Waypoint[], includeDwell: boolean): number[] {
  const times: number[] = [];
  let acc = 0;
  for (let i = 0; i < waypoints.length; i++) {
    if (i > 0) {
      acc += Math.max(0.1, waypoints[i].durationSec || 0.1);
    }
    times.push(acc);
    if (includeDwell && i > 0 && waypoints[i].dwellSec && waypoints[i].dwellSec! > 0) {
      acc += waypoints[i].dwellSec!;
    }
  }
  return times;
}

function computeSupportSurfaceZ(
  obj: WorkpieceObject,
  allObjects: WorkpieceObject[],
  floorZMm: number
): { supportZ: number; slotId?: string; isPlaceSlot: boolean } {
  const [x, y] = obj.position;
  let supportZ = floorZMm;
  let matchedSlotId: string | undefined;
  let isPlaceSlot = false;

  // Check Pick & Place fixture trays
  for (const zone of WORKCELL_FIXTURES) {
    const halfX = zone.sizeMm[0] * 0.5;
    const halfY = zone.sizeMm[1] * 0.5;
    if (
      Math.abs(x - zone.center[0]) <= halfX &&
      Math.abs(y - zone.center[1]) <= halfY
    ) {
      supportZ = Math.max(supportZ, zone.sizeMm[2]);
    }
    for (const slot of zone.slots) {
      const distXY = Math.hypot(x - slot.position[0], y - slot.position[1]);
      if (distXY <= 34) {
        matchedSlotId = slot.id;
        isPlaceSlot = slot.zone === 'place';
      }
    }
  }

  // Check stacking on top of other settled unattached workpieces
  const halfObjX = obj.dimensionsMm[0] * 0.45;
  const halfObjY = obj.dimensionsMm[1] * 0.45;
  for (const other of allObjects) {
    if (other.id === obj.id || other.attachedToTcp) continue;
    const otherTopZ = other.position[2] + other.heightMm * 0.5;
    if (other.position[2] >= obj.position[2] - 1) continue;
    const dx = Math.abs(x - other.position[0]);
    const dy = Math.abs(y - other.position[1]);
    if (dx < halfObjX + other.dimensionsMm[0] * 0.45 && dy < halfObjY + other.dimensionsMm[1] * 0.45) {
      supportZ = Math.max(supportZ, otherTopZ);
    }
  }

  return { supportZ, slotId: matchedSlotId, isPlaceSlot };
}

function evaluateFullState(
  prevJoints: Vec6,
  targetJoints: Vec6,
  config: RobotConfig,
  safety: SafetySettings,
  eoatType: EOATType,
  workpieces: WorkpieceObject[],
  enforceFloor = true
) {
  const held = getHeldWorkpiece(workpieces);
  let finalJoints: Vec6;
  let clamped = false;
  let collision: CollisionState;

  if (enforceFloor && safety.floorLimitEnabled) {
    const res = clampJointsToFloor(prevJoints, targetJoints, config, safety, eoatType, held);
    finalJoints = res.joints;
    clamped = res.clamped;
    collision = res.collision;
  } else {
    finalJoints = clampJoints(targetJoints, config);
    collision = evaluateCollisions(finalJoints, config, safety, eoatType, held);
  }

  const fk = computeFK(finalJoints, config);
  const jacobian = computeJacobian(finalJoints, config, fk);
  const syncedWorkpieces = syncAttachedWorkpieces(workpieces, fk);

  return {
    joints: finalJoints,
    fk,
    jacobian,
    collision,
    floorClampActive: clamped,
    workpieces: syncedWorkpieces,
  };
}

function computeGraspTcpZ(eoatType: EOATType, padHeightMm: number, objHeightMm: number): number {
  if (eoatType === 'gripper') {
    return padHeightMm + objHeightMm * 0.5;
  }
  return padHeightMm + objHeightMm;
}

function buildTransferWaypoints(
  transfers: Array<{
    kind: WorkpieceKind;
    pickSlotId: string;
    placeSlotId: string;
    label: string;
  }>,
  config: RobotConfig,
  eoatType: EOATType
): Waypoint[] {
  const waypoints: Waypoint[] = [];
  let seed: Vec6 = [...AR4_PRESET_POSES.home.joints] as Vec6;

  waypoints.push({
    id: `demo-wp-${nextWaypointSeq++}`,
    name: 'Home',
    joints: [...seed] as Vec6,
    durationSec: 0,
    toolAction: 'release',
    phaseLabel: 'Home',
  });

  const solveStep = (pos: Vec3): Vec6 => {
    const res = solveIK(
      { position: pos, eulerZYX: DOWNWARD_EULER },
      seed,
      config,
      { maxIterations: 120, posTolMm: 0.05 }
    );
    seed = res.joints;
    return [...res.joints] as Vec6;
  };

  for (const t of transfers) {
    const pickSlot = getFixtureSlotById(t.pickSlotId);
    const placeSlot = getFixtureSlotById(t.placeSlotId);
    if (!pickSlot || !placeSlot) continue;

    const tpl = WORKPIECE_TEMPLATES[t.kind];
    const zPickGrasp = computeGraspTcpZ(eoatType, pickSlot.padHeightMm, tpl.heightMm);
    const zPlaceRelease = computeGraspTcpZ(eoatType, placeSlot.padHeightMm, tpl.heightMm) + 1.5;
    const zPickAppr = pickSlot.padHeightMm + tpl.heightMm + 70;
    const zPlaceAppr = placeSlot.padHeightMm + tpl.heightMm + 70;

    // 1. Approach Pick
    waypoints.push({
      id: `demo-wp-${nextWaypointSeq++}`,
      name: `Approach ${pickSlot.id}`,
      joints: solveStep([pickSlot.position[0], pickSlot.position[1], zPickAppr]),
      durationSec: 1.3,
      phaseLabel: `Approach ${pickSlot.id} (${t.label})`,
    });

    // 2. Descend & Grab
    waypoints.push({
      id: `demo-wp-${nextWaypointSeq++}`,
      name: `Grab ${pickSlot.id}`,
      joints: solveStep([pickSlot.position[0], pickSlot.position[1], zPickGrasp]),
      durationSec: 0.85,
      toolAction: 'grab',
      dwellSec: 0.35,
      phaseLabel: `Grab ${t.label} @ ${pickSlot.id}`,
    });

    // 3. Lift Pick
    waypoints.push({
      id: `demo-wp-${nextWaypointSeq++}`,
      name: `Lift ${pickSlot.id}`,
      joints: solveStep([pickSlot.position[0], pickSlot.position[1], zPickAppr]),
      durationSec: 0.85,
      phaseLabel: `Lift ${t.label}`,
    });

    // 4. Transit & Approach Place
    waypoints.push({
      id: `demo-wp-${nextWaypointSeq++}`,
      name: `Approach ${placeSlot.id}`,
      joints: solveStep([placeSlot.position[0], placeSlot.position[1], zPlaceAppr]),
      durationSec: 1.45,
      phaseLabel: `Transit → ${placeSlot.id}`,
    });

    // 5. Descend & Release
    waypoints.push({
      id: `demo-wp-${nextWaypointSeq++}`,
      name: `Place ${placeSlot.id}`,
      joints: solveStep([placeSlot.position[0], placeSlot.position[1], zPlaceRelease]),
      durationSec: 0.85,
      toolAction: 'release',
      dwellSec: 0.35,
      phaseLabel: `Release ${t.label} @ ${placeSlot.id}`,
    });

    // 6. Vertical Clear Place
    waypoints.push({
      id: `demo-wp-${nextWaypointSeq++}`,
      name: `Clear ${placeSlot.id}`,
      joints: solveStep([placeSlot.position[0], placeSlot.position[1], zPlaceAppr]),
      durationSec: 0.75,
      phaseLabel: `Retract ${placeSlot.id}`,
    });
  }

  // Final Retreat Home
  waypoints.push({
    id: `demo-wp-${nextWaypointSeq++}`,
    name: 'Retreat Home',
    joints: [...AR4_PRESET_POSES.home.joints] as Vec6,
    durationSec: 1.2,
    phaseLabel: 'Cycle Complete — Home',
  });

  return waypoints;
}

// ---------------------------------------------------------------------------
// Store Initialization
// ---------------------------------------------------------------------------

const initialEoatType: EOATType = 'gripper';
const initialConfig = cloneConfig(AR4_MK5_DEFAULT_CONFIG);
initialConfig.tcpOffset = [...EOAT_CATALOG[initialEoatType].tcpOffset] as Vec3;
const initialSafety: SafetySettings = { ...DEFAULT_SAFETY_SETTINGS };
const initialWorkpieces = makeDefaultWorkpieces();
const initialJoints: Vec6 = [...AR4_PRESET_POSES.home.joints] as Vec6;
const initialEval = evaluateFullState(
  initialJoints,
  initialJoints,
  initialConfig,
  initialSafety,
  initialEoatType,
  initialWorkpieces,
  false
);
const initialWaypoints = makeDefaultWaypoints();
const initialTrajectory = planTrajectory(initialWaypoints, 'joint', initialConfig);

export const useRobotStore = create<RobotStoreState>((set, get) => ({
  config: initialConfig,
  joints: initialEval.joints,
  fk: initialEval.fk,
  jacobian: initialEval.jacobian,
  activePreset: 'home',

  safety: initialSafety,
  collision: initialEval.collision,
  floorClampActive: false,

  eoatType: initialEoatType,
  gripperClosure: 0,
  toolEnergized: false,

  workpieces: initialWorkpieces,
  showWorkcell: true,
  showSafetyPerimeter: true,
  cycleStats: makeInitialCycleStats(initialWorkpieces.length, 'none'),

  teleopEnabled: false,
  teleopSpeed: 1.0,
  teleopPrecision: false,
  selectedJogJoint: 1,
  clickTarget: null,
  activeKeys: [],

  ikTarget: {
    position: [...initialEval.fk.position] as Vec3,
    eulerZYX: { ...initialEval.fk.eulerZYX },
    quaternion: { ...initialEval.fk.quaternion },
  },
  ikResult: null,
  showIkGizmo: false,
  liveIkGizmo: true,
  ikGizmoMode: 'translate',

  renderMode: 'cad',
  showFrames: false,
  showLabels: false,
  showGrid: true,
  showCots: true,
  showWorkspace: true,
  showTrajectoryPath: true,
  cameraPreset: 'isometric',
  cameraCommandId: 0,

  workspaceData: null,
  workspaceGenerating: false,
  workspaceProgress: 0,
  workspaceSampleCount: 15000,
  workspaceColorMode: 'z',
  workspacePointSize: 5,
  workspaceOpacity: 0.72,
  workspaceSlice: { ...DEFAULT_WORKSPACE_SLICE },
  workspaceError: null,

  waypoints: initialWaypoints,
  interpolationMode: 'joint',
  trajectory: initialTrajectory,
  isPlaying: false,
  isLooping: false,
  playbackSpeed: 1.0,
  playbackTimeSec: 0,

  studioMode: 'control',
  keyboardLayout: getSavedKeyboardLayout() ?? 'qwerty',
  quickGuideOpen: (() => {
    if (typeof window === 'undefined') return false;
    try {
      return window.localStorage.getItem('ar4_studio_guide_dismissed') !== '1';
    } catch {
      return false;
    }
  })(),
  leftPanelOpen: true,
  rightPanelOpen: false,
  bottomPanelOpen: false,
  leftTab: 'fk',
  rightTab: 'telemetry',

  // -------------------------------------------------------------------------
  // FK & Robot Config Actions
  // -------------------------------------------------------------------------

  setJoint: (index, valueDeg) => {
    if (index < 0 || index > 5 || !Number.isFinite(valueDeg)) return;
    const state = get();
    const next = [...state.joints] as Vec6;
    next[index] = valueDeg;
    const res = evaluateFullState(
      state.joints,
      next,
      state.config,
      state.safety,
      state.eoatType,
      state.workpieces,
      true
    );
    set({
      joints: res.joints,
      fk: res.fk,
      jacobian: res.jacobian,
      collision: res.collision,
      floorClampActive: res.floorClampActive,
      workpieces: res.workpieces,
      activePreset: null,
      isPlaying: false,
    });
  },

  setJoints: (joints, syncIkTarget = false) => {
    const state = get();
    const res = evaluateFullState(
      state.joints,
      joints,
      state.config,
      state.safety,
      state.eoatType,
      state.workpieces,
      true
    );
    set({
      joints: res.joints,
      fk: res.fk,
      jacobian: res.jacobian,
      collision: res.collision,
      floorClampActive: res.floorClampActive,
      workpieces: res.workpieces,
      activePreset: null,
      ...(syncIkTarget
        ? {
            ikTarget: {
              position: [...res.fk.position] as Vec3,
              eulerZYX: { ...res.fk.eulerZYX },
              quaternion: { ...res.fk.quaternion },
            },
          }
        : {}),
    });
  },

  applyPreset: (preset) => {
    const state = get();
    const targetJoints = [...AR4_PRESET_POSES[preset].joints] as Vec6;
    const res = evaluateFullState(
      state.joints,
      targetJoints,
      state.config,
      state.safety,
      state.eoatType,
      state.workpieces,
      true
    );
    set({
      joints: res.joints,
      fk: res.fk,
      jacobian: res.jacobian,
      collision: res.collision,
      floorClampActive: res.floorClampActive,
      workpieces: res.workpieces,
      activePreset: preset,
      isPlaying: false,
      ikTarget: {
        position: [...res.fk.position] as Vec3,
        eulerZYX: { ...res.fk.eulerZYX },
        quaternion: { ...res.fk.quaternion },
      },
      ikResult: null,
    });
  },

  updateDHParam: (jointIndex, patch) => {
    if (jointIndex < 0 || jointIndex > 5) return;
    const state = get();
    const nextConfig = cloneConfig(state.config);
    nextConfig.joints[jointIndex] = {
      ...nextConfig.joints[jointIndex],
      ...patch,
    };
    const res = evaluateFullState(
      state.joints,
      state.joints,
      nextConfig,
      state.safety,
      state.eoatType,
      state.workpieces,
      true
    );
    const nextTraj = planTrajectory(state.waypoints, state.interpolationMode, nextConfig);
    set({
      config: nextConfig,
      joints: res.joints,
      fk: res.fk,
      jacobian: res.jacobian,
      collision: res.collision,
      floorClampActive: res.floorClampActive,
      workpieces: res.workpieces,
      trajectory: nextTraj,
    });
  },

  setTcpOffset: (tcpOffset) => {
    const state = get();
    const nextConfig = cloneConfig(state.config);
    nextConfig.tcpOffset = [tcpOffset[0], tcpOffset[1], tcpOffset[2]];
    const res = evaluateFullState(
      state.joints,
      state.joints,
      nextConfig,
      state.safety,
      state.eoatType,
      state.workpieces,
      true
    );
    const nextTraj = planTrajectory(state.waypoints, state.interpolationMode, nextConfig);
    set({
      config: nextConfig,
      joints: res.joints,
      fk: res.fk,
      jacobian: res.jacobian,
      collision: res.collision,
      floorClampActive: res.floorClampActive,
      workpieces: res.workpieces,
      trajectory: nextTraj,
      ikTarget: {
        position: [...res.fk.position] as Vec3,
        eulerZYX: { ...res.fk.eulerZYX },
        quaternion: { ...res.fk.quaternion },
      },
    });
  },

  resetConfig: () => {
    const state = get();
    const nextConfig = cloneConfig(AR4_MK5_DEFAULT_CONFIG);
    nextConfig.tcpOffset = [...EOAT_CATALOG[state.eoatType].tcpOffset] as Vec3;
    const res = evaluateFullState(
      state.joints,
      state.joints,
      nextConfig,
      state.safety,
      state.eoatType,
      state.workpieces,
      true
    );
    const nextTraj = planTrajectory(state.waypoints, state.interpolationMode, nextConfig);
    set({
      config: nextConfig,
      joints: res.joints,
      fk: res.fk,
      jacobian: res.jacobian,
      collision: res.collision,
      floorClampActive: res.floorClampActive,
      workpieces: res.workpieces,
      trajectory: nextTraj,
    });
  },

  // -------------------------------------------------------------------------
  // Safety & Collision Actions
  // -------------------------------------------------------------------------

  setSafety: (patch) => {
    const state = get();
    const nextSafety: SafetySettings = { ...state.safety, ...patch };
    const res = evaluateFullState(
      state.joints,
      state.joints,
      state.config,
      nextSafety,
      state.eoatType,
      state.workpieces,
      nextSafety.floorLimitEnabled
    );
    set({
      safety: nextSafety,
      joints: res.joints,
      fk: res.fk,
      jacobian: res.jacobian,
      collision: res.collision,
      floorClampActive: res.floorClampActive,
      workpieces: res.workpieces,
    });
  },

  toggleFloorLimit: () => {
    const state = get();
    get().setSafety({ floorLimitEnabled: !state.safety.floorLimitEnabled });
  },

  toggleSelfCollision: () => {
    const state = get();
    get().setSafety({ selfCollisionEnabled: !state.safety.selfCollisionEnabled });
  },

  // -------------------------------------------------------------------------
  // EOAT & Workcell Actions
  // -------------------------------------------------------------------------

  setEoatType: (type) => {
    const state = get();
    if (state.eoatType === type) return;

    // Release any held workpiece cleanly before swapping tools
    const releasedWorkpieces = state.workpieces.map((obj) => {
      if (!obj.attachedToTcp) return obj;
      const { supportZ } = computeSupportSurfaceZ(obj, state.workpieces, state.safety.floorZMm);
      const restZ = supportZ + obj.heightMm * 0.5;
      return {
        ...obj,
        attachedToTcp: false,
        velocityZ: 0,
        isFalling: obj.position[2] > restZ + 0.05,
        slotId: undefined,
        placedInTarget: false,
      };
    });

    const nextConfig = cloneConfig(state.config);
    nextConfig.tcpOffset = [...EOAT_CATALOG[type].tcpOffset] as Vec3;

    const res = evaluateFullState(
      state.joints,
      state.joints,
      nextConfig,
      state.safety,
      type,
      releasedWorkpieces,
      true
    );
    const nextTraj = planTrajectory(state.waypoints, state.interpolationMode, nextConfig);

    set({
      eoatType: type,
      gripperClosure: 0,
      toolEnergized: false,
      config: nextConfig,
      joints: res.joints,
      fk: res.fk,
      jacobian: res.jacobian,
      collision: res.collision,
      floorClampActive: res.floorClampActive,
      workpieces: res.workpieces,
      trajectory: nextTraj,
      isPlaying: false,
      ikTarget: {
        position: [...res.fk.position] as Vec3,
        eulerZYX: { ...res.fk.eulerZYX },
        quaternion: { ...res.fk.quaternion },
      },
      ikResult: null,
      cycleStats: {
        ...state.cycleStats,
        statusNotice: `Equipped ${EOAT_CATALOG[type].name} (TCP Z = +${EOAT_CATALOG[type].tcpOffset[2]} mm).`,
      },
    });
  },

  setGripperClosure: (pct) => {
    const state = get();
    const clampedPct = Math.max(0, Math.min(100, pct));
    const isNowClosed = clampedPct >= 65;
    const hasHeld = getHeldWorkpiece(state.workpieces) !== null;
    const shouldRelease = clampedPct < 40 && hasHeld;

    set({
      gripperClosure: clampedPct,
      toolEnergized: isNowClosed,
    });

    if (state.eoatType === 'gripper') {
      if (isNowClosed && !hasHeld) {
        get().attemptGrasp();
      } else if (shouldRelease) {
        get().releaseHeldObject();
      }
    }
  },

  setToolEnergized: (on) => {
    const state = get();
    if (state.eoatType === 'none') {
      set({
        toolEnergized: false,
        gripperClosure: 0,
        cycleStats: {
          ...state.cycleStats,
          statusNotice: 'Equip Gripper, Suction Cup, or Electromagnet to actuate tool.',
        },
      });
      return;
    }

    if (state.eoatType === 'gripper') {
      set({
        gripperClosure: on ? 100 : 0,
        toolEnergized: on,
      });
      if (on) {
        get().attemptGrasp();
      } else {
        get().releaseHeldObject();
      }
    } else {
      set({ toolEnergized: on });
      if (on) {
        get().attemptGrasp();
      } else {
        get().releaseHeldObject();
      }
    }
  },

  spawnWorkpiece: (kind, slotId) => {
    const state = get();
    // Choose first free Pick slot if slotId not provided
    let resolvedSlotId = slotId;
    if (!resolvedSlotId) {
      const occupied = new Set(state.workpieces.map((w) => w.slotId).filter(Boolean));
      const pickZone = WORKCELL_FIXTURES.find((z) => z.id === 'pick');
      const freeSlot = pickZone?.slots.find((s) => !occupied.has(s.id));
      resolvedSlotId = freeSlot?.id;
    }
    const obj = createWorkpieceAtSlot(kind, resolvedSlotId);
    const nextWorkpieces = [...state.workpieces, obj];
    set({
      workpieces: nextWorkpieces,
      cycleStats: {
        ...state.cycleStats,
        totalParts: nextWorkpieces.length,
        partsPlaced: nextWorkpieces.filter((w) => w.placedInTarget).length,
      },
    });
  },

  removeWorkpiece: (id) => {
    const state = get();
    const nextWorkpieces = state.workpieces.filter((w) => w.id !== id);
    set({
      workpieces: nextWorkpieces,
      cycleStats: {
        ...state.cycleStats,
        totalParts: nextWorkpieces.length,
        partsPlaced: nextWorkpieces.filter((w) => w.placedInTarget).length,
      },
    });
  },

  resetWorkcell: () => {
    const state = get();
    const nextWorkpieces = makeDefaultWorkpieces();
    const collision = evaluateCollisions(
      state.joints,
      state.config,
      state.safety,
      state.eoatType,
      null,
      state.fk
    );
    triggeredWaypointIndices.clear();
    set({
      workpieces: nextWorkpieces,
      gripperClosure: 0,
      toolEnergized: false,
      collision,
      isPlaying: false,
      playbackTimeSec: 0,
      cycleStats: makeInitialCycleStats(nextWorkpieces.length, 'none'),
    });
  },

  attemptGrasp: () => {
    const state = get();
    if (getHeldWorkpiece(state.workpieces)) return true;

    const candidates = state.workpieces
      .filter((obj) => !obj.attachedToTcp)
      .map((obj) => ({
        obj,
        check: canGraspObject(state.eoatType, state.fk.position, obj),
      }))
      .sort((a, b) => {
        if (a.check.ok !== b.check.ok) return a.check.ok ? -1 : 1;
        return a.check.distanceMm - b.check.distanceMm;
      });

    if (candidates.length === 0) return false;

    const best = candidates[0];
    if (!best.check.ok) {
      // Show a diagnostic notice if the tool is reasonably close or rejected for non-ferrous material
      const spec = EOAT_CATALOG[state.eoatType];
      if (
        best.check.distanceMm <= Math.max(80, spec.graspToleranceMm * 2) ||
        (spec.ferrousOnly && !best.obj.ferrous)
      ) {
        set({
          cycleStats: {
            ...state.cycleStats,
            statusNotice: best.check.reason ?? 'Unable to grasp workpiece.',
          },
        });
      }
      return false;
    }

    const targetObj = best.obj;
    const tcpInv = mat4InverseRigid(state.fk.tcpTransform);
    const attachOffsetLocal = transformPoint(tcpInv, targetObj.position);
    const attachQuatLocal = normalizeQuaternion(
      quaternionMultiply(quaternionConjugate(state.fk.quaternion), targetObj.quaternion)
    );

    const nextWorkpieces = state.workpieces.map((obj) =>
      obj.id === targetObj.id
        ? {
            ...obj,
            attachedToTcp: true,
            attachOffsetLocal,
            attachQuatLocal,
            velocityZ: 0,
            isFalling: false,
            slotId: undefined,
            placedInTarget: false,
          }
        : obj
    );

    const held = getHeldWorkpiece(nextWorkpieces);
    const collision = evaluateCollisions(
      state.joints,
      state.config,
      state.safety,
      state.eoatType,
      held,
      state.fk
    );

    set({
      workpieces: nextWorkpieces,
      collision,
      cycleStats: {
        ...state.cycleStats,
        partsPlaced: nextWorkpieces.filter((w) => w.placedInTarget).length,
        statusNotice: null,
      },
    });
    return true;
  },

  releaseHeldObject: () => {
    const state = get();
    if (!getHeldWorkpiece(state.workpieces)) return;

    const nextWorkpieces = state.workpieces.map((obj) => {
      if (!obj.attachedToTcp) return obj;
      const { supportZ } = computeSupportSurfaceZ(obj, state.workpieces, state.safety.floorZMm);
      const restZ = supportZ + obj.heightMm * 0.5;
      return {
        ...obj,
        attachedToTcp: false,
        velocityZ: 0,
        isFalling: obj.position[2] > restZ + 0.05,
        slotId: undefined,
        placedInTarget: false,
      };
    });

    const collision = evaluateCollisions(
      state.joints,
      state.config,
      state.safety,
      state.eoatType,
      null,
      state.fk
    );

    set({
      workpieces: nextWorkpieces,
      collision,
      cycleStats: {
        ...state.cycleStats,
        partsPlaced: nextWorkpieces.filter((w) => w.placedInTarget).length,
      },
    });
  },

  stepWorkcellPhysics: (deltaSec) => {
    const dt = Math.min(Math.max(deltaSec, 0), 0.05);
    if (dt <= 0) return;

    const state = get();
    if (state.workpieces.length === 0) return;

    let anyChanged = false;
    const nextWorkpieces = state.workpieces.map((obj) => {
      if (obj.attachedToTcp) {
        const pos = transformPoint(state.fk.tcpTransform, obj.attachOffsetLocal);
        const quat = normalizeQuaternion(
          quaternionMultiply(state.fk.quaternion, obj.attachQuatLocal)
        );
        const moved =
          Math.abs(pos[0] - obj.position[0]) > 1e-4 ||
          Math.abs(pos[1] - obj.position[1]) > 1e-4 ||
          Math.abs(pos[2] - obj.position[2]) > 1e-4 ||
          Math.abs(quat.w - obj.quaternion.w) > 1e-4 ||
          Math.abs(quat.x - obj.quaternion.x) > 1e-4 ||
          Math.abs(quat.y - obj.quaternion.y) > 1e-4 ||
          Math.abs(quat.z - obj.quaternion.z) > 1e-4 ||
          obj.isFalling;
        if (!moved) return obj;
        anyChanged = true;
        return { ...obj, position: pos, quaternion: quat, velocityZ: 0, isFalling: false };
      }

      const { supportZ, slotId, isPlaceSlot } = computeSupportSurfaceZ(
        obj,
        state.workpieces,
        state.safety.floorZMm
      );
      const restZ = supportZ + obj.heightMm * 0.5;
      const zDiff = obj.position[2] - restZ;

      if (zDiff > 0.05 || obj.velocityZ < -1e-3) {
        anyChanged = true;
        let vNext = obj.velocityZ - GRAVITY_MM_S2 * dt;
        let zNext = obj.position[2] + vNext * dt;
        let quatNext = obj.quaternion;
        let landedSlot: string | undefined = undefined;
        let placed = false;
        let falling = true;

        if (zNext <= restZ) {
          zNext = restZ;
          vNext = 0;
          quatNext = { ...IDENTITY_QUAT };
          landedSlot = slotId;
          placed = isPlaceSlot;
          falling = false;
        }

        return {
          ...obj,
          position: [obj.position[0], obj.position[1], zNext] as Vec3,
          quaternion: quatNext,
          velocityZ: vNext,
          isFalling: falling,
          slotId: landedSlot,
          placedInTarget: placed,
        };
      }

      // Already resting: ensure exact landed coordinates, isFalling=false, and slot metadata are synced
      if (
        obj.isFalling ||
        Math.abs(zDiff) > 0.01 ||
        obj.slotId !== slotId ||
        obj.placedInTarget !== isPlaceSlot
      ) {
        anyChanged = true;
        return {
          ...obj,
          position: [obj.position[0], obj.position[1], restZ] as Vec3,
          velocityZ: 0,
          isFalling: false,
          slotId,
          placedInTarget: isPlaceSlot,
        };
      }

      return obj;
    });

    if (!anyChanged) return;

    const placedCount = nextWorkpieces.filter((w) => w.placedInTarget).length;
    set({
      workpieces: nextWorkpieces,
      ...(placedCount !== state.cycleStats.partsPlaced
        ? {
            cycleStats: {
              ...state.cycleStats,
              partsPlaced: placedCount,
            },
          }
        : {}),
    });
  },

  // -------------------------------------------------------------------------
  // Automated Pick & Place Demos
  // -------------------------------------------------------------------------

  clearStatusNotice: () =>
    set((state) => ({
      cycleStats: { ...state.cycleStats, statusNotice: null },
    })),

  loadSinglePickPlaceDemo: () => {
    const state = get();
    const activeEoat: EOATType = state.eoatType === 'none' ? 'gripper' : state.eoatType;
    const nextConfig = cloneConfig(state.config);
    nextConfig.tcpOffset = [...EOAT_CATALOG[activeEoat].tcpOffset] as Vec3;

    const demoWorkpieces = [createWorkpieceAtSlot('steel_cube', 'P1', 'obj-steel-1')];
    const waypoints = buildTransferWaypoints(
      [{ kind: 'steel_cube', pickSlotId: 'P1', placeSlotId: 'D1', label: 'Steel Cube' }],
      nextConfig,
      activeEoat
    );
    const trajectory = planTrajectory(waypoints, 'joint', nextConfig, 30);
    const homeJoints: Vec6 = [...AR4_PRESET_POSES.home.joints] as Vec6;
    const evalRes = evaluateFullState(
      homeJoints,
      homeJoints,
      nextConfig,
      state.safety,
      activeEoat,
      demoWorkpieces,
      true
    );

    triggeredWaypointIndices.clear();
    triggeredWaypointIndices.add(0);

    set({
      eoatType: activeEoat,
      config: nextConfig,
      joints: evalRes.joints,
      fk: evalRes.fk,
      jacobian: evalRes.jacobian,
      collision: evalRes.collision,
      floorClampActive: evalRes.floorClampActive,
      workpieces: evalRes.workpieces,
      gripperClosure: 0,
      toolEnergized: false,
      showWorkcell: true,
      waypoints,
      interpolationMode: 'joint',
      trajectory,
      isPlaying: true,
      isLooping: false,
      playbackTimeSec: 0,
      activePreset: null,
      cycleStats: {
        activeDemo: 'single_pick_place',
        cycleTimeSec: 0,
        currentPhase: 'Approach P1 (Steel Cube)',
        partsPlaced: 0,
        totalParts: 1,
        lastCycleDurationSec: state.cycleStats.lastCycleDurationSec,
        statusNotice:
          state.eoatType === 'none'
            ? 'Equipped AR4-SG1 Parallel Gripper and started Pick & Place demo.'
            : null,
      },
    });
  },

  loadPalletizeDemo: () => {
    const state = get();
    const activeEoat: EOATType = state.eoatType === 'none' ? 'gripper' : state.eoatType;
    const nextConfig = cloneConfig(state.config);
    nextConfig.tcpOffset = [...EOAT_CATALOG[activeEoat].tcpOffset] as Vec3;

    const demoWorkpieces = makeDefaultWorkpieces();
    const allTransfers: Array<{
      kind: WorkpieceKind;
      pickSlotId: string;
      placeSlotId: string;
      label: string;
    }> = [
      { kind: 'steel_cube', pickSlotId: 'P1', placeSlotId: 'D1', label: 'Steel Cube' },
      { kind: 'aluminum_cylinder', pickSlotId: 'P2', placeSlotId: 'D2', label: 'Al Cylinder' },
      { kind: 'polymer_block', pickSlotId: 'P3', placeSlotId: 'D3', label: 'Polymer Block' },
    ];

    const ferrousOnly = EOAT_CATALOG[activeEoat].ferrousOnly;
    const compatibleTransfers = ferrousOnly
      ? allTransfers.filter((t) => WORKPIECE_TEMPLATES[t.kind].ferrous)
      : allTransfers;

    const statusNotice = ferrousOnly
      ? 'Electromagnet mode: skipping non-ferrous Aluminum Cylinder (P2) & Polymer Block (P3). Transferring ferrous Steel Cube (P1 → D1).'
      : state.eoatType === 'none'
        ? 'Equipped AR4-SG1 Parallel Gripper and started 3-Part Palletize cycle.'
        : null;

    const waypoints = buildTransferWaypoints(compatibleTransfers, nextConfig, activeEoat);
    const trajectory = planTrajectory(waypoints, 'joint', nextConfig, 30);
    const homeJoints: Vec6 = [...AR4_PRESET_POSES.home.joints] as Vec6;
    const evalRes = evaluateFullState(
      homeJoints,
      homeJoints,
      nextConfig,
      state.safety,
      activeEoat,
      demoWorkpieces,
      true
    );

    triggeredWaypointIndices.clear();
    triggeredWaypointIndices.add(0);

    set({
      eoatType: activeEoat,
      config: nextConfig,
      joints: evalRes.joints,
      fk: evalRes.fk,
      jacobian: evalRes.jacobian,
      collision: evalRes.collision,
      floorClampActive: evalRes.floorClampActive,
      workpieces: evalRes.workpieces,
      gripperClosure: 0,
      toolEnergized: false,
      showWorkcell: true,
      waypoints,
      interpolationMode: 'joint',
      trajectory,
      isPlaying: true,
      isLooping: false,
      playbackTimeSec: 0,
      activePreset: null,
      cycleStats: {
        activeDemo: 'palletize_3',
        cycleTimeSec: 0,
        currentPhase: 'Approach P1 (Steel Cube)',
        partsPlaced: 0,
        totalParts: compatibleTransfers.length,
        lastCycleDurationSec: state.cycleStats.lastCycleDurationSec,
        statusNotice,
      },
    });
  },

  // -------------------------------------------------------------------------
  // Live Teleop / Teach Pendant Actions
  // -------------------------------------------------------------------------

  setTeleopEnabled: (enabled) => {
    if (enabled) {
      set({
        teleopEnabled: true,
        isPlaying: false,
        clickTarget: null,
      });
    } else {
      set({
        teleopEnabled: false,
        teleopPrecision: false,
        clickTarget: null,
        activeKeys: [],
      });
    }
  },

  toggleTeleop: () => {
    const state = get();
    get().setTeleopEnabled(!state.teleopEnabled);
  },

  setTeleopSpeed: (speed) => {
    if (!Number.isFinite(speed)) return;
    set({ teleopSpeed: Math.max(0.25, Math.min(2.0, speed)) });
  },

  setTeleopPrecision: (active) => {
    if (get().teleopPrecision === active) return;
    set({ teleopPrecision: active });
  },

  setSelectedJogJoint: (joint) => {
    if (!Number.isFinite(joint)) return;
    const clamped = Math.max(1, Math.min(6, Math.round(joint)));
    set({ selectedJogJoint: clamped });
  },

  setClickTarget: (target) => {
    if (!target) {
      set({ clickTarget: null });
      return;
    }
    const state = get();
    const clampedTcpPos: Vec3 = [...target.targetTcpPos] as Vec3;
    if (state.safety.floorLimitEnabled) {
      const held = getHeldWorkpiece(state.workpieces);
      const minZ = getSafeFloorTargetZ(state.eoatType, state.safety, held);
      if (clampedTcpPos[2] < minZ) {
        clampedTcpPos[2] = minZ;
      }
    }
    set({
      clickTarget: {
        ...target,
        position: [...target.position] as Vec3,
        targetTcpPos: clampedTcpPos,
      },
      isPlaying: false,
    });
  },

  clearClickTarget: () => set({ clickTarget: null }),

  setActiveKeys: (keys) => {
    const prev = get().activeKeys;
    if (prev.length === keys.length && prev.every((k, i) => k === keys[i])) {
      return;
    }
    set({ activeKeys: keys });
  },

  teleopGrip: () => {
    const state = get();
    if (state.eoatType === 'none') {
      set({
        toolEnergized: false,
        gripperClosure: 0,
        cycleStats: {
          ...state.cycleStats,
          statusNotice: 'No end-effector equipped. Select Gripper, Suction Cup, or Electromagnet to grip.',
        },
      });
      return false;
    }

    set({
      ...(state.eoatType === 'gripper' ? { gripperClosure: 100 } : {}),
      toolEnergized: true,
    });

    if (getHeldWorkpiece(get().workpieces)) {
      return true;
    }
    return get().attemptGrasp();
  },

  teleopRelease: () => {
    set({
      gripperClosure: 0,
      toolEnergized: false,
    });
    get().releaseHeldObject();
  },

  applyTeleopCartesianStep: (deltaPosMm, deltaRollDeg) => {
    const state = get();
    const held = getHeldWorkpiece(state.workpieces);
    const step = computeTeleopCartesianStep(
      state.joints,
      deltaPosMm,
      deltaRollDeg,
      state.config,
      state.safety,
      state.eoatType,
      held,
      state.fk
    );

    const fk = computeFK(step.joints, state.config);
    const jacobian = computeJacobian(step.joints, state.config, fk);
    const syncedWorkpieces = syncAttachedWorkpieces(state.workpieces, fk);
    const nextHeld = getHeldWorkpiece(syncedWorkpieces);
    const collision = evaluateCollisions(
      step.joints,
      state.config,
      state.safety,
      state.eoatType,
      nextHeld,
      fk
    );

    set({
      joints: step.joints,
      fk,
      jacobian,
      collision,
      floorClampActive: step.floorClamped,
      workpieces: syncedWorkpieces,
      activePreset: null,
      isPlaying: false,
      ikTarget: {
        position: [...fk.position] as Vec3,
        eulerZYX: { ...fk.eulerZYX },
        quaternion: { ...fk.quaternion },
      },
    });
    return step.converged;
  },

  applyTeleopJointStep: (jointIndex0to5, deltaDeg) => {
    const state = get();
    const held = getHeldWorkpiece(state.workpieces);
    const step = computeTeleopJointStep(
      state.joints,
      jointIndex0to5,
      deltaDeg,
      state.config,
      state.safety,
      state.eoatType,
      held
    );

    const fk = computeFK(step.joints, state.config);
    const jacobian = computeJacobian(step.joints, state.config, fk);
    const syncedWorkpieces = syncAttachedWorkpieces(state.workpieces, fk);
    const nextHeld = getHeldWorkpiece(syncedWorkpieces);
    const collision = evaluateCollisions(
      step.joints,
      state.config,
      state.safety,
      state.eoatType,
      nextHeld,
      fk
    );

    set({
      joints: step.joints,
      fk,
      jacobian,
      collision,
      floorClampActive: step.floorClamped,
      workpieces: syncedWorkpieces,
      activePreset: null,
      isPlaying: false,
      ikTarget: {
        position: [...fk.position] as Vec3,
        eulerZYX: { ...fk.eulerZYX },
        quaternion: { ...fk.quaternion },
      },
    });
    return !step.selfCollisionBlocked;
  },

  // -------------------------------------------------------------------------
  // IK Actions
  // -------------------------------------------------------------------------

  setIkTarget: (patch) => {
    const state = get();
    const nextPos: Vec3 = patch.position
      ? ([...patch.position] as Vec3)
      : ([...state.ikTarget.position] as Vec3);

    if (state.safety.floorLimitEnabled) {
      const held = getHeldWorkpiece(state.workpieces);
      const minZ = getSafeFloorTargetZ(state.eoatType, state.safety, held);
      if (nextPos[2] < minZ) {
        nextPos[2] = minZ;
      }
    }

    set({
      ikTarget: {
        position: nextPos,
        eulerZYX: patch.eulerZYX ? { ...patch.eulerZYX } : state.ikTarget.eulerZYX,
        quaternion: patch.quaternion !== undefined ? patch.quaternion : undefined,
      },
    });
  },

  syncIkTargetFromFk: () => {
    const { fk } = get();
    set({
      ikTarget: {
        position: [...fk.position] as Vec3,
        eulerZYX: { ...fk.eulerZYX },
        quaternion: { ...fk.quaternion },
      },
      ikResult: null,
    });
  },

  runIkSolve: (targetOverride, applyIfConverged = true) => {
    const state = get();
    const rawTarget = targetOverride ?? state.ikTarget;
    const held = getHeldWorkpiece(state.workpieces);

    const clampedPos: Vec3 = [...rawTarget.position] as Vec3;
    let targetFloorClamped = false;
    if (state.safety.floorLimitEnabled) {
      const minZ = getSafeFloorTargetZ(state.eoatType, state.safety, held);
      if (clampedPos[2] < minZ) {
        clampedPos[2] = minZ;
        targetFloorClamped = true;
      }
    }

    const target: IKTarget = {
      position: clampedPos,
      eulerZYX: { ...rawTarget.eulerZYX },
      quaternion: rawTarget.quaternion ? { ...rawTarget.quaternion } : undefined,
    };

    const ikResult = solveIK(target, state.joints, state.config, {
      safety: state.safety,
      eoatType: state.eoatType,
      heldObjectHalfHeightMm: held ? held.heightMm * 0.5 : undefined,
    });

    if (applyIfConverged && ikResult.converged) {
      const res = evaluateFullState(
        state.joints,
        ikResult.joints,
        state.config,
        state.safety,
        state.eoatType,
        state.workpieces,
        true
      );
      set({
        ikTarget: target,
        ikResult,
        joints: res.joints,
        fk: res.fk,
        jacobian: res.jacobian,
        collision: res.collision,
        floorClampActive: res.floorClampActive || targetFloorClamped,
        workpieces: res.workpieces,
        activePreset: null,
        isPlaying: false,
      });
    } else {
      set({
        ikTarget: target,
        ikResult,
        floorClampActive: targetFloorClamped,
      });
    }
    return ikResult;
  },

  setShowIkGizmo: (show) => set({ showIkGizmo: show }),
  setLiveIkGizmo: (live) => set({ liveIkGizmo: live }),
  setIkGizmoMode: (ikGizmoMode) => set({ ikGizmoMode }),

  // -------------------------------------------------------------------------
  // Viewport Actions
  // -------------------------------------------------------------------------

  setRenderMode: (renderMode) => set({ renderMode }),
  toggleOverlay: (key) => set((state) => ({ [key]: !state[key] })),
  setOverlay: (key, value) => set({ [key]: value }),
  triggerCameraPreset: (cameraPreset) =>
    set((state) => ({ cameraPreset, cameraCommandId: state.cameraCommandId + 1 })),

  // -------------------------------------------------------------------------
  // Workspace Actions
  // -------------------------------------------------------------------------

  setWorkspaceSampleCount: (workspaceSampleCount) => set({ workspaceSampleCount }),
  setWorkspaceColorMode: (workspaceColorMode) => set({ workspaceColorMode }),
  setWorkspacePointSize: (workspacePointSize) => set({ workspacePointSize }),
  setWorkspaceOpacity: (workspaceOpacity) => set({ workspaceOpacity }),
  setWorkspaceSlice: (patch) =>
    set((state) => ({
      workspaceSlice: { ...state.workspaceSlice, ...patch },
    })),
  resetWorkspaceSlice: () => set({ workspaceSlice: { ...DEFAULT_WORKSPACE_SLICE } }),
  setWorkspaceGenerating: (workspaceGenerating, progress) =>
    set((state) => ({
      workspaceGenerating,
      workspaceProgress: progress !== undefined ? progress : state.workspaceProgress,
      workspaceError: workspaceGenerating ? null : state.workspaceError,
    })),
  setWorkspaceProgress: (workspaceProgress) => set({ workspaceProgress }),
  setWorkspaceData: (workspaceData) =>
    set({
      workspaceData,
      workspaceGenerating: false,
      workspaceProgress: workspaceData ? 100 : 0,
      workspaceError: null,
    }),
  setWorkspaceError: (workspaceError) =>
    set({
      workspaceError,
      workspaceGenerating: false,
    }),

  // -------------------------------------------------------------------------
  // Trajectory & Playback Actions
  // -------------------------------------------------------------------------

  addWaypoint: (name, durationSec = 2.0) => {
    const state = get();
    const id = `wp-${nextWaypointSeq++}`;
    const wp: Waypoint = {
      id,
      name: name ?? `Waypoint ${state.waypoints.length + 1}`,
      joints: [...state.joints] as Vec6,
      durationSec: state.waypoints.length === 0 ? 0 : Math.max(0.2, durationSec),
    };
    const waypoints = [...state.waypoints, wp];
    const trajectory = planTrajectory(waypoints, state.interpolationMode, state.config);
    set({ waypoints, trajectory });
  },

  updateWaypoint: (id, patch) => {
    const state = get();
    const waypoints = state.waypoints.map((w) => (w.id === id ? { ...w, ...patch } : w));
    const trajectory = planTrajectory(waypoints, state.interpolationMode, state.config);
    set({ waypoints, trajectory });
  },

  removeWaypoint: (id) => {
    const state = get();
    const waypoints = state.waypoints.filter((w) => w.id !== id);
    const trajectory = planTrajectory(waypoints, state.interpolationMode, state.config);
    triggeredWaypointIndices.clear();
    set({
      waypoints,
      trajectory,
      isPlaying: waypoints.length < 2 ? false : state.isPlaying,
      playbackTimeSec: 0,
    });
  },

  reorderWaypoint: (id, direction) => {
    const state = get();
    const idx = state.waypoints.findIndex((w) => w.id === id);
    if (idx < 0) return;
    const swapIdx = direction === 'up' ? idx - 1 : idx + 1;
    if (swapIdx < 0 || swapIdx >= state.waypoints.length) return;
    const waypoints = [...state.waypoints];
    [waypoints[idx], waypoints[swapIdx]] = [waypoints[swapIdx], waypoints[idx]];
    const trajectory = planTrajectory(waypoints, state.interpolationMode, state.config);
    set({ waypoints, trajectory });
  },

  clearWaypoints: () => {
    triggeredWaypointIndices.clear();
    set({
      waypoints: [],
      trajectory: null,
      isPlaying: false,
      playbackTimeSec: 0,
    });
  },

  jumpToWaypoint: (id) => {
    const state = get();
    const wp = state.waypoints.find((w) => w.id === id);
    if (!wp) return;
    const res = evaluateFullState(
      state.joints,
      wp.joints,
      state.config,
      state.safety,
      state.eoatType,
      state.workpieces,
      true
    );
    set({
      joints: res.joints,
      fk: res.fk,
      jacobian: res.jacobian,
      collision: res.collision,
      floorClampActive: res.floorClampActive,
      workpieces: res.workpieces,
      activePreset: null,
      isPlaying: false,
    });
  },

  setInterpolationMode: (interpolationMode) => {
    const state = get();
    const trajectory = planTrajectory(state.waypoints, interpolationMode, state.config);
    triggeredWaypointIndices.clear();
    set({ interpolationMode, trajectory, playbackTimeSec: 0, isPlaying: false });
  },

  recomputeTrajectory: () => {
    const state = get();
    const trajectory = planTrajectory(state.waypoints, state.interpolationMode, state.config);
    set({ trajectory });
  },

  setPlaying: (isPlaying) => {
    const state = get();
    if (isPlaying && (!state.trajectory || state.trajectory.totalDurationSec <= 0)) {
      return;
    }
    if (isPlaying && state.playbackTimeSec >= (state.trajectory?.totalDurationSec ?? 0) - 1e-4) {
      triggeredWaypointIndices.clear();
      set({ isPlaying: true, playbackTimeSec: 0 });
      return;
    }
    set({ isPlaying });
  },

  setLooping: (isLooping) => set({ isLooping }),
  setPlaybackSpeed: (playbackSpeed) =>
    set({ playbackSpeed: Math.max(0.1, Math.min(4.0, playbackSpeed)) }),

  setPlaybackTime: (timeSec) => {
    const state = get();
    const traj = state.trajectory;
    if (!traj || traj.samples.length === 0) {
      set({ playbackTimeSec: 0 });
      return;
    }
    const clampedTime = Math.max(0, Math.min(traj.totalDurationSec, timeSec));
    const sample = sampleTrajectoryAtTime(traj, clampedTime);
    if (!sample) return;
    const res = evaluateFullState(
      state.joints,
      sample.joints,
      state.config,
      state.safety,
      state.eoatType,
      state.workpieces,
      true
    );
    set({
      playbackTimeSec: clampedTime,
      joints: res.joints,
      fk: res.fk,
      jacobian: res.jacobian,
      collision: res.collision,
      floorClampActive: res.floorClampActive,
      workpieces: res.workpieces,
      activePreset: null,
      cycleStats: {
        ...state.cycleStats,
        cycleTimeSec: clampedTime,
        currentPhase: sample.phaseLabel ?? state.cycleStats.currentPhase,
      },
    });
  },

  stepPlayback: (deltaSec) => {
    const state = get();
    if (!state.isPlaying || !state.trajectory || state.trajectory.totalDurationSec <= 0) return;

    const total = state.trajectory.totalDurationSec;
    const prevTime = state.playbackTimeSec;
    let nextTime = prevTime + deltaSec * state.playbackSpeed;
    let stillPlaying = true;
    let wrappedLoop = false;
    let finishedCycle = false;

    if (nextTime >= total) {
      if (state.isLooping) {
        nextTime = nextTime % total;
        wrappedLoop = true;
      } else {
        nextTime = total;
        stillPlaying = false;
        finishedCycle = true;
      }
    }

    // Reset workpieces if a looped demo cycle wraps around to start
    if (wrappedLoop) {
      triggeredWaypointIndices.clear();
      if (state.cycleStats.activeDemo === 'single_pick_place') {
        set({
          workpieces: [createWorkpieceAtSlot('steel_cube', 'P1', 'obj-steel-1')],
          gripperClosure: 0,
          toolEnergized: false,
        });
      } else if (state.cycleStats.activeDemo === 'palletize_3') {
        set({
          workpieces: makeDefaultWorkpieces(),
          gripperClosure: 0,
          toolEnergized: false,
        });
      }
    }

    const freshState = get();
    const sample = sampleTrajectoryAtTime(freshState.trajectory, nextTime);
    if (!sample) return;

    const res = evaluateFullState(
      freshState.joints,
      sample.joints,
      freshState.config,
      freshState.safety,
      freshState.eoatType,
      freshState.workpieces,
      true
    );

    // Determine active phase label from sample or waypoint schedule
    const hasDwellSamples = freshState.trajectory?.samples.some((s) => s.isDwell) ?? false;
    const wpTimes = getWaypointScheduleTimes(freshState.waypoints, hasDwellSamples);
    let activePhase = sample.phaseLabel;
    if (!activePhase && freshState.waypoints.length > 0) {
      const targetWpIdx = Math.min(freshState.waypoints.length - 1, sample.segmentIndex + 1);
      activePhase =
        freshState.waypoints[targetWpIdx]?.phaseLabel ??
        freshState.waypoints[targetWpIdx]?.name ??
        freshState.cycleStats.currentPhase;
    }

    set({
      playbackTimeSec: nextTime,
      isPlaying: stillPlaying,
      joints: res.joints,
      fk: res.fk,
      jacobian: res.jacobian,
      collision: res.collision,
      floorClampActive: res.floorClampActive,
      workpieces: res.workpieces,
      activePreset: null,
      cycleStats: {
        ...freshState.cycleStats,
        cycleTimeSec: nextTime,
        currentPhase: finishedCycle ? 'Cycle Complete' : activePhase ?? 'Running',
        lastCycleDurationSec: finishedCycle || wrappedLoop ? total : freshState.cycleStats.lastCycleDurationSec,
      },
    });

    // Fire waypoint toolActions ('grab' | 'release') once per cycle pass
    if (sample.waypointIndex !== undefined && sample.toolAction && sample.toolAction !== 'hold') {
      if (!triggeredWaypointIndices.has(sample.waypointIndex)) {
        triggeredWaypointIndices.add(sample.waypointIndex);
        get().setToolEnergized(sample.toolAction === 'grab');
      }
    } else {
      // Fallback schedule check when trajectory samples omit explicit waypointIndex/dwell metadata
      for (let i = 1; i < freshState.waypoints.length; i++) {
        const wp = freshState.waypoints[i];
        if (!wp.toolAction || wp.toolAction === 'hold') continue;
        if (triggeredWaypointIndices.has(i)) continue;
        const tTrigger = wpTimes[i] ?? 0;
        if (nextTime >= tTrigger - 0.005 && prevTime <= tTrigger + 0.15) {
          triggeredWaypointIndices.add(i);
          get().setToolEnergized(wp.toolAction === 'grab');
        }
      }
    }
  },

  // -------------------------------------------------------------------------
  // UI Layout Actions
  // -------------------------------------------------------------------------

  setStudioMode: (studioMode) => {
    if (studioMode === 'control') {
      set({
        studioMode,
        leftPanelOpen: true,
        rightPanelOpen: false,
        bottomPanelOpen: false,
      });
    } else if (studioMode === 'program') {
      set({
        studioMode,
        bottomPanelOpen: true,
        rightPanelOpen: false,
      });
    } else {
      set({
        studioMode,
        rightPanelOpen: true,
        bottomPanelOpen: false,
      });
    }
  },
  setKeyboardLayout: (keyboardLayout, persist = true) => {
    if (persist) saveKeyboardLayout(keyboardLayout);
    set({ keyboardLayout });
  },
  setQuickGuideOpen: (quickGuideOpen) => set({ quickGuideOpen }),
  dismissQuickGuide: () => {
    if (typeof window !== 'undefined') {
      try {
        window.localStorage.setItem('ar4_studio_guide_dismissed', '1');
      } catch {
        // ignore
      }
    }
    set({ quickGuideOpen: false });
  },
  setLeftPanelOpen: (leftPanelOpen) => set({ leftPanelOpen }),
  setRightPanelOpen: (rightPanelOpen) =>
    set((state) => ({
      rightPanelOpen,
      studioMode: rightPanelOpen ? 'analyze' : state.bottomPanelOpen ? 'program' : 'control',
    })),
  setBottomPanelOpen: (bottomPanelOpen) =>
    set((state) => ({
      bottomPanelOpen,
      studioMode: bottomPanelOpen ? 'program' : state.rightPanelOpen ? 'analyze' : 'control',
    })),
  setLeftTab: (leftTab) => set({ leftTab }),
  setRightTab: (rightTab) => set({ rightTab }),

  // -------------------------------------------------------------------------
  // JSON Export / Import
  // -------------------------------------------------------------------------

  exportPayload: () => {
    const state = get();
    return {
      version: '2.0.0',
      config: cloneConfig(state.config),
      joints: [...state.joints] as Vec6,
      waypoints: state.waypoints.map((w) => ({
        ...w,
        joints: [...w.joints] as Vec6,
      })),
      interpolationMode: state.interpolationMode,
      eoatType: state.eoatType,
      safety: { ...state.safety },
      workpieces: state.workpieces.map((obj) => ({
        ...obj,
        dimensionsMm: [...obj.dimensionsMm] as Vec3,
        position: [...obj.position] as Vec3,
        quaternion: { ...obj.quaternion },
        attachOffsetLocal: [...obj.attachOffsetLocal] as Vec3,
        attachQuatLocal: { ...obj.attachQuatLocal },
      })),
    };
  },

  importPayload: (payload) => {
    try {
      if (
        !payload ||
        !payload.config ||
        !Array.isArray(payload.config.joints) ||
        payload.config.joints.length !== 6
      ) {
        return { ok: false, error: 'Invalid robot configuration: expected 6 DH joints.' };
      }
      if (!Array.isArray(payload.joints) || payload.joints.length !== 6) {
        return { ok: false, error: 'Invalid joint vector: expected 6 joint angles.' };
      }
      const state = get();
      const nextConfig = cloneConfig(payload.config);
      const nextJoints = [...payload.joints] as Vec6;
      const mode: InterpolationMode =
        payload.interpolationMode === 'cartesian' ? 'cartesian' : 'joint';
      const nextEoat: EOATType =
        payload.eoatType && payload.eoatType in EOAT_CATALOG ? payload.eoatType : state.eoatType;
      const nextSafety: SafetySettings = payload.safety
        ? { ...DEFAULT_SAFETY_SETTINGS, ...payload.safety }
        : state.safety;
      const nextWorkpieces: WorkpieceObject[] = Array.isArray(payload.workpieces)
        ? payload.workpieces.map((w) => ({
            ...w,
            isFalling: Boolean(w.isFalling),
            dimensionsMm: [...w.dimensionsMm] as Vec3,
            position: [...w.position] as Vec3,
            quaternion: { ...w.quaternion },
            attachOffsetLocal: [...w.attachOffsetLocal] as Vec3,
            attachQuatLocal: { ...w.attachQuatLocal },
          }))
        : state.workpieces;

      const waypoints: Waypoint[] = Array.isArray(payload.waypoints)
        ? payload.waypoints.map((w, idx) => ({
            id: typeof w.id === 'string' && w.id ? w.id : `wp-import-${idx + 1}`,
            name: typeof w.name === 'string' && w.name ? w.name : `Waypoint ${idx + 1}`,
            joints: clampJoints(w.joints as Vec6, nextConfig),
            durationSec:
              typeof w.durationSec === 'number' && w.durationSec >= 0 ? w.durationSec : 2.0,
            toolAction: w.toolAction,
            dwellSec: w.dwellSec,
            phaseLabel: w.phaseLabel,
          }))
        : [];

      const res = evaluateFullState(
        nextJoints,
        nextJoints,
        nextConfig,
        nextSafety,
        nextEoat,
        nextWorkpieces,
        nextSafety.floorLimitEnabled
      );
      const trajectory = planTrajectory(waypoints, mode, nextConfig);
      triggeredWaypointIndices.clear();

      set({
        config: nextConfig,
        eoatType: nextEoat,
        safety: nextSafety,
        workpieces: res.workpieces,
        joints: res.joints,
        fk: res.fk,
        jacobian: res.jacobian,
        collision: res.collision,
        floorClampActive: res.floorClampActive,
        activePreset: null,
        waypoints,
        interpolationMode: mode,
        trajectory,
        isPlaying: false,
        playbackTimeSec: 0,
        ikTarget: {
          position: [...res.fk.position] as Vec3,
          eulerZYX: { ...res.fk.eulerZYX },
          quaternion: { ...res.fk.quaternion },
        },
        ikResult: null,
      });
      return { ok: true };
    } catch (err) {
      return {
        ok: false,
        error: err instanceof Error ? err.message : 'Failed to import simulator JSON payload.',
      };
    }
  },
}));
