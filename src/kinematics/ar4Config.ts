import type {
  EOATSpec,
  EOATType,
  FixtureSlot,
  FixtureZone,
  PosePresetKey,
  RobotConfig,
  SafetySettings,
  Vec6,
  WorkpieceKind,
  WorkpieceTemplate,
  WorkspaceSliceConfig,
} from './types';

/**
 * Exact AR4-MK5 Standard Denavit-Hartenberg (DH) configuration.
 * Source of truth: `AR4 kinematic model (standard DH).xlsm` & `github_repo/README.md`.
 *
 * Standard DH convention: A_i = Rz(theta_i) * Tz(d_i) * Tx(a_i) * Rx(alpha_i),
 * where theta_i = q_i + thetaOffsetDeg.
 */
export const AR4_MK5_DEFAULT_CONFIG: RobotConfig = {
  name: 'AR4-MK5 6-DOF',
  tcpOffset: [0, 0, 0],
  joints: [
    {
      joint: 1,
      name: 'J1 Base Yaw',
      thetaOffsetDeg: 0,
      alphaDeg: -90,
      aMm: 64.2,
      dMm: 169.77, // Includes 18.00 mm J1 Base Enclosure Front (151.77 mm from Part #01 bottom)
      minDeg: -170,
      maxDeg: 170,
      stepsPerDeg: 88.8889,
      subassembly: '01_LINK1_TURRET',
    },
    {
      joint: 2,
      name: 'J2 Shoulder Pitch',
      thetaOffsetDeg: -90,
      alphaDeg: 0,
      aMm: 305.0,
      dMm: 0,
      minDeg: -42,
      maxDeg: 90,
      stepsPerDeg: 111.1111,
      subassembly: '02_LINK2_UPPER_ARM',
    },
    {
      joint: 3,
      name: 'J3 Elbow Pitch',
      thetaOffsetDeg: 180,
      alphaDeg: 90,
      aMm: 0,
      dMm: 0,
      minDeg: -89,
      maxDeg: 52,
      stepsPerDeg: 111.1111,
      subassembly: '03_LINK3_ELBOW',
    },
    {
      joint: 4,
      name: 'J4 Forearm Roll',
      thetaOffsetDeg: 0,
      alphaDeg: -90,
      aMm: 0,
      dMm: 222.63, // Excel DH exact (STL stackup 222.59 mm; manual p.373 222.94 mm)
      minDeg: -165,
      maxDeg: 165,
      stepsPerDeg: 99.5556,
      subassembly: '04_LINK4_FOREARM',
    },
    {
      joint: 5,
      name: 'J5 Wrist Pitch',
      thetaOffsetDeg: 0,
      alphaDeg: 90,
      aMm: 0,
      dMm: 0,
      minDeg: -105,
      maxDeg: 105,
      stepsPerDeg: 43.7205,
      subassembly: '05_LINK5_WRIST_PITCH',
    },
    {
      joint: 6,
      name: 'J6 Tool Roll',
      thetaOffsetDeg: 0,
      alphaDeg: 0,
      aMm: 0,
      dMm: 41.0,
      minDeg: -155,
      maxDeg: 155,
      stepsPerDeg: 44.4444,
      subassembly: '06_LINK6_TOOL_FLANGE',
    },
  ],
};

export interface PosePreset {
  key: PosePresetKey;
  label: string;
  description: string;
  joints: Vec6;
}

/**
 * Verified reference poses under the exact Excel Standard DH convention:
 * - home:              Flange at [286.83, 0.00, 433.77] mm, tool straight down (-Z), non-singular.
 * - zero:              Flange at [327.83, 0.00, 474.77] mm, tool forward (+X), CAD Zero & wrist singularity (q5 = 0).
 * - candle:            Flange at [68.80, 0.00, 738.36] mm, forearm straight up (+Z).
 * - ready:             Flange at [378.95, 0.00, 445.25] mm, comfortable operating pose.
 * - wrist_singularity: Explicit wrist singularity demo (q5 = 0 deg -> J4 & J6 axes collinear).
 */
export const AR4_PRESET_POSES: Record<PosePresetKey, PosePreset> = {
  home: {
    key: 'home',
    label: 'Home',
    description: 'Excel default home [0, 0, 0, 0, 90, 0] — tool pointing down (-Z)',
    joints: [0, 0, 0, 0, 90, 0],
  },
  zero: {
    key: 'zero',
    label: 'CAD Zero',
    description: 'AR4_MK5_MAIN CAD zero pose [0, 0, 0, 0, 0, 0] — tool forward (+X)',
    joints: [0, 0, 0, 0, 0, 0],
  },
  candle: {
    key: 'candle',
    label: 'Candle',
    description: 'Vertical reach pose [0, 0, -89, 0, 0, 0] — forearm straight up (+Z)',
    joints: [0, 0, -89, 0, 0, 0],
  },
  ready: {
    key: 'ready',
    label: 'Ready',
    description: 'Operating pose [0, 15, -20, 0, 75, 0] — forward & downward ready',
    joints: [0, 15, -20, 0, 75, 0],
  },
  wrist_singularity: {
    key: 'wrist_singularity',
    label: 'Wrist Singularity',
    description: 'Collinear J4 & J6 axes (q5 = 0°) — wrist singularity demonstration',
    joints: [20, 20, -15, 0, 0, 0],
  },
};

// ---------------------------------------------------------------------------
// End-of-Arm Tooling (EOAT) Catalog
// ---------------------------------------------------------------------------

/**
 * Verified End-of-Arm Tooling specifications mounted onto Part #26 (Frame {6} Z_6 = 0).
 * - `gripper`: Real AR4-SG1 CAD body STLs (Z_6 = 0..46.75 mm) + CNC wide-stroke fingers
 *   (58 mm opening, fingertip reach 92 mm, grasp TCP at Z_6 = 80 mm).
 * - `suction`: Industrial bellows vacuum cup (TCP at Z_6 = 58 mm, top-surface grasp).
 * - `magnet`: Cylindrical 24V electromagnet (TCP at Z_6 = 52 mm, ferrous parts only).
 */
export const EOAT_CATALOG: Record<EOATType, EOATSpec> = {
  none: {
    type: 'none',
    name: 'Bare Tool Flange',
    shortName: 'Bare Flange',
    description: 'Unencumbered Part #26 J6 Gripper Mount interface (zero TCP offset).',
    tcpOffset: [0, 0, 0],
    lengthMm: 0,
    tipRadiusMm: 22,
    graspToleranceMm: 0,
    ferrousOnly: false,
  },
  gripper: {
    type: 'gripper',
    name: 'AR4-SG1 Parallel Gripper',
    shortName: 'Gripper',
    description: 'AR4-SG1 servo carriage with CNC wide-stroke 58 mm parallel jaws.',
    tcpOffset: [0, 0, 80],
    lengthMm: 92,
    tipRadiusMm: 24,
    graspToleranceMm: 38,
    ferrousOnly: false,
    maxOpeningMm: 58,
  },
  suction: {
    type: 'suction',
    name: 'Vacuum Suction Cup',
    shortName: 'Suction',
    description: 'Pneumatic bellows suction cup for smooth flat-top workpieces.',
    tcpOffset: [0, 0, 58],
    lengthMm: 58,
    tipRadiusMm: 18,
    graspToleranceMm: 34,
    ferrousOnly: false,
  },
  magnet: {
    type: 'magnet',
    name: '24V Electromagnet',
    shortName: 'Magnet',
    description: 'Industrial holding electromagnet — ferrous (steel) workpieces only.',
    tcpOffset: [0, 0, 52],
    lengthMm: 52,
    tipRadiusMm: 20,
    graspToleranceMm: 34,
    ferrousOnly: true,
  },
};

export const DEFAULT_SAFETY_SETTINGS: SafetySettings = {
  floorLimitEnabled: true,
  floorZMm: 0,
  floorMarginMm: 2,
  selfCollisionEnabled: true,
};

// ---------------------------------------------------------------------------
// Workcell Workpieces, Fixtures & Safety Perimeter
// ---------------------------------------------------------------------------

export const WORKPIECE_TEMPLATES: Record<WorkpieceKind, WorkpieceTemplate> = {
  steel_cube: {
    kind: 'steel_cube',
    label: 'Steel Cube (40 mm)',
    dimensionsMm: [40, 40, 40],
    heightMm: 40,
    ferrous: true,
    color: '#8b9bb0',
    metalness: 0.82,
    roughness: 0.28,
  },
  aluminum_cylinder: {
    kind: 'aluminum_cylinder',
    label: 'Aluminum Cylinder (Ø36×50)',
    dimensionsMm: [36, 36, 50],
    radiusMm: 18,
    heightMm: 50,
    ferrous: false,
    color: '#cbd5e1',
    metalness: 0.78,
    roughness: 0.24,
  },
  polymer_block: {
    kind: 'polymer_block',
    label: 'Polymer Block (45×35×30)',
    dimensionsMm: [45, 35, 30],
    heightMm: 30,
    ferrous: false,
    color: '#f59e0b',
    metalness: 0.08,
    roughness: 0.52,
  },
};

/**
 * Verified Pick & Place Workcell Fixtures (Z-up robotics frame, mm).
 *
 * Shifted +40 mm forward in X relative to [280, ±210] -> [320, ±210] so ALL 36
 * tool × slot × phase poses (P1–P3 & D1–D3 across Gripper, Suction, Magnet) converge
 * to < 0.01 mm with zero near-limit joints and zero wrist singularities (q5 >= 6.6 deg).
 */
export const WORKCELL_FIXTURES: readonly FixtureZone[] = [
  {
    id: 'pick',
    title: 'Infeed Pick Tray',
    center: [320, -210, 0],
    sizeMm: [230, 96, 8],
    slots: [
      { id: 'P1', zone: 'pick', label: 'Pick P1', position: [250, -210, 8], padHeightMm: 8, pocketSizeMm: [56, 56] },
      { id: 'P2', zone: 'pick', label: 'Pick P2', position: [320, -210, 8], padHeightMm: 8, pocketSizeMm: [56, 56] },
      { id: 'P3', zone: 'pick', label: 'Pick P3', position: [390, -210, 8], padHeightMm: 8, pocketSizeMm: [56, 56] },
    ],
  },
  {
    id: 'place',
    title: 'Outfeed Place Pallet',
    center: [320, 210, 0],
    sizeMm: [230, 96, 8],
    slots: [
      { id: 'D1', zone: 'place', label: 'Place D1', position: [250, 210, 8], padHeightMm: 8, pocketSizeMm: [56, 56] },
      { id: 'D2', zone: 'place', label: 'Place D2', position: [320, 210, 8], padHeightMm: 8, pocketSizeMm: [56, 56] },
      { id: 'D3', zone: 'place', label: 'Place D3', position: [390, 210, 8], padHeightMm: 8, pocketSizeMm: [56, 56] },
    ],
  },
];

export const WORKCELL_PERIMETER = {
  xMin: -250,
  xMax: 520,
  yMin: -360,
  yMax: 360,
} as const;

export const TELEOP_DEFAULTS = {
  linearSpeedMmPerSec: 180,
  rollSpeedDegPerSec: 95,
  jointSpeedDegPerSec: 55,
  precisionScale: 0.25,
  clickHoverOffsetMm: 45,
  clickApproachSpeedMmPerSec: 260,
} as const;

export function getFixtureSlotById(slotId: string): FixtureSlot | undefined {
  for (const zone of WORKCELL_FIXTURES) {
    const found = zone.slots.find((s) => s.id === slotId);
    if (found) return found;
  }
  return undefined;
}

export const DEFAULT_WORKSPACE_SLICE: WorkspaceSliceConfig = {
  enabled: false,
  xMin: -750,
  xMax: 750,
  yMin: -750,
  yMax: 750,
  zMin: -200,
  zMax: 850,
};

/** Deep-clone a RobotConfig cleanly without shared references. */
export function cloneConfig(config: RobotConfig = AR4_MK5_DEFAULT_CONFIG): RobotConfig {
  return {
    name: config.name,
    tcpOffset: [config.tcpOffset[0], config.tcpOffset[1], config.tcpOffset[2]],
    joints: config.joints.map((j) => ({ ...j })),
  };
}

/** Clamp a 6-DOF joint vector into the active RobotConfig travel limits. */
export function clampJoints(joints: Vec6, config: RobotConfig): Vec6 {
  return [
    Math.min(config.joints[0].maxDeg, Math.max(config.joints[0].minDeg, joints[0])),
    Math.min(config.joints[1].maxDeg, Math.max(config.joints[1].minDeg, joints[1])),
    Math.min(config.joints[2].maxDeg, Math.max(config.joints[2].minDeg, joints[2])),
    Math.min(config.joints[3].maxDeg, Math.max(config.joints[3].minDeg, joints[3])),
    Math.min(config.joints[4].maxDeg, Math.max(config.joints[4].minDeg, joints[4])),
    Math.min(config.joints[5].maxDeg, Math.max(config.joints[5].minDeg, joints[5])),
  ];
}
