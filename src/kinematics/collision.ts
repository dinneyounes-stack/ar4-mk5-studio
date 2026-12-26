import type {
  CollisionState,
  EOATType,
  FKResult,
  FloorViolationInfo,
  Mat4,
  RobotConfig,
  SafetySettings,
  SelfCollisionPair,
  Vec3,
  Vec6,
  WorkpieceObject,
} from './types';
import { AR4_PRESET_POSES, EOAT_CATALOG, clampJoints } from './ar4Config';
import { computeFK, normalizeQuaternion, quaternionMultiply, quaternionToMat3 } from './dh';

/**
 * Workcell Multi-Point Floor-Limit & Capsule Self-Collision Engine.
 *
 * Pure TypeScript — zero Three.js or React dependencies.
 */

const FLOOR_BISECTION_ITERS = 28;
/** Tolerance (mm) allowing a held workpiece resting flush on Z = floorZMm without false floor alarms. */
const HELD_OBJECT_TABLE_CONTACT_TOL_MM = 0.5;

function transformPoint(m: Mat4, p: Vec3): Vec3 {
  return [
    m[0] * p[0] + m[1] * p[1] + m[2] * p[2] + m[3],
    m[4] * p[0] + m[5] * p[1] + m[6] * p[2] + m[7],
    m[8] * p[0] + m[9] * p[1] + m[10] * p[2] + m[11],
  ];
}

function segmentSegmentClosest(
  a0: Vec3,
  a1: Vec3,
  b0: Vec3,
  b1: Vec3
): { dist: number; pointA: Vec3; pointB: Vec3 } {
  const ux = a1[0] - a0[0], uy = a1[1] - a0[1], uz = a1[2] - a0[2];
  const vx = b1[0] - b0[0], vy = b1[1] - b0[1], vz = b1[2] - b0[2];
  const wx = a0[0] - b0[0], wy = a0[1] - b0[1], wz = a0[2] - b0[2];

  const a = ux * ux + uy * uy + uz * uz;
  const b = ux * vx + uy * vy + uz * vz;
  const c = vx * vx + vy * vy + vz * vz;
  const d = ux * wx + uy * wy + uz * wz;
  const e = vx * wx + vy * wy + vz * wz;
  const D = a * c - b * b;

  let sc: number, sN: number, sD = D;
  let tc: number, tN: number, tD = D;
  const EPS = 1e-9;

  if (D < EPS) {
    sN = 0;
    sD = 1;
    tN = e;
    tD = c;
  } else {
    sN = b * e - c * d;
    tN = a * e - b * d;
    if (sN < 0) {
      sN = 0;
      tN = e;
      tD = c;
    } else if (sN > sD) {
      sN = sD;
      tN = e + b;
      tD = c;
    }
  }

  if (tN < 0) {
    tN = 0;
    if (-d < 0) sN = 0;
    else if (-d > a) sN = sD;
    else {
      sN = -d;
      sD = a;
    }
  } else if (tN > tD) {
    tN = tD;
    if (-d + b < 0) sN = 0;
    else if (-d + b > a) sN = sD;
    else {
      sN = -d + b;
      sD = a;
    }
  }

  sc = Math.abs(sN) < EPS ? 0 : sN / sD;
  tc = Math.abs(tN) < EPS ? 0 : tN / tD;

  const pA: Vec3 = [a0[0] + sc * ux, a0[1] + sc * uy, a0[2] + sc * uz];
  const pB: Vec3 = [b0[0] + tc * vx, b0[1] + tc * vy, b0[2] + tc * vz];
  const dist = Math.hypot(pA[0] - pB[0], pA[1] - pB[1], pA[2] - pB[2]);
  return { dist, pointA: pA, pointB: pB };
}

/**
 * Computes the lowest world-space point on a circular disk of radius `radiusMm`
 * centered at `center` with unit normal `axis`.
 */
function lowestPointOnDisk(center: Vec3, axis: Vec3, radiusMm: number): Vec3 {
  const radialZDrop = Math.sqrt(Math.max(0, 1 - axis[2] * axis[2]));
  if (radialZDrop < 1e-6 || radiusMm <= 0) {
    return [center[0], center[1], center[2]];
  }
  const dx = (axis[2] * axis[0]) / radialZDrop;
  const dy = (axis[2] * axis[1]) / radialZDrop;
  return [
    center[0] + dx * radiusMm,
    center[1] + dy * radiusMm,
    center[2] - radialZDrop * radiusMm,
  ];
}

/**
 * Computes the exact lowest world-space point of a rigidly attached workpiece
 * (exact 8-corner oriented bounding box minimum for boxes, exact tilted rim minimum for cylinders).
 */
function computeHeldWorkpieceLowestPoint(
  fk: FKResult,
  heldObject: WorkpieceObject
): Vec3 {
  const center = transformPoint(fk.tcpTransform, heldObject.attachOffsetLocal);
  const worldQuat = normalizeQuaternion(
    quaternionMultiply(fk.quaternion, heldObject.attachQuatLocal)
  );
  const R = quaternionToMat3(worldQuat);

  if (heldObject.radiusMm !== undefined && heldObject.radiusMm > 0) {
    const az: Vec3 = [R[2], R[5], R[8]];
    const hz = heldObject.heightMm * 0.5;
    const sz = az[2] >= 0 ? -1 : 1;
    const endCenter: Vec3 = [
      center[0] + sz * hz * az[0],
      center[1] + sz * hz * az[1],
      center[2] + sz * hz * az[2],
    ];
    return lowestPointOnDisk(endCenter, az, heldObject.radiusMm);
  }

  const hx = heldObject.dimensionsMm[0] * 0.5;
  const hy = heldObject.dimensionsMm[1] * 0.5;
  const hz = heldObject.dimensionsMm[2] * 0.5;
  const sx = R[6] >= 0 ? -1 : 1;
  const sy = R[7] >= 0 ? -1 : 1;
  const sz = R[8] >= 0 ? -1 : 1;

  return [
    center[0] + sx * hx * R[0] + sy * hy * R[1] + sz * hz * R[2],
    center[1] + sx * hx * R[3] + sy * hy * R[4] + sz * hz * R[5],
    center[2] - (hx * Math.abs(R[6]) + hy * Math.abs(R[7]) + hz * Math.abs(R[8])),
  ];
}

/**
 * Returns the minimum safe world-Z coordinate (mm) for a downward-pointing TCP.
 * Keeps `tipBeyondTcp + floorMarginMm` clearance for empty tools, while allowing a held
 * workpiece's bottom surface to rest cleanly on `floorZMm` (so Z = 0 table pickups never bind).
 */
export function getSafeFloorTargetZ(
  eoatType: EOATType,
  safety: SafetySettings,
  heldObject?: WorkpieceObject | null
): number {
  const spec = EOAT_CATALOG[eoatType];
  const tipBeyondTcp = Math.max(0, spec.lengthMm - spec.tcpOffset[2]);
  const margin = safety.floorLimitEnabled ? safety.floorMarginMm : 0;
  const emptyToolClearance = tipBeyondTcp + margin;

  let heldDropBelowTcp = 0;
  if (heldObject) {
    // Parallel gripper holds object centered at TCP; top-contact tools hold object hanging below TCP
    heldDropBelowTcp = eoatType === 'gripper' ? heldObject.heightMm * 0.5 : heldObject.heightMm;
  }

  return safety.floorZMm + Math.max(emptyToolClearance, heldDropBelowTcp);
}

/**
 * Evaluates multi-point floor clearance and non-adjacent link capsule self-collisions
 * for a 6-DOF pose, including opposing gripper jaws and exact rotated held-object corners.
 *
 * Robot links, EOAT tips, and TCP are enforced against `floorZMm + floorMarginMm`.
 * A rigidly attached workpiece is allowed physical table contact down to `floorZMm - 0.5 mm`
 * so grasping an object resting on `Z = 0` never triggers a false floor crash before lifting.
 */
export function evaluateCollisions(
  joints: Vec6,
  config: RobotConfig,
  safety: SafetySettings,
  eoatType: EOATType,
  heldObject?: WorkpieceObject | null,
  precomputedFK?: FKResult
): CollisionState {
  const fk = precomputedFK ?? computeFK(joints, config);
  const spec = EOAT_CATALOG[eoatType];

  const p1 = fk.jointPositions[1];
  const p2 = fk.jointPositions[2];
  const p3 = fk.jointPositions[3];
  const p4 = fk.jointPositions[4];

  const f6 = fk.flangeTransform;
  const flangePos: Vec3 = [f6[3], f6[7], f6[11]];
  const y6: Vec3 = [f6[1], f6[5], f6[9]];
  const z6: Vec3 = [f6[2], f6[6], f6[10]];

  const toolTip: Vec3 = [
    flangePos[0] + z6[0] * spec.lengthMm,
    flangePos[1] + z6[1] * spec.lengthMm,
    flangePos[2] + z6[2] * spec.lengthMm,
  ];

  const robotFloorThreshold = safety.floorZMm + safety.floorMarginMm;
  const heldFloorThreshold = safety.floorZMm - HELD_OBJECT_TABLE_CONTACT_TOL_MM;

  interface Probe {
    part: string;
    point: Vec3;
    effectiveZ: number;
    threshold: number;
    joints: number[];
  }

  const midForearm: Vec3 = [
    0.5 * (p3[0] + p4[0]),
    0.5 * (p3[1] + p4[1]),
    0.5 * (p3[2] + p4[2]),
  ];
  const flangeLowest = lowestPointOnDisk(flangePos, z6, 22);

  const probes: Probe[] = [
    {
      part: 'J3 Elbow Housing',
      point: [p2[0], p2[1], p2[2] - 32],
      effectiveZ: p2[2] - 32,
      threshold: robotFloorThreshold,
      joints: [2, 3],
    },
    {
      part: 'J4 Forearm Housing',
      point: [p3[0], p3[1], p3[2] - 28],
      effectiveZ: p3[2] - 28,
      threshold: robotFloorThreshold,
      joints: [2, 3, 4],
    },
    {
      part: 'J4 Forearm Mid-Body',
      point: [midForearm[0], midForearm[1], midForearm[2] - 28],
      effectiveZ: midForearm[2] - 28,
      threshold: robotFloorThreshold,
      joints: [2, 3, 4],
    },
    {
      part: 'J5 Wrist Housing',
      point: [p4[0], p4[1], p4[2] - 28],
      effectiveZ: p4[2] - 28,
      threshold: robotFloorThreshold,
      joints: [2, 3, 5],
    },
    {
      part: 'J6 Tool Flange',
      point: flangeLowest,
      effectiveZ: flangeLowest[2],
      threshold: robotFloorThreshold,
      joints: [2, 3, 5, 6],
    },
  ];

  if (spec.lengthMm > 0) {
    const tipLowest = lowestPointOnDisk(toolTip, z6, spec.tipRadiusMm);
    probes.push({
      part: spec.shortName,
      point: tipLowest,
      effectiveZ: tipLowest[2],
      threshold: robotFloorThreshold,
      joints: [2, 3, 5, 6],
    });

    // Opposing parallel gripper jaw fingertips at +/- Y_6 * (maxOpeningMm / 2) at Z_6 = lengthMm
    if (eoatType === 'gripper') {
      const halfOpen = (spec.maxOpeningMm ?? 58) * 0.5;
      const jawNegY: Vec3 = [
        toolTip[0] - y6[0] * halfOpen,
        toolTip[1] - y6[1] * halfOpen,
        toolTip[2] - y6[2] * halfOpen,
      ];
      const jawPosY: Vec3 = [
        toolTip[0] + y6[0] * halfOpen,
        toolTip[1] + y6[1] * halfOpen,
        toolTip[2] + y6[2] * halfOpen,
      ];
      probes.push({
        part: 'Gripper Jaw (-Y)',
        point: jawNegY,
        effectiveZ: jawNegY[2],
        threshold: robotFloorThreshold,
        joints: [2, 3, 5, 6],
      });
      probes.push({
        part: 'Gripper Jaw (+Y)',
        point: jawPosY,
        effectiveZ: jawPosY[2],
        threshold: robotFloorThreshold,
        joints: [2, 3, 5, 6],
      });
    }
  }

  // Active TCP probe (catches arbitrary custom TCP offsets exceeding tool length)
  const tcpPos = fk.position;
  probes.push({
    part: 'Tool TCP',
    point: tcpPos,
    effectiveZ: tcpPos[2],
    threshold: robotFloorThreshold,
    joints: [2, 3, 5, 6],
  });

  // Exact world-space lowest corner/rim of rigidly attached held workpiece
  // Allowed physical table contact down to floorZMm - 0.5 mm so Z = 0 pickups never false-alarm
  if (heldObject && heldObject.attachedToTcp) {
    const heldLowest = computeHeldWorkpieceLowestPoint(fk, heldObject);
    probes.push({
      part: `Held ${heldObject.name}`,
      point: heldLowest,
      effectiveZ: heldLowest[2],
      threshold: heldFloorThreshold,
      joints: [2, 3, 5, 6],
    });
  }

  let lowestPhysical = probes[0];
  let worstViolating: Probe | null = null;
  let worstViolationClearance = 0;

  for (let i = 0; i < probes.length; i++) {
    const p = probes[i];
    if (p.effectiveZ < lowestPhysical.effectiveZ) {
      lowestPhysical = p;
    }
    const clearance = p.effectiveZ - p.threshold;
    if (clearance < -1e-3 && (worstViolating === null || clearance < worstViolationClearance)) {
      worstViolating = p;
      worstViolationClearance = clearance;
    }
  }

  const floorViolated = worstViolating !== null;
  const reportedProbe = worstViolating ?? lowestPhysical;

  const floor: FloorViolationInfo = {
    violated: floorViolated,
    minZMm: reportedProbe.effectiveZ,
    lowestPoint: reportedProbe.point,
    offendingPart: reportedProbe.part,
    floorZMm: safety.floorZMm,
    marginMm: safety.floorMarginMm,
  };

  // Capsule self-collision checks between non-adjacent sub-assemblies
  const selfCollisionPairs: SelfCollisionPair[] = [];
  if (safety.selfCollisionEnabled) {
    const capsules: Array<{
      name: string;
      a: Vec3;
      b: Vec3;
      radius: number;
      joints: number[];
    }> = [
      {
        name: 'Base Turret',
        a: [0, 0, 22],
        b: [0, 0, 145],
        radius: 46,
        joints: [1],
      },
      {
        name: 'Base Motor Tail',
        a: [-145, 0, 55],
        b: [-75, 0, 95],
        radius: 36,
        joints: [1],
      },
      {
        name: 'Upper Arm (L2)',
        a: p1,
        b: p2,
        radius: 30,
        joints: [2],
      },
      {
        name: 'Forearm (L4)',
        a: p3,
        b: p4,
        radius: 26,
        joints: [3, 4],
      },
      {
        name: eoatType === 'none' ? 'Wrist Flange (L6)' : `${spec.shortName} (L6)`,
        a: p4,
        b: spec.lengthMm > 0 ? toolTip : flangePos,
        radius: Math.max(18, spec.tipRadiusMm),
        joints: [5, 6],
      },
    ];

    const pairsToCheck: Array<[number, number]> = [
      [0, 3], // Base Turret vs Forearm
      [0, 4], // Base Turret vs Wrist/EOAT
      [1, 3], // Base Motor Tail vs Forearm
      [1, 4], // Base Motor Tail vs Wrist/EOAT
      [2, 4], // Upper Arm vs Wrist/EOAT
    ];

    for (const [iA, iB] of pairsToCheck) {
      const cA = capsules[iA];
      const cB = capsules[iB];
      const res = segmentSegmentClosest(cA.a, cA.b, cB.a, cB.b);
      const clearanceMm = res.dist - (cA.radius + cB.radius);
      if (clearanceMm < 0) {
        selfCollisionPairs.push({
          linkA: cA.name,
          linkB: cB.name,
          jointIndices: Array.from(new Set([...cA.joints, ...cB.joints])),
          clearanceMm,
          pointA: res.pointA,
          pointB: res.pointB,
        });
      }
    }
  }

  const affected = new Set<number>();
  if (floorViolated && safety.floorLimitEnabled) {
    for (const j of reportedProbe.joints) affected.add(j);
  }
  for (const pair of selfCollisionPairs) {
    for (const j of pair.jointIndices) affected.add(j);
  }

  return {
    floor,
    selfCollision: selfCollisionPairs.length > 0,
    selfCollisionPairs,
    affectedJoints: Array.from(affected).sort((a, b) => a - b),
  };
}

/**
 * Projects `targetJoints` against the active worktable floor limit via high-precision
 * bisection (>= 28 iterations) from `prevJoints`, permits smooth upward recovery when
 * already in violation, or lifts primarily pitch joints (J2/J3/J5) toward Home when stuck.
 */
export function clampJointsToFloor(
  prevJoints: Vec6,
  targetJoints: Vec6,
  config: RobotConfig,
  safety: SafetySettings,
  eoatType: EOATType,
  heldObject?: WorkpieceObject | null
): { joints: Vec6; clamped: boolean; collision: CollisionState } {
  const clampedTarget = clampJoints(targetJoints, config);
  const targetCol = evaluateCollisions(clampedTarget, config, safety, eoatType, heldObject);

  if (!safety.floorLimitEnabled || !targetCol.floor.violated) {
    return { joints: clampedTarget, clamped: false, collision: targetCol };
  }

  const safePrev = clampJoints(prevJoints, config);
  const prevCol = evaluateCollisions(safePrev, config, safety, eoatType, heldObject);

  // If already in violation and moving strictly upward away from the floor, allow smooth recovery
  if (prevCol.floor.violated && targetCol.floor.minZMm > prevCol.floor.minZMm + 1e-4) {
    return { joints: clampedTarget, clamped: false, collision: targetCol };
  }

  let anchor: Vec6;
  let anchorCol: CollisionState;

  if (!prevCol.floor.violated) {
    anchor = safePrev;
    anchorCol = prevCol;
  } else {
    // Both prev and target violate without upward recovery (e.g., Floor Limit just enabled or longer EOAT equipped):
    // First lift primarily J2, J3, J5 toward Home while preserving J1, J4, J6!
    const home = AR4_PRESET_POSES.home.joints;
    const pitchLiftAnchor = clampJoints(
      [clampedTarget[0], home[1], home[2], clampedTarget[3], home[4], clampedTarget[5]],
      config
    );
    const pitchLiftCol = evaluateCollisions(pitchLiftAnchor, config, safety, eoatType, heldObject);

    if (!pitchLiftCol.floor.violated) {
      anchor = pitchLiftAnchor;
      anchorCol = pitchLiftCol;
    } else {
      anchor = clampJoints([...home] as Vec6, config);
      anchorCol = evaluateCollisions(anchor, config, safety, eoatType, heldObject);
    }
  }

  let lo = 0;
  let hi = 1;
  let bestQ = anchor;
  let bestCol = anchorCol;

  for (let iter = 0; iter < FLOOR_BISECTION_ITERS; iter++) {
    const mid = 0.5 * (lo + hi);
    const qMid: Vec6 = [
      anchor[0] + (clampedTarget[0] - anchor[0]) * mid,
      anchor[1] + (clampedTarget[1] - anchor[1]) * mid,
      anchor[2] + (clampedTarget[2] - anchor[2]) * mid,
      anchor[3] + (clampedTarget[3] - anchor[3]) * mid,
      anchor[4] + (clampedTarget[4] - anchor[4]) * mid,
      anchor[5] + (clampedTarget[5] - anchor[5]) * mid,
    ];
    const colMid = evaluateCollisions(qMid, config, safety, eoatType, heldObject);
    if (!colMid.floor.violated) {
      lo = mid;
      bestQ = qMid;
      bestCol = colMid;
    } else {
      hi = mid;
    }
  }

  return { joints: bestQ, clamped: true, collision: bestCol };
}

/**
 * Validates whether the equipped EOAT at `tcpPosition` can grasp `object`
 * (checks tool availability, ferrous compatibility, and capture tolerance).
 */
export function canGraspObject(
  eoatType: EOATType,
  tcpPosition: Vec3,
  object: WorkpieceObject
): { ok: boolean; reason?: string; distanceMm: number } {
  const spec = EOAT_CATALOG[eoatType];
  // Parallel gripper grasps object center; Suction & Electromagnet contact object top face
  const targetPoint: Vec3 =
    eoatType === 'gripper'
      ? [object.position[0], object.position[1], object.position[2]]
      : [object.position[0], object.position[1], object.position[2] + object.heightMm * 0.5];

  const distanceMm = Math.hypot(
    tcpPosition[0] - targetPoint[0],
    tcpPosition[1] - targetPoint[1],
    tcpPosition[2] - targetPoint[2]
  );

  if (eoatType === 'none') {
    return {
      ok: false,
      reason: 'No end-effector equipped. Select Gripper, Suction Cup, or Electromagnet first.',
      distanceMm,
    };
  }

  if (spec.ferrousOnly && !object.ferrous) {
    return {
      ok: false,
      reason: `Electromagnet cannot lift non-ferrous ${object.name}. Switch to Gripper or Suction Cup.`,
      distanceMm,
    };
  }

  if (distanceMm > spec.graspToleranceMm) {
    return {
      ok: false,
      reason: `${spec.shortName} TCP is ${distanceMm.toFixed(1)} mm from ${object.name} (max ${spec.graspToleranceMm} mm).`,
      distanceMm,
    };
  }

  return { ok: true, distanceMm };
}
