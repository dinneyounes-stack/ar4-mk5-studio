import type {
  CollisionState,
  EOATType,
  FKResult,
  Quaternion,
  RobotConfig,
  SafetySettings,
  TeleopGraspFeedback,
  Vec3,
  Vec6,
  WorkpieceObject,
} from './types';
import { EOAT_CATALOG, clampJoints } from './ar4Config';
import {
  canGraspObject,
  clampJointsToFloor,
  evaluateCollisions,
  getSafeFloorTargetZ,
} from './collision';
import {
  computeFK,
  eulerZYXToQuaternion,
  mat4ExtractRotation,
  normalizeQuaternion,
  quaternionMultiply,
  quaternionToEulerZYX,
  quaternionToMat3,
  rotationAngleRad,
  slerpQuaternion,
} from './dh';
import { solveIK } from './ik';

/**
 * Live Teleop / Teach Pendant Kinematics Steppers & Click-Approach Solver.
 *
 * Pure TypeScript — zero Three.js or React dependencies.
 */

const DEG2RAD = Math.PI / 180;
const RAD2DEG = 180 / Math.PI;

function worstSelfCollisionClearance(col: CollisionState): number {
  return col.selfCollisionPairs.reduce((m, p) => Math.min(m, p.clearanceMm), 0);
}

function blocksDeeperSelfCollision(
  safety: SafetySettings,
  curCol: CollisionState,
  candCol: CollisionState
): boolean {
  if (!safety.selfCollisionEnabled || !candCol.selfCollision) {
    return false;
  }
  if (!curCol.selfCollision) {
    return true;
  }
  return worstSelfCollisionClearance(candCol) < worstSelfCollisionClearance(curCol) - 1e-4;
}

function maxJointDeltaDeg(a: Vec6, b: Vec6): number {
  let maxD = 0;
  for (let i = 0; i < 6; i++) {
    const d = Math.abs(a[i] - b[i]);
    if (d > maxD) maxD = d;
  }
  return maxD;
}

/**
 * Applies an incremental Cartesian TCP translation (`deltaPosMm`, base Z-up mm)
 * and tool-Z wrist roll (`deltaRollDeg`) starting from `currentJoints`.
 *
 * - Pure J6 roll fast-path (`|deltaPos| < 1e-6`) steps J6 directly with zero TCP positional drift.
 * - Continuous single-branch DLS IK (`randomRestarts: 0`) rejects large branch flips.
 * - Enforces Floor `Z >= 0` (while allowing upward table-pickup recovery) and blocks deeper self-collisions.
 */
export function computeTeleopCartesianStep(
  currentJoints: Vec6,
  deltaPosMm: Vec3,
  deltaRollDeg: number,
  config: RobotConfig,
  safety: SafetySettings,
  eoatType: EOATType,
  heldObject?: WorkpieceObject | null,
  precomputedFK?: FKResult
): { joints: Vec6; targetPos: Vec3; floorClamped: boolean; converged: boolean } {
  const fk = precomputedFK ?? computeFK(currentJoints, config);
  const linMag = Math.hypot(deltaPosMm[0], deltaPosMm[1], deltaPosMm[2]);
  const absRoll = Math.abs(deltaRollDeg);

  if (linMag < 1e-9 && absRoll < 1e-9) {
    return {
      joints: currentJoints,
      targetPos: [...fk.position] as Vec3,
      floorClamped: false,
      converged: true,
    };
  }

  // Fast-path for pure Q/E wrist roll: rotate J6 directly so TCP position has ZERO drift
  if (linMag < 1e-6 && absRoll > 1e-6) {
    const candidate = [...currentJoints] as Vec6;
    candidate[5] += deltaRollDeg;
    let finalJoints = clampJoints(candidate, config);
    let floorClamped = false;

    const curCol = evaluateCollisions(currentJoints, config, safety, eoatType, heldObject, fk);
    let candCol = evaluateCollisions(finalJoints, config, safety, eoatType, heldObject);

    if (safety.floorLimitEnabled && candCol.floor.violated) {
      if (candCol.floor.minZMm <= curCol.floor.minZMm + 1e-4) {
        const proj = clampJointsToFloor(currentJoints, finalJoints, config, safety, eoatType, heldObject);
        finalJoints = proj.joints;
        floorClamped = proj.clamped;
        candCol = proj.collision;
      }
    }

    if (blocksDeeperSelfCollision(safety, curCol, candCol)) {
      return {
        joints: currentJoints,
        targetPos: [...fk.position] as Vec3,
        floorClamped,
        converged: false,
      };
    }

    const fkAfter = computeFK(finalJoints, config);
    return {
      joints: finalJoints,
      targetPos: [...fkAfter.position] as Vec3,
      floorClamped,
      converged: true,
    };
  }

  const rawTargetPos: Vec3 = [
    fk.position[0] + deltaPosMm[0],
    fk.position[1] + deltaPosMm[1],
    fk.position[2] + deltaPosMm[2],
  ];

  let floorClamped = false;
  const targetPos: Vec3 = [...rawTargetPos] as Vec3;

  if (safety.floorLimitEnabled) {
    const minSafeZ = getSafeFloorTargetZ(eoatType, safety, heldObject);
    if (targetPos[2] < minSafeZ) {
      if (deltaPosMm[2] > 0 && rawTargetPos[2] > fk.position[2]) {
        // Strictly lifting out of a low/table-contact pose — permit smooth upward recovery
        targetPos[2] = rawTargetPos[2];
      } else {
        targetPos[2] = fk.position[2] >= minSafeZ ? minSafeZ : fk.position[2];
        floorClamped = true;
      }
    }
  }

  let targetQuat: Quaternion = fk.quaternion;
  if (absRoll > 1e-6) {
    const half = 0.5 * deltaRollDeg * DEG2RAD;
    const qRollZ: Quaternion = {
      w: Math.cos(half),
      x: 0,
      y: 0,
      z: Math.sin(half),
    };
    targetQuat = normalizeQuaternion(quaternionMultiply(fk.quaternion, qRollZ));
  }

  const targetEuler = quaternionToEulerZYX(targetQuat);
  const ik = solveIK(
    {
      position: targetPos,
      eulerZYX: targetEuler,
      quaternion: targetQuat,
    },
    currentJoints,
    config,
    {
      maxIterations: 48,
      posTolMm: 0.1,
      rotTolRad: 0.1 * DEG2RAD,
      dampingBase: 0.015,
      dampingMax: 1.5,
      randomRestarts: 0, // Continuous local branch — never jump configurations mid-jog
      safety: deltaPosMm[2] > 0 ? undefined : safety,
      eoatType,
      heldObjectHalfHeightMm: heldObject ? heldObject.heightMm * 0.5 : undefined,
    }
  );

  // Reject stalled/unreachable jumps or discontinuous branch flips (> 20 deg on small teleop steps)
  const effectiveLinDist = Math.hypot(
    targetPos[0] - fk.position[0],
    targetPos[1] - fk.position[1],
    targetPos[2] - fk.position[2]
  );
  const maxAllowedJumpDeg =
    effectiveLinDist <= 15 && absRoll <= 15
      ? 20
      : Math.max(20, effectiveLinDist * 1.1 + absRoll * 1.5);

  if (maxJointDeltaDeg(ik.joints, currentJoints) > maxAllowedJumpDeg) {
    return {
      joints: currentJoints,
      targetPos,
      floorClamped,
      converged: false,
    };
  }

  if (!ik.converged && ik.positionErrorMm > effectiveLinDist + 1.5) {
    return {
      joints: currentJoints,
      targetPos,
      floorClamped,
      converged: false,
    };
  }

  // Guard candidate against floor penetration and deeper self-collision while permitting upward recovery
  let finalJoints = clampJoints(ik.joints, config);
  const curCol = evaluateCollisions(currentJoints, config, safety, eoatType, heldObject, fk);
  let candCol = evaluateCollisions(finalJoints, config, safety, eoatType, heldObject);

  if (safety.floorLimitEnabled && candCol.floor.violated) {
    if (candCol.floor.minZMm <= curCol.floor.minZMm + 1e-4) {
      const proj = clampJointsToFloor(currentJoints, finalJoints, config, safety, eoatType, heldObject);
      finalJoints = proj.joints;
      floorClamped = floorClamped || proj.clamped;
      candCol = proj.collision;
    }
  }

  if (blocksDeeperSelfCollision(safety, curCol, candCol)) {
    return {
      joints: currentJoints,
      targetPos,
      floorClamped,
      converged: false,
    };
  }

  return {
    joints: finalJoints,
    targetPos,
    floorClamped,
    converged: ik.converged,
  };
}

/**
 * Applies an incremental single-joint jog (`jointIndex` 0..5, `deltaDeg`)
 * while enforcing mechanical travel limits, floor protection, and self-collision blocking
 * (permitting upward floor recovery and collision escape).
 */
export function computeTeleopJointStep(
  currentJoints: Vec6,
  jointIndex: number,
  deltaDeg: number,
  config: RobotConfig,
  safety: SafetySettings,
  eoatType: EOATType,
  heldObject?: WorkpieceObject | null
): { joints: Vec6; floorClamped: boolean; selfCollisionBlocked: boolean } {
  if (jointIndex < 0 || jointIndex > 5 || !Number.isFinite(deltaDeg) || Math.abs(deltaDeg) < 1e-9) {
    return { joints: currentJoints, floorClamped: false, selfCollisionBlocked: false };
  }

  const candidate = [...currentJoints] as Vec6;
  candidate[jointIndex] += deltaDeg;
  let finalJoints = clampJoints(candidate, config);
  let floorClamped = false;
  let selfCollisionBlocked = false;

  const curCol = evaluateCollisions(currentJoints, config, safety, eoatType, heldObject);
  let candCol = evaluateCollisions(finalJoints, config, safety, eoatType, heldObject);

  if (safety.floorLimitEnabled && candCol.floor.violated) {
    if (candCol.floor.minZMm <= curCol.floor.minZMm + 1e-4) {
      const proj = clampJointsToFloor(currentJoints, finalJoints, config, safety, eoatType, heldObject);
      finalJoints = proj.joints;
      floorClamped = proj.clamped;
      candCol = proj.collision;
    }
  }

  if (blocksDeeperSelfCollision(safety, curCol, candCol)) {
    finalJoints = currentJoints;
    selfCollisionBlocked = true;
  }

  return {
    joints: finalJoints,
    floorClamped,
    selfCollisionBlocked,
  };
}

/**
 * Computes a single smooth frame step toward a clicked 3D target position `targetTcpPos`,
 * linearly interpolating TCP position at up to `maxLinearStepMm` while SLERP-aligning
 * the tool axis toward vertical downward `-Z` with minimal yaw spin and strict floor safety.
 */
export function computeTeleopClickApproachStep(
  currentJoints: Vec6,
  targetTcpPos: Vec3,
  maxLinearStepMm: number,
  config: RobotConfig,
  safety: SafetySettings,
  eoatType: EOATType,
  heldObject?: WorkpieceObject | null,
  precomputedFK?: FKResult
): { joints: Vec6; arrived: boolean; floorClamped: boolean; reachable: boolean } {
  const fk = precomputedFK ?? computeFK(currentJoints, config);

  let floorClamped = false;
  const goalPos: Vec3 = [targetTcpPos[0], targetTcpPos[1], targetTcpPos[2]];
  if (safety.floorLimitEnabled) {
    const minSafeZ = getSafeFloorTargetZ(eoatType, safety, heldObject);
    if (goalPos[2] < minSafeZ) {
      goalPos[2] = minSafeZ;
      floorClamped = true;
    }
  }

  // Choose the closest straight-down (-Z) orientation to current X_6 projection (zero extra wrist spin)
  const fTcp = fk.tcpTransform;
  const x6x = fTcp[0];
  const x6y = fTcp[4];
  const yawDeg = Math.hypot(x6x, x6y) > 1e-4 ? Math.atan2(x6y, x6x) * RAD2DEG : 180;
  const goalDownQuat = eulerZYXToQuaternion({ rz: yawDeg, ry: 0, rx: 180 });
  const goalDownR = quaternionToMat3(goalDownQuat);

  const curR = mat4ExtractRotation(fk.tcpTransform);
  const dx = goalPos[0] - fk.position[0];
  const dy = goalPos[1] - fk.position[1];
  const dz = goalPos[2] - fk.position[2];
  const dist = Math.hypot(dx, dy, dz);
  const rotRemDeg = rotationAngleRad(goalDownR, curR) * RAD2DEG;

  if (dist <= 1.0 && rotRemDeg <= 1.5) {
    return {
      joints: currentJoints,
      arrived: true,
      floorClamped,
      reachable: true,
    };
  }

  const stepMm = Math.max(0.5, maxLinearStepMm);
  const posFrac = dist > 1e-6 ? Math.min(1, stepMm / dist) : 1;
  const rotFrac = rotRemDeg > 1e-6 ? Math.min(1, Math.max(posFrac, Math.min(1, 8 / rotRemDeg))) : 1;

  const stepPos: Vec3 = [
    fk.position[0] + dx * posFrac,
    fk.position[1] + dy * posFrac,
    fk.position[2] + dz * posFrac,
  ];
  const stepQuat = slerpQuaternion(fk.quaternion, goalDownQuat, rotFrac);
  const stepEuler = quaternionToEulerZYX(stepQuat);

  let ik = solveIK(
    { position: stepPos, eulerZYX: stepEuler, quaternion: stepQuat },
    currentJoints,
    config,
    {
      maxIterations: 64,
      posTolMm: 0.1,
      rotTolRad: 0.1 * DEG2RAD,
      dampingBase: 0.01,
      dampingMax: 1.5,
      randomRestarts: 0,
      safety,
      eoatType,
      heldObjectHalfHeightMm: heldObject ? heldObject.heightMm * 0.5 : undefined,
    }
  );

  // If stalled near a singularity (e.g. starting at CAD Zero q5=0), allow a gentle local retry
  if (!ik.converged && ik.positionErrorMm > stepMm + 1.0) {
    const retry = solveIK(
      { position: stepPos, eulerZYX: stepEuler, quaternion: stepQuat },
      currentJoints,
      config,
      {
        maxIterations: 80,
        posTolMm: 0.1,
        rotTolRad: 0.1 * DEG2RAD,
        randomRestarts: 4,
        safety,
        eoatType,
        heldObjectHalfHeightMm: heldObject ? heldObject.heightMm * 0.5 : undefined,
      }
    );
    if (retry.converged) {
      ik = retry;
    }
  }

  let finalJoints = clampJoints(ik.joints, config);
  const curCol = evaluateCollisions(currentJoints, config, safety, eoatType, heldObject, fk);
  let candCol = evaluateCollisions(finalJoints, config, safety, eoatType, heldObject);

  if (safety.floorLimitEnabled && candCol.floor.violated) {
    if (candCol.floor.minZMm <= curCol.floor.minZMm + 1e-4) {
      const proj = clampJointsToFloor(currentJoints, finalJoints, config, safety, eoatType, heldObject);
      finalJoints = proj.joints;
      floorClamped = floorClamped || proj.clamped;
      candCol = proj.collision;
    }
  }

  if (blocksDeeperSelfCollision(safety, curCol, candCol)) {
    return {
      joints: currentJoints,
      arrived: false,
      floorClamped,
      reachable: false,
    };
  }

  const fkNext = computeFK(finalJoints, config);
  const newDist = Math.hypot(
    goalPos[0] - fkNext.position[0],
    goalPos[1] - fkNext.position[1],
    goalPos[2] - fkNext.position[2]
  );
  const newRotDeg = rotationAngleRad(goalDownR, mat4ExtractRotation(fkNext.tcpTransform)) * RAD2DEG;
  const madeProgress = newDist < dist - 0.15 || newRotDeg < rotRemDeg - 0.15;

  return {
    joints: finalJoints,
    arrived: newDist <= 1.2 && newRotDeg <= 2.0,
    floorClamped,
    reachable: ik.converged || madeProgress,
  };
}

/**
 * Evaluates live Teleop grasp proximity & tool-compatibility feedback for HUD indicators.
 */
export function getTeleopGraspFeedback(
  eoatType: EOATType,
  tcpPosition: Vec3,
  workpieces: WorkpieceObject[]
): TeleopGraspFeedback {
  const held = workpieces.find((w) => w.attachedToTcp);
  if (held) {
    return {
      state: 'holding',
      objectName: held.name,
      distanceMm: 0,
    };
  }

  const unattached = workpieces.filter((w) => !w.attachedToTcp);
  if (unattached.length === 0) {
    return { state: 'ready' };
  }

  const spec = EOAT_CATALOG[eoatType];
  const evals = unattached
    .map((obj) => ({
      obj,
      check: canGraspObject(eoatType, tcpPosition, obj),
    }))
    .sort((a, b) => a.check.distanceMm - b.check.distanceMm);

  const bestValid = evals.find((e) => e.check.ok);
  if (bestValid) {
    return {
      state: 'in_range',
      objectName: bestValid.obj.name,
      distanceMm: bestValid.check.distanceMm,
    };
  }

  const inRangeIncompatible = evals.find(
    (e) =>
      (eoatType === 'none' && e.check.distanceMm <= 38) ||
      (spec.graspToleranceMm > 0 && e.check.distanceMm <= spec.graspToleranceMm)
  );
  if (inRangeIncompatible) {
    return {
      state: 'incompatible',
      objectName: inRangeIncompatible.obj.name,
      reason: inRangeIncompatible.check.reason,
      distanceMm: inRangeIncompatible.check.distanceMm,
    };
  }

  const closest = evals[0];
  return {
    state: 'ready',
    objectName: closest?.obj.name,
    distanceMm: closest?.check.distanceMm,
  };
}
