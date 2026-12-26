import type {
  EOATType,
  FKResult,
  IKOptions,
  IKResult,
  IKStatus,
  IKTarget,
  Mat3,
  RobotConfig,
  SafetySettings,
  Vec3,
  Vec6,
  WorkpieceObject,
} from './types';
import { AR4_PRESET_POSES, clampJoints } from './ar4Config';
import {
  computeFK,
  eulerZYXToMat3,
  mat4ExtractRotation,
  quaternionToMat3,
  rotationErrorVector,
} from './dh';
import { computeGeometricJacobianMatrix, JACOBIAN_CHAR_LENGTH_MM } from './jacobian';
import { evaluateCollisions } from './collision';

/**
 * 6-DOF Inverse Kinematics Solver via Damped Least-Squares (Levenberg-Marquardt).
 *
 * Features:
 * - Scale-balanced 6D residual (mm / L_scale + SO(3) logarithm orientation error in radians).
 * - Exact 6x6 Gaussian elimination with partial pivoting.
 * - Adaptive damping with step-size clamping, limit projection, active-set boundary release,
 *   and optional worktable floor-barrier enforcement (`safety.floorLimitEnabled`).
 * - Deterministic multi-start fallback: seedJoints -> Home -> Ready -> geometric elbow-up
 *   wrist-center branches -> Mulberry32 PRNG restarts.
 *
 * Pure TypeScript — zero Three.js or React dependencies.
 */

const DEG2RAD = Math.PI / 180;
const RAD2DEG = 180 / Math.PI;
const MAX_STEP_DEG = 25;
const FLOOR_BACKTRACK_FACTORS = [0.5, 0.25, 0.125, 0.0625] as const;

/** Deterministic Mulberry32 PRNG for reproducible multi-start IK restarts. */
function createMulberry32(seed: number): () => number {
  let state = seed >>> 0;
  return () => {
    state = (state + 0x6d2b79f5) >>> 0;
    let t = Math.imul(state ^ (state >>> 15), 1 | state);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

function wrapDeg180(deg: number): number {
  let a = deg;
  while (a > 180) a -= 360;
  while (a < -180) a += 360;
  return a;
}

/**
 * Solves a 6x6 linear system A * x = b using Gaussian elimination with partial pivoting.
 * Returns null if the system is numerically singular.
 */
export function solveLinear6x6(A: number[][], b: number[]): Vec6 | null {
  const n = 6;
  const aug: number[][] = [
    [A[0][0], A[0][1], A[0][2], A[0][3], A[0][4], A[0][5], b[0]],
    [A[1][0], A[1][1], A[1][2], A[1][3], A[1][4], A[1][5], b[1]],
    [A[2][0], A[2][1], A[2][2], A[2][3], A[2][4], A[2][5], b[2]],
    [A[3][0], A[3][1], A[3][2], A[3][3], A[3][4], A[3][5], b[3]],
    [A[4][0], A[4][1], A[4][2], A[4][3], A[4][4], A[4][5], b[4]],
    [A[5][0], A[5][1], A[5][2], A[5][3], A[5][4], A[5][5], b[5]],
  ];

  for (let col = 0; col < n; col++) {
    let pivotRow = col;
    let maxAbs = Math.abs(aug[col][col]);
    for (let row = col + 1; row < n; row++) {
      const val = Math.abs(aug[row][col]);
      if (val > maxAbs) {
        maxAbs = val;
        pivotRow = row;
      }
    }
    if (maxAbs < 1e-14 || !Number.isFinite(maxAbs)) {
      return null;
    }
    if (pivotRow !== col) {
      const tmp = aug[col];
      aug[col] = aug[pivotRow];
      aug[pivotRow] = tmp;
    }

    const pivot = aug[col][col];
    for (let row = col + 1; row < n; row++) {
      const factor = aug[row][col] / pivot;
      if (factor === 0) continue;
      for (let k = col + 1; k <= n; k++) {
        aug[row][k] -= factor * aug[col][k];
      }
    }
  }

  const x: Vec6 = [0, 0, 0, 0, 0, 0];
  for (let row = n - 1; row >= 0; row--) {
    let sum = aug[row][n];
    for (let col = row + 1; col < n; col++) {
      sum -= aug[row][col] * x[col];
    }
    x[row] = sum / aug[row][row];
  }

  return x;
}

interface FloorConstraintContext {
  enabled: boolean;
  safety: SafetySettings;
  eoatType: EOATType;
  heldProxy: WorkpieceObject | null;
}

interface CandidateEval {
  joints: Vec6;
  posErrMm: number;
  rotErrRad: number;
  cost: number;
  iterations: number;
  converged: boolean;
  floorSafe: boolean;
}

function buildFloorConstraintContext(options?: IKOptions): FloorConstraintContext {
  const safety = options?.safety;
  if (!safety || !safety.floorLimitEnabled) {
    return {
      enabled: false,
      safety: {
        floorLimitEnabled: false,
        floorZMm: 0,
        floorMarginMm: 0,
        selfCollisionEnabled: false,
      },
      eoatType: options?.eoatType ?? 'none',
      heldProxy: null,
    };
  }

  const eoatType: EOATType = options?.eoatType ?? 'none';
  const halfH = options?.heldObjectHalfHeightMm;
  let heldProxy: WorkpieceObject | null = null;
  if (halfH && halfH > 0) {
    const h = halfH * 2;
    heldProxy = {
      id: '__ik_held_proxy__',
      name: 'Held Workpiece',
      kind: 'steel_cube',
      dimensionsMm: [h, h, h],
      heightMm: h,
      ferrous: true,
      color: '#8b9bb0',
      position: [0, 0, 0],
      quaternion: { w: 1, x: 0, y: 0, z: 0 },
      velocityZ: 0,
      isFalling: false,
      attachedToTcp: true,
      attachOffsetLocal: eoatType === 'gripper' ? [0, 0, 0] : [0, 0, halfH],
      attachQuatLocal: { w: 1, x: 0, y: 0, z: 0 },
      placedInTarget: false,
    };
  }

  return {
    enabled: true,
    safety: { ...safety, selfCollisionEnabled: false },
    eoatType,
    heldProxy,
  };
}

function checkFloorSafety(
  joints: Vec6,
  config: RobotConfig,
  fk: FKResult,
  floorCtx: FloorConstraintContext
): { safe: boolean; minZMm: number } {
  if (!floorCtx.enabled) {
    return { safe: true, minZMm: Infinity };
  }
  const col = evaluateCollisions(
    joints,
    config,
    floorCtx.safety,
    floorCtx.eoatType,
    floorCtx.heldProxy,
    fk
  );
  return { safe: !col.floor.violated, minZMm: col.floor.minZMm };
}

function evaluateResidual(
  joints: Vec6,
  targetPos: Vec3,
  targetR: Mat3,
  config: RobotConfig,
  invLScale: number
) {
  const fk = computeFK(joints, config);
  const dx = targetPos[0] - fk.position[0];
  const dy = targetPos[1] - fk.position[1];
  const dz = targetPos[2] - fk.position[2];

  const currentR = mat4ExtractRotation(fk.tcpTransform);
  const rotErr = rotationErrorVector(targetR, currentR);

  const posErrMm = Math.hypot(dx, dy, dz);
  const rotErrRad = Math.hypot(rotErr[0], rotErr[1], rotErr[2]);

  const es: Vec6 = [
    dx * invLScale,
    dy * invLScale,
    dz * invLScale,
    rotErr[0],
    rotErr[1],
    rotErr[2],
  ];
  const cost =
    0.5 *
    (es[0] * es[0] +
      es[1] * es[1] +
      es[2] * es[2] +
      es[3] * es[3] +
      es[4] * es[4] +
      es[5] * es[5]);

  return { fk, es, posErrMm, rotErrRad, cost };
}

/**
 * Generates analytical wrist-center + spherical-wrist branch seeds for rapid global convergence.
 * Prioritizes elbow-up configurations (higher J3 elbow Z) so floor-constrained solves stay above Z >= 0.
 */
function generateGeometricSeeds(
  targetPos: Vec3,
  targetR: Mat3,
  config: RobotConfig
): { seeds: Vec6[]; q1Front: number } {
  const j0 = config.joints[0];
  const j1 = config.joints[1];
  const j2 = config.joints[2];
  const j3 = config.joints[3];
  const j4 = config.joints[4];
  const j5 = config.joints[5];

  const a1 = j0.aMm;
  const d1 = j0.dMm;
  const a2 = j1.aMm;
  const d4 = j3.dMm;
  const d6 = j5.dMm;
  const [tx, ty, tz] = config.tcpOffset;

  // Frame 6 vector from wrist center p4 to TCP is [tx, ty, tz + d6]
  const v6x = tx;
  const v6y = ty;
  const v6z = tz + d6;

  // Wrist center target in base frame: p_w = p_target - R_target * v_6
  const pwx = targetPos[0] - (targetR[0] * v6x + targetR[1] * v6y + targetR[2] * v6z);
  const pwy = targetPos[1] - (targetR[3] * v6x + targetR[4] * v6y + targetR[5] * v6z);
  const pwz = targetPos[2] - (targetR[6] * v6x + targetR[7] * v6y + targetR[8] * v6z);

  const rXY = Math.hypot(pwx, pwy);
  const q1Front = rXY > 1e-4 ? wrapDeg180(Math.atan2(pwy, pwx) * RAD2DEG - j0.thetaOffsetDeg) : 0;
  const q1Back = wrapDeg180(q1Front + 180);

  const seeds: Vec6[] = [];

  if (Math.abs(a2) > 1e-3 && Math.abs(d4) > 1e-3) {
    const configs: Array<{ q1: number; r: number }> = [
      { q1: q1Front, r: rXY - a1 },
      { q1: q1Back, r: -rXY - a1 },
    ];

    for (const cfg of configs) {
      if (cfg.q1 < j0.minDeg - 20 || cfg.q1 > j0.maxDeg + 20) continue;
      const r = cfg.r;
      const z = pwz - d1;
      const dSq = r * r + z * z;
      const sinQ3Raw = (a2 * a2 + d4 * d4 - dSq) / (2 * a2 * d4);
      const sinQ3 = Math.min(1, Math.max(-1, sinQ3Raw));

      // Primary elbow-up branch q3 in [-90, 90], then flipped branch if within limits
      const q3Primary = Math.asin(sinQ3);
      const q3Candidates = [q3Primary];
      const q3Flip = sinQ3 >= 0 ? Math.PI - q3Primary : -Math.PI - q3Primary;
      const q3FlipDeg = q3Flip * RAD2DEG;
      if (q3FlipDeg >= j2.minDeg - 15 && q3FlipDeg <= j2.maxDeg + 15) {
        q3Candidates.push(q3Flip);
      }

      for (const q3Rad of q3Candidates) {
        const s3 = Math.sin(q3Rad);
        const c3 = Math.cos(q3Rad);
        const A = a2 - d4 * s3;
        const B = d4 * c3;
        const q2Rad = Math.atan2(A * r - B * z, A * z + B * r);

        const q1Deg = Math.min(j0.maxDeg, Math.max(j0.minDeg, cfg.q1));
        const q2Deg = Math.min(j1.maxDeg, Math.max(j1.minDeg, q2Rad * RAD2DEG));
        const q3Deg = Math.min(j2.maxDeg, Math.max(j2.minDeg, q3Rad * RAD2DEG));

        // Compute R_0^3 to solve exact wrist orientation branches R_3^6 = (R_0^3)^T * R_target
        const fkPartial = computeFK([q1Deg, q2Deg, q3Deg, 0, 0, 0], config);
        const f3 = fkPartial.frames[3];
        const m02 = f3[0] * targetR[2] + f3[4] * targetR[5] + f3[8] * targetR[8];
        const m12 = f3[1] * targetR[2] + f3[5] * targetR[5] + f3[9] * targetR[8];
        const m22 = f3[2] * targetR[2] + f3[6] * targetR[5] + f3[10] * targetR[8];
        const m20 = f3[2] * targetR[0] + f3[6] * targetR[3] + f3[10] * targetR[6];
        const m21 = f3[2] * targetR[1] + f3[6] * targetR[4] + f3[10] * targetR[7];

        const s5 = Math.hypot(m02, m12);
        if (s5 > 1e-4) {
          const q5Pos = Math.atan2(s5, m22) * RAD2DEG;
          const q4Pos = Math.atan2(m12, m02) * RAD2DEG;
          const q6Pos = Math.atan2(m21, -m20) * RAD2DEG;
          seeds.push(clampJoints([q1Deg, q2Deg, q3Deg, q4Pos, q5Pos, q6Pos], config));

          const q5Neg = -q5Pos;
          const q4Neg = Math.atan2(-m12, -m02) * RAD2DEG;
          const q6Neg = Math.atan2(-m21, m20) * RAD2DEG;
          seeds.push(clampJoints([q1Deg, q2Deg, q3Deg, q4Neg, q5Neg, q6Neg], config));
        } else {
          // Near wrist singularity (q5 ~ 0): solve coupled q4 + q6 from m00, m10
          const m00 = f3[0] * targetR[0] + f3[4] * targetR[3] + f3[8] * targetR[6];
          const m10 = f3[1] * targetR[0] + f3[5] * targetR[3] + f3[9] * targetR[6];
          const sum46 = Math.atan2(m10, m00) * RAD2DEG;
          const half = wrapDeg180(sum46) * 0.5;
          seeds.push(clampJoints([q1Deg, q2Deg, q3Deg, half, 0, half], config));
          seeds.push(
            clampJoints(
              [q1Deg, q2Deg, q3Deg, 0, Math.min(j4.maxDeg, Math.max(j4.minDeg, 10)), wrapDeg180(sum46)],
              config
            )
          );
        }
      }
    }
  }

  return { seeds, q1Front };
}

function runSingleLMStart(
  initialJoints: Vec6,
  targetPos: Vec3,
  targetR: Mat3,
  config: RobotConfig,
  maxIterations: number,
  posTolMm: number,
  rotTolRad: number,
  dampingBase: number,
  dampingMax: number,
  floorCtx: FloorConstraintContext
): CandidateEval {
  const invLScale = 1 / JACOBIAN_CHAR_LENGTH_MM;
  let q = clampJoints(initialJoints, config);
  let state = evaluateResidual(q, targetPos, targetR, config, invLScale);
  let floor = checkFloorSafety(q, config, state.fk, floorCtx);

  if (state.posErrMm <= posTolMm && state.rotErrRad <= rotTolRad && floor.safe) {
    return {
      joints: q,
      posErrMm: state.posErrMm,
      rotErrRad: state.rotErrRad,
      cost: state.cost,
      iterations: 0,
      converged: true,
      floorSafe: true,
    };
  }

  let lambda = Math.max(dampingBase, 0.01);
  let iterations = 0;
  let consecutiveRejects = 0;

  for (let iter = 1; iter <= maxIterations; iter++) {
    iterations = iter;
    const rawJ = computeGeometricJacobianMatrix(state.fk);

    // Scale linear rows by 1 / L_scale
    const js: number[][] = [
      [
        rawJ[0][0] * invLScale, rawJ[0][1] * invLScale, rawJ[0][2] * invLScale,
        rawJ[0][3] * invLScale, rawJ[0][4] * invLScale, rawJ[0][5] * invLScale,
      ],
      [
        rawJ[1][0] * invLScale, rawJ[1][1] * invLScale, rawJ[1][2] * invLScale,
        rawJ[1][3] * invLScale, rawJ[1][4] * invLScale, rawJ[1][5] * invLScale,
      ],
      [
        rawJ[2][0] * invLScale, rawJ[2][1] * invLScale, rawJ[2][2] * invLScale,
        rawJ[2][3] * invLScale, rawJ[2][4] * invLScale, rawJ[2][5] * invLScale,
      ],
      rawJ[3],
      rawJ[4],
      rawJ[5],
    ];

    // Active-set mask: if a joint sits on its mechanical limit and the steepest-descent
    // gradient pushes further outward, zero its Jacobian column so remaining joints compensate.
    const es = state.es;
    for (let j = 0; j < 6; j++) {
      const lim = config.joints[j];
      const atMin = q[j] <= lim.minDeg + 1e-7;
      const atMax = q[j] >= lim.maxDeg - 1e-7;
      if (atMin || atMax) {
        const gradJ =
          js[0][j] * es[0] +
          js[1][j] * es[1] +
          js[2][j] * es[2] +
          js[3][j] * es[3] +
          js[4][j] * es[4] +
          js[5][j] * es[5];
        if ((atMin && gradJ < 0) || (atMax && gradJ > 0)) {
          js[0][j] = 0;
          js[1][j] = 0;
          js[2][j] = 0;
          js[3][j] = 0;
          js[4][j] = 0;
          js[5][j] = 0;
        }
      }
    }

    // Form damped normal matrix A = Js * Js^T + lambda^2 * I_6
    const lamSq = lambda * lambda;
    const A: number[][] = [
      [0, 0, 0, 0, 0, 0],
      [0, 0, 0, 0, 0, 0],
      [0, 0, 0, 0, 0, 0],
      [0, 0, 0, 0, 0, 0],
      [0, 0, 0, 0, 0, 0],
      [0, 0, 0, 0, 0, 0],
    ];

    for (let r = 0; r < 6; r++) {
      const jr = js[r];
      for (let c = r; c < 6; c++) {
        const jc = js[c];
        const dot =
          jr[0] * jc[0] +
          jr[1] * jc[1] +
          jr[2] * jc[2] +
          jr[3] * jc[3] +
          jr[4] * jc[4] +
          jr[5] * jc[5];
        A[r][c] = r === c ? dot + lamSq : dot;
        A[c][r] = A[r][c];
      }
    }

    const xi = solveLinear6x6(A, es);
    if (!xi) {
      lambda = Math.min(dampingMax, lambda * 4);
      consecutiveRejects++;
      if (consecutiveRejects >= 6) break;
      continue;
    }

    // dq_rad = Js^T * xi -> convert to degrees
    const dqDeg: Vec6 = [0, 0, 0, 0, 0, 0];
    let maxAbsStep = 0;
    for (let j = 0; j < 6; j++) {
      const dqRad =
        js[0][j] * xi[0] +
        js[1][j] * xi[1] +
        js[2][j] * xi[2] +
        js[3][j] * xi[3] +
        js[4][j] * xi[4] +
        js[5][j] * xi[5];
      const stepDeg = dqRad * RAD2DEG;
      dqDeg[j] = stepDeg;
      const absStep = Math.abs(stepDeg);
      if (absStep > maxAbsStep) maxAbsStep = absStep;
    }

    if (maxAbsStep > MAX_STEP_DEG) {
      const scale = MAX_STEP_DEG / maxAbsStep;
      for (let j = 0; j < 6; j++) dqDeg[j] *= scale;
    }

    let candidateQ = clampJoints(
      [
        q[0] + dqDeg[0],
        q[1] + dqDeg[1],
        q[2] + dqDeg[2],
        q[3] + dqDeg[3],
        q[4] + dqDeg[4],
        q[5] + dqDeg[5],
      ],
      config
    );
    let candidateState = evaluateResidual(candidateQ, targetPos, targetR, config, invLScale);
    let candidateFloor = checkFloorSafety(candidateQ, config, candidateState.fk, floorCtx);

    // Floor barrier enforcement inside LM loop: backtrack along step if floor clearance is breached
    let accepted = false;
    if (!floorCtx.enabled) {
      accepted = candidateState.cost < state.cost;
    } else if (candidateFloor.safe) {
      accepted = !floor.safe || candidateState.cost < state.cost;
    } else if (floor.safe) {
      // Currently floor-safe, full step breached floor -> backtrack fractionally to stay above Z >= 0
      for (const frac of FLOOR_BACKTRACK_FACTORS) {
        const backQ = clampJoints(
          [
            q[0] + dqDeg[0] * frac,
            q[1] + dqDeg[1] * frac,
            q[2] + dqDeg[2] * frac,
            q[3] + dqDeg[3] * frac,
            q[4] + dqDeg[4] * frac,
            q[5] + dqDeg[5] * frac,
          ],
          config
        );
        const backState = evaluateResidual(backQ, targetPos, targetR, config, invLScale);
        const backFloor = checkFloorSafety(backQ, config, backState.fk, floorCtx);
        if (backFloor.safe && backState.cost < state.cost) {
          candidateQ = backQ;
          candidateState = backState;
          candidateFloor = backFloor;
          accepted = true;
          break;
        }
      }
    } else {
      // Starting seed itself was below floor: only accept steps that strictly lift floor clearance
      accepted =
        candidateFloor.minZMm > floor.minZMm + 1e-3 ||
        (candidateFloor.minZMm >= floor.minZMm - 1e-3 && candidateState.cost < state.cost);
    }

    if (accepted) {
      const improvement = state.cost - candidateState.cost;
      q = candidateQ;
      state = candidateState;
      floor = candidateFloor;
      consecutiveRejects = 0;
      lambda = Math.max(dampingBase, lambda * 0.45);

      if (state.posErrMm <= posTolMm && state.rotErrRad <= rotTolRad && floor.safe) {
        return {
          joints: q,
          posErrMm: state.posErrMm,
          rotErrRad: state.rotErrRad,
          cost: state.cost,
          iterations,
          converged: true,
          floorSafe: true,
        };
      }

      // Detect asymptotic stall in a non-zero local minimum
      if (improvement >= 0 && improvement < 1e-13 * Math.max(1, state.cost) && maxAbsStep < 1e-5) {
        break;
      }
    } else {
      lambda = Math.min(dampingMax, Math.max(lambda * 3.0, 0.01));
      consecutiveRejects++;
      if (lambda >= dampingMax && consecutiveRejects >= 5) {
        break;
      }
    }
  }

  const converged = state.posErrMm <= posTolMm && state.rotErrRad <= rotTolRad && floor.safe;
  return {
    joints: q,
    posErrMm: state.posErrMm,
    rotErrRad: state.rotErrRad,
    cost: state.cost,
    iterations,
    converged,
    floorSafe: floor.safe,
  };
}

function isBetterCandidate(
  cand: CandidateEval,
  currentBest: CandidateEval,
  floorEnabled: boolean
): boolean {
  if (cand.converged !== currentBest.converged) {
    return cand.converged;
  }
  if (floorEnabled && cand.floorSafe !== currentBest.floorSafe) {
    return cand.floorSafe;
  }
  return cand.cost < currentBest.cost;
}

function findNearLimitJoints(joints: Vec6, config: RobotConfig): number[] {
  const near: number[] = [];
  for (let i = 0; i < 6; i++) {
    const j = config.joints[i];
    const span = Math.max(0, j.maxDeg - j.minDeg);
    const margin = Math.min(2.0, span * 0.05);
    if (joints[i] - j.minDeg <= margin + 1e-9 || j.maxDeg - joints[i] <= margin + 1e-9) {
      near.push(i + 1);
    }
  }
  return near;
}

/**
 * Solves 6-DOF Inverse Kinematics for the given TCP target pose and robot configuration,
 * enforcing worktable floor clearance when `options.safety.floorLimitEnabled` is true.
 */
export function solveIK(
  target: IKTarget,
  seedJoints: Vec6,
  config: RobotConfig,
  options?: IKOptions
): IKResult {
  const maxIterations = options?.maxIterations ?? 120;
  const posTolMm = options?.posTolMm ?? 0.05;
  const rotTolRad = options?.rotTolRad ?? 0.05 * DEG2RAD;
  const dampingBase = options?.dampingBase ?? 1e-4;
  const dampingMax = options?.dampingMax ?? 2.0;
  const randomRestarts = options?.randomRestarts ?? 16;
  const prngSeed = options?.seed ?? 1337;
  const floorCtx = buildFloorConstraintContext(options);

  const targetPos: Vec3 = [target.position[0], target.position[1], target.position[2]];
  const targetR: Mat3 = target.quaternion
    ? quaternionToMat3(target.quaternion)
    : eulerZYXToMat3(target.eulerZYX);

  // Triangle-inequality reach upper bound: skip unnecessary restarts if grossly out of reach
  let maxLinkSpan = Math.hypot(config.tcpOffset[0], config.tcpOffset[1], config.tcpOffset[2]);
  for (let i = 0; i < 6; i++) {
    maxLinkSpan += Math.abs(config.joints[i].aMm) + Math.abs(config.joints[i].dMm);
  }
  const targetDist = Math.hypot(targetPos[0], targetPos[1], targetPos[2]);
  const clearlyOutOfReach = targetDist > maxLinkSpan + 10;

  let totalIterations = 0;
  let best = runSingleLMStart(
    seedJoints,
    targetPos,
    targetR,
    config,
    maxIterations,
    posTolMm,
    rotTolRad,
    dampingBase,
    dampingMax,
    floorCtx
  );
  totalIterations += best.iterations;

  if (!best.converged && !clearlyOutOfReach) {
    // Multi-start schedule: Home -> Ready -> Geometric elbow-up branches -> Deterministic PRNG restarts
    const candidateSeeds: Vec6[] = [
      [...AR4_PRESET_POSES.home.joints] as Vec6,
      [...AR4_PRESET_POSES.ready.joints] as Vec6,
    ];

    const { seeds: geomSeeds, q1Front } = generateGeometricSeeds(targetPos, targetR, config);
    if (floorCtx.enabled && geomSeeds.length > 1) {
      // Prioritize analytical seeds whose starting configuration is already floor-safe & elbow-high
      geomSeeds.sort((a, b) => {
        const fkA = computeFK(a, config);
        const fkB = computeFK(b, config);
        const safeA = checkFloorSafety(a, config, fkA, floorCtx).safe ? 1 : 0;
        const safeB = checkFloorSafety(b, config, fkB, floorCtx).safe ? 1 : 0;
        if (safeA !== safeB) return safeB - safeA;
        return fkB.jointPositions[2][2] - fkA.jointPositions[2][2];
      });
    }
    for (const s of geomSeeds) {
      candidateSeeds.push(s);
    }

    const rand = createMulberry32(prngSeed);
    for (let r = 0; r < randomRestarts; r++) {
      const sample: Vec6 = [0, 0, 0, 0, 0, 0];
      for (let j = 0; j < 6; j++) {
        const lim = config.joints[j];
        if (j === 0 && r % 2 === 0) {
          const jitter = (rand() - 0.5) * 60;
          sample[j] = Math.min(lim.maxDeg, Math.max(lim.minDeg, q1Front + jitter));
        } else {
          sample[j] = lim.minDeg + rand() * (lim.maxDeg - lim.minDeg);
        }
      }
      candidateSeeds.push(sample);
    }

    for (const seed of candidateSeeds) {
      const attempt = runSingleLMStart(
        seed,
        targetPos,
        targetR,
        config,
        maxIterations,
        posTolMm,
        rotTolRad,
        dampingBase,
        dampingMax,
        floorCtx
      );
      totalIterations += attempt.iterations;

      if (attempt.converged) {
        best = attempt;
        break;
      }
      if (isBetterCandidate(attempt, best, floorCtx.enabled)) {
        best = attempt;
      }
    }
  }

  const nearLimitJoints = findNearLimitJoints(best.joints, config);
  const finalConverged = best.converged && (!floorCtx.enabled || best.floorSafe);

  let status: IKStatus;
  if (!finalConverged) {
    status = 'unreachable';
  } else if (nearLimitJoints.length > 0) {
    status = 'near_limit';
  } else {
    status = 'converged';
  }

  return {
    joints: best.joints,
    status,
    converged: finalConverged,
    positionErrorMm: best.posErrMm,
    orientationErrorDeg: best.rotErrRad * RAD2DEG,
    iterations: totalIterations,
    nearLimitJoints,
  };
}
