/**
 * Dedicated ES Module Web Worker for Monte Carlo 3D Reachable Workspace Generation.
 *
 * Pure TypeScript with ZERO Three.js dependencies.
 * Samples random joint configurations strictly inside each joint's [minDeg, maxDeg]
 * limits using a deterministic Mulberry32 PRNG, evaluates exact Standard DH Forward
 * Kinematics and exact Yoshikawa manipulability w = |det(J_norm)| = sqrt(det(J_norm * J_norm^T)),
 * computes bounding metrics + 3D occupancy voxel volume, and transfers Float32Array
 * buffers back to the main thread with zero copy.
 */

import type {
  RobotConfig,
  WorkspaceData,
  WorkspaceMetrics,
  WorkspaceWorkerRequest,
  WorkspaceWorkerResponse,
} from '../kinematics/types';

const DEG2RAD = Math.PI / 180;
/** Characteristic length (mm) matching the kinematics engine's length-normalized Jacobian. */
const L_CHAR_MM = 250;
const INV_L_CHAR = 1 / L_CHAR_MM;
/** 3D occupancy voxel edge length in mm (30 mm -> 0.027 L per occupied voxel). */
const VOXEL_SIZE_MM = 30;
const VOXEL_VOLUME_LITERS = (VOXEL_SIZE_MM / 1000) ** 3 * 1000;
const INV_VOXEL_SIZE = 1 / VOXEL_SIZE_MM;
/** 17-bit per axis integer voxel key packing (fits within 51 bits < Number.MAX_SAFE_INTEGER). */
const VOXEL_BIAS = 65536;
const VOXEL_STRIDE = 131072;
const VOXEL_MAX_INDEX = VOXEL_STRIDE - 1;

const workerScope = self as unknown as DedicatedWorkerGlobalScope;

/** Deterministic Mulberry32 PRNG returning uniform floats in [0, 1). */
function createMulberry32(seed: number): () => number {
  let state = seed >>> 0;
  return () => {
    state = (state + 0x6d2b79f5) | 0;
    let t = Math.imul(state ^ (state >>> 15), 1 | state);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

/**
 * Exact |det(M)| for a 6x6 row-major matrix in-place via Gaussian elimination
 * with partial pivoting. For square 6x6 length-normalized geometric Jacobian J_norm,
 * Yoshikawa manipulability is w = prod(sigma_k) = sqrt(det(J_norm * J_norm^T)) = |det(J_norm)|.
 */
function absDet6x6InPlace(m: Float64Array): number {
  let det = 1.0;

  for (let col = 0; col < 6; col++) {
    let pivotRow = col;
    let maxAbs = Math.abs(m[col * 6 + col]);

    for (let r = col + 1; r < 6; r++) {
      const val = Math.abs(m[r * 6 + col]);
      if (val > maxAbs) {
        maxAbs = val;
        pivotRow = r;
      }
    }

    if (maxAbs < 1e-12) {
      return 0;
    }

    if (pivotRow !== col) {
      const rowA = col * 6;
      const rowB = pivotRow * 6;
      for (let k = col; k < 6; k++) {
        const tmp = m[rowA + k];
        m[rowA + k] = m[rowB + k];
        m[rowB + k] = tmp;
      }
    }

    const pivotRowOffset = col * 6;
    const pivot = m[pivotRowOffset + col];
    det *= pivot;
    const invPivot = 1.0 / pivot;

    for (let r = col + 1; r < 6; r++) {
      const rOffset = r * 6;
      const factor = m[rOffset + col] * invPivot;
      if (factor !== 0) {
        for (let k = col + 1; k < 6; k++) {
          m[rOffset + k] -= factor * m[pivotRowOffset + k];
        }
      }
    }
  }

  return Number.isFinite(det) ? Math.abs(det) : 0;
}

/** Pack signed 3D integer voxel indices into a collision-free safe JS integer. */
function packVoxelKey(ix: number, iy: number, iz: number): number {
  const bx = Math.min(VOXEL_MAX_INDEX, Math.max(0, ix + VOXEL_BIAS));
  const by = Math.min(VOXEL_MAX_INDEX, Math.max(0, iy + VOXEL_BIAS));
  const bz = Math.min(VOXEL_MAX_INDEX, Math.max(0, iz + VOXEL_BIAS));
  return (bx * VOXEL_STRIDE + by) * VOXEL_STRIDE + bz;
}

/** Pre-extracted DH parameters for zero-allocation inner loop sampling. */
interface PreparedKinematics {
  minDeg: Float64Array;
  spanDeg: Float64Array;
  thetaOffsetRad: Float64Array;
  cosAlpha: Float64Array;
  sinAlpha: Float64Array;
  aMm: Float64Array;
  dMm: Float64Array;
  tcpX: number;
  tcpY: number;
  tcpZ: number;
}

function prepareKinematics(config: RobotConfig): PreparedKinematics {
  if (!config || !Array.isArray(config.joints) || config.joints.length !== 6) {
    throw new Error('Invalid RobotConfig: expected exactly 6 DH joints.');
  }

  const minDeg = new Float64Array(6);
  const spanDeg = new Float64Array(6);
  const thetaOffsetRad = new Float64Array(6);
  const cosAlpha = new Float64Array(6);
  const sinAlpha = new Float64Array(6);
  const aMm = new Float64Array(6);
  const dMm = new Float64Array(6);

  for (let i = 0; i < 6; i++) {
    const j = config.joints[i];
    const lo = Math.min(j.minDeg, j.maxDeg);
    const hi = Math.max(j.minDeg, j.maxDeg);
    minDeg[i] = lo;
    spanDeg[i] = hi - lo;
    thetaOffsetRad[i] = j.thetaOffsetDeg * DEG2RAD;
    const alphaRad = j.alphaDeg * DEG2RAD;
    cosAlpha[i] = Math.cos(alphaRad);
    sinAlpha[i] = Math.sin(alphaRad);
    aMm[i] = j.aMm;
    dMm[i] = j.dMm;
  }

  const tcp = config.tcpOffset ?? [0, 0, 0];
  return {
    minDeg,
    spanDeg,
    thetaOffsetRad,
    cosAlpha,
    sinAlpha,
    aMm,
    dMm,
    tcpX: tcp[0] ?? 0,
    tcpY: tcp[1] ?? 0,
    tcpZ: tcp[2] ?? 0,
  };
}

let activeGenerationId = 0;
let pendingTimer: ReturnType<typeof setTimeout> | null = null;
let yieldChannel: MessageChannel | null = null;

function closeYieldChannel(): void {
  if (yieldChannel !== null) {
    yieldChannel.port1.onmessage = null;
    try {
      yieldChannel.port1.close();
      yieldChannel.port2.close();
    } catch {
      // Ignore already-closed ports
    }
    yieldChannel = null;
  }
}

function cancelActiveRun(): void {
  activeGenerationId++;
  if (pendingTimer !== null) {
    clearTimeout(pendingTimer);
    pendingTimer = null;
  }
  closeYieldChannel();
}

/**
 * Yields back to the worker event loop between batches so incoming `cancel`
 * messages are processed promptly, using MessageChannel to avoid the 4 ms
 * nested setTimeout clamping penalty in browsers.
 */
function scheduleNextBatch(fn: () => void): void {
  if (typeof MessageChannel !== 'undefined') {
    if (yieldChannel === null) {
      yieldChannel = new MessageChannel();
    }
    yieldChannel.port1.onmessage = () => {
      if (yieldChannel) {
        yieldChannel.port1.onmessage = null;
      }
      fn();
    };
    yieldChannel.port2.postMessage(null);
    return;
  }

  pendingTimer = setTimeout(() => {
    pendingTimer = null;
    fn();
  }, 0);
}

function postError(message: string): void {
  const response: WorkspaceWorkerResponse = {
    type: 'error',
    message,
  };
  workerScope.postMessage(response);
}

function startGeneration(
  config: RobotConfig,
  rawSampleCount: number,
  seed: number,
  rawBatchSize: number
): void {
  cancelActiveRun();
  const runId = activeGenerationId;

  const sampleCount = Math.floor(rawSampleCount);
  if (!Number.isFinite(sampleCount) || sampleCount <= 0) {
    postError('Invalid sampleCount: expected a positive integer.');
    return;
  }

  const batchSize = Math.max(100, Math.floor(Number.isFinite(rawBatchSize) ? rawBatchSize : 1000));
  const kin = prepareKinematics(config);
  const rng = createMulberry32(seed);
  const startTime = performance.now();

  // Output transferable buffers (allocated once)
  const positions = new Float32Array(sampleCount * 3);
  const zValues = new Float32Array(sampleCount);
  const radii = new Float32Array(sampleCount);
  const manipulabilities = new Float32Array(sampleCount);

  // Scratch buffers reused across every sample (zero inner-loop allocations)
  const ox = new Float64Array(6);
  const oy = new Float64Array(6);
  const oz = new Float64Array(6);
  const zx = new Float64Array(6);
  const zy = new Float64Array(6);
  const zz = new Float64Array(6);
  const jac = new Float64Array(36);

  // Bounding metrics accumulators
  let minX = Infinity;
  let minY = Infinity;
  let minZ = Infinity;
  let maxX = -Infinity;
  let maxY = -Infinity;
  let maxZ = -Infinity;
  let maxHorizontalReachMm = 0;
  let maxRawManip = 0;

  // 3D occupancy voxel grid for hollow workspace volume estimation
  const occupiedVoxels = new Set<number>();

  let completed = 0;

  const runBatch = () => {
    if (runId !== activeGenerationId) {
      return;
    }

    try {
      const end = Math.min(sampleCount, completed + batchSize);
      const {
        minDeg,
        spanDeg,
        thetaOffsetRad,
        cosAlpha,
        sinAlpha,
        aMm,
        dMm,
        tcpX,
        tcpY,
        tcpZ,
      } = kin;

      for (let s = completed; s < end; s++) {
        // Cumulative transform T_0^j starts at identity (T_0^0)
        let r00 = 1, r01 = 0, r02 = 0, px = 0;
        let r10 = 0, r11 = 1, r12 = 0, py = 0;
        let r20 = 0, r21 = 0, r22 = 1, pz = 0;

        for (let j = 0; j < 6; j++) {
          // Record frame {j} origin and Z-axis for geometric Jacobian column j
          ox[j] = px;
          oy[j] = py;
          oz[j] = pz;
          zx[j] = r02;
          zy[j] = r12;
          zz[j] = r22;

          // Uniform joint sample strictly inside [minDeg, maxDeg]
          const qDeg = minDeg[j] + rng() * spanDeg[j];
          const th = qDeg * DEG2RAD + thetaOffsetRad[j];
          const ct = Math.cos(th);
          const st = Math.sin(th);
          const ca = cosAlpha[j];
          const sa = sinAlpha[j];
          const a = aMm[j];
          const d = dMm[j];

          // Standard DH transform A_{j+1} = Rz(theta) * Tz(d) * Tx(a) * Rx(alpha)
          const a01 = -st * ca;
          const a02 = st * sa;
          const a03 = a * ct;
          const a11 = ct * ca;
          const a12 = -ct * sa;
          const a13 = a * st;

          // T_0^{j+1} = T_0^j * A_{j+1}
          const n00 = r00 * ct + r01 * st;
          const n01 = r00 * a01 + r01 * a11 + r02 * sa;
          const n02 = r00 * a02 + r01 * a12 + r02 * ca;
          const npx = r00 * a03 + r01 * a13 + r02 * d + px;

          const n10 = r10 * ct + r11 * st;
          const n11 = r10 * a01 + r11 * a11 + r12 * sa;
          const n12 = r10 * a02 + r11 * a12 + r12 * ca;
          const npy = r10 * a03 + r11 * a13 + r12 * d + py;

          const n20 = r20 * ct + r21 * st;
          const n21 = r20 * a01 + r21 * a11 + r22 * sa;
          const n22 = r20 * a02 + r21 * a12 + r22 * ca;
          const npz = r20 * a03 + r21 * a13 + r22 * d + pz;

          r00 = n00; r01 = n01; r02 = n02; px = npx;
          r10 = n10; r11 = n11; r12 = n12; py = npy;
          r20 = n20; r21 = n21; r22 = n22; pz = npz;
        }

        // Apply TCP offset in Frame {6}
        const peX = px + r00 * tcpX + r01 * tcpY + r02 * tcpZ;
        const peY = py + r10 * tcpX + r11 * tcpY + r12 * tcpZ;
        const peZ = pz + r20 * tcpX + r21 * tcpY + r22 * tcpZ;

        // Build length-normalized 6x6 geometric Jacobian in base frame
        for (let col = 0; col < 6; col++) {
          const rx = peX - ox[col];
          const ry = peY - oy[col];
          const rz = peZ - oz[col];
          const zix = zx[col];
          const ziy = zy[col];
          const ziz = zz[col];

          jac[col] = (ziy * rz - ziz * ry) * INV_L_CHAR;
          jac[6 + col] = (ziz * rx - zix * rz) * INV_L_CHAR;
          jac[12 + col] = (zix * ry - ziy * rx) * INV_L_CHAR;
          jac[18 + col] = zix;
          jac[24 + col] = ziy;
          jac[30 + col] = ziz;
        }

        const rawManip = absDet6x6InPlace(jac);
        if (rawManip > maxRawManip) {
          maxRawManip = rawManip;
        }

        const radius = Math.hypot(peX, peY);
        const pIdx = s * 3;
        positions[pIdx] = peX;
        positions[pIdx + 1] = peY;
        positions[pIdx + 2] = peZ;
        zValues[s] = peZ;
        radii[s] = radius;
        manipulabilities[s] = rawManip;

        // Update bounding metrics
        if (peX < minX) minX = peX;
        if (peX > maxX) maxX = peX;
        if (peY < minY) minY = peY;
        if (peY > maxY) maxY = peY;
        if (peZ < minZ) minZ = peZ;
        if (peZ > maxZ) maxZ = peZ;
        if (radius > maxHorizontalReachMm) maxHorizontalReachMm = radius;

        // Mark occupied 30 mm voxel
        const ix = Math.floor(peX * INV_VOXEL_SIZE);
        const iy = Math.floor(peY * INV_VOXEL_SIZE);
        const iz = Math.floor(peZ * INV_VOXEL_SIZE);
        occupiedVoxels.add(packVoxelKey(ix, iy, iz));
      }

      completed = end;

      if (completed < sampleCount) {
        const percent = Math.min(99, Math.round((completed / sampleCount) * 100));
        const progressMsg: WorkspaceWorkerResponse = {
          type: 'progress',
          completed,
          total: sampleCount,
          percent,
        };
        workerScope.postMessage(progressMsg);
        scheduleNextBatch(runBatch);
        return;
      }

      // Normalize manipulabilities cleanly into [0, 1]
      if (maxRawManip > 1e-12) {
        const invMaxManip = 1.0 / maxRawManip;
        for (let i = 0; i < sampleCount; i++) {
          const norm = manipulabilities[i] * invMaxManip;
          manipulabilities[i] = norm > 1 ? 1 : norm < 0 ? 0 : norm;
        }
      } else {
        manipulabilities.fill(0);
      }

      const metrics: WorkspaceMetrics = {
        sampleCount,
        maxHorizontalReachMm,
        maxVerticalReachMm: maxZ,
        minZMm: minZ,
        approxVolumeLiters: occupiedVoxels.size * VOXEL_VOLUME_LITERS,
        bounds: {
          min: [minX, minY, minZ],
          max: [maxX, maxY, maxZ],
        },
      };

      const data: WorkspaceData = {
        positions,
        zValues,
        radii,
        manipulabilities,
        metrics,
      };

      closeYieldChannel();
      const durationMs = performance.now() - startTime;
      const completeMsg: WorkspaceWorkerResponse = {
        type: 'complete',
        data,
        durationMs,
      };

      workerScope.postMessage(completeMsg, [
        positions.buffer,
        zValues.buffer,
        radii.buffer,
        manipulabilities.buffer,
      ]);
    } catch (err) {
      cancelActiveRun();
      postError(err instanceof Error ? err.message : 'Workspace generation failed unexpectedly.');
    }
  };

  runBatch();
}

workerScope.onmessage = (event: MessageEvent<WorkspaceWorkerRequest>) => {
  try {
    const req = event.data;
    if (!req || typeof req !== 'object') {
      postError('Received malformed workspace worker request.');
      return;
    }

    if (req.type === 'cancel') {
      cancelActiveRun();
      return;
    }

    if (req.type === 'generate') {
      startGeneration(
        req.config,
        req.sampleCount,
        req.seed ?? 42,
        req.batchSize ?? 1000
      );
      return;
    }
  } catch (err) {
    cancelActiveRun();
    postError(err instanceof Error ? err.message : 'Unhandled error in workspace worker.');
  }
};
