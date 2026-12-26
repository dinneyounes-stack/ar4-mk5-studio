import type { FKResult, JacobianResult, RobotConfig, SingularityFlags, Vec6 } from './types';
import { computeFK } from './dh';

/**
 * 6x6 Geometric Jacobian, Symmetric Jacobi Singular Value Decomposition,
 * Yoshikawa Manipulability, and AR4-MK5 Singularity Diagnostics.
 *
 * Pure TypeScript — zero Three.js or React dependencies.
 */

const DEG2RAD = Math.PI / 180;

/** Characteristic length (mm) used to normalize linear (mm/rad) and angular (rad/rad) rows. */
export const JACOBIAN_CHAR_LENGTH_MM = 250;

/**
 * Computes the raw 6x6 base-frame geometric Jacobian for revolute joints:
 *   J_{v,i} = z_i x (p_e - p_i)   [mm/rad]
 *   J_{w,i} = z_i                  [rad/rad]
 */
export function computeGeometricJacobianMatrix(fk: FKResult): number[][] {
  const pe = fk.position;
  const matrix: number[][] = [
    [0, 0, 0, 0, 0, 0],
    [0, 0, 0, 0, 0, 0],
    [0, 0, 0, 0, 0, 0],
    [0, 0, 0, 0, 0, 0],
    [0, 0, 0, 0, 0, 0],
    [0, 0, 0, 0, 0, 0],
  ];

  for (let i = 0; i < 6; i++) {
    const f = fk.frames[i];
    const piX = f[3];
    const piY = f[7];
    const piZ = f[11];
    const ziX = f[2];
    const ziY = f[6];
    const ziZ = f[10];

    const rx = pe[0] - piX;
    const ry = pe[1] - piY;
    const rz = pe[2] - piZ;

    matrix[0][i] = ziY * rz - ziZ * ry;
    matrix[1][i] = ziZ * rx - ziX * rz;
    matrix[2][i] = ziX * ry - ziY * rx;
    matrix[3][i] = ziX;
    matrix[4][i] = ziY;
    matrix[5][i] = ziZ;
  }

  return matrix;
}

/**
 * Deterministic cyclic Jacobi eigenvalue decomposition for a 6x6 real symmetric matrix.
 * Returns eigenvalues sorted in descending order.
 */
export function symmetricJacobiEigenvalues6x6(sym: number[][]): number[] {
  const n = 6;
  const a: number[][] = [
    [sym[0][0], sym[0][1], sym[0][2], sym[0][3], sym[0][4], sym[0][5]],
    [sym[1][0], sym[1][1], sym[1][2], sym[1][3], sym[1][4], sym[1][5]],
    [sym[2][0], sym[2][1], sym[2][2], sym[2][3], sym[2][4], sym[2][5]],
    [sym[3][0], sym[3][1], sym[3][2], sym[3][3], sym[3][4], sym[3][5]],
    [sym[4][0], sym[4][1], sym[4][2], sym[4][3], sym[4][4], sym[4][5]],
    [sym[5][0], sym[5][1], sym[5][2], sym[5][3], sym[5][4], sym[5][5]],
  ];

  const maxSweeps = 50;
  for (let sweep = 0; sweep < maxSweeps; sweep++) {
    let maxOffDiag = 0;
    for (let p = 0; p < n - 1; p++) {
      for (let q = p + 1; q < n; q++) {
        const val = Math.abs(a[p][q]);
        if (val > maxOffDiag) maxOffDiag = val;
      }
    }
    if (maxOffDiag < 1e-14) break;

    for (let p = 0; p < n - 1; p++) {
      for (let q = p + 1; q < n; q++) {
        const apq = a[p][q];
        if (Math.abs(apq) <= 1e-15) continue;

        const app = a[p][p];
        const aqq = a[q][q];
        const tau = (aqq - app) / (2 * apq);
        const t =
          tau >= 0
            ? 1 / (tau + Math.hypot(1, tau))
            : -1 / (-tau + Math.hypot(1, tau));
        const c = 1 / Math.hypot(1, t);
        const s = t * c;

        a[p][p] = app - t * apq;
        a[q][q] = aqq + t * apq;
        a[p][q] = 0;
        a[q][p] = 0;

        for (let k = 0; k < n; k++) {
          if (k === p || k === q) continue;
          const akp = a[k][p];
          const akq = a[k][q];
          const newAkp = c * akp - s * akq;
          const newAkq = s * akp + c * akq;
          a[k][p] = newAkp;
          a[p][k] = newAkp;
          a[k][q] = newAkq;
          a[q][k] = newAkq;
        }
      }
    }
  }

  const eig = [a[0][0], a[1][1], a[2][2], a[3][3], a[4][4], a[5][5]];
  eig.sort((u, v) => v - u);
  return eig;
}

function detectSingularities(joints: Vec6, config: RobotConfig, fk: FKResult): SingularityFlags {
  // 1. Wrist singularity: J4 axis (z3) and J6 axis (z5) collinear -> |dot(z3, z5)| > 0.996 (|q5| < ~5.1 deg)
  const f3 = fk.frames[3];
  const f5 = fk.frames[5];
  const dotZ3Z5 = f3[2] * f5[2] + f3[6] * f5[6] + f3[10] * f5[10];
  const wristAlignment = Math.min(1, Math.abs(dotZ3Z5));
  const wrist = wristAlignment > 0.996;

  // 2. Elbow singularity: upper arm (p2 - p1) and forearm (p4 - p2) near collinear (full extension or fold)
  const p1 = fk.jointPositions[1];
  const p2 = fk.jointPositions[2];
  const p4 = fk.jointPositions[4];

  const ux = p2[0] - p1[0];
  const uy = p2[1] - p1[1];
  const uz = p2[2] - p1[2];
  const vx = p4[0] - p2[0];
  const vy = p4[1] - p2[1];
  const vz = p4[2] - p2[2];

  const uLen = Math.hypot(ux, uy, uz);
  const vLen = Math.hypot(vx, vy, vz);
  let elbow: boolean;
  if (uLen > 1e-3 && vLen > 1e-3) {
    const cx = uy * vz - uz * vy;
    const cy = uz * vx - ux * vz;
    const cz = ux * vy - uy * vx;
    const sinElbow = Math.hypot(cx, cy, cz) / (uLen * vLen);
    // Equivalent to |sin((q3 + 90 deg))| < 0.14 (i.e. q3 <= -82 deg near full extension or >= +82 deg fold)
    elbow = sinElbow < 0.14;
  } else {
    elbow = Math.abs(Math.sin((joints[2] + 90) * DEG2RAD)) < 0.14;
  }

  // 3. Shoulder singularity: wrist center p4 radial distance from J1 Z-axis < 25 mm
  const wristRadiusMm = Math.hypot(p4[0], p4[1]);
  const shoulder = wristRadiusMm < 25;

  const affectedSet = new Set<number>();
  const warnings: string[] = [];

  if (wrist) {
    affectedSet.add(4);
    affectedSet.add(5);
    affectedSet.add(6);
    const axisAngleDeg = (Math.acos(wristAlignment) * 180) / Math.PI;
    warnings.push(
      `Wrist singularity: J4 & J6 axes nearly collinear (${axisAngleDeg.toFixed(1)}° apart, q5=${joints[4].toFixed(1)}°).`
    );
  }

  if (elbow) {
    affectedSet.add(2);
    affectedSet.add(3);
    const a2 = Math.abs(config.joints[1]?.aMm ?? 305);
    const d4 = Math.abs(config.joints[3]?.dMm ?? 222.63);
    const dist = Math.hypot(p4[0] - p1[0], p4[1] - p1[1], p4[2] - p1[2]);
    const isExtended = dist >= Math.hypot(a2, d4);
    warnings.push(
      `Elbow singularity: forearm near full ${isExtended ? 'extension' : 'fold'} (q3=${joints[2].toFixed(1)}°).`
    );
  }

  if (shoulder) {
    affectedSet.add(1);
    affectedSet.add(2);
    warnings.push(
      `Shoulder singularity: wrist center ${wristRadiusMm.toFixed(1)} mm from J1 vertical axis (< 25 mm).`
    );
  }

  const affectedJoints = Array.from(affectedSet).sort((a, b) => a - b);

  return {
    wrist,
    elbow,
    shoulder,
    any: wrist || elbow || shoulder,
    affectedJoints,
    warnings,
  };
}

/**
 * Computes the 6x6 geometric Jacobian, exact singular values (via Jacobi eigendecomposition
 * of the length-normalized Gram matrix J_norm * J_norm^T), Yoshikawa manipulability,
 * condition number, and wrist/elbow/shoulder singularity diagnostics.
 */
export function computeJacobian(
  joints: Vec6,
  config: RobotConfig,
  precomputedFK?: FKResult
): JacobianResult {
  const fk = precomputedFK ?? computeFK(joints, config);
  const matrix = computeGeometricJacobianMatrix(fk);

  // Length-normalize linear rows (0..2) by 1 / L_char so all 6 rows are dimensionless
  const invL = 1 / JACOBIAN_CHAR_LENGTH_MM;
  const jNorm: number[][] = [
    [
      matrix[0][0] * invL, matrix[0][1] * invL, matrix[0][2] * invL,
      matrix[0][3] * invL, matrix[0][4] * invL, matrix[0][5] * invL,
    ],
    [
      matrix[1][0] * invL, matrix[1][1] * invL, matrix[1][2] * invL,
      matrix[1][3] * invL, matrix[1][4] * invL, matrix[1][5] * invL,
    ],
    [
      matrix[2][0] * invL, matrix[2][1] * invL, matrix[2][2] * invL,
      matrix[2][3] * invL, matrix[2][4] * invL, matrix[2][5] * invL,
    ],
    [matrix[3][0], matrix[3][1], matrix[3][2], matrix[3][3], matrix[3][4], matrix[3][5]],
    [matrix[4][0], matrix[4][1], matrix[4][2], matrix[4][3], matrix[4][4], matrix[4][5]],
    [matrix[5][0], matrix[5][1], matrix[5][2], matrix[5][3], matrix[5][4], matrix[5][5]],
  ];

  // Gram matrix G = J_norm * J_norm^T (6x6 symmetric PSD)
  const gram: number[][] = Array.from({ length: 6 }, () => [0, 0, 0, 0, 0, 0]);
  for (let r = 0; r < 6; r++) {
    const jr = jNorm[r];
    for (let c = r; c < 6; c++) {
      const jc = jNorm[c];
      const sum =
        jr[0] * jc[0] +
        jr[1] * jc[1] +
        jr[2] * jc[2] +
        jr[3] * jc[3] +
        jr[4] * jc[4] +
        jr[5] * jc[5];
      gram[r][c] = sum;
      gram[c][r] = sum;
    }
  }

  const eigenvalues = symmetricJacobiEigenvalues6x6(gram);
  const singularValues = eigenvalues.map((lam) => Math.sqrt(Math.max(0, lam)));

  // Yoshikawa manipulability w = prod(sigma_k) = sqrt(max(0, det(J_norm * J_norm^T)))
  const manipulability =
    singularValues[0] *
    singularValues[1] *
    singularValues[2] *
    singularValues[3] *
    singularValues[4] *
    singularValues[5];

  // Calibrate reference manipulability from manipulator geometry so Home sits ~0.65 and peak ~1.0
  const a1 = Math.abs(config.joints[0]?.aMm ?? 64.2);
  const a2 = Math.abs(config.joints[1]?.aMm ?? 305.0);
  const d4 = Math.abs(config.joints[3]?.dMm ?? 222.63);
  const geomWRef =
    a2 > 1e-3 && d4 > 1e-3
      ? ((a1 + Math.hypot(a2, d4)) * a2 * d4) /
        (JACOBIAN_CHAR_LENGTH_MM * JACOBIAN_CHAR_LENGTH_MM * JACOBIAN_CHAR_LENGTH_MM)
      : 2.0;
  const wRef = Math.max(0.25, geomWRef);
  const normalizedManipulability = Math.min(1, Math.max(0, manipulability / wRef));

  const conditionNumber = singularValues[0] / Math.max(singularValues[5], 1e-9);
  const singularities = detectSingularities(joints, config, fk);

  return {
    matrix,
    singularValues,
    manipulability,
    normalizedManipulability,
    conditionNumber,
    singularities,
  };
}
