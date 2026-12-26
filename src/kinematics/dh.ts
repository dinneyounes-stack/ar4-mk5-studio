import type { EulerZYX, FKResult, Mat3, Mat4, Quaternion, RobotConfig, Vec3, Vec6 } from './types';

/**
 * Standard Denavit-Hartenberg (DH) Forward Kinematics & 3D Rigid Transform utilities.
 *
 * Pure TypeScript — zero Three.js or React dependencies.
 * All matrices (`Mat3`, `Mat4`) use ROW-MAJOR storage.
 */

const DEG2RAD = Math.PI / 180;
const RAD2DEG = 180 / Math.PI;

function cleanAngleDeg(deg: number): number {
  if (!Number.isFinite(deg)) return 0;
  let a = deg;
  while (a > 180) a -= 360;
  while (a < -180) a += 360;
  if (Math.abs(a) < 1e-9) return 0;
  if (a <= -180 + 1e-9) return 180;
  return a;
}

export function mat4Identity(): Mat4 {
  return [
    1, 0, 0, 0,
    0, 1, 0, 0,
    0, 0, 1, 0,
    0, 0, 0, 1,
  ];
}

export function mat4FromTranslation(t: Vec3): Mat4 {
  return [
    1, 0, 0, t[0],
    0, 1, 0, t[1],
    0, 0, 1, t[2],
    0, 0, 0, 1,
  ];
}

export function mat4Multiply(a: Mat4, b: Mat4): Mat4 {
  return [
    a[0] * b[0] + a[1] * b[4] + a[2] * b[8] + a[3] * b[12],
    a[0] * b[1] + a[1] * b[5] + a[2] * b[9] + a[3] * b[13],
    a[0] * b[2] + a[1] * b[6] + a[2] * b[10] + a[3] * b[14],
    a[0] * b[3] + a[1] * b[7] + a[2] * b[11] + a[3] * b[15],

    a[4] * b[0] + a[5] * b[4] + a[6] * b[8] + a[7] * b[12],
    a[4] * b[1] + a[5] * b[5] + a[6] * b[9] + a[7] * b[13],
    a[4] * b[2] + a[5] * b[6] + a[6] * b[10] + a[7] * b[14],
    a[4] * b[3] + a[5] * b[7] + a[6] * b[11] + a[7] * b[15],

    a[8] * b[0] + a[9] * b[4] + a[10] * b[8] + a[11] * b[12],
    a[8] * b[1] + a[9] * b[5] + a[10] * b[9] + a[11] * b[13],
    a[8] * b[2] + a[9] * b[6] + a[10] * b[10] + a[11] * b[14],
    a[8] * b[3] + a[9] * b[7] + a[10] * b[11] + a[11] * b[15],

    a[12] * b[0] + a[13] * b[4] + a[14] * b[8] + a[15] * b[12],
    a[12] * b[1] + a[13] * b[5] + a[14] * b[9] + a[15] * b[13],
    a[12] * b[2] + a[13] * b[6] + a[14] * b[10] + a[15] * b[14],
    a[12] * b[3] + a[13] * b[7] + a[14] * b[11] + a[15] * b[15],
  ];
}

/**
 * Exact inverse of a rigid-body homogeneous transform T = [R p; 0 1]:
 * T^-1 = [R^T  -R^T*p; 0 1].
 */
export function mat4InverseRigid(m: Mat4): Mat4 {
  const r00 = m[0], r01 = m[1], r02 = m[2], px = m[3];
  const r10 = m[4], r11 = m[5], r12 = m[6], py = m[7];
  const r20 = m[8], r21 = m[9], r22 = m[10], pz = m[11];

  return [
    r00, r10, r20, -(r00 * px + r10 * py + r20 * pz),
    r01, r11, r21, -(r01 * px + r11 * py + r21 * pz),
    r02, r12, r22, -(r02 * px + r12 * py + r22 * pz),
    0, 0, 0, 1,
  ];
}

export function mat4ExtractRotation(m: Mat4): Mat3 {
  return [
    m[0], m[1], m[2],
    m[4], m[5], m[6],
    m[8], m[9], m[10],
  ];
}

export function mat3Multiply(a: Mat3, b: Mat3): Mat3 {
  return [
    a[0] * b[0] + a[1] * b[3] + a[2] * b[6],
    a[0] * b[1] + a[1] * b[4] + a[2] * b[7],
    a[0] * b[2] + a[1] * b[5] + a[2] * b[8],

    a[3] * b[0] + a[4] * b[3] + a[5] * b[6],
    a[3] * b[1] + a[4] * b[4] + a[5] * b[7],
    a[3] * b[2] + a[4] * b[5] + a[5] * b[8],

    a[6] * b[0] + a[7] * b[3] + a[8] * b[6],
    a[6] * b[1] + a[7] * b[4] + a[8] * b[7],
    a[6] * b[2] + a[7] * b[5] + a[8] * b[8],
  ];
}

export function mat3Transpose(m: Mat3): Mat3 {
  return [
    m[0], m[3], m[6],
    m[1], m[4], m[7],
    m[2], m[5], m[8],
  ];
}

/**
 * Standard DH transform: A_i = Rz(theta) * Tz(d) * Tx(a) * Rx(alpha).
 */
export function dhMatrix(thetaDeg: number, alphaDeg: number, aMm: number, dMm: number): Mat4 {
  const th = thetaDeg * DEG2RAD;
  const al = alphaDeg * DEG2RAD;
  const ct = Math.cos(th);
  const st = Math.sin(th);
  const ca = Math.cos(al);
  const sa = Math.sin(al);

  return [
    ct, -st * ca, st * sa, aMm * ct,
    st, ct * ca, -ct * sa, aMm * st,
    0, sa, ca, dMm,
    0, 0, 0, 1,
  ];
}

export function eulerZYXToMat3(euler: EulerZYX): Mat3 {
  const rz = euler.rz * DEG2RAD;
  const ry = euler.ry * DEG2RAD;
  const rx = euler.rx * DEG2RAD;
  const cz = Math.cos(rz);
  const sz = Math.sin(rz);
  const cy = Math.cos(ry);
  const sy = Math.sin(ry);
  const cx = Math.cos(rx);
  const sx = Math.sin(rx);

  return [
    cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx,
    sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx,
    -sy, cy * sx, cy * cx,
  ];
}

export function mat3ToEulerZYX(r: Mat3): EulerZYX {
  const r00 = r[0];
  const r01 = r[1];
  const r10 = r[3];
  const r11 = r[4];
  const r20 = r[6];
  const r21 = r[7];
  const r22 = r[8];

  const cy = Math.hypot(r00, r10);
  const ry = Math.atan2(-r20, cy);
  let rz: number;
  let rx: number;

  if (cy > 1e-7) {
    rz = Math.atan2(r10, r00);
    rx = Math.atan2(r21, r22);
  } else {
    // Gimbal lock (ry = +/- 90 deg): rx = 0, absorb coupled yaw/roll into rz
    rz = Math.atan2(-r01, r11);
    rx = 0;
  }

  return {
    rz: cleanAngleDeg(rz * RAD2DEG),
    ry: cleanAngleDeg(ry * RAD2DEG),
    rx: cleanAngleDeg(rx * RAD2DEG),
  };
}

export function mat4ToEulerZYX(m: Mat4): EulerZYX {
  return mat3ToEulerZYX([
    m[0], m[1], m[2],
    m[4], m[5], m[6],
    m[8], m[9], m[10],
  ]);
}

export function normalizeQuaternion(q: Quaternion): Quaternion {
  const norm = Math.hypot(q.w, q.x, q.y, q.z);
  if (norm < 1e-15 || !Number.isFinite(norm)) {
    return { w: 1, x: 0, y: 0, z: 0 };
  }
  const inv = 1 / norm;
  return { w: q.w * inv, x: q.x * inv, y: q.y * inv, z: q.z * inv };
}

export function quaternionConjugate(q: Quaternion): Quaternion {
  return { w: q.w, x: -q.x, y: -q.y, z: -q.z };
}

export function quaternionMultiply(a: Quaternion, b: Quaternion): Quaternion {
  return {
    w: a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
    x: a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
    y: a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
    z: a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
  };
}

/**
 * Shepperd's numerically stable rotation matrix to unit quaternion conversion.
 * Canonicalizes the hemisphere to w >= 0 so shortest-arc angle lies in [0, pi].
 */
export function mat3ToQuaternion(r: Mat3): Quaternion {
  const r00 = r[0], r01 = r[1], r02 = r[2];
  const r10 = r[3], r11 = r[4], r12 = r[5];
  const r20 = r[6], r21 = r[7], r22 = r[8];
  const trace = r00 + r11 + r22;

  let w: number;
  let x: number;
  let y: number;
  let z: number;

  if (trace > 0) {
    const s = Math.sqrt(Math.max(0, trace + 1.0)) * 2;
    w = 0.25 * s;
    x = (r21 - r12) / s;
    y = (r02 - r20) / s;
    z = (r10 - r01) / s;
  } else if (r00 > r11 && r00 > r22) {
    const s = Math.sqrt(Math.max(0, 1.0 + r00 - r11 - r22)) * 2;
    w = (r21 - r12) / s;
    x = 0.25 * s;
    y = (r01 + r10) / s;
    z = (r02 + r20) / s;
  } else if (r11 > r22) {
    const s = Math.sqrt(Math.max(0, 1.0 + r11 - r00 - r22)) * 2;
    w = (r02 - r20) / s;
    x = (r01 + r10) / s;
    y = 0.25 * s;
    z = (r12 + r21) / s;
  } else {
    const s = Math.sqrt(Math.max(0, 1.0 + r22 - r00 - r11)) * 2;
    w = (r10 - r01) / s;
    x = (r02 + r20) / s;
    y = (r12 + r21) / s;
    z = 0.25 * s;
  }

  const q = normalizeQuaternion({ w, x, y, z });
  if (q.w < 0) {
    return { w: -q.w, x: -q.x, y: -q.y, z: -q.z };
  }
  return q;
}

export function mat4ToQuaternion(m: Mat4): Quaternion {
  return mat3ToQuaternion([
    m[0], m[1], m[2],
    m[4], m[5], m[6],
    m[8], m[9], m[10],
  ]);
}

export function eulerZYXToQuaternion(euler: EulerZYX): Quaternion {
  const rz = euler.rz * 0.5 * DEG2RAD;
  const ry = euler.ry * 0.5 * DEG2RAD;
  const rx = euler.rx * 0.5 * DEG2RAD;
  const cz = Math.cos(rz), sz = Math.sin(rz);
  const cy = Math.cos(ry), sy = Math.sin(ry);
  const cx = Math.cos(rx), sx = Math.sin(rx);

  const q = normalizeQuaternion({
    w: cz * cy * cx + sz * sy * sx,
    x: cz * cy * sx - sz * sy * cx,
    y: cz * sy * cx + sz * cy * sx,
    z: sz * cy * cx - cz * sy * sx,
  });
  if (q.w < 0) {
    return { w: -q.w, x: -q.x, y: -q.y, z: -q.z };
  }
  return q;
}

export function quaternionToMat3(q: Quaternion): Mat3 {
  const u = normalizeQuaternion(q);
  const { w, x, y, z } = u;
  const xx = x * x, yy = y * y, zz = z * z;
  const xy = x * y, xz = x * z, yz = y * z;
  const wx = w * x, wy = w * y, wz = w * z;

  return [
    1 - 2 * (yy + zz), 2 * (xy - wz), 2 * (xz + wy),
    2 * (xy + wz), 1 - 2 * (xx + zz), 2 * (yz - wx),
    2 * (xz - wy), 2 * (yz + wx), 1 - 2 * (xx + yy),
  ];
}

export function quaternionToEulerZYX(q: Quaternion): EulerZYX {
  return mat3ToEulerZYX(quaternionToMat3(q));
}

/**
 * Shortest-arc Spherical Linear Interpolation (SLERP) between unit quaternions a and b.
 */
export function slerpQuaternion(a: Quaternion, b: Quaternion, t: number): Quaternion {
  const qa = normalizeQuaternion(a);
  const qb = normalizeQuaternion(b);
  const u = Math.min(1, Math.max(0, t));

  let dot = qa.w * qb.w + qa.x * qb.x + qa.y * qb.y + qa.z * qb.z;
  let bw = qb.w;
  let bx = qb.x;
  let by = qb.y;
  let bz = qb.z;

  if (dot < 0) {
    dot = -dot;
    bw = -bw;
    bx = -bx;
    by = -by;
    bz = -bz;
  }

  if (dot > 0.9995) {
    return normalizeQuaternion({
      w: qa.w + u * (bw - qa.w),
      x: qa.x + u * (bx - qa.x),
      y: qa.y + u * (by - qa.y),
      z: qa.z + u * (bz - qa.z),
    });
  }

  const theta0 = Math.acos(Math.min(1, Math.max(-1, dot)));
  const sin0 = Math.sin(theta0);
  const s0 = Math.sin((1 - u) * theta0) / sin0;
  const s1 = Math.sin(u * theta0) / sin0;

  return normalizeQuaternion({
    w: s0 * qa.w + s1 * bw,
    x: s0 * qa.x + s1 * bx,
    y: s0 * qa.y + s1 * by,
    z: s0 * qa.z + s1 * bz,
  });
}

/**
 * SO(3) logarithm map returning the base-frame axis-angle rotation error vector
 * omega * theta = log(targetR * currentR^T)^vee in radians.
 *
 * Uses Shepperd's quaternion extraction on R_err = targetR * currentR^T so that
 * angles near 0 and near pi (180 deg) remain completely smooth and NaN-free.
 */
export function rotationErrorVector(targetR: Mat3, currentR: Mat3): Vec3 {
  const rErr: Mat3 = [
    targetR[0] * currentR[0] + targetR[1] * currentR[1] + targetR[2] * currentR[2],
    targetR[0] * currentR[3] + targetR[1] * currentR[4] + targetR[2] * currentR[5],
    targetR[0] * currentR[6] + targetR[1] * currentR[7] + targetR[2] * currentR[8],

    targetR[3] * currentR[0] + targetR[4] * currentR[1] + targetR[5] * currentR[2],
    targetR[3] * currentR[3] + targetR[4] * currentR[4] + targetR[5] * currentR[5],
    targetR[3] * currentR[6] + targetR[4] * currentR[7] + targetR[5] * currentR[8],

    targetR[6] * currentR[0] + targetR[7] * currentR[1] + targetR[8] * currentR[2],
    targetR[6] * currentR[3] + targetR[7] * currentR[4] + targetR[8] * currentR[5],
    targetR[6] * currentR[6] + targetR[7] * currentR[7] + targetR[8] * currentR[8],
  ];

  const q = mat3ToQuaternion(rErr); // canonicalized w >= 0
  const vNorm = Math.hypot(q.x, q.y, q.z);

  if (vNorm < 1e-10) {
    // Small-angle exact first-order limit: theta/vNorm -> 2/w -> 2
    return [2 * q.x, 2 * q.y, 2 * q.z];
  }

  const angle = 2 * Math.atan2(vNorm, q.w);
  const scale = angle / vNorm;
  return [q.x * scale, q.y * scale, q.z * scale];
}

/** Geodesic rotation angle distance in radians between two rotation matrices. */
export function rotationAngleRad(targetR: Mat3, currentR: Mat3): number {
  const err = rotationErrorVector(targetR, currentR);
  return Math.hypot(err[0], err[1], err[2]);
}

/**
 * Computes full Standard DH Forward Kinematics for a 6-DOF serial manipulator.
 */
export function computeFK(joints: Vec6, config: RobotConfig): FKResult {
  const frames: Mat4[] = [mat4Identity()];
  const jointPositions: Vec3[] = [[0, 0, 0]];
  let current = frames[0];

  for (let i = 0; i < 6; i++) {
    const j = config.joints[i];
    const Ai = dhMatrix(joints[i] + j.thetaOffsetDeg, j.alphaDeg, j.aMm, j.dMm);
    current = mat4Multiply(current, Ai);
    frames.push(current);
    jointPositions.push([current[3], current[7], current[11]]);
  }

  const flangeTransform = current;
  const [tx, ty, tz] = config.tcpOffset;
  const tcpTransform =
    tx !== 0 || ty !== 0 || tz !== 0
      ? mat4Multiply(flangeTransform, mat4FromTranslation(config.tcpOffset))
      : flangeTransform;

  const position: Vec3 = [tcpTransform[3], tcpTransform[7], tcpTransform[11]];
  const eulerZYX = mat4ToEulerZYX(tcpTransform);
  const quaternion = mat4ToQuaternion(tcpTransform);
  const stepCounts: Vec6 = [
    Math.round(joints[0] * config.joints[0].stepsPerDeg),
    Math.round(joints[1] * config.joints[1].stepsPerDeg),
    Math.round(joints[2] * config.joints[2].stepsPerDeg),
    Math.round(joints[3] * config.joints[3].stepsPerDeg),
    Math.round(joints[4] * config.joints[4].stepsPerDeg),
    Math.round(joints[5] * config.joints[5].stepsPerDeg),
  ];

  return {
    frames,
    jointPositions,
    flangeTransform,
    tcpTransform,
    position,
    eulerZYX,
    quaternion,
    stepCounts,
  };
}

/** Export alias for computeFK. */
export const forwardKinematics = computeFK;
