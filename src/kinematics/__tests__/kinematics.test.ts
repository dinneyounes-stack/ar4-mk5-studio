import { describe, expect, it } from 'vitest';
import {
  AR4_MK5_DEFAULT_CONFIG,
  AR4_PRESET_POSES,
  DEFAULT_SAFETY_SETTINGS,
  EOAT_CATALOG,
  TELEOP_DEFAULTS,
  WORKCELL_FIXTURES,
  WORKPIECE_TEMPLATES,
  canGraspObject,
  clampJointsToFloor,
  cloneConfig,
  computeFK,
  computeJacobian,
  computeTeleopCartesianStep,
  computeTeleopClickApproachStep,
  computeTeleopJointStep,
  eulerZYXToMat3,
  eulerZYXToQuaternion,
  evaluateCollisions,
  forwardKinematics,
  getSafeFloorTargetZ,
  getTeleopGraspFeedback,
  mat4ExtractRotation,
  mat4InverseRigid,
  mat4Multiply,
  mat4ToEulerZYX,
  planTrajectory,
  quaternionToMat3,
  quinticSmoothstep,
  rotationAngleRad,
  rotationErrorVector,
  sampleTrajectoryAtTime,
  slerpQuaternion,
  solveIK,
  type EOATType,
  type Mat3,
  type SafetySettings,
  type Vec6,
  type Waypoint,
  type WorkpieceKind,
  type WorkpieceObject,
} from '../index';
import { useRobotStore } from '../../store/useRobotStore';

const DEG2RAD = Math.PI / 180;
const RAD2DEG = 180 / Math.PI;

function createSeededRand(seed: number): () => number {
  let state = seed >>> 0;
  return () => {
    state = (state + 0x6d2b79f5) >>> 0;
    let t = Math.imul(state ^ (state >>> 15), 1 | state);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

describe('Test 1: Standard DH Forward Kinematics & Rigid Transform Utilities', () => {
  it('matches exact Excel Home Pose [0, 0, 0, 0, 90, 0] within 0.01 mm', () => {
    const fk = computeFK([0, 0, 0, 0, 90, 0], AR4_MK5_DEFAULT_CONFIG);

    expect(fk.position[0]).toBeCloseTo(286.83, 2);
    expect(fk.position[1]).toBeCloseTo(0.0, 2);
    expect(fk.position[2]).toBeCloseTo(433.77, 2);

    // Rotation matrix is diag(-1, 1, -1) -> tool axis Z6 = [0, 0, -1]
    const R = mat4ExtractRotation(fk.flangeTransform);
    expect(R[0]).toBeCloseTo(-1, 6);
    expect(R[4]).toBeCloseTo(1, 6);
    expect(R[8]).toBeCloseTo(-1, 6);
    expect(fk.flangeTransform[2]).toBeCloseTo(0, 6);
    expect(fk.flangeTransform[6]).toBeCloseTo(0, 6);
    expect(fk.flangeTransform[10]).toBeCloseTo(-1, 6);

    // ZYX Euler matches Excel (180, 0, 180)
    expect(Math.abs(fk.eulerZYX.rz)).toBeCloseTo(180, 4);
    expect(fk.eulerZYX.ry).toBeCloseTo(0, 4);
    expect(Math.abs(fk.eulerZYX.rx)).toBeCloseTo(180, 4);

    // Alias check
    expect(forwardKinematics).toBe(computeFK);
  });

  it('matches exact CAD Zero Pose [0, 0, 0, 0, 0, 0] within 0.01 mm', () => {
    const fk = computeFK([0, 0, 0, 0, 0, 0], AR4_MK5_DEFAULT_CONFIG);

    expect(fk.position[0]).toBeCloseTo(327.83, 2);
    expect(fk.position[1]).toBeCloseTo(0.0, 2);
    expect(fk.position[2]).toBeCloseTo(474.77, 2);

    // Tool axis Z6 = [+1, 0, 0]
    expect(fk.flangeTransform[2]).toBeCloseTo(1, 6);
    expect(fk.flangeTransform[6]).toBeCloseTo(0, 6);
    expect(fk.flangeTransform[10]).toBeCloseTo(0, 6);

    // ZYX Euler = (0, 90, 0)
    expect(fk.eulerZYX.rz).toBeCloseTo(0, 4);
    expect(fk.eulerZYX.ry).toBeCloseTo(90, 4);
    expect(fk.eulerZYX.rx).toBeCloseTo(0, 4);
  });

  it('matches Candle and Ready preset reference poses within 0.01 mm', () => {
    const candle = computeFK(AR4_PRESET_POSES.candle.joints, AR4_MK5_DEFAULT_CONFIG);
    expect(candle.position[0]).toBeCloseTo(68.8, 2);
    expect(candle.position[1]).toBeCloseTo(0.0, 2);
    expect(candle.position[2]).toBeCloseTo(738.36, 2);

    const ready = computeFK(AR4_PRESET_POSES.ready.joints, AR4_MK5_DEFAULT_CONFIG);
    expect(ready.position[0]).toBeCloseTo(378.95, 2);
    expect(ready.position[1]).toBeCloseTo(0.0, 2);
    expect(ready.position[2]).toBeCloseTo(445.25, 2);
    expect(Math.abs(ready.eulerZYX.rz)).toBeCloseTo(180, 3);
    expect(ready.eulerZYX.ry).toBeCloseTo(20, 3);
    expect(Math.abs(ready.eulerZYX.rx)).toBeCloseTo(180, 3);
  });

  it('transforms custom TCP offset accurately in Frame 6', () => {
    const cfg = cloneConfig(AR4_MK5_DEFAULT_CONFIG);
    cfg.tcpOffset = [0, 0, 50];

    const homeTcp = computeFK([0, 0, 0, 0, 90, 0], cfg);
    expect(homeTcp.position[0]).toBeCloseTo(286.83, 2);
    expect(homeTcp.position[1]).toBeCloseTo(0.0, 2);
    expect(homeTcp.position[2]).toBeCloseTo(383.77, 2); // -50 mm along world -Z

    const zeroTcp = computeFK([0, 0, 0, 0, 0, 0], cfg);
    expect(zeroTcp.position[0]).toBeCloseTo(377.83, 2); // +50 mm along world +X
    expect(zeroTcp.position[1]).toBeCloseTo(0.0, 2);
    expect(zeroTcp.position[2]).toBeCloseTo(474.77, 2);
  });

  it('verifies mat4InverseRigid, Euler/Quaternion conversions, and SO(3) log map at 0 and pi', () => {
    const fk = computeFK([32, 18, -25, 40, 62, -75], AR4_MK5_DEFAULT_CONFIG);
    const inv = mat4InverseRigid(fk.tcpTransform);
    const prod = mat4Multiply(inv, fk.tcpTransform);
    for (let r = 0; r < 4; r++) {
      for (let c = 0; c < 4; c++) {
        expect(prod[r * 4 + c]).toBeCloseTo(r === c ? 1 : 0, 10);
      }
    }

    // Gimbal lock round-trip (ry = +/- 90 deg)
    const rPos90 = eulerZYXToMat3({ rz: 35, ry: 90, rx: -20 });
    const ePos90 = mat4ToEulerZYX([
      rPos90[0], rPos90[1], rPos90[2], 0,
      rPos90[3], rPos90[4], rPos90[5], 0,
      rPos90[6], rPos90[7], rPos90[8], 0,
      0, 0, 0, 1,
    ]);
    expect(rotationAngleRad(rPos90, eulerZYXToMat3(ePos90))).toBeLessThan(1e-10);

    // SO(3) logarithm map near 0 and at exact pi (180 deg) — zero NaNs!
    const I: Mat3 = [1, 0, 0, 0, 1, 0, 0, 0, 1];
    const errZero = rotationErrorVector(I, I);
    expect(Math.hypot(...errZero)).toBeLessThan(1e-12);

    const rotPiZ: Mat3 = [-1, 0, 0, 0, -1, 0, 0, 0, 1];
    const errPi = rotationErrorVector(rotPiZ, I);
    expect(errPi.every(Number.isFinite)).toBe(true);
    expect(Math.hypot(...errPi)).toBeCloseTo(Math.PI, 10);
    expect(Math.abs(errPi[2])).toBeCloseTo(Math.PI, 10);

    // SLERP antipodal hemisphere alignment
    const qA = fk.quaternion;
    const qNegA = { w: -qA.w, x: -qA.x, y: -qA.y, z: -qA.z };
    const qMid = slerpQuaternion(qA, qNegA, 0.5);
    expect(rotationAngleRad(quaternionToMat3(qA), quaternionToMat3(qMid))).toBeLessThan(1e-10);
  });
});

describe('Test 2: FK -> IK -> FK Round-Trip & Unreachability', () => {
  it('converges across 20 deterministic random valid AR4-MK5 poses from Home seed (< 0.1 mm, < 0.1 deg)', () => {
    const rand = createSeededRand(202505);
    const homeSeed: Vec6 = [...AR4_PRESET_POSES.home.joints] as Vec6;
    let worstPosErr = 0;
    let worstRotErrDeg = 0;

    for (let i = 0; i < 20; i++) {
      // Sample valid joint angles across full workspace (staying 2 deg inside hard stops)
      const trueJoints: Vec6 = AR4_MK5_DEFAULT_CONFIG.joints.map((j) => {
        const lo = j.minDeg + 2;
        const hi = j.maxDeg - 2;
        return lo + rand() * (hi - lo);
      }) as Vec6;

      const targetFk = computeFK(trueJoints, AR4_MK5_DEFAULT_CONFIG);
      const ik = solveIK(
        {
          position: targetFk.position,
          eulerZYX: targetFk.eulerZYX,
          quaternion: targetFk.quaternion,
        },
        homeSeed,
        AR4_MK5_DEFAULT_CONFIG
      );

      expect(ik.converged).toBe(true);
      expect(ik.status === 'converged' || ik.status === 'near_limit').toBe(true);

      // Verify strict joint limit compliance
      for (let j = 0; j < 6; j++) {
        const lim = AR4_MK5_DEFAULT_CONFIG.joints[j];
        expect(Number.isFinite(ik.joints[j])).toBe(true);
        expect(ik.joints[j]).toBeGreaterThanOrEqual(lim.minDeg - 1e-9);
        expect(ik.joints[j]).toBeLessThanOrEqual(lim.maxDeg + 1e-9);
      }

      // Independently re-verify with FK
      const checkFk = computeFK(ik.joints, AR4_MK5_DEFAULT_CONFIG);
      const posErr = Math.hypot(
        checkFk.position[0] - targetFk.position[0],
        checkFk.position[1] - targetFk.position[1],
        checkFk.position[2] - targetFk.position[2]
      );
      const rotErrDeg =
        rotationAngleRad(
          mat4ExtractRotation(targetFk.tcpTransform),
          mat4ExtractRotation(checkFk.tcpTransform)
        ) * RAD2DEG;

      worstPosErr = Math.max(worstPosErr, posErr);
      worstRotErrDeg = Math.max(worstRotErrDeg, rotErrDeg);

      expect(posErr).toBeLessThan(0.1);
      expect(rotErrDeg).toBeLessThan(0.1);
    }

    expect(worstPosErr).toBeLessThan(0.1);
    expect(worstRotErrDeg).toBeLessThan(0.1);
  });

  it('converges accurately from Euler-only IKTarget and with custom TCP offset', () => {
    const cfg = cloneConfig(AR4_MK5_DEFAULT_CONFIG);
    cfg.tcpOffset = [12, -8, 65];

    const targetFk = computeFK([45, 25, -30, -50, 65, 80], cfg);
    const ik = solveIK(
      { position: targetFk.position, eulerZYX: targetFk.eulerZYX },
      AR4_PRESET_POSES.home.joints,
      cfg
    );

    expect(ik.converged).toBe(true);
    expect(ik.positionErrorMm).toBeLessThan(0.1);
    expect(ik.orientationErrorDeg).toBeLessThan(0.1);
  });

  it('cleanly reports unreachable for out-of-envelope target [1500, 0, 500]', () => {
    const ik = solveIK(
      {
        position: [1500, 0, 500],
        eulerZYX: { rz: 180, ry: 0, rx: 180 },
      },
      AR4_PRESET_POSES.home.joints,
      AR4_MK5_DEFAULT_CONFIG
    );

    expect(ik.status).toBe('unreachable');
    expect(ik.converged).toBe(false);
    expect(ik.positionErrorMm).toBeGreaterThan(500);
    expect(ik.joints.every(Number.isFinite)).toBe(true);
  });

  it('flags status near_limit when solution approaches mechanical travel limits', () => {
    const nearLimitPose: Vec6 = [0, 10, -88.5, 0, 60, 0];
    const fk = computeFK(nearLimitPose, AR4_MK5_DEFAULT_CONFIG);
    const ik = solveIK(
      { position: fk.position, eulerZYX: fk.eulerZYX, quaternion: fk.quaternion },
      nearLimitPose,
      AR4_MK5_DEFAULT_CONFIG
    );

    expect(ik.converged).toBe(true);
    expect(ik.status).toBe('near_limit');
    expect(ik.nearLimitJoints).toContain(3);
  });
});

describe('Test 3: Analytical 6x6 Geometric Jacobian vs Central Finite Differences', () => {
  const testCases: Array<{ name: string; joints: Vec6; tcpOffset?: [number, number, number] }> = [
    { name: 'Home Pose', joints: [0, 0, 0, 0, 90, 0] },
    { name: 'Ready Pose', joints: [0, 15, -20, 0, 75, 0] },
    { name: 'General 3D Pose', joints: [42, 28, -35, -60, 48, 110] },
    { name: 'Custom TCP Offset Pose', joints: [-75, 35, -12, 95, -55, -40], tcpOffset: [15, -25, 80] },
  ];

  for (const tc of testCases) {
    it(`matches central finite-difference Jacobian to < 1e-4 on all 36 entries (${tc.name})`, () => {
      const cfg = cloneConfig(AR4_MK5_DEFAULT_CONFIG);
      if (tc.tcpOffset) cfg.tcpOffset = tc.tcpOffset;

      const jac = computeJacobian(tc.joints, cfg);
      const hRad = 1e-6;
      const hDeg = hRad * RAD2DEG;
      let maxEntryErr = 0;

      for (let col = 0; col < 6; col++) {
        const qPlus = [...tc.joints] as Vec6;
        const qMinus = [...tc.joints] as Vec6;
        qPlus[col] += hDeg;
        qMinus[col] -= hDeg;

        const fkPlus = computeFK(qPlus, cfg);
        const fkMinus = computeFK(qMinus, cfg);

        // Linear velocity finite difference (mm/rad)
        const numLin = [
          (fkPlus.position[0] - fkMinus.position[0]) / (2 * hRad),
          (fkPlus.position[1] - fkMinus.position[1]) / (2 * hRad),
          (fkPlus.position[2] - fkMinus.position[2]) / (2 * hRad),
        ];

        // Angular velocity finite difference via SO(3) log map: log(R+ * R-^T) / (2h) (rad/rad)
        const rotDiff = rotationErrorVector(
          mat4ExtractRotation(fkPlus.tcpTransform),
          mat4ExtractRotation(fkMinus.tcpTransform)
        );
        const numAng = [rotDiff[0] / (2 * hRad), rotDiff[1] / (2 * hRad), rotDiff[2] / (2 * hRad)];

        for (let r = 0; r < 3; r++) {
          const linErr = Math.abs(jac.matrix[r][col] - numLin[r]);
          const angErr = Math.abs(jac.matrix[r + 3][col] - numAng[r]);
          maxEntryErr = Math.max(maxEntryErr, linErr, angErr);
          expect(linErr).toBeLessThan(1e-4);
          expect(angErr).toBeLessThan(1e-4);
        }
      }

      // Check singular values properties
      expect(jac.singularValues).toHaveLength(6);
      for (let i = 0; i < 5; i++) {
        expect(jac.singularValues[i]).toBeGreaterThanOrEqual(jac.singularValues[i + 1] - 1e-12);
      }
      const prodSigma = jac.singularValues.reduce((acc, s) => acc * s, 1);
      expect(jac.manipulability).toBeCloseTo(prodSigma, 10);
      expect(maxEntryErr).toBeLessThan(1e-4);
    });
  }
});

describe('Test 4: Manipulability & Singularity Detection (Wrist, Elbow, Shoulder)', () => {
  it('detects wrist singularity at CAD Zero [0,0,0,0,0,0] and [20,20,-15,0,0,0]', () => {
    const wristPoses: Vec6[] = [
      [0, 0, 0, 0, 0, 0],
      [20, 20, -15, 0, 0, 0],
    ];

    for (const q of wristPoses) {
      const jac = computeJacobian(q, AR4_MK5_DEFAULT_CONFIG);
      expect(jac.manipulability).toBeLessThan(1e-4);
      expect(jac.normalizedManipulability).toBeLessThan(1e-4);
      expect(jac.conditionNumber).toBeGreaterThan(1e4);
      expect(jac.singularities.wrist).toBe(true);
      expect(jac.singularities.any).toBe(true);
      expect(jac.singularities.affectedJoints).toEqual(expect.arrayContaining([4, 5, 6]));
      expect(jac.singularities.warnings.length).toBeGreaterThan(0);
    }
  });

  it('reports high manipulability and zero singularities at Home Pose [0,0,0,0,90,0]', () => {
    const jac = computeJacobian([0, 0, 0, 0, 90, 0], AR4_MK5_DEFAULT_CONFIG);
    expect(jac.manipulability).toBeGreaterThan(0.8);
    expect(jac.normalizedManipulability).toBeGreaterThanOrEqual(0.4);
    expect(jac.normalizedManipulability).toBeLessThanOrEqual(0.85);
    expect(jac.conditionNumber).toBeLessThan(20);
    expect(jac.singularities.any).toBe(false);
    expect(jac.singularities.wrist).toBe(false);
    expect(jac.singularities.elbow).toBe(false);
    expect(jac.singularities.shoulder).toBe(false);
    expect(jac.singularities.affectedJoints).toEqual([]);
  });

  it('detects elbow singularity near full extension (q3 = -88 deg)', () => {
    const jac = computeJacobian([0, 10, -88, 0, 60, 0], AR4_MK5_DEFAULT_CONFIG);
    expect(jac.singularities.elbow).toBe(true);
    expect(jac.singularities.any).toBe(true);
    expect(jac.singularities.affectedJoints).toEqual(expect.arrayContaining([2, 3]));
    expect(jac.normalizedManipulability).toBeLessThan(0.1);
  });

  it('detects shoulder singularity when wrist center passes over J1 vertical axis', () => {
    // At q2 = -20 deg, q3 = -60 deg: p4 radial distance from J1 Z-axis is ~1.5 mm (< 25 mm)
    const jac = computeJacobian([0, -20, -60, 0, 60, 0], AR4_MK5_DEFAULT_CONFIG);
    expect(jac.singularities.shoulder).toBe(true);
    expect(jac.singularities.elbow).toBe(false);
    expect(jac.singularities.wrist).toBe(false);
    expect(jac.singularities.any).toBe(true);
    expect(jac.singularities.affectedJoints).toEqual(expect.arrayContaining([1, 2]));
  });
});

describe('Test 5: Trajectory Planner (Joint Quintic & Cartesian Linear + SLERP)', () => {
  it('plans smooth quintic minimum-jerk joint-space trajectories hitting exact waypoints', () => {
    expect(quinticSmoothstep(0)).toBe(0);
    expect(quinticSmoothstep(0.5)).toBeCloseTo(0.5, 10);
    expect(quinticSmoothstep(1)).toBe(1);

    const waypoints: Waypoint[] = [
      { id: 'w1', name: 'Home', joints: [0, 0, 0, 0, 90, 0], durationSec: 0 },
      { id: 'w2', name: 'Pick', joints: [35, 22, -18, 0, 86, 35], durationSec: 2.0 },
      { id: 'w3', name: 'Place', joints: [-40, 28, -10, 0, 72, -40], durationSec: 2.0 },
    ];

    const traj = planTrajectory(waypoints, 'joint', AR4_MK5_DEFAULT_CONFIG, 30);
    expect(traj.totalDurationSec).toBeCloseTo(4.0, 6);
    expect(traj.hasUnreachable).toBe(false);
    expect(traj.samples.length).toBeGreaterThan(100);

    // Strictly monotonic timestamps
    for (let i = 1; i < traj.samples.length; i++) {
      expect(traj.samples[i].timeSec).toBeGreaterThan(traj.samples[i - 1].timeSec);
    }

    // Exact boundary values
    const first = traj.samples[0];
    const last = traj.samples[traj.samples.length - 1];
    for (let j = 0; j < 6; j++) {
      expect(first.joints[j]).toBeCloseTo(waypoints[0].joints[j], 6);
      expect(last.joints[j]).toBeCloseTo(waypoints[2].joints[j], 6);
    }

    // Smooth arbitrary time sampling with SLERP
    const mid = sampleTrajectoryAtTime(traj, 1.0);
    expect(mid).not.toBeNull();
    expect(mid!.joints[0]).toBeCloseTo(17.5, 3);
    expect(Math.hypot(mid!.quaternion.w, mid!.quaternion.x, mid!.quaternion.y, mid!.quaternion.z)).toBeCloseTo(1, 6);
  });

  it('plans straight-line Cartesian trajectories with quaternion SLERP and flags unreachable paths', () => {
    const startQ: Vec6 = [0, 15, -20, 0, 75, 0];
    const endQ: Vec6 = [25, 25, -10, -10, 65, 20];
    const fkStart = computeFK(startQ, AR4_MK5_DEFAULT_CONFIG);
    const fkEnd = computeFK(endQ, AR4_MK5_DEFAULT_CONFIG);

    const reachableWaypoints: Waypoint[] = [
      { id: 'c1', name: 'Start', joints: startQ, durationSec: 0 },
      { id: 'c2', name: 'End', joints: endQ, durationSec: 1.5 },
    ];

    const traj = planTrajectory(reachableWaypoints, 'cartesian', AR4_MK5_DEFAULT_CONFIG, 20);
    expect(traj.hasUnreachable).toBe(false);
    expect(traj.samples.every((s) => s.reachable)).toBe(true);

    // Verify every sample lies tightly on the Cartesian straight line between fkStart and fkEnd
    const lineVec = [
      fkEnd.position[0] - fkStart.position[0],
      fkEnd.position[1] - fkStart.position[1],
      fkEnd.position[2] - fkStart.position[2],
    ];
    const lineLen = Math.hypot(lineVec[0], lineVec[1], lineVec[2]);
    for (const s of traj.samples) {
      const rel = [
        s.position[0] - fkStart.position[0],
        s.position[1] - fkStart.position[1],
        s.position[2] - fkStart.position[2],
      ];
      const cx = rel[1] * lineVec[2] - rel[2] * lineVec[1];
      const cy = rel[2] * lineVec[0] - rel[0] * lineVec[2];
      const cz = rel[0] * lineVec[1] - rel[1] * lineVec[0];
      const perpDistMm = Math.hypot(cx, cy, cz) / lineLen;
      expect(perpDistMm).toBeLessThan(0.5);
    }

    // Verify smooth SLERP interpolation via sampleTrajectoryAtTime
    const interp = sampleTrajectoryAtTime(traj, 0.75);
    expect(interp).not.toBeNull();
    expect(interp!.reachable).toBe(true);
    expect(interp!.position[0]).toBeCloseTo((fkStart.position[0] + fkEnd.position[0]) * 0.5, 1);

    // Unreachable Cartesian chord: connecting opposite low-Z extended poses passes through base inner deadzone
    const unreachableWaypoints: Waypoint[] = [
      { id: 'u1', name: 'Low Front', joints: [0, 88, -60, 0, 0, 0], durationSec: 0 },
      { id: 'u2', name: 'Low Back', joints: [170, 88, -60, 0, 0, 0], durationSec: 1.0 },
    ];
    const unreachTraj = planTrajectory(unreachableWaypoints, 'cartesian', AR4_MK5_DEFAULT_CONFIG, 12);
    expect(unreachTraj.hasUnreachable).toBe(true);
    expect(unreachTraj.samples.some((s) => !s.reachable)).toBe(true);
    expect(unreachTraj.samples.every((s) => s.joints.every(Number.isFinite))).toBe(true);
  });
});

function makeTestWorkpiece(
  kind: WorkpieceKind,
  position: [number, number, number],
  overrides?: Partial<WorkpieceObject>
): WorkpieceObject {
  const tpl = WORKPIECE_TEMPLATES[kind];
  return {
    id: `test-${kind}`,
    name: tpl.label.split(' (')[0],
    kind,
    dimensionsMm: [...tpl.dimensionsMm],
    radiusMm: tpl.radiusMm,
    heightMm: tpl.heightMm,
    ferrous: tpl.ferrous,
    color: tpl.color,
    position,
    quaternion: { w: 1, x: 0, y: 0, z: 0 },
    velocityZ: 0,
    isFalling: false,
    attachedToTcp: false,
    attachOffsetLocal: [0, 0, 0],
    attachQuatLocal: { w: 1, x: 0, y: 0, z: 0 },
    placedInTarget: false,
    ...overrides,
  };
}

describe('Test 6: Floor Limit Regression & Multi-Point Clearance Clamping', () => {
  it('flags floor violation on regression pose [0, 90, 32.5, 45.6, 62, 34.5] and clamps strictly >= 0 for Bare Flange & Gripper', () => {
    const regressionPose: Vec6 = [0, 90, 32.5, 45.6, 62, 34.5];
    const safety: SafetySettings = { ...DEFAULT_SAFETY_SETTINGS };

    // 1. Bare Flange dips below Z = 0 (~ -20.62 mm at flange TCP)
    const bareCfg = cloneConfig(AR4_MK5_DEFAULT_CONFIG);
    bareCfg.tcpOffset = [...EOAT_CATALOG.none.tcpOffset];
    const fkBare = computeFK(regressionPose, bareCfg);
    expect(fkBare.position[2]).toBeCloseTo(-20.62, 1);

    const colBare = evaluateCollisions(regressionPose, bareCfg, safety, 'none', null, fkBare);
    expect(colBare.floor.violated).toBe(true);
    expect(colBare.floor.minZMm).toBeLessThan(0);

    // Clamp from Home -> regression pose (Bare Flange)
    const clampedBare = clampJointsToFloor(
      AR4_PRESET_POSES.home.joints,
      regressionPose,
      bareCfg,
      safety,
      'none'
    );
    expect(clampedBare.clamped).toBe(true);
    expect(clampedBare.collision.floor.violated).toBe(false);
    expect(clampedBare.collision.floor.minZMm).toBeGreaterThanOrEqual(
      safety.floorZMm + safety.floorMarginMm - 1e-2
    );
    const fkClampedBare = computeFK(clampedBare.joints, bareCfg);
    expect(fkClampedBare.position[2]).toBeGreaterThanOrEqual(0);
    for (let i = 1; i < fkClampedBare.jointPositions.length; i++) {
      expect(fkClampedBare.jointPositions[i][2]).toBeGreaterThanOrEqual(0);
    }

    // 2. Parallel Gripper (80 mm TCP, 92 mm jaw fingertips) — test BOTH from Home and when prevJoints also violates!
    const gripCfg = cloneConfig(AR4_MK5_DEFAULT_CONFIG);
    gripCfg.tcpOffset = [...EOAT_CATALOG.gripper.tcpOffset];
    const colGrip = evaluateCollisions(regressionPose, gripCfg, safety, 'gripper');
    expect(colGrip.floor.violated).toBe(true);
    expect(colGrip.floor.minZMm).toBeLessThan(-20);

    const clampedFromHome = clampJointsToFloor(
      AR4_PRESET_POSES.home.joints,
      regressionPose,
      gripCfg,
      safety,
      'gripper'
    );
    expect(clampedFromHome.clamped).toBe(true);
    expect(clampedFromHome.collision.floor.violated).toBe(false);
    expect(clampedFromHome.collision.floor.minZMm).toBeGreaterThanOrEqual(0);

    // Both prev and target violate (e.g., Floor Limit toggled ON while below floor) -> preserves J1/J4/J6 while lifting pitch!
    const clampedSelfLift = clampJointsToFloor(
      regressionPose,
      regressionPose,
      gripCfg,
      safety,
      'gripper'
    );
    expect(clampedSelfLift.clamped).toBe(true);
    expect(clampedSelfLift.collision.floor.violated).toBe(false);
    expect(clampedSelfLift.collision.floor.minZMm).toBeGreaterThanOrEqual(
      safety.floorZMm + safety.floorMarginMm - 1e-2
    );
    expect(clampedSelfLift.joints[0]).toBeCloseTo(regressionPose[0], 4);
    expect(clampedSelfLift.joints[3]).toBeCloseTo(regressionPose[3], 4);
    expect(clampedSelfLift.joints[5]).toBeCloseTo(regressionPose[5], 4);

    // Disabling floorLimitEnabled passes target through unclamped
    const unclamped = clampJointsToFloor(
      AR4_PRESET_POSES.home.joints,
      regressionPose,
      bareCfg,
      { ...safety, floorLimitEnabled: false },
      'none'
    );
    expect(unclamped.clamped).toBe(false);
    expect(unclamped.joints[1]).toBeCloseTo(regressionPose[1], 6);
  });

  it('catches sideways-rolled gripper jaw poke-through and rotated held-cube corner floor clips', () => {
    const gripCfg = cloneConfig(AR4_MK5_DEFAULT_CONFIG);
    gripCfg.tcpOffset = [...EOAT_CATALOG.gripper.tcpOffset];
    const safety: SafetySettings = { ...DEFAULT_SAFETY_SETTINGS, floorMarginMm: 2 };

    // Position gripper horizontally (tool +Z_6 along +X_world) with jaw slide axis Y_6 rolled vertically (+Z_world)
    // Tool tip center is at Z = 25 mm (> 2 mm), so without jaw fingertip probes a naive center check would miss it,
    // while the lower jaw at Z = 25 - 29 = -4 mm pokes below Z = 0!
    const ikSideways = solveIK(
      { position: [380, 0, 25], eulerZYX: { rz: 0, ry: 90, rx: 90 } },
      AR4_PRESET_POSES.home.joints,
      gripCfg
    );
    expect(ikSideways.converged).toBe(true);
    const colSideways = evaluateCollisions(ikSideways.joints, gripCfg, safety, 'gripper');
    expect(colSideways.floor.violated).toBe(true);
    expect(colSideways.floor.minZMm).toBeLessThan(0);

    // Held 40x40x40 mm Steel Cube rotated 45 deg about X at TCP Z = 25 mm:
    // Upright half-height is 20 mm (bottom Z = 5 mm >= 2 mm),
    // but rotated 45 deg diagonal half-height is 20*sqrt(2) = 28.28 mm -> lowest corner Z = -3.28 mm (< 0)!
    const ikDown = solveIK(
      { position: [300, 0, 25], eulerZYX: { rz: 180, ry: 0, rx: 180 } },
      AR4_PRESET_POSES.home.joints,
      gripCfg
    );
    expect(ikDown.converged).toBe(true);
    const uprightCube = makeTestWorkpiece('steel_cube', [300, 0, 25], {
      attachedToTcp: true,
      attachOffsetLocal: [0, 0, 0],
      attachQuatLocal: { w: 1, x: 0, y: 0, z: 0 },
    });
    const colUpright = evaluateCollisions(ikDown.joints, gripCfg, safety, 'gripper', uprightCube);
    expect(colUpright.floor.violated).toBe(false);
    expect(colUpright.floor.minZMm).toBeCloseTo(5.0, 1);

    const tiltedCube = makeTestWorkpiece('steel_cube', [300, 0, 25], {
      attachedToTcp: true,
      attachOffsetLocal: [0, 0, 0],
      attachQuatLocal: eulerZYXToQuaternion({ rz: 0, ry: 0, rx: 45 }),
    });
    const colTilted = evaluateCollisions(ikDown.joints, gripCfg, safety, 'gripper', tiltedCube);
    expect(colTilted.floor.violated).toBe(true);
    expect(colTilted.floor.minZMm).toBeCloseTo(25 - 20 * Math.SQRT2, 1);
  });
});

describe('Test 7: Floor-Constrained DLS IK Across All Workcell Slots & Tools', () => {
  it('converges floor-safely (< 0.05 mm, < 0.05 deg) for all 6 workcell slots (P1-P3, D1-D3) across Gripper, Suction, and Magnet', () => {
    const tools: EOATType[] = ['gripper', 'suction', 'magnet'];
    const allSlots = [...WORKCELL_FIXTURES[0].slots, ...WORKCELL_FIXTURES[1].slots];
    const safety: SafetySettings = { ...DEFAULT_SAFETY_SETTINGS };

    let totalSolved = 0;
    for (const tool of tools) {
      const cfg = cloneConfig(AR4_MK5_DEFAULT_CONFIG);
      cfg.tcpOffset = [...EOAT_CATALOG[tool].tcpOffset];
      const partHeight = WORKPIECE_TEMPLATES.steel_cube.heightMm;

      for (const slot of allSlots) {
        const zGrasp =
          tool === 'gripper'
            ? slot.padHeightMm + partHeight * 0.5
            : slot.padHeightMm + partHeight;
        const zApproach = slot.padHeightMm + partHeight + 70;

        for (const zTarget of [zApproach, zGrasp]) {
          const ik = solveIK(
            {
              position: [slot.position[0], slot.position[1], zTarget],
              eulerZYX: { rz: 180, ry: 0, rx: 180 },
            },
            AR4_PRESET_POSES.home.joints,
            cfg,
            { safety, eoatType: tool }
          );

          expect(ik.converged).toBe(true);
          expect(ik.positionErrorMm).toBeLessThan(0.05);
          expect(ik.orientationErrorDeg).toBeLessThan(0.05);

          const col = evaluateCollisions(ik.joints, cfg, safety, tool);
          expect(col.floor.violated).toBe(false);
          expect(col.floor.minZMm).toBeGreaterThanOrEqual(safety.floorZMm + safety.floorMarginMm - 1e-2);
          totalSolved++;
        }
      }
    }

    expect(totalSolved).toBe(36);
  });

  it('refuses to converge below the worktable floor when floorLimitEnabled is true', () => {
    const gripCfg = cloneConfig(AR4_MK5_DEFAULT_CONFIG);
    gripCfg.tcpOffset = [...EOAT_CATALOG.gripper.tcpOffset];
    const safety: SafetySettings = { ...DEFAULT_SAFETY_SETTINGS };

    // Target TCP Z = -20 mm is strictly below Z = 0
    const ikBelow = solveIK(
      { position: [300, 0, -20], eulerZYX: { rz: 180, ry: 0, rx: 180 } },
      AR4_PRESET_POSES.home.joints,
      gripCfg,
      { safety, eoatType: 'gripper' }
    );
    expect(ikBelow.converged).toBe(false);
    expect(ikBelow.status).toBe('unreachable');
    expect(evaluateCollisions(ikBelow.joints, gripCfg, safety, 'gripper').floor.violated).toBe(false);

    // Target TCP Z = 8 mm with Gripper (jaw tips extend 12 mm below TCP -> Z = -4 mm < 2 mm!)
    const minSafeZ = getSafeFloorTargetZ('gripper', safety);
    expect(minSafeZ).toBe(14); // 0 + 2 + (92 - 80) = 14 mm
    const ikJawClip = solveIK(
      { position: [300, 0, 8], eulerZYX: { rz: 180, ry: 0, rx: 180 } },
      AR4_PRESET_POSES.home.joints,
      gripCfg,
      { safety, eoatType: 'gripper' }
    );
    expect(ikJawClip.converged).toBe(false);
    expect(ikJawClip.status).toBe('unreachable');
  });
});

describe('Test 8: Capsule Self-Collision Detection', () => {
  it('reports zero self-collisions on Home, CAD Zero, Candle, Ready, and Pick/Place poses', () => {
    const gripCfg = cloneConfig(AR4_MK5_DEFAULT_CONFIG);
    gripCfg.tcpOffset = [...EOAT_CATALOG.gripper.tcpOffset];
    const safety: SafetySettings = { ...DEFAULT_SAFETY_SETTINGS };

    const safePoses: Vec6[] = [
      AR4_PRESET_POSES.home.joints,
      AR4_PRESET_POSES.zero.joints,
      AR4_PRESET_POSES.candle.joints,
      AR4_PRESET_POSES.ready.joints,
    ];

    for (const q of safePoses) {
      const col = evaluateCollisions(q, gripCfg, safety, 'gripper');
      expect(col.selfCollision).toBe(false);
      expect(col.selfCollisionPairs).toHaveLength(0);
    }

    // Verify all 6 Pick & Place grasp poses are free of self-collision
    for (const zone of WORKCELL_FIXTURES) {
      for (const slot of zone.slots) {
        const ik = solveIK(
          { position: [slot.position[0], slot.position[1], slot.padHeightMm + 20], eulerZYX: { rz: 180, ry: 0, rx: 180 } },
          AR4_PRESET_POSES.home.joints,
          gripCfg,
          { safety, eoatType: 'gripper' }
        );
        const col = evaluateCollisions(ik.joints, gripCfg, safety, 'gripper');
        expect(col.selfCollision).toBe(false);
      }
    }
  });

  it('flags genuine self-collisions with affected joints when wrist/EOAT folds into Upper Arm or Base Motor Tail', () => {
    const gripCfg = cloneConfig(AR4_MK5_DEFAULT_CONFIG);
    gripCfg.tcpOffset = [...EOAT_CATALOG.gripper.tcpOffset];
    const safety: SafetySettings = { ...DEFAULT_SAFETY_SETTINGS };

    // Folded pose: J3 = +52 deg, J5 = +105 deg curls gripper directly into Upper Arm (L2)
    const foldedIntoUpperArm: Vec6 = [0, 30, 52, 0, 105, 0];
    const colFold = evaluateCollisions(foldedIntoUpperArm, gripCfg, safety, 'gripper');
    expect(colFold.selfCollision).toBe(true);
    expect(colFold.selfCollisionPairs.length).toBeGreaterThan(0);
    expect(colFold.selfCollisionPairs[0].clearanceMm).toBeLessThan(0);
    expect(colFold.affectedJoints).toEqual(expect.arrayContaining([2, 5, 6]));

    // Swung behind base into Base Motor Tail (J1 = 170 deg, J2 = 85 deg, J3 = 52 deg, J5 = 80 deg)
    const foldedIntoBase: Vec6 = [170, 85, 52, 0, 80, 0];
    const colBase = evaluateCollisions(foldedIntoBase, gripCfg, safety, 'gripper');
    expect(colBase.selfCollision).toBe(true);
    expect(colBase.selfCollisionPairs.some((p) => p.linkA.includes('Base'))).toBe(true);
    expect(colBase.affectedJoints).toContain(1);
  });
});

describe('Test 9: Dynamic TCP Offset Across EOAT Catalog', () => {
  it('shifts FK TCP accurately along J6 +Z axis in both Home (-Z) and CAD Zero (+X) orientations', () => {
    const expectedOffsets: Array<[EOATType, number]> = [
      ['none', 0],
      ['gripper', 80],
      ['suction', 58],
      ['magnet', 52],
    ];

    const baseHome = computeFK(AR4_PRESET_POSES.home.joints, AR4_MK5_DEFAULT_CONFIG);
    const baseZero = computeFK(AR4_PRESET_POSES.zero.joints, AR4_MK5_DEFAULT_CONFIG);

    for (const [eoat, expectedZ] of expectedOffsets) {
      expect(EOAT_CATALOG[eoat].tcpOffset).toEqual([0, 0, expectedZ]);

      const cfg = cloneConfig(AR4_MK5_DEFAULT_CONFIG);
      cfg.tcpOffset = [...EOAT_CATALOG[eoat].tcpOffset];

      // Home pose: J6 +Z points along world -Z -> TCP Z decreases by expectedZ
      const fkHome = computeFK(AR4_PRESET_POSES.home.joints, cfg);
      expect(fkHome.position[0]).toBeCloseTo(baseHome.position[0], 2);
      expect(fkHome.position[1]).toBeCloseTo(baseHome.position[1], 2);
      expect(fkHome.position[2]).toBeCloseTo(baseHome.position[2] - expectedZ, 2);

      // CAD Zero pose: J6 +Z points along world +X -> TCP X increases by expectedZ
      const fkZero = computeFK(AR4_PRESET_POSES.zero.joints, cfg);
      expect(fkZero.position[0]).toBeCloseTo(baseZero.position[0] + expectedZ, 2);
      expect(fkZero.position[1]).toBeCloseTo(baseZero.position[1], 2);
      expect(fkZero.position[2]).toBeCloseTo(baseZero.position[2], 2);
    }
  });
});

describe('Test 10: EOAT Workpiece Grasp Compatibility', () => {
  it('enforces ferrous-only magnet rules, tool presence, and grasp capture radii across all workpieces', () => {
    const steel = makeTestWorkpiece('steel_cube', [250, -210, 28]); // height 40, top Z = 48
    const alu = makeTestWorkpiece('aluminum_cylinder', [320, -210, 33]); // height 50, top Z = 58
    const poly = makeTestWorkpiece('polymer_block', [390, -210, 23]); // height 30, top Z = 38

    // Electromagnet: accepts ferrous steel at top face, rejects non-ferrous aluminum & polymer
    const magSteel = canGraspObject('magnet', [250, -210, 48], steel);
    expect(magSteel.ok).toBe(true);
    expect(magSteel.distanceMm).toBeCloseTo(0, 6);

    const magAlu = canGraspObject('magnet', [320, -210, 58], alu);
    expect(magAlu.ok).toBe(false);
    expect(magAlu.reason?.toLowerCase()).toContain('non-ferrous');

    const magPoly = canGraspObject('magnet', [390, -210, 38], poly);
    expect(magPoly.ok).toBe(false);
    expect(magPoly.reason?.toLowerCase()).toContain('non-ferrous');

    // Out-of-range steel cube rejected by Electromagnet (> 30 mm)
    const magFar = canGraspObject('magnet', [250, -210, 100], steel);
    expect(magFar.ok).toBe(false);
    expect(magFar.distanceMm).toBeGreaterThan(30);

    // Parallel Gripper: accepts all three at center within 34 mm, rejects out-of-range
    expect(canGraspObject('gripper', [250, -210, 28], steel).ok).toBe(true);
    expect(canGraspObject('gripper', [320, -210, 33], alu).ok).toBe(true);
    expect(canGraspObject('gripper', [390, -210, 23], poly).ok).toBe(true);
    expect(canGraspObject('gripper', [250, -210, 90], steel).ok).toBe(false);

    // Suction Cup: accepts all three at top face within 30 mm, rejects out-of-range
    expect(canGraspObject('suction', [250, -210, 48], steel).ok).toBe(true);
    expect(canGraspObject('suction', [320, -210, 58], alu).ok).toBe(true);
    expect(canGraspObject('suction', [390, -210, 38], poly).ok).toBe(true);
    expect(canGraspObject('suction', [390, -210, 95], poly).ok).toBe(false);

    // Bare Flange: rejects everything
    expect(canGraspObject('none', [250, -210, 28], steel).ok).toBe(false);
  });
});

describe('Test 11: Trajectory Waypoint Dwell & Tool Action Metadata', () => {
  it('inserts exact dwell holds and preserves toolAction/phaseLabel/waypointIndex across travel and dwell boundaries', () => {
    const waypoints: Waypoint[] = [
      { id: 'd0', name: 'Home', joints: [0, 0, 0, 0, 90, 0], durationSec: 0, phaseLabel: 'Home' },
      {
        id: 'd1',
        name: 'Grab P1',
        joints: [-25, 22, -10, 0, 78, -25],
        durationSec: 1.0,
        toolAction: 'grab',
        dwellSec: 0.3,
        phaseLabel: 'Grab Steel Cube',
      },
      {
        id: 'd2',
        name: 'Place D1',
        joints: [25, 22, -10, 0, 78, 25],
        durationSec: 1.2,
        toolAction: 'release',
        dwellSec: 0.3,
        phaseLabel: 'Release Steel Cube',
      },
    ];

    for (const mode of ['joint', 'cartesian'] as const) {
      const traj = planTrajectory(waypoints, mode, AR4_MK5_DEFAULT_CONFIG, 30);

      // Total duration = 1.0 + 0.3 + 1.2 + 0.3 = 2.8 s
      expect(traj.totalDurationSec).toBeCloseTo(2.8, 6);
      expect(traj.hasUnreachable).toBe(false);

      // Timestamps strictly monotonic
      for (let i = 1; i < traj.samples.length; i++) {
        expect(traj.samples[i].timeSec).toBeGreaterThan(traj.samples[i - 1].timeSec);
      }

      // Mid-travel at t = 0.5 s: NOT dwelling, toolAction NOT triggered prematurely
      const midTravel = sampleTrajectoryAtTime(traj, 0.5)!;
      expect(midTravel.isDwell).toBe(false);
      expect(midTravel.toolAction).toBeUndefined();
      expect(midTravel.phaseLabel).toBe('Grab Steel Cube');

      // Mid-dwell at t = 1.15 s (inside [1.0, 1.3]): dwelling with 'grab' at waypoint 1, stationary pose!
      const dwellStart = sampleTrajectoryAtTime(traj, 1.05)!;
      const dwellEnd = sampleTrajectoryAtTime(traj, 1.25)!;
      expect(dwellStart.isDwell).toBe(true);
      expect(dwellStart.toolAction).toBe('grab');
      expect(dwellStart.waypointIndex).toBe(1);
      expect(dwellStart.phaseLabel).toBe('Grab Steel Cube');
      for (let j = 0; j < 6; j++) {
        expect(dwellStart.joints[j]).toBeCloseTo(dwellEnd.joints[j], 5);
      }

      // Post-dwell transit at t = 1.8 s (inside [1.3, 2.5]): NOT dwelling, phase switched to Release
      const transit = sampleTrajectoryAtTime(traj, 1.8)!;
      expect(transit.isDwell).toBe(false);
      expect(transit.phaseLabel).toBe('Release Steel Cube');

      // Final dwell at t = 2.65 s (inside [2.5, 2.8]): dwelling with 'release' at waypoint 2
      const releaseDwell = sampleTrajectoryAtTime(traj, 2.65)!;
      expect(releaseDwell.isDwell).toBe(true);
      expect(releaseDwell.toolAction).toBe('release');
      expect(releaseDwell.waypointIndex).toBe(2);
    }
  });
});

describe('Test 12: Mid-Air Drop & Re-Grasp Regression Suite (Gripper, Suction, Electromagnet)', () => {
  it('picks Steel Cube from P1, drops mid-air onto bare Z=0 table, settles, re-grasps with zero snap, and lifts cleanly with Gripper', () => {
    const store = useRobotStore.getState();
    store.setEoatType('gripper');
    store.setSafety({ ...DEFAULT_SAFETY_SETTINGS, floorLimitEnabled: true, selfCollisionEnabled: true });
    store.resetWorkcell();
    store.applyPreset('home');
    store.setTeleopEnabled(true);

    // 1. Move to Steel Cube at P1 ([250, -210, 28]) and grip
    const ikPick = useRobotStore.getState().runIkSolve(
      { position: [250, -210, 28], eulerZYX: { rz: 180, ry: 0, rx: 180 } },
      true
    );
    expect(ikPick.converged).toBe(true);
    expect(useRobotStore.getState().teleopGrip()).toBe(true);

    let steel = useRobotStore.getState().workpieces.find((w) => w.kind === 'steel_cube')!;
    expect(steel.attachedToTcp).toBe(true);
    expect(steel.isFalling).toBe(false);

    // 2. Carry Steel Cube to mid-air transit pose over bare worktable (310, 0, 210)
    const ikMidAir = useRobotStore.getState().runIkSolve(
      { position: [310, 0, 210], eulerZYX: { rz: 180, ry: 0, rx: 180 } },
      true
    );
    expect(ikMidAir.converged).toBe(true);
    steel = useRobotStore.getState().workpieces.find((w) => w.kind === 'steel_cube')!;
    expect(steel.position[2]).toBeGreaterThan(150);

    // 3. Release in mid-air -> detaches and begins gravity drop
    useRobotStore.getState().teleopRelease();
    steel = useRobotStore.getState().workpieces.find((w) => w.kind === 'steel_cube')!;
    expect(steel.attachedToTcp).toBe(false);
    expect(steel.isFalling).toBe(true);

    // 4. Step physics at 60 Hz until settled cleanly on bare Z = 0 table
    for (let i = 0; i < 120; i++) {
      useRobotStore.getState().stepWorkcellPhysics(1 / 60);
    }
    steel = useRobotStore.getState().workpieces.find((w) => w.kind === 'steel_cube')!;
    expect(steel.isFalling).toBe(false);
    expect(steel.velocityZ).toBe(0);
    expect(steel.position[0]).toBeCloseTo(310, 0);
    expect(steel.position[1]).toBeCloseTo(0, 0);
    expect(steel.position[2]).toBeCloseTo(20.0, 2); // 40 mm cube resting on Z = 0 -> center Z = 20 mm

    // 5. Move TCP down to the new resting (x, y, 20) center with Floor Z>=0 active
    const landedPos: [number, number, number] = [...steel.position];
    const ikRegrasp = useRobotStore.getState().runIkSolve(
      { position: [landedPos[0], landedPos[1], 20], eulerZYX: { rz: 180, ry: 0, rx: 180 } },
      true
    );
    expect(ikRegrasp.converged).toBe(true);

    const feedback = getTeleopGraspFeedback(
      useRobotStore.getState().eoatType,
      useRobotStore.getState().fk.position,
      useRobotStore.getState().workpieces
    );
    expect(feedback.state).toBe('in_range');
    expect(feedback.objectName).toBe(steel.name);

    // 6. Re-grasp cleanly with zero snap/teleport and zero false floor violation
    const preGraspPos: [number, number, number] = [...steel.position];
    expect(useRobotStore.getState().teleopGrip()).toBe(true);
    steel = useRobotStore.getState().workpieces.find((w) => w.kind === 'steel_cube')!;
    expect(steel.attachedToTcp).toBe(true);
    expect(steel.isFalling).toBe(false);
    const snapDist = Math.hypot(
      steel.position[0] - preGraspPos[0],
      steel.position[1] - preGraspPos[1],
      steel.position[2] - preGraspPos[2]
    );
    expect(snapDist).toBeLessThan(0.01);
    expect(useRobotStore.getState().collision.floor.violated).toBe(false);

    // 7. Jog upward via Teleop -> Steel Cube lifts cleanly back into mid-air with zero floor violation
    const lifted = useRobotStore.getState().applyTeleopCartesianStep([0, 0, 30], 0);
    expect(lifted).toBe(true);
    steel = useRobotStore.getState().workpieces.find((w) => w.kind === 'steel_cube')!;
    expect(steel.attachedToTcp).toBe(true);
    expect(steel.position[2]).toBeGreaterThan(45);
    expect(useRobotStore.getState().collision.floor.violated).toBe(false);
  });

  it('completes full mid-air drop and top-center re-grasp cycle for both Vacuum Suction Cup and 24V Electromagnet', () => {
    for (const tool of ['suction', 'magnet'] as const) {
      const store = useRobotStore.getState();
      store.setEoatType(tool);
      store.setSafety({ ...DEFAULT_SAFETY_SETTINGS, floorLimitEnabled: true, selfCollisionEnabled: true });
      store.resetWorkcell();
      store.applyPreset('home');
      store.setTeleopEnabled(true);

      // Pick Steel Cube at P1 top face (pad 8 + height 40 = 48 mm)
      const ikPick = useRobotStore.getState().runIkSolve(
        { position: [250, -210, 48], eulerZYX: { rz: 180, ry: 0, rx: 180 } },
        true
      );
      expect(ikPick.converged).toBe(true);
      expect(useRobotStore.getState().teleopGrip()).toBe(true);

      // Carry mid-air over bare table (320, 20, 200) and drop
      const ikMid = useRobotStore.getState().runIkSolve(
        { position: [320, 20, 200], eulerZYX: { rz: 180, ry: 0, rx: 180 } },
        true
      );
      expect(ikMid.converged).toBe(true);
      useRobotStore.getState().teleopRelease();

      for (let i = 0; i < 120; i++) {
        useRobotStore.getState().stepWorkcellPhysics(1 / 60);
      }

      let steel = useRobotStore.getState().workpieces.find((w) => w.kind === 'steel_cube')!;
      expect(steel.isFalling).toBe(false);
      expect(steel.position[2]).toBeCloseTo(20.0, 2);

      // Move TCP to top-center face at Z = 40 mm and re-grasp
      const topZ = steel.position[2] + steel.heightMm * 0.5;
      expect(topZ).toBeCloseTo(40.0, 2);
      const ikRe = useRobotStore.getState().runIkSolve(
        { position: [steel.position[0], steel.position[1], topZ], eulerZYX: { rz: 180, ry: 0, rx: 180 } },
        true
      );
      expect(ikRe.converged).toBe(true);

      const prePos: [number, number, number] = [...steel.position];
      expect(useRobotStore.getState().teleopGrip()).toBe(true);
      steel = useRobotStore.getState().workpieces.find((w) => w.kind === 'steel_cube')!;
      expect(steel.attachedToTcp).toBe(true);
      expect(
        Math.hypot(
          steel.position[0] - prePos[0],
          steel.position[1] - prePos[1],
          steel.position[2] - prePos[2]
        )
      ).toBeLessThan(0.01);
      expect(useRobotStore.getState().collision.floor.violated).toBe(false);

      // Lift cleanly off bare table
      expect(useRobotStore.getState().applyTeleopCartesianStep([0, 0, 35], 0)).toBe(true);
      steel = useRobotStore.getState().workpieces.find((w) => w.kind === 'steel_cube')!;
      expect(steel.position[2]).toBeGreaterThan(50);
      expect(useRobotStore.getState().collision.floor.violated).toBe(false);
    }

    // Restore default clean store state
    useRobotStore.getState().setTeleopEnabled(false);
    useRobotStore.getState().setEoatType('gripper');
    useRobotStore.getState().resetWorkcell();
    useRobotStore.getState().applyPreset('home');
  });
});

describe('Test 13: Teleop Cartesian Jog, Floor Clamping, Pure J6 Roll & Precision Scale', () => {
  it('accurately jogs +/-X, +/-Y, +/-Z, clamps at Floor Z>=0, performs zero-drift Q/E roll, and applies 25% Shift precision', () => {
    const cfg = cloneConfig(AR4_MK5_DEFAULT_CONFIG);
    cfg.tcpOffset = [...EOAT_CATALOG.gripper.tcpOffset];
    const safety: SafetySettings = { ...DEFAULT_SAFETY_SETTINGS };
    const startQ: Vec6 = [...AR4_PRESET_POSES.home.joints] as Vec6;
    const startFk = computeFK(startQ, cfg);

    // Test +X, -X, +Y, -Y, +Z, -Z Cartesian increments
    const deltas: Array<[number, number, number]> = [
      [12, 0, 0],
      [-12, 0, 0],
      [0, 12, 0],
      [0, -12, 0],
      [0, 0, 12],
      [0, 0, -12],
    ];
    for (const d of deltas) {
      const res = computeTeleopCartesianStep(startQ, d, 0, cfg, safety, 'gripper', null, startFk);
      expect(res.converged).toBe(true);
      const fkNext = computeFK(res.joints, cfg);
      expect(fkNext.position[0]).toBeCloseTo(startFk.position[0] + d[0], 1);
      expect(fkNext.position[1]).toBeCloseTo(startFk.position[1] + d[1], 1);
      expect(fkNext.position[2]).toBeCloseTo(startFk.position[2] + d[2], 1);
    }

    // Pure Q/E roll fast-path: J6 rotates cleanly with ZERO TCP positional drift
    const rollPos = computeTeleopCartesianStep(startQ, [0, 0, 0], 12, cfg, safety, 'gripper', null, startFk);
    expect(rollPos.converged).toBe(true);
    expect(rollPos.joints[5]).toBeCloseTo(startQ[5] + 12, 6);
    const fkRoll = computeFK(rollPos.joints, cfg);
    expect(
      Math.hypot(
        fkRoll.position[0] - startFk.position[0],
        fkRoll.position[1] - startFk.position[1],
        fkRoll.position[2] - startFk.position[2]
      )
    ).toBeLessThan(1e-9);

    // Shift 25% precision scaling reduces step displacement by exact 4x
    const dt = 0.05;
    const fullLin = TELEOP_DEFAULTS.linearSpeedMmPerSec * dt;
    const precLin = fullLin * TELEOP_DEFAULTS.precisionScale;
    const stepFull = computeTeleopCartesianStep(startQ, [fullLin, 0, 0], 0, cfg, safety, 'gripper', null, startFk);
    const stepPrec = computeTeleopCartesianStep(startQ, [precLin, 0, 0], 0, cfg, safety, 'gripper', null, startFk);
    const dFull = computeFK(stepFull.joints, cfg).position[0] - startFk.position[0];
    const dPrec = computeFK(stepPrec.joints, cfg).position[0] - startFk.position[0];
    expect(dFull / dPrec).toBeCloseTo(4.0, 1);

    // Downward -Z jog stops cleanly at Floor Z >= 0 (minSafeZ = 14 mm for empty Gripper)
    const lowIk = solveIK(
      { position: [300, 0, 18], eulerZYX: { rz: 180, ry: 0, rx: 180 } },
      startQ,
      cfg,
      { safety, eoatType: 'gripper' }
    );
    expect(lowIk.converged).toBe(true);
    const clampDown = computeTeleopCartesianStep(lowIk.joints, [0, 0, -25], 0, cfg, safety, 'gripper');
    expect(clampDown.floorClamped).toBe(true);
    const colAfter = evaluateCollisions(clampDown.joints, cfg, safety, 'gripper');
    expect(colAfter.floor.violated).toBe(false);
    expect(colAfter.floor.minZMm).toBeGreaterThanOrEqual(safety.floorZMm + safety.floorMarginMm - 1e-2);
  });
});

describe('Test 14: Teleop Joint-by-Joint Jog (Limits, Floor & Self-Collision)', () => {
  it('jogs selected joints smoothly, clamps mechanical limits, enforces Floor Z>=0, and blocks deeper self-collision', () => {
    const cfg = cloneConfig(AR4_MK5_DEFAULT_CONFIG);
    cfg.tcpOffset = [...EOAT_CATALOG.gripper.tcpOffset];
    const safety: SafetySettings = { ...DEFAULT_SAFETY_SETTINGS };
    const home = [...AR4_PRESET_POSES.home.joints] as Vec6;

    // Smooth jog on J1
    const j1Step = computeTeleopJointStep(home, 0, 10, cfg, safety, 'gripper');
    expect(j1Step.joints[0]).toBeCloseTo(10, 6);
    expect(j1Step.floorClamped).toBe(false);
    expect(j1Step.selfCollisionBlocked).toBe(false);

    // Hard limit clamp on J1 (+170 deg max)
    const nearMax: Vec6 = [168, 0, 0, 0, 90, 0];
    const j1Clamped = computeTeleopJointStep(nearMax, 0, 10, cfg, safety, 'gripper');
    expect(j1Clamped.joints[0]).toBeCloseTo(cfg.joints[0].maxDeg, 6);

    // Floor clamp when jogging J2 downward toward table
    const lowPose: Vec6 = [0, 60, 32.5, 45.6, 62, 34.5];
    const j2Floor = computeTeleopJointStep(lowPose, 1, 30, cfg, safety, 'gripper');
    expect(j2Floor.floorClamped).toBe(true);
    expect(evaluateCollisions(j2Floor.joints, cfg, safety, 'gripper').floor.violated).toBe(false);

    // Self-collision blocking: block curling J5 deeper into Upper Arm, while allowing J5 escape outward
    const collidingPose: Vec6 = [0, 30, 52, 0, 95, 0];
    expect(evaluateCollisions(collidingPose, cfg, safety, 'gripper').selfCollision).toBe(true);

    const deeper = computeTeleopJointStep(collidingPose, 4, 8, cfg, safety, 'gripper');
    expect(deeper.selfCollisionBlocked).toBe(true);
    expect(deeper.joints[4]).toBeCloseTo(collidingPose[4], 6);

    const escape = computeTeleopJointStep(collidingPose, 4, -8, cfg, safety, 'gripper');
    expect(escape.selfCollisionBlocked).toBe(false);
    expect(escape.joints[4]).toBeCloseTo(collidingPose[4] - 8, 6);
  });
});

describe('Test 15: Teleop Alt/Option+Click Smooth Approach Helper', () => {
  it('converges smoothly onto clicked hover target while staying floor-safe and aligning tool axis to -Z', () => {
    const cfg = cloneConfig(AR4_MK5_DEFAULT_CONFIG);
    cfg.tcpOffset = [...EOAT_CATALOG.gripper.tcpOffset];
    const safety: SafetySettings = { ...DEFAULT_SAFETY_SETTINGS };

    // Start from a tilted Ready-like pose and approach clicked point above worktable [310, -140, 85]
    let q: Vec6 = [10, 20, -15, 0, 55, 10];
    const targetTcpPos: [number, number, number] = [310, -140, 85];
    let arrived = false;

    for (let step = 0; step < 60; step++) {
      const res = computeTeleopClickApproachStep(q, targetTcpPos, 8, cfg, safety, 'gripper');
      expect(res.reachable).toBe(true);
      q = res.joints;
      const col = evaluateCollisions(q, cfg, safety, 'gripper');
      expect(col.floor.violated).toBe(false);
      if (res.arrived) {
        arrived = true;
        break;
      }
    }

    expect(arrived).toBe(true);
    const fkEnd = computeFK(q, cfg);
    expect(
      Math.hypot(
        fkEnd.position[0] - targetTcpPos[0],
        fkEnd.position[1] - targetTcpPos[1],
        fkEnd.position[2] - targetTcpPos[2]
      )
    ).toBeLessThan(1.5);
    // Tool Z_6 aligned straight down (-Z)
    expect(fkEnd.flangeTransform[10]).toBeLessThan(-0.99);

    // Below-floor click target gets automatically clamped to getSafeFloorTargetZ
    const belowFloor = computeTeleopClickApproachStep(
      AR4_PRESET_POSES.home.joints,
      [300, 0, -25],
      10,
      cfg,
      safety,
      'gripper'
    );
    expect(belowFloor.floorClamped).toBe(true);
    expect(evaluateCollisions(belowFloor.joints, cfg, safety, 'gripper').floor.violated).toBe(false);
  });
});
