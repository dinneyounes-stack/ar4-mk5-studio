import type {
  InterpolationMode,
  RobotConfig,
  TrajectoryResult,
  TrajectorySample,
  Vec3,
  Vec6,
  Waypoint,
} from './types';
import { clampJoints } from './ar4Config';
import { computeFK, quaternionToEulerZYX, slerpQuaternion } from './dh';
import { solveIK } from './ik';

/**
 * Multi-Waypoint Trajectory Planner (Joint-Space Quintic Minimum-Jerk & Cartesian Linear + SLERP)
 * with Waypoint Dwell Support & EOAT Tool Action Metadata.
 *
 * Pure TypeScript — zero Three.js or React dependencies.
 */

const DEG2RAD = Math.PI / 180;

/**
 * Minimum-jerk quintic smoothstep polynomial: s(u) = 10u^3 - 15u^4 + 6u^5.
 * Guarantees s(0)=0, s(1)=1, s'(0)=s'(1)=0, s''(0)=s''(1)=0.
 */
export function quinticSmoothstep(u: number): number {
  const t = Math.min(1, Math.max(0, u));
  return t * t * t * (10 + t * (-15 + 6 * t));
}

function appendDwellSamples(
  samples: TrajectorySample[],
  anchor: TrajectorySample,
  startTimeSec: number,
  dwellSec: number,
  rate: number,
  segmentIndex: number,
  waypointIndex: number,
  wp: Waypoint
): number {
  const dwellSteps = Math.max(1, Math.round(dwellSec * rate));
  const phaseLabel = wp.phaseLabel ?? wp.name;
  for (let d = 1; d <= dwellSteps; d++) {
    samples.push({
      timeSec: startTimeSec + (d / dwellSteps) * dwellSec,
      joints: [...anchor.joints] as Vec6,
      position: [...anchor.position] as Vec3,
      quaternion: { ...anchor.quaternion },
      reachable: anchor.reachable,
      segmentIndex,
      waypointIndex,
      toolAction: wp.toolAction,
      phaseLabel,
      isDwell: true,
    });
  }
  return startTimeSec + dwellSec;
}

/**
 * Generates a time-parameterized trajectory across an ordered list of waypoints.
 * - `'joint'`: quintic minimum-jerk joint-space interpolation (strictly inside joint limits).
 * - `'cartesian'`: quintic time-scaled linear TCP translation + shortest-arc quaternion SLERP,
 *   solving continuous seeded IK at every sample and flagging unreachable segments.
 * - Supports per-waypoint `dwellSec`, `toolAction`, and `phaseLabel` metadata.
 */
export function planTrajectory(
  waypoints: Waypoint[],
  mode: InterpolationMode,
  config: RobotConfig,
  samplesPerSecond = 30
): TrajectoryResult {
  if (waypoints.length === 0) {
    return { samples: [], totalDurationSec: 0, hasUnreachable: false };
  }

  const rate = Math.max(1, samplesPerSecond);
  const samples: TrajectorySample[] = [];

  if (waypoints.length === 1) {
    const wp0 = waypoints[0];
    const q0 = clampJoints(wp0.joints, config);
    const fk = computeFK(q0, config);
    const first: TrajectorySample = {
      timeSec: 0,
      joints: q0,
      position: fk.position,
      quaternion: fk.quaternion,
      reachable: true,
      segmentIndex: 0,
      waypointIndex: 0,
      toolAction: wp0.toolAction,
      phaseLabel: wp0.phaseLabel ?? wp0.name,
      isDwell: false,
    };
    samples.push(first);
    let totalDurationSec = 0;
    if (wp0.dwellSec && Number.isFinite(wp0.dwellSec) && wp0.dwellSec > 0) {
      totalDurationSec = appendDwellSamples(samples, first, 0, wp0.dwellSec, rate, 0, 0, wp0);
    }
    return { samples, totalDurationSec, hasUnreachable: false };
  }

  let elapsed = 0;
  let hasUnreachable = false;
  let prevCartesianJoints: Vec6 = clampJoints(waypoints[0].joints, config);

  for (let seg = 0; seg < waypoints.length - 1; seg++) {
    const wpA = waypoints[seg];
    const wpB = waypoints[seg + 1];
    const wpTargetIdx = seg + 1;
    const qa = clampJoints(wpA.joints, config);
    const qb = clampJoints(wpB.joints, config);
    const rawDur = wpB.durationSec;
    const dur = Math.max(0.1, Number.isFinite(rawDur) && rawDur > 0 ? rawDur : 0.1);
    const steps = Math.max(2, Math.round(dur * rate) + 1);
    const travelPhaseLabel = wpB.phaseLabel ?? wpB.name;

    if (mode === 'joint') {
      for (let k = 0; k < steps; k++) {
        if (seg > 0 && k === 0) continue;
        const u = k / (steps - 1);
        const s = quinticSmoothstep(u);
        const q: Vec6 = [
          qa[0] + (qb[0] - qa[0]) * s,
          qa[1] + (qb[1] - qa[1]) * s,
          qa[2] + (qb[2] - qa[2]) * s,
          qa[3] + (qb[3] - qa[3]) * s,
          qa[4] + (qb[4] - qa[4]) * s,
          qa[5] + (qb[5] - qa[5]) * s,
        ];
        const fk = computeFK(q, config);

        const isStart = seg === 0 && k === 0;
        const isArrival = k === steps - 1;

        samples.push({
          timeSec: elapsed + u * dur,
          joints: q,
          position: fk.position,
          quaternion: fk.quaternion,
          reachable: true,
          segmentIndex: seg,
          waypointIndex: isStart ? 0 : isArrival ? wpTargetIdx : undefined,
          toolAction: isStart ? wpA.toolAction : isArrival ? wpB.toolAction : undefined,
          phaseLabel: isStart ? (wpA.phaseLabel ?? wpA.name) : travelPhaseLabel,
          isDwell: false,
        });
      }
    } else {
      // Cartesian-Space interpolation: linear TCP position + shortest-arc quaternion SLERP
      const fkA = computeFK(qa, config);
      const fkB = computeFK(qb, config);
      const posA = fkA.position;
      const posB = fkB.position;
      const quatA = fkA.quaternion;
      const quatB = fkB.quaternion;

      if (seg === 0) {
        prevCartesianJoints = qa;
      }

      for (let k = 0; k < steps; k++) {
        if (seg > 0 && k === 0) continue;
        const u = k / (steps - 1);
        const s = quinticSmoothstep(u);
        const isArrival = k === steps - 1;

        if (seg === 0 && k === 0) {
          samples.push({
            timeSec: 0,
            joints: qa,
            position: posA,
            quaternion: quatA,
            reachable: true,
            segmentIndex: 0,
            waypointIndex: 0,
            toolAction: wpA.toolAction,
            phaseLabel: wpA.phaseLabel ?? wpA.name,
            isDwell: false,
          });
          prevCartesianJoints = qa;
          continue;
        }

        const pDes: Vec3 = [
          posA[0] + (posB[0] - posA[0]) * s,
          posA[1] + (posB[1] - posA[1]) * s,
          posA[2] + (posB[2] - posA[2]) * s,
        ];
        const qDes = slerpQuaternion(quatA, quatB, s);
        const eulerDes = quaternionToEulerZYX(qDes);

        const ik = solveIK(
          { position: pDes, eulerZYX: eulerDes, quaternion: qDes },
          prevCartesianJoints,
          config,
          {
            maxIterations: 80,
            posTolMm: 0.1,
            rotTolRad: 0.1 * DEG2RAD,
            randomRestarts: 4,
            seed: 2025 + seg * 1000 + k,
          }
        );

        if (ik.converged) {
          prevCartesianJoints = ik.joints;
          const fkSolved = computeFK(ik.joints, config);
          samples.push({
            timeSec: elapsed + u * dur,
            joints: ik.joints,
            position: fkSolved.position,
            quaternion: fkSolved.quaternion,
            reachable: true,
            segmentIndex: seg,
            waypointIndex: isArrival ? wpTargetIdx : undefined,
            toolAction: isArrival ? wpB.toolAction : undefined,
            phaseLabel: travelPhaseLabel,
            isDwell: false,
          });
        } else if (isArrival) {
          // Exact end waypoint qb is guaranteed reachable even if an earlier midpoint was not
          prevCartesianJoints = qb;
          samples.push({
            timeSec: elapsed + u * dur,
            joints: qb,
            position: posB,
            quaternion: quatB,
            reachable: true,
            segmentIndex: seg,
            waypointIndex: wpTargetIdx,
            toolAction: wpB.toolAction,
            phaseLabel: travelPhaseLabel,
            isDwell: false,
          });
        } else {
          hasUnreachable = true;
          prevCartesianJoints = ik.joints;
          samples.push({
            timeSec: elapsed + u * dur,
            joints: ik.joints,
            position: pDes,
            quaternion: qDes,
            reachable: false,
            segmentIndex: seg,
            phaseLabel: travelPhaseLabel,
            isDwell: false,
          });
        }
      }
    }

    elapsed += dur;

    // Insert dwell hold samples at arrival waypoint when dwellSec > 0
    if (wpB.dwellSec && Number.isFinite(wpB.dwellSec) && wpB.dwellSec > 0 && samples.length > 0) {
      const arrivalSample = samples[samples.length - 1];
      elapsed = appendDwellSamples(
        samples,
        arrivalSample,
        elapsed,
        wpB.dwellSec,
        rate,
        seg,
        wpTargetIdx,
        wpB
      );
    }
  }

  return {
    samples,
    totalDurationSec: elapsed,
    hasUnreachable,
  };
}

/**
 * Smoothly interpolates a TrajectoryResult at an arbitrary timestamp `timeSec`,
 * using linear joint/position interpolation, shortest-arc quaternion SLERP,
 * and crisp dwell / toolAction / phaseLabel metadata continuity.
 */
export function sampleTrajectoryAtTime(
  trajectory: TrajectoryResult | null,
  timeSec: number
): TrajectorySample | null {
  if (!trajectory || trajectory.samples.length === 0) return null;
  const { samples } = trajectory;

  if (timeSec <= samples[0].timeSec) {
    const first = samples[0];
    return {
      timeSec: first.timeSec,
      joints: [...first.joints] as Vec6,
      position: [...first.position] as Vec3,
      quaternion: { ...first.quaternion },
      reachable: first.reachable,
      segmentIndex: first.segmentIndex,
      toolAction: first.toolAction,
      phaseLabel: first.phaseLabel,
      waypointIndex: first.waypointIndex,
      isDwell: first.isDwell,
    };
  }

  const last = samples[samples.length - 1];
  if (timeSec >= last.timeSec) {
    return {
      timeSec: last.timeSec,
      joints: [...last.joints] as Vec6,
      position: [...last.position] as Vec3,
      quaternion: { ...last.quaternion },
      reachable: last.reachable,
      segmentIndex: last.segmentIndex,
      toolAction: last.toolAction,
      phaseLabel: last.phaseLabel,
      waypointIndex: last.waypointIndex,
      isDwell: last.isDwell,
    };
  }

  let lo = 0;
  let hi = samples.length - 1;
  while (lo + 1 < hi) {
    const mid = (lo + hi) >> 1;
    if (samples[mid].timeSec <= timeSec) lo = mid;
    else hi = mid;
  }

  const s0 = samples[lo];
  const s1 = samples[hi];
  const span = Math.max(1e-9, s1.timeSec - s0.timeSec);
  const alpha = Math.min(1, Math.max(0, (timeSec - s0.timeSec) / span));
  const inDwell = Boolean(s1.isDwell);

  return {
    timeSec,
    joints: [
      s0.joints[0] + (s1.joints[0] - s0.joints[0]) * alpha,
      s0.joints[1] + (s1.joints[1] - s0.joints[1]) * alpha,
      s0.joints[2] + (s1.joints[2] - s0.joints[2]) * alpha,
      s0.joints[3] + (s1.joints[3] - s0.joints[3]) * alpha,
      s0.joints[4] + (s1.joints[4] - s0.joints[4]) * alpha,
      s0.joints[5] + (s1.joints[5] - s0.joints[5]) * alpha,
    ],
    position: [
      s0.position[0] + (s1.position[0] - s0.position[0]) * alpha,
      s0.position[1] + (s1.position[1] - s0.position[1]) * alpha,
      s0.position[2] + (s1.position[2] - s0.position[2]) * alpha,
    ],
    quaternion: slerpQuaternion(s0.quaternion, s1.quaternion, alpha),
    reachable: s0.reachable && s1.reachable,
    segmentIndex: inDwell ? s0.segmentIndex : s1.segmentIndex,
    toolAction: s0.toolAction,
    waypointIndex: s0.waypointIndex,
    phaseLabel: inDwell ? (s0.phaseLabel ?? s1.phaseLabel) : (s1.phaseLabel ?? s0.phaseLabel),
    isDwell: inDwell,
  };
}
