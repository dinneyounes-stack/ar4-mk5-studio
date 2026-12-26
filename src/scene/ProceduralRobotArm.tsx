import React, { useLayoutEffect, useMemo, useRef } from 'react';
import * as THREE from 'three';
import { useRobotStore } from '../store/useRobotStore';
import type { Mat4, Vec3 } from '../kinematics';

const UP_Y = new THREE.Vector3(0, 1, 0);

function applyRowMajorMat4(target: THREE.Matrix4, m: readonly number[]): void {
  target.set(
    m[0], m[1], m[2], m[3],
    m[4], m[5], m[6], m[7],
    m[8], m[9], m[10], m[11],
    m[12], m[13], m[14], m[15]
  );
}

interface SegmentTransform {
  position: [number, number, number];
  quaternion: [number, number, number, number];
  length: number;
}

function computeSegmentTransform(start: Vec3, end: Vec3): SegmentTransform | null {
  const dx = end[0] - start[0];
  const dy = end[1] - start[1];
  const dz = end[2] - start[2];
  const length = Math.hypot(dx, dy, dz);
  if (length < 0.5) return null;

  const dir = new THREE.Vector3(dx / length, dy / length, dz / length);
  const quat = new THREE.Quaternion().setFromUnitVectors(UP_Y, dir);
  return {
    position: [(start[0] + end[0]) * 0.5, (start[1] + end[1]) * 0.5, (start[2] + end[2]) * 0.5],
    quaternion: [quat.x, quat.y, quat.z, quat.w],
    length,
  };
}

interface JointBarrelProps {
  frame: Mat4;
  radius: number;
  length: number;
  zOffset: number;
  ringColor: string;
  isSingular: boolean;
  singularityColor: string;
}

const JointBarrel: React.FC<JointBarrelProps> = ({
  frame,
  radius,
  length,
  zOffset,
  ringColor,
  isSingular,
  singularityColor,
}) => {
  const groupRef = useRef<THREE.Group>(null);

  useLayoutEffect(() => {
    const grp = groupRef.current;
    if (!grp) return;
    grp.matrixAutoUpdate = false;
    applyRowMajorMat4(grp.matrix, frame);
    grp.matrixWorldNeedsUpdate = true;
  }, [frame]);

  return (
    <group ref={groupRef}>
      <group position={[0, 0, zOffset]}>
        {/* Main dark anodized motor/joint housing aligned along local Z (joint rotation axis) */}
        <mesh rotation={[Math.PI / 2, 0, 0]} castShadow receiveShadow>
          <cylinderGeometry args={[radius, radius, length, 32]} />
          <meshStandardMaterial
            color="#1e232a"
            metalness={0.48}
            roughness={0.48}
            emissive={isSingular ? singularityColor : '#000000'}
            emissiveIntensity={isSingular ? 0.28 : 0}
          />
        </mesh>

        {/* Machined brushed aluminum end caps */}
        <mesh rotation={[Math.PI / 2, 0, 0]} position={[0, 0, length * 0.5 + 1.5]} castShadow>
          <cylinderGeometry args={[radius * 0.78, radius * 0.86, 3, 28]} />
          <meshStandardMaterial color="#b4becb" metalness={0.78} roughness={0.28} />
        </mesh>
        <mesh rotation={[Math.PI / 2, 0, 0]} position={[0, 0, -(length * 0.5 + 1.5)]} castShadow>
          <cylinderGeometry args={[radius * 0.86, radius * 0.78, 3, 28]} />
          <meshStandardMaterial color="#b4becb" metalness={0.78} roughness={0.28} />
        </mesh>

        {/* Dual status accent rings (cyan nominal, amber near-limit, amber/red singularity) */}
        <mesh position={[0, 0, length * 0.42]}>
          <torusGeometry args={[radius + 0.8, 1.8, 12, 36]} />
          <meshStandardMaterial
            color={ringColor}
            emissive={ringColor}
            emissiveIntensity={isSingular ? 1.35 : 0.85}
            roughness={0.25}
            metalness={0.2}
          />
        </mesh>
        <mesh position={[0, 0, -length * 0.42]}>
          <torusGeometry args={[radius + 0.8, 1.8, 12, 36]} />
          <meshStandardMaterial
            color={ringColor}
            emissive={ringColor}
            emissiveIntensity={isSingular ? 1.35 : 0.85}
            roughness={0.25}
            metalness={0.2}
          />
        </mesh>

        {/* Singularity glowing halo ring around affected joint axis */}
        {isSingular && (
          <mesh>
            <torusGeometry args={[radius + 14, 2.8, 16, 48]} />
            <meshBasicMaterial color={singularityColor} transparent opacity={0.85} />
          </mesh>
        )}
      </group>
    </group>
  );
};

interface LinkBoneProps {
  start: Vec3;
  end: Vec3;
  radiusStart: number;
  radiusEnd: number;
  isSingular: boolean;
  singularityColor: string;
}

const LinkBone: React.FC<LinkBoneProps> = ({
  start,
  end,
  radiusStart,
  radiusEnd,
  isSingular,
  singularityColor,
}) => {
  const seg = useMemo(() => computeSegmentTransform(start, end), [start, end]);
  if (!seg) return null;

  return (
    <group position={seg.position} quaternion={seg.quaternion}>
      {/* Tapered machined aluminum structural link */}
      <mesh castShadow receiveShadow>
        <cylinderGeometry args={[radiusEnd, radiusStart, seg.length, 24]} />
        <meshStandardMaterial
          color="#c8cdd4"
          metalness={0.76}
          roughness={0.30}
          emissive={isSingular ? singularityColor : '#000000'}
          emissiveIntensity={isSingular ? 0.25 : 0}
        />
      </mesh>
      {/* Subtle dark collar band at mid-span for visual precision */}
      {seg.length > 55 && (
        <mesh castShadow>
          <cylinderGeometry
            args={[
              (radiusStart + radiusEnd) * 0.5 + 1.4,
              (radiusStart + radiusEnd) * 0.5 + 1.4,
              Math.min(18, seg.length * 0.14),
              24,
            ]}
          />
          <meshStandardMaterial color="#2f3a4a" metalness={0.62} roughness={0.42} />
        </mesh>
      )}
    </group>
  );
};

interface FlangeAndTcpProps {
  flangeFrame: Mat4;
  tcpOffset: Vec3;
  showTcpStick: boolean;
}

const FlangeAndTcp: React.FC<FlangeAndTcpProps> = ({ flangeFrame, tcpOffset, showTcpStick }) => {
  const groupRef = useRef<THREE.Group>(null);

  useLayoutEffect(() => {
    const grp = groupRef.current;
    if (!grp) return;
    grp.matrixAutoUpdate = false;
    applyRowMajorMat4(grp.matrix, flangeFrame);
    grp.matrixWorldNeedsUpdate = true;
  }, [flangeFrame]);

  const tcpSeg = useMemo(
    () => computeSegmentTransform([0, 0, 0], tcpOffset),
    [tcpOffset[0], tcpOffset[1], tcpOffset[2]]
  );

  return (
    <group ref={groupRef}>
      {/* ISO tool flange disk at Frame {6} */}
      <mesh rotation={[Math.PI / 2, 0, 0]} position={[0, 0, -4]} castShadow receiveShadow>
        <cylinderGeometry args={[21, 22, 8, 32]} />
        <meshStandardMaterial color="#3b4758" metalness={0.72} roughness={0.32} />
      </mesh>
      <mesh position={[0, 0, 0.4]}>
        <torusGeometry args={[15, 1.5, 12, 32]} />
        <meshStandardMaterial
          color="#e06d53"
          metalness={0.55}
          roughness={0.35}
        />
      </mesh>
      {/* Small alignment pin along +X of flange */}
      <mesh position={[15, 0, 1.5]} rotation={[Math.PI / 2, 0, 0]}>
        <cylinderGeometry args={[2.2, 2.2, 3.5, 12]} />
        <meshStandardMaterial color="#38bdf8" emissive="#38bdf8" emissiveIntensity={0.6} />
      </mesh>

      {/* Custom TCP offset rod & tip sphere on Bare Flange whenever tcpOffset is non-zero */}
      {showTcpStick && tcpSeg && (
        <group>
          <mesh position={tcpSeg.position} quaternion={tcpSeg.quaternion} castShadow>
            <cylinderGeometry args={[2.4, 3.4, tcpSeg.length, 16]} />
            <meshStandardMaterial
              color="#7dd3fc"
              metalness={0.55}
              roughness={0.28}
              emissive="#0284c7"
              emissiveIntensity={0.35}
            />
          </mesh>
          <mesh position={tcpOffset}>
            <sphereGeometry args={[5.5, 20, 20]} />
            <meshStandardMaterial
              color="#38bdf8"
              emissive="#38bdf8"
              emissiveIntensity={0.95}
              roughness={0.2}
              metalness={0.3}
            />
          </mesh>
        </group>
      )}
    </group>
  );
};

const JOINT_DIMENSIONS: Array<{ radius: number; length: number; linkRadiusStart: number; linkRadiusEnd: number }> = [
  { radius: 44, length: 48, linkRadiusStart: 30, linkRadiusEnd: 24 }, // J1
  { radius: 36, length: 62, linkRadiusStart: 22, linkRadiusEnd: 17 }, // J2
  { radius: 30, length: 54, linkRadiusStart: 18, linkRadiusEnd: 15 }, // J3
  { radius: 24, length: 42, linkRadiusStart: 16, linkRadiusEnd: 13 }, // J4
  { radius: 21, length: 40, linkRadiusStart: 13, linkRadiusEnd: 11 }, // J5
  { radius: 18, length: 24, linkRadiusStart: 12, linkRadiusEnd: 11 }, // J6
];

/**
 * Lightweight Procedural / Kinematic Stick Rig (`renderMode === 'procedural'`).
 * Strictly follows live `fk.frames[0..6]`, `fk.jointPositions[0..6]`, and live DH parameters
 * (`aMm`, `dMm`, `alphaDeg`, `thetaOffsetDeg`) so editing any DH parameter immediately stretches
 * and reorients every link and joint housing.
 */
export const ProceduralRobotArm: React.FC = () => {
  const fk = useRobotStore((s) => s.fk);
  const config = useRobotStore((s) => s.config);
  const joints = useRobotStore((s) => s.joints);
  const jacobian = useRobotStore((s) => s.jacobian);
  const collision = useRobotStore((s) => s.collision);
  const floorClampActive = useRobotStore((s) => s.floorClampActive);
  const eoatType = useRobotStore((s) => s.eoatType);

  const singularitySet = useMemo(
    () => new Set(jacobian.singularities.affectedJoints),
    [jacobian.singularities.affectedJoints]
  );

  const selfCollisionSet = useMemo(() => {
    const s = new Set<number>();
    for (const pair of collision.selfCollisionPairs) {
      for (const j of pair.jointIndices) s.add(j);
    }
    return s;
  }, [collision.selfCollisionPairs]);

  const collisionAffectedSet = useMemo(
    () => new Set(collision.affectedJoints),
    [collision.affectedJoints]
  );

  const isSevereSingularity =
    jacobian.singularities.any &&
    (jacobian.normalizedManipulability < 0.05 || jacobian.conditionNumber > 250);
  const singularityColor = isSevereSingularity ? '#ef4444' : '#f59e0b';

  // Compute exact DH intermediate elbow points M_i = O_{i-1} + d_i * Z_{i-1}
  // so every link renders both axial d_i and radial a_i segments cleanly.
  const dhSegments = useMemo(() => {
    const items: Array<{
      jointIdx: number; // 1..6
      oPrev: Vec3;
      mid: Vec3;
      oCurr: Vec3;
      hasD: boolean;
      hasA: boolean;
      barrelZOffset: number;
    }> = [];

    for (let i = 0; i < 6; i++) {
      const fPrev = fk.frames[i];
      const oPrev = fk.jointPositions[i];
      const oCurr = fk.jointPositions[i + 1];
      const jParam = config.joints[i];
      const d = jParam.dMm;
      const a = jParam.aMm;

      // Z_{i-1} unit axis is column 2 of row-major Mat4: [m[2], m[6], m[10]]
      const zx = fPrev[2];
      const zy = fPrev[6];
      const zz = fPrev[10];
      const mid: Vec3 = [oPrev[0] + d * zx, oPrev[1] + d * zy, oPrev[2] + d * zz];

      const hasD = Math.abs(d) > 0.5;
      const hasA = Math.abs(a) > 0.5;

      // Offset barrels nicely along Z_{i-1} when two consecutive frames share an origin (J3/J4, J5/J6) or at base J1
      let barrelZOffset = 0;
      if (i === 0 && hasD) {
        barrelZOffset = Math.sign(d) * Math.min(48, Math.abs(d) * 0.34);
      } else if (i === 3 && hasD) {
        barrelZOffset = Math.sign(d) * Math.min(54, Math.abs(d) * 0.25);
      } else if (i === 5 && hasD) {
        barrelZOffset = Math.sign(d) * Math.min(26, Math.abs(d) * 0.62);
      }

      items.push({
        jointIdx: i + 1,
        oPrev,
        mid,
        oCurr,
        hasD,
        hasA,
        barrelZOffset,
      });
    }
    return items;
  }, [fk.frames, fk.jointPositions, config.joints]);

  return (
    <group name="procedural-robot-arm">
      {/* Base pedestal plate anchored on Z = 0 */}
      <group position={[0, 0, 0]}>
        <mesh rotation={[Math.PI / 2, 0, 0]} position={[0, 0, 10]} castShadow receiveShadow>
          <cylinderGeometry args={[76, 84, 20, 40]} />
          <meshStandardMaterial color="#1e2736" metalness={0.42} roughness={0.56} />
        </mesh>
        <mesh rotation={[Math.PI / 2, 0, 0]} position={[0, 0, 22]} castShadow receiveShadow>
          <cylinderGeometry args={[62, 68, 8, 36]} />
          <meshStandardMaterial color="#3b4758" metalness={0.68} roughness={0.36} />
        </mesh>
        <mesh position={[0, 0, 20.5]}>
          <torusGeometry args={[72, 1.8, 12, 48]} />
          <meshStandardMaterial color="#38bdf8" emissive="#38bdf8" emissiveIntensity={0.45} />
        </mesh>
      </group>

      {/* Joints J1..J6 and dynamic DH link segments */}
      {dhSegments.map((seg, i) => {
        const jParam = config.joints[i];
        const q = joints[i];
        const span = Math.max(1e-3, jParam.maxDeg - jParam.minDeg);
        const nearMargin = span * 0.05;
        const atLimit = q <= jParam.minDeg + 0.5 || q >= jParam.maxDeg - 0.5;
        const nearLimit = q <= jParam.minDeg + nearMargin || q >= jParam.maxDeg - nearMargin;
        const isSelfColliding = selfCollisionSet.has(seg.jointIdx);
        const isFloorAffected =
          (collision.floor.violated || floorClampActive) &&
          (collisionAffectedSet.has(seg.jointIdx) || seg.jointIdx >= 5);
        const isSingular = singularitySet.has(seg.jointIdx);
        const isWarningHighlighted = isSelfColliding || isFloorAffected || isSingular;

        const highlightColor = isSelfColliding
          ? '#ef4444'
          : isFloorAffected
            ? collision.floor.violated
              ? '#ef4444'
              : '#f59e0b'
            : singularityColor;

        const ringColor = isWarningHighlighted
          ? highlightColor
          : atLimit
            ? '#f43f5e'
            : nearLimit
              ? '#f59e0b'
              : '#38bdf8';

        const dim = JOINT_DIMENSIONS[i];

        return (
          <group key={seg.jointIdx}>
            <JointBarrel
              frame={fk.frames[i]}
              radius={dim.radius}
              length={dim.length}
              zOffset={seg.barrelZOffset}
              ringColor={ringColor}
              isSingular={isWarningHighlighted}
              singularityColor={highlightColor}
            />

            {/* Axial link segment along Z_{i-1} of length d_i */}
            {seg.hasD && (
              <LinkBone
                start={seg.oPrev}
                end={seg.mid}
                radiusStart={dim.linkRadiusStart}
                radiusEnd={seg.hasA ? dim.linkRadiusStart * 0.88 : dim.linkRadiusEnd}
                isSingular={isWarningHighlighted}
                singularityColor={highlightColor}
              />
            )}

            {/* Elbow knuckle sphere when both d_i and a_i are non-zero */}
            {seg.hasD && seg.hasA && (
              <mesh position={seg.mid} castShadow receiveShadow>
                <sphereGeometry args={[dim.linkRadiusStart * 0.96, 20, 20]} />
                <meshStandardMaterial color="#3b4758" metalness={0.68} roughness={0.38} />
              </mesh>
            )}

            {/* Radial link segment along X_i of length a_i */}
            {seg.hasA && (
              <LinkBone
                start={seg.mid}
                end={seg.oCurr}
                radiusStart={dim.linkRadiusStart * 0.9}
                radiusEnd={dim.linkRadiusEnd}
                isSingular={isWarningHighlighted}
                singularityColor={highlightColor}
              />
            )}
          </group>
        );
      })}

      {/* Tool Flange + optional TCP offset indicator (only on Bare Flange when no EOAT is mounted) */}
      <FlangeAndTcp
        flangeFrame={fk.frames[6]}
        tcpOffset={config.tcpOffset}
        showTcpStick={eoatType === 'none'}
      />
    </group>
  );
};
