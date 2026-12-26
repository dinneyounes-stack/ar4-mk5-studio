import React, { useLayoutEffect, useMemo, useRef } from 'react';
import * as THREE from 'three';
import { Html } from '@react-three/drei';
import { useRobotStore } from '../store/useRobotStore';
import type { Mat4, Vec3 } from '../kinematics';

function applyRowMajorMat4(target: THREE.Matrix4, m: readonly number[]): void {
  target.set(
    m[0], m[1], m[2], m[3],
    m[4], m[5], m[6], m[7],
    m[8], m[9], m[10], m[11],
    m[12], m[13], m[14], m[15]
  );
}

interface TriadProps {
  frame: Mat4;
  axisLength: number;
  radius: number;
  coneRadius: number;
  coneLength: number;
}

const FrameTriad: React.FC<TriadProps> = ({
  frame,
  axisLength,
  radius,
  coneRadius,
  coneLength,
}) => {
  const groupRef = useRef<THREE.Group>(null);

  useLayoutEffect(() => {
    const grp = groupRef.current;
    if (!grp) return;
    grp.matrixAutoUpdate = false;
    applyRowMajorMat4(grp.matrix, frame);
    grp.matrixWorldNeedsUpdate = true;
  }, [frame]);

  const shaftLength = Math.max(1, axisLength - coneLength);

  return (
    <group ref={groupRef}>
      {/* Origin pin */}
      <mesh>
        <sphereGeometry args={[radius * 1.9, 12, 12]} />
        <meshBasicMaterial color="#e2e8f0" />
      </mesh>

      {/* +X Axis (Red #ef4444) */}
      <group rotation={[0, 0, -Math.PI / 2]}>
        <mesh position={[0, shaftLength * 0.5, 0]}>
          <cylinderGeometry args={[radius, radius, shaftLength, 10]} />
          <meshBasicMaterial color="#ef4444" />
        </mesh>
        <mesh position={[0, shaftLength + coneLength * 0.5, 0]}>
          <coneGeometry args={[coneRadius, coneLength, 12]} />
          <meshBasicMaterial color="#ef4444" />
        </mesh>
      </group>

      {/* +Y Axis (Green #22c55e) */}
      <group>
        <mesh position={[0, shaftLength * 0.5, 0]}>
          <cylinderGeometry args={[radius, radius, shaftLength, 10]} />
          <meshBasicMaterial color="#22c55e" />
        </mesh>
        <mesh position={[0, shaftLength + coneLength * 0.5, 0]}>
          <coneGeometry args={[coneRadius, coneLength, 12]} />
          <meshBasicMaterial color="#22c55e" />
        </mesh>
      </group>

      {/* +Z Axis (Blue #3b82f6) */}
      <group rotation={[Math.PI / 2, 0, 0]}>
        <mesh position={[0, shaftLength * 0.5, 0]}>
          <cylinderGeometry args={[radius, radius, shaftLength, 10]} />
          <meshBasicMaterial color="#3b82f6" />
        </mesh>
        <mesh position={[0, shaftLength + coneLength * 0.5, 0]}>
          <coneGeometry args={[coneRadius, coneLength, 12]} />
          <meshBasicMaterial color="#3b82f6" />
        </mesh>
      </group>
    </group>
  );
};

interface LabelEntry {
  key: string;
  text: string;
  position: Vec3;
  variant: 'base' | 'joint' | 'singular' | 'tcp';
}

const LABEL_BADGE_STYLES: Record<LabelEntry['variant'], React.CSSProperties> = {
  base: {
    background: 'rgba(11, 15, 23, 0.84)',
    border: '1px solid rgba(100, 116, 139, 0.7)',
    color: '#cbd5e1',
  },
  joint: {
    background: 'rgba(15, 23, 42, 0.84)',
    border: '1px solid rgba(56, 189, 248, 0.45)',
    color: '#e2e8f0',
  },
  singular: {
    background: 'rgba(69, 10, 10, 0.88)',
    border: '1px solid rgba(245, 158, 11, 0.9)',
    color: '#fde68a',
  },
  tcp: {
    background: 'rgba(8, 47, 73, 0.9)',
    border: '1px solid rgba(56, 189, 248, 0.9)',
    color: '#7dd3fc',
  },
};

export const DHFrameGizmos: React.FC = () => {
  const showFrames = useRobotStore((s) => s.showFrames);
  const showLabels = useRobotStore((s) => s.showLabels);
  const fk = useRobotStore((s) => s.fk);
  const config = useRobotStore((s) => s.config);
  const jacobian = useRobotStore((s) => s.jacobian);

  const hasTcpOffset =
    Math.abs(config.tcpOffset[0]) > 0.01 ||
    Math.abs(config.tcpOffset[1]) > 0.01 ||
    Math.abs(config.tcpOffset[2]) > 0.01;

  const affectedSet = useMemo(
    () => new Set(jacobian.singularities.affectedJoints),
    [jacobian.singularities.affectedJoints]
  );

  // Compute cleanly non-overlapping anchor positions for {0}, J1..J6, and TCP tags.
  const labels = useMemo<LabelEntry[]>(() => {
    if (!showLabels) return [];

    const pos = fk.jointPositions;
    const mid = (a: Vec3, b: Vec3, t: number): Vec3 => [
      a[0] + (b[0] - a[0]) * t,
      a[1] + (b[1] - a[1]) * t,
      a[2] + (b[2] - a[2]) * t,
    ];

    const j1Anchor: Vec3 = [pos[0][0], pos[0][1] - 74, pos[0][2] + Math.max(45, config.joints[0].dMm * 0.48)];
    const j2Anchor: Vec3 = [pos[1][0], pos[1][1] - 66, pos[1][2] + 18];
    const j3Anchor: Vec3 = [pos[2][0] - 28, pos[2][1] - 58, pos[2][2] + 34];
    const j4AnchorRaw = mid(pos[3], pos[4], 0.52);
    const j4Anchor: Vec3 = [j4AnchorRaw[0], j4AnchorRaw[1] - 52, j4AnchorRaw[2] + 22];
    const j5Anchor: Vec3 = [pos[4][0], pos[4][1] - 50, pos[4][2] + 34];
    const j6Mid = mid(pos[5], pos[6], 0.65);
    const j6Anchor: Vec3 = [j6Mid[0] + 18, j6Mid[1] + 44, j6Mid[2] + 10];
    const tcpAnchor: Vec3 = [fk.position[0] + 22, fk.position[1] - 32, fk.position[2] - 26];

    return [
      { key: 'frame-0', text: '{0}', position: [-52, -58, 14], variant: 'base' },
      { key: 'j1', text: 'J1', position: j1Anchor, variant: affectedSet.has(1) ? 'singular' : 'joint' },
      { key: 'j2', text: 'J2', position: j2Anchor, variant: affectedSet.has(2) ? 'singular' : 'joint' },
      { key: 'j3', text: 'J3', position: j3Anchor, variant: affectedSet.has(3) ? 'singular' : 'joint' },
      { key: 'j4', text: 'J4', position: j4Anchor, variant: affectedSet.has(4) ? 'singular' : 'joint' },
      { key: 'j5', text: 'J5', position: j5Anchor, variant: affectedSet.has(5) ? 'singular' : 'joint' },
      { key: 'j6', text: 'J6', position: j6Anchor, variant: affectedSet.has(6) ? 'singular' : 'joint' },
      { key: 'tcp', text: 'TCP', position: tcpAnchor, variant: 'tcp' },
    ];
  }, [showLabels, fk.jointPositions, fk.position, config.joints, affectedSet]);

  if (!showFrames && !showLabels) return null;

  return (
    <group name="dh-frame-gizmos">
      {/* RGB Coordinate Frame Triads for {0}..{6} and TCP */}
      {showFrames && (
        <group name="dh-triads">
          {fk.frames.map((frame, idx) => {
            const isBaseOrFlange = idx === 0 || idx === 6;
            return (
              <FrameTriad
                key={`frame-triad-${idx}`}
                frame={frame}
                axisLength={isBaseOrFlange ? 76 : 62}
                radius={isBaseOrFlange ? 1.65 : 1.35}
                coneRadius={isBaseOrFlange ? 4.4 : 3.6}
                coneLength={isBaseOrFlange ? 12.5 : 10.5}
              />
            );
          })}
          {hasTcpOffset && (
            <FrameTriad
              frame={fk.tcpTransform}
              axisLength={80}
              radius={1.75}
              coneRadius={4.6}
              coneLength={13.0}
            />
          )}
        </group>
      )}

      {/* Minimal Monospace Non-Interactive Joint & Frame Labels */}
      {showLabels && (
        <group name="dh-labels">
          {labels.map((label) => (
            <Html
              key={label.key}
              position={label.position}
              center
              zIndexRange={[10, 0]}
              style={{ pointerEvents: 'none', userSelect: 'none' }}
            >
              <div
                style={{
                  ...LABEL_BADGE_STYLES[label.variant],
                  fontFamily: "'JetBrains Mono', ui-monospace, SFMono-Regular, Menlo, monospace",
                  fontSize: '10px',
                  fontWeight: 600,
                  lineHeight: 1.15,
                  letterSpacing: '0.04em',
                  padding: '2px 5px',
                  borderRadius: '4px',
                  whiteSpace: 'nowrap',
                  pointerEvents: 'none',
                  userSelect: 'none',
                  boxShadow: '0 2px 6px rgba(0, 0, 0, 0.45)',
                }}
              >
                {label.text}
              </div>
            </Html>
          ))}
        </group>
      )}
    </group>
  );
};
