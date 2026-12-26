import React, { useMemo, useRef } from 'react';
import * as THREE from 'three';
import { useFrame } from '@react-three/fiber';
import { Line } from '@react-three/drei';
import { computeFK, sampleTrajectoryAtTime, type Vec3 } from '../kinematics';
import { useRobotStore } from '../store/useRobotStore';

const REACHABLE_COLOR = new THREE.Color('#38bdf8');
const UNREACHABLE_COLOR = new THREE.Color('#ef4444');

export const TrajectoryTrail: React.FC = () => {
  const showTrajectoryPath = useRobotStore((s) => s.showTrajectoryPath);
  const trajectory = useRobotStore((s) => s.trajectory);
  const waypoints = useRobotStore((s) => s.waypoints);
  const config = useRobotStore((s) => s.config);
  const playbackTimeSec = useRobotStore((s) => s.playbackTimeSec);
  const isPlaying = useRobotStore((s) => s.isPlaying);

  const beaconHaloRef = useRef<THREE.Mesh>(null);
  const lineRevRef = useRef(0);

  // Build per-segment point pairs & vertex colors (cyan = reachable, crimson = unreachable)
  const segmentData = useMemo(() => {
    lineRevRef.current += 1;
    if (!trajectory || trajectory.samples.length < 2) {
      return null;
    }

    const { samples } = trajectory;
    const points: Vec3[] = [];
    const colors: THREE.Color[] = [];
    const unreachablePoints: Vec3[] = [];

    for (let i = 0; i < samples.length - 1; i++) {
      const a = samples[i];
      const b = samples[i + 1];
      const segReachable = a.reachable && b.reachable;
      const col = segReachable ? REACHABLE_COLOR : UNREACHABLE_COLOR;

      points.push(a.position, b.position);
      colors.push(col, col);

      if (!a.reachable && i % 2 === 0) {
        unreachablePoints.push(a.position);
      }
    }

    return {
      rev: lineRevRef.current,
      points,
      colors,
      unreachablePoints,
    };
  }, [trajectory]);

  // Compute FK TCP positions for all waypoints
  const waypointPositions = useMemo(() => {
    return waypoints.map((wp, idx) => {
      const fk = computeFK(wp.joints, config);
      const isFirst = idx === 0;
      const isLast = idx === waypoints.length - 1 && waypoints.length > 1;
      return {
        id: wp.id,
        position: fk.position,
        color: isFirst ? '#10b981' : isLast ? '#a855f7' : '#38bdf8',
      };
    });
  }, [waypoints, config]);

  // Current TCP beacon position at playbackTimeSec
  const activeSample = useMemo(() => {
    if (!trajectory || trajectory.samples.length === 0) return null;
    return sampleTrajectoryAtTime(trajectory, playbackTimeSec);
  }, [trajectory, playbackTimeSec]);

  useFrame((state) => {
    if (!beaconHaloRef.current) return;
    const freq = isPlaying ? 7.0 : 2.8;
    const scale = 1.0 + 0.22 * Math.sin(state.clock.elapsedTime * freq);
    beaconHaloRef.current.scale.set(scale, scale, scale);
  });

  if (!showTrajectoryPath) return null;

  return (
    <group name="trajectory-trail">
      {/* Per-segment colored TCP trajectory curve (thick WebGL2 LineSegments2) */}
      {segmentData && segmentData.points.length >= 2 && (
        <Line
          key={`traj-line-${segmentData.rev}`}
          segments
          points={segmentData.points}
          vertexColors={segmentData.colors}
          lineWidth={2.6}
          transparent
          opacity={0.94}
        />
      )}

      {/* Subtle crimson warning beads along unreachable Cartesian segments */}
      {segmentData &&
        segmentData.unreachablePoints.map((pt, idx) => (
          <mesh key={`unreach-${idx}`} position={pt}>
            <sphereGeometry args={[3.6, 10, 10]} />
            <meshBasicMaterial color="#ef4444" />
          </mesh>
        ))}

      {/* Waypoint FK TCP markers */}
      {waypointPositions.map((wp) => (
        <group key={wp.id} position={wp.position}>
          <mesh>
            <sphereGeometry args={[6.2, 16, 16]} />
            <meshStandardMaterial
              color={wp.color}
              emissive={wp.color}
              emissiveIntensity={0.85}
              roughness={0.25}
              metalness={0.2}
            />
          </mesh>
          <mesh>
            <sphereGeometry args={[9.5, 14, 14]} />
            <meshBasicMaterial color={wp.color} transparent opacity={0.22} depthWrite={false} />
          </mesh>
        </group>
      ))}

      {/* Animated amber beacon sphere at current playbackTimeSec */}
      {activeSample && (
        <group position={activeSample.position} name="trajectory-playback-beacon">
          <mesh>
            <sphereGeometry args={[8.5, 20, 20]} />
            <meshStandardMaterial
              color={activeSample.reachable ? '#f59e0b' : '#ef4444'}
              emissive={activeSample.reachable ? '#f59e0b' : '#ef4444'}
              emissiveIntensity={1.2}
              roughness={0.18}
              metalness={0.25}
            />
          </mesh>
          <mesh ref={beaconHaloRef}>
            <sphereGeometry args={[14.5, 18, 18]} />
            <meshBasicMaterial
              color={activeSample.reachable ? '#fbbf24' : '#ef4444'}
              transparent
              opacity={0.28}
              depthWrite={false}
            />
          </mesh>
        </group>
      )}
    </group>
  );
};
