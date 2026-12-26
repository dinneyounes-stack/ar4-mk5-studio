import React, { useMemo, useRef } from 'react';
import * as THREE from 'three';
import { useFrame } from '@react-three/fiber';
import type { Vec3 } from '../kinematics';
import { useRobotStore } from '../store/useRobotStore';

const UP_Y = new THREE.Vector3(0, 1, 0);

interface DashedBridgeProps {
  pointA: Vec3;
  pointB: Vec3;
}

/** Crisp 3D dashed crimson connector between two colliding capsule closest points. */
const DashedCollisionBridge: React.FC<DashedBridgeProps> = ({ pointA, pointB }) => {
  const dashes = useMemo(() => {
    const dx = pointB[0] - pointA[0];
    const dy = pointB[1] - pointA[1];
    const dz = pointB[2] - pointA[2];
    const dist = Math.hypot(dx, dy, dz);
    if (dist < 1.0) return [];

    const dir = new THREE.Vector3(dx / dist, dy / dist, dz / dist);
    const quat = new THREE.Quaternion().setFromUnitVectors(UP_Y, dir);
    const qTuple: [number, number, number, number] = [quat.x, quat.y, quat.z, quat.w];

    const step = 11;
    const dashLen = 6.5;
    const segments: Array<{ pos: Vec3; len: number; quat: [number, number, number, number] }> = [];
    for (let s = 0; s < dist; s += step) {
      const segLen = Math.min(dashLen, dist - s);
      if (segLen < 1.5) break;
      const mid = s + segLen * 0.5;
      segments.push({
        pos: [pointA[0] + dir.x * mid, pointA[1] + dir.y * mid, pointA[2] + dir.z * mid],
        len: segLen,
        quat: qTuple,
      });
    }
    return segments;
  }, [pointA, pointB]);

  return (
    <group>
      {dashes.map((seg, i) => (
        <mesh key={i} position={seg.pos} quaternion={seg.quat}>
          <cylinderGeometry args={[2.0, 2.0, seg.len, 8]} />
          <meshBasicMaterial color="#ef4444" transparent opacity={0.95} />
        </mesh>
      ))}
    </group>
  );
};

export const CollisionVisuals: React.FC = () => {
  const safety = useRobotStore((s) => s.safety);
  const collision = useRobotStore((s) => s.collision);
  const floorClampActive = useRobotStore((s) => s.floorClampActive);

  const floorRingOuterRef = useRef<THREE.Mesh>(null);
  const floorRingInnerRef = useRef<THREE.Mesh>(null);
  const selfGroupRef = useRef<THREE.Group>(null);

  const floorClearanceMm = collision.floor.minZMm - (safety.floorZMm + safety.floorMarginMm);
  const atFloorStop = safety.floorLimitEnabled && floorClearanceMm <= 0.5;
  const showFloorWarning =
    floorClampActive ||
    collision.floor.violated ||
    (safety.floorLimitEnabled && floorClearanceMm < 6.0);
  const isFloorCritical = floorClampActive || collision.floor.violated || atFloorStop;
  const floorColor = isFloorCritical ? '#ef4444' : '#f59e0b';

  useFrame((state) => {
    const t = state.clock.elapsedTime;
    if (showFloorWarning) {
      const pulseOuter = 1 + 0.16 * Math.sin(t * 7.2);
      const pulseInner = 1 + 0.08 * Math.sin(t * 7.2 + 1.2);
      if (floorRingOuterRef.current) {
        floorRingOuterRef.current.scale.set(pulseOuter, pulseOuter, 1);
      }
      if (floorRingInnerRef.current) {
        floorRingInnerRef.current.scale.set(pulseInner, pulseInner, 1);
      }
    }
    if (collision.selfCollision && selfGroupRef.current) {
      const pulseSelf = 1 + 0.14 * Math.sin(t * 9.0);
      selfGroupRef.current.children.forEach((child) => {
        child.traverse((node) => {
          if (node.name === 'collision-halo') {
            node.scale.set(pulseSelf, pulseSelf, pulseSelf);
          }
        });
      });
    }
  });

  if (!showFloorWarning && !collision.selfCollision) return null;

  const lowest = collision.floor.lowestPoint;

  return (
    <group name="collision-visuals">
      {/* 1. Pulsing Floor Clearance / Ground-Limit Warning Ring & Crosshairs on Worktable */}
      {showFloorWarning && (
        <group
          position={[lowest[0], lowest[1], safety.floorZMm + 0.85]}
          name="floor-warning-ring"
        >
          {/* Translucent danger disc */}
          <mesh>
            <circleGeometry args={[32, 36]} />
            <meshBasicMaterial
              color={floorColor}
              transparent
              opacity={isFloorCritical ? 0.22 : 0.11}
              side={THREE.DoubleSide}
              depthWrite={false}
            />
          </mesh>

          {/* Inner crisp warning ring */}
          <mesh ref={floorRingInnerRef}>
            <ringGeometry args={[20, 24, 36]} />
            <meshBasicMaterial
              color={floorColor}
              transparent
              opacity={0.92}
              side={THREE.DoubleSide}
              depthWrite={false}
            />
          </mesh>

          {/* Outer pulsing ripple ring */}
          <mesh ref={floorRingOuterRef}>
            <ringGeometry args={[34, 37.5, 40]} />
            <meshBasicMaterial
              color={floorColor}
              transparent
              opacity={0.65}
              side={THREE.DoubleSide}
              depthWrite={false}
            />
          </mesh>

          {/* Crisp target crosshairs */}
          <mesh>
            <planeGeometry args={[52, 2.2]} />
            <meshBasicMaterial color={floorColor} transparent opacity={0.85} depthWrite={false} />
          </mesh>
          <mesh>
            <planeGeometry args={[2.2, 52]} />
            <meshBasicMaterial color={floorColor} transparent opacity={0.85} depthWrite={false} />
          </mesh>
        </group>
      )}

      {/* 2. Self-Collision Crimson Warning Spheres + Dashed 3D Bridge Line */}
      {collision.selfCollision && collision.selfCollisionPairs.length > 0 && (
        <group ref={selfGroupRef} name="self-collision-markers">
          {collision.selfCollisionPairs.map((pair, idx) => (
            <group key={`self-col-${pair.linkA}-${pair.linkB}-${idx}`}>
              {/* Point A crimson core & pulsing halo */}
              <group position={pair.pointA}>
                <mesh>
                  <sphereGeometry args={[9.5, 16, 16]} />
                  <meshStandardMaterial
                    color="#ef4444"
                    emissive="#ef4444"
                    emissiveIntensity={1.5}
                    roughness={0.2}
                  />
                </mesh>
                <mesh name="collision-halo">
                  <sphereGeometry args={[17, 16, 16]} />
                  <meshBasicMaterial color="#ef4444" transparent opacity={0.32} depthWrite={false} />
                </mesh>
              </group>

              {/* Point B crimson core & pulsing halo */}
              <group position={pair.pointB}>
                <mesh>
                  <sphereGeometry args={[9.5, 16, 16]} />
                  <meshStandardMaterial
                    color="#ef4444"
                    emissive="#ef4444"
                    emissiveIntensity={1.5}
                    roughness={0.2}
                  />
                </mesh>
                <mesh name="collision-halo">
                  <sphereGeometry args={[17, 16, 16]} />
                  <meshBasicMaterial color="#ef4444" transparent opacity={0.32} depthWrite={false} />
                </mesh>
              </group>

              {/* Dashed 3D crimson connector between closest colliding capsule points */}
              <DashedCollisionBridge pointA={pair.pointA} pointB={pair.pointB} />
            </group>
          ))}
        </group>
      )}
    </group>
  );
};
