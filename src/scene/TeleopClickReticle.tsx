import React, { useEffect, useMemo, useRef, useState } from 'react';
import * as THREE from 'three';
import { useFrame } from '@react-three/fiber';
import type { TeleopClickTarget } from '../kinematics';
import { useRobotStore } from '../store/useRobotStore';

const RETICLE_MIN_SHOW_MS = 2000;
const RETICLE_POST_ARRIVE_FADE_MS = 850;

export const TeleopClickReticle: React.FC = () => {
  const clickTarget = useRobotStore((s) => s.clickTarget);
  const teleopEnabled = useRobotStore((s) => s.teleopEnabled);

  const [visibleTarget, setVisibleTarget] = useState<TeleopClickTarget | null>(null);
  const fadeUntilRef = useRef<number>(0);
  const fadeStartRef = useRef<number>(0);
  const isActiveRef = useRef<boolean>(false);

  const outerRingRef = useRef<THREE.Mesh>(null);
  const diamondRef = useRef<THREE.Group>(null);
  const rootGroupRef = useRef<THREE.Group>(null);

  useEffect(() => {
    if (!teleopEnabled) {
      isActiveRef.current = false;
      setVisibleTarget(null);
      return;
    }

    if (clickTarget) {
      isActiveRef.current = true;
      setVisibleTarget(clickTarget);
      fadeStartRef.current = 0;
      fadeUntilRef.current = Date.now() + RETICLE_MIN_SHOW_MS;
    } else if (isActiveRef.current) {
      isActiveRef.current = false;
      const now = Date.now();
      const endMs = Math.max(fadeUntilRef.current, now + RETICLE_POST_ARRIVE_FADE_MS);
      fadeStartRef.current = now;
      fadeUntilRef.current = endMs;
    }
  }, [clickTarget, teleopEnabled]);

  // Dashed vertical alignment ticks from clicked surface Z up to targetTcpPos Z
  const verticalDashes = useMemo(() => {
    if (!visibleTarget) return [];
    const z0 = visibleTarget.position[2] + 1.5;
    const z1 = visibleTarget.targetTcpPos[2] - 6;
    const span = z1 - z0;
    if (span < 4) return [];

    const step = 9.0;
    const dashLen = 4.8;
    const out: Array<{ z: number; len: number }> = [];
    for (let z = z0; z < z1; z += step) {
      const len = Math.min(dashLen, z1 - z);
      if (len < 1.5) break;
      out.push({ z: z + len * 0.5, len });
    }
    return out;
  }, [visibleTarget]);

  useFrame((state, delta) => {
    if (!visibleTarget) return;

    const t = state.clock.elapsedTime;

    // Pulse outer ground ring
    if (outerRingRef.current) {
      const s = 1 + 0.14 * Math.sin(t * 6.0);
      outerRingRef.current.scale.set(s, s, 1);
    }

    // Gently spin & bob target hover diamond
    if (diamondRef.current) {
      diamondRef.current.rotation.z += Math.min(delta, 0.05) * 1.9;
    }

    // Smooth opacity fade-out after click target arrives/clears
    let alpha = 1.0;
    if (!isActiveRef.current) {
      const now = Date.now();
      if (now >= fadeUntilRef.current) {
        setVisibleTarget(null);
        return;
      }
      const totalFade = Math.max(1, fadeUntilRef.current - fadeStartRef.current);
      const remaining = Math.max(0, fadeUntilRef.current - now);
      alpha = Math.min(1, remaining / totalFade);
    }

    if (rootGroupRef.current) {
      rootGroupRef.current.traverse((obj) => {
        if (obj instanceof THREE.Mesh) {
          const mat = obj.material;
          if (mat instanceof THREE.MeshBasicMaterial || mat instanceof THREE.MeshStandardMaterial) {
            const baseOpacity = (obj.userData.baseOpacity as number | undefined) ?? 0.85;
            mat.opacity = baseOpacity * alpha;
          }
        }
      });
    }
  });

  if (!visibleTarget || !teleopEnabled) return null;

  const [px, py, pz] = visibleTarget.position;
  const [tx, ty, tz] = visibleTarget.targetTcpPos;

  return (
    <group ref={rootGroupRef} name="teleop-click-reticle">
      {/* Ground / surface target crosshair & pulsing cyan outer ring */}
      <group position={[px, py, pz + 0.85]}>
        <mesh ref={outerRingRef} userData={{ baseOpacity: 0.9 }}>
          <ringGeometry args={[17.5, 21.0, 40]} />
          <meshBasicMaterial color="#22d3ee" transparent opacity={0.9} side={THREE.DoubleSide} depthWrite={false} />
        </mesh>

        <mesh userData={{ baseOpacity: 0.45 }}>
          <ringGeometry args={[10.5, 12.2, 32]} />
          <meshBasicMaterial color="#38bdf8" transparent opacity={0.45} side={THREE.DoubleSide} depthWrite={false} />
        </mesh>

        {/* Center dot */}
        <mesh userData={{ baseOpacity: 0.95 }}>
          <circleGeometry args={[3.2, 16]} />
          <meshBasicMaterial color="#7dd3fc" transparent opacity={0.95} side={THREE.DoubleSide} depthWrite={false} />
        </mesh>

        {/* 4 Inner crosshair ticks */}
        <mesh position={[19, 0, 0]} userData={{ baseOpacity: 0.9 }}>
          <planeGeometry args={[14, 1.8]} />
          <meshBasicMaterial color="#38bdf8" transparent opacity={0.9} side={THREE.DoubleSide} depthWrite={false} />
        </mesh>
        <mesh position={[-19, 0, 0]} userData={{ baseOpacity: 0.9 }}>
          <planeGeometry args={[14, 1.8]} />
          <meshBasicMaterial color="#38bdf8" transparent opacity={0.9} side={THREE.DoubleSide} depthWrite={false} />
        </mesh>
        <mesh position={[0, 19, 0]} userData={{ baseOpacity: 0.9 }}>
          <planeGeometry args={[1.8, 14]} />
          <meshBasicMaterial color="#38bdf8" transparent opacity={0.9} side={THREE.DoubleSide} depthWrite={false} />
        </mesh>
        <mesh position={[0, -19, 0]} userData={{ baseOpacity: 0.9 }}>
          <planeGeometry args={[1.8, 14]} />
          <meshBasicMaterial color="#38bdf8" transparent opacity={0.9} side={THREE.DoubleSide} depthWrite={false} />
        </mesh>
      </group>

      {/* Dashed vertical alignment guide from clicked point up to targetTcpPos */}
      {verticalDashes.map((dash, idx) => (
        <mesh
          key={`reticle-dash-${idx}`}
          position={[px, py, dash.z]}
          rotation={[Math.PI / 2, 0, 0]}
          userData={{ baseOpacity: 0.65 }}
        >
          <cylinderGeometry args={[0.9, 0.9, dash.len, 8]} />
          <meshBasicMaterial color="#38bdf8" transparent opacity={0.65} depthWrite={false} />
        </mesh>
      ))}

      {/* Glowing target hover diamond at targetTcpPos */}
      <group ref={diamondRef} position={[tx, ty, tz]}>
        <mesh userData={{ baseOpacity: 0.85 }}>
          <octahedronGeometry args={[6.2, 0]} />
          <meshStandardMaterial
            color="#38bdf8"
            emissive="#22d3ee"
            emissiveIntensity={1.1}
            transparent
            opacity={0.85}
            roughness={0.2}
          />
        </mesh>
        <mesh userData={{ baseOpacity: 0.7 }}>
          <octahedronGeometry args={[10.5, 0]} />
          <meshBasicMaterial color="#7dd3fc" wireframe transparent opacity={0.7} depthWrite={false} />
        </mesh>
      </group>
    </group>
  );
};
