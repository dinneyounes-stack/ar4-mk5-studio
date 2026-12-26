import React, { useCallback, useEffect, useMemo } from 'react';
import * as THREE from 'three';
import type { ThreeEvent } from '@react-three/fiber';
import { TELEOP_DEFAULTS, WORKPIECE_TEMPLATES, type WorkpieceObject } from '../kinematics';
import { useRobotStore } from '../store/useRobotStore';

interface WorkpieceItemProps {
  obj: WorkpieceObject;
}

const WorkpieceItem: React.FC<WorkpieceItemProps> = React.memo(({ obj }) => {
  const tpl = WORKPIECE_TEMPLATES[obj.kind];
  const [dx, dy, dz] = obj.dimensionsMm;

  // Crisp edge geometry for box workpieces (steel cube & polymer block)
  const boxEdges = useMemo(() => {
    if (obj.kind === 'aluminum_cylinder') return null;
    const g = new THREE.BoxGeometry(dx + 0.4, dy + 0.4, dz + 0.4);
    const e = new THREE.EdgesGeometry(g);
    g.dispose();
    return e;
  }, [obj.kind, dx, dy, dz]);

  useEffect(() => {
    return () => {
      boxEdges?.dispose();
    };
  }, [boxEdges]);

  const statusRimColor = obj.attachedToTcp
    ? '#38bdf8'
    : obj.placedInTarget
      ? '#10b981'
      : null;

  const quatTuple: [number, number, number, number] = [
    obj.quaternion.x,
    obj.quaternion.y,
    obj.quaternion.z,
    obj.quaternion.w,
  ];

  // Alt/Option + Click raycast targeting directly over this workpiece in Teleop mode
  const handleAltClick = useCallback(
    (e: ThreeEvent<MouseEvent>) => {
      if (!e.altKey || obj.attachedToTcp) return;
      const state = useRobotStore.getState();
      if (!state.teleopEnabled) return;
      e.stopPropagation();

      const topZ = obj.position[2] + obj.heightMm * 0.5;
      const hoverZ = topZ + TELEOP_DEFAULTS.clickHoverOffsetMm;
      state.setClickTarget({
        position: [obj.position[0], obj.position[1], topZ],
        targetTcpPos: [obj.position[0], obj.position[1], hoverZ],
        label: obj.name,
        workpieceId: obj.id,
        createdAtMs: Date.now(),
      });
    },
    [obj]
  );

  return (
    <group
      position={obj.position}
      quaternion={quatTuple}
      name={`workpiece-${obj.id}`}
      onClick={handleAltClick}
    >
      {/* 1. Ferrous Brushed Steel Cube (40×40×40 mm) */}
      {obj.kind === 'steel_cube' && (
        <group>
          <mesh castShadow receiveShadow>
            <boxGeometry args={[dx, dy, dz]} />
            <meshStandardMaterial
              color={tpl.color}
              metalness={tpl.metalness}
              roughness={tpl.roughness}
              emissive={statusRimColor ?? '#000000'}
              emissiveIntensity={obj.attachedToTcp ? 0.22 : obj.placedInTarget ? 0.14 : 0}
            />
          </mesh>
          {/* Subtle dark chamfered steel edge lines */}
          {boxEdges && (
            <lineSegments geometry={boxEdges}>
              <lineBasicMaterial
                color={statusRimColor ?? '#334155'}
                transparent
                opacity={statusRimColor ? 0.95 : 0.65}
              />
            </lineSegments>
          )}
          {/* Ferrous / Magnetic target disc emblem on top face (+Z) */}
          <mesh position={[0, 0, dz * 0.5 + 0.18]}>
            <ringGeometry args={[7.5, 10.5, 24]} />
            <meshBasicMaterial color="#1e293b" side={THREE.DoubleSide} />
          </mesh>
          <mesh position={[0, 0, dz * 0.5 + 0.24]}>
            <circleGeometry args={[3.5, 16]} />
            <meshStandardMaterial color="#cbd5e1" metalness={0.92} roughness={0.18} />
          </mesh>
          <mesh position={[0, 0, dz * 0.5 + 0.26]}>
            <ringGeometry args={[11.2, 12.2, 24]} />
            <meshBasicMaterial color={statusRimColor ?? '#38bdf8'} transparent opacity={0.8} side={THREE.DoubleSide} />
          </mesh>
        </group>
      )}

      {/* 2. Non-Ferrous Turned Brushed Aluminum Cylinder (Ø36×50 mm, axis along Z!) */}
      {obj.kind === 'aluminum_cylinder' && (
        <group>
          <mesh rotation={[Math.PI / 2, 0, 0]} castShadow receiveShadow>
            <cylinderGeometry args={[obj.radiusMm ?? 18, obj.radiusMm ?? 18, dz, 36]} />
            <meshStandardMaterial
              color={tpl.color}
              metalness={tpl.metalness}
              roughness={tpl.roughness}
              emissive={statusRimColor ?? '#000000'}
              emissiveIntensity={obj.attachedToTcp ? 0.22 : obj.placedInTarget ? 0.14 : 0}
            />
          </mesh>
          {/* Top & bottom turned lathe chamfer accent rings */}
          <mesh position={[0, 0, dz * 0.5 + 0.12]}>
            <ringGeometry args={[(obj.radiusMm ?? 18) * 0.42, (obj.radiusMm ?? 18) * 0.48, 28]} />
            <meshBasicMaterial color="#475569" side={THREE.DoubleSide} />
          </mesh>
          <mesh position={[0, 0, dz * 0.5 + 0.16]}>
            <torusGeometry args={[(obj.radiusMm ?? 18) - 0.5, 0.85, 10, 36]} />
            <meshBasicMaterial
              color={statusRimColor ?? '#64748b'}
              transparent
              opacity={statusRimColor ? 0.95 : 0.6}
            />
          </mesh>
          <mesh position={[0, 0, -dz * 0.5 + 0.6]}>
            <torusGeometry args={[(obj.radiusMm ?? 18) + 0.4, 0.8, 10, 36]} />
            <meshBasicMaterial
              color={statusRimColor ?? '#475569'}
              transparent
              opacity={statusRimColor ? 0.9 : 0.4}
            />
          </mesh>
        </group>
      )}

      {/* 3. Non-Ferrous Satin Amber Delrin/POM Polymer Block (45×35×30 mm) */}
      {obj.kind === 'polymer_block' && (
        <group>
          <mesh castShadow receiveShadow>
            <boxGeometry args={[dx, dy, dz]} />
            <meshStandardMaterial
              color={tpl.color}
              metalness={tpl.metalness}
              roughness={tpl.roughness}
              emissive={statusRimColor ?? '#000000'}
              emissiveIntensity={obj.attachedToTcp ? 0.25 : obj.placedInTarget ? 0.16 : 0}
            />
          </mesh>
          {/* Crisp machined edge outline */}
          {boxEdges && (
            <lineSegments geometry={boxEdges}>
              <lineBasicMaterial
                color={statusRimColor ?? '#92400e'}
                transparent
                opacity={statusRimColor ? 0.95 : 0.7}
              />
            </lineSegments>
          )}
          {/* Subtle recessed top pocket trim on polymer block */}
          <mesh position={[0, 0, dz * 0.5 + 0.14]}>
            <planeGeometry args={[dx * 0.68, dy * 0.62]} />
            <meshStandardMaterial color="#d97706" metalness={0.05} roughness={0.62} />
          </mesh>
        </group>
      )}

      {/* Subtle bottom base glow halo when successfully placed in Outfeed Target Slot */}
      {obj.placedInTarget && !obj.attachedToTcp && (
        <mesh position={[0, 0, -dz * 0.5 + 0.45]}>
          <ringGeometry
            args={[
              Math.max(dx, dy) * 0.56,
              Math.max(dx, dy) * 0.65,
              32,
            ]}
          />
          <meshBasicMaterial color="#10b981" transparent opacity={0.62} side={THREE.DoubleSide} />
        </mesh>
      )}
    </group>
  );
});
WorkpieceItem.displayName = 'WorkpieceItem';

export const WorkpieceMeshes: React.FC = () => {
  const workpieces = useRobotStore((s) => s.workpieces);

  if (workpieces.length === 0) return null;

  return (
    <group name="workcell-workpieces">
      {workpieces.map((obj) => (
        <WorkpieceItem key={obj.id} obj={obj} />
      ))}
    </group>
  );
};
