import React, { useLayoutEffect, useMemo, useRef } from 'react';
import * as THREE from 'three';
import type { CadMaterialRole, LinkIndex } from './ar4CadManifest';
import { AR4_GLB_BUNDLES, type GlbLinkBundle } from './glbManifest';
import {
  ensureArmGlbBundlesLoaded,
  getCachedGlbBundle,
  type ExtractedGlbPrimitive,
} from './glbLoader';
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

// ============================================================================
// Premium CAD Materials by MaterialRole (shared & singularity-tinted variants)
// ============================================================================

interface MaterialSpec {
  color: string;
  metalness: number;
  roughness: number;
}

const ROLE_MATERIAL_SPECS: Record<CadMaterialRole, MaterialSpec> = {
  aluminum: { color: '#c8cdd4', metalness: 0.76, roughness: 0.30 },
  darkMetal: { color: '#3b4758', metalness: 0.68, roughness: 0.38 },
  motor: { color: '#1b2029', metalness: 0.32, roughness: 0.62 },
  pulley: { color: '#d4a017', metalness: 0.82, roughness: 0.28 },
  bearing: { color: '#9fb0c4', metalness: 0.90, roughness: 0.20 },
  accent: { color: '#e06d53', metalness: 0.55, roughness: 0.35 },
  polymer: { color: '#1e2736', metalness: 0.12, roughness: 0.74 },
};

type HighlightState = 'none' | 'amber' | 'crimson';

function createRoleMaterials(): Record<HighlightState, Record<CadMaterialRole, THREE.MeshStandardMaterial>> {
  const buildSet = (highlight: HighlightState) => {
    const out = {} as Record<CadMaterialRole, THREE.MeshStandardMaterial>;
    const roles = Object.keys(ROLE_MATERIAL_SPECS) as CadMaterialRole[];
    for (const role of roles) {
      const spec = ROLE_MATERIAL_SPECS[role];
      const baseColor = new THREE.Color(spec.color);
      let emissive = '#000000';
      let emissiveIntensity = 0;

      if (highlight === 'amber') {
        baseColor.lerp(new THREE.Color('#f59e0b'), 0.24);
        emissive = '#f59e0b';
        emissiveIntensity = 0.32;
      } else if (highlight === 'crimson') {
        baseColor.lerp(new THREE.Color('#ef4444'), 0.32);
        emissive = '#ef4444';
        emissiveIntensity = 0.44;
      }

      out[role] = new THREE.MeshStandardMaterial({
        color: baseColor,
        metalness: spec.metalness,
        roughness: spec.roughness,
        emissive: new THREE.Color(emissive),
        emissiveIntensity,
      });
    }
    return out;
  };

  return {
    none: buildSet('none'),
    amber: buildSet('amber'),
    crimson: buildSet('crimson'),
  };
}

let sharedMaterialSets: Record<HighlightState, Record<CadMaterialRole, THREE.MeshStandardMaterial>> | null = null;
function getMaterialSets() {
  if (!sharedMaterialSets) {
    sharedMaterialSets = createRoleMaterials();
  }
  return sharedMaterialSets;
}

// ============================================================================
// Subcomponents
// ============================================================================

interface GlbPrimitiveMeshProps {
  prim: ExtractedGlbPrimitive;
  material: THREE.MeshStandardMaterial;
}

const GlbPrimitiveMesh: React.FC<GlbPrimitiveMeshProps> = React.memo(({ prim, material }) => {
  const meshRef = useRef<THREE.Mesh>(null);

  useLayoutEffect(() => {
    const mesh = meshRef.current;
    if (!mesh) return;
    mesh.matrixAutoUpdate = false;
    mesh.matrix.copy(prim.matrix);
    mesh.matrixWorldNeedsUpdate = true;
  }, [prim.matrix]);

  if (!prim.geometry.attributes.position) return null;

  return (
    <mesh
      ref={meshRef}
      name={prim.name}
      geometry={prim.geometry}
      material={material}
      dispose={null}
      castShadow
      receiveShadow
    />
  );
});
GlbPrimitiveMesh.displayName = 'GlbPrimitiveMesh';

interface CadLinkGroupProps {
  linkIndex: LinkIndex;
  frame: Mat4;
  bundles: GlbLinkBundle[];
  highlight: HighlightState;
  children?: React.ReactNode;
}

const CadLinkGroup: React.FC<CadLinkGroupProps> = ({
  linkIndex,
  frame,
  bundles,
  highlight,
  children,
}) => {
  const groupRef = useRef<THREE.Group>(null);
  const materials = getMaterialSets()[highlight];

  useLayoutEffect(() => {
    const grp = groupRef.current;
    if (!grp) return;
    grp.matrixAutoUpdate = false;
    applyRowMajorMat4(grp.matrix, frame);
    grp.matrixWorldNeedsUpdate = true;
  }, [frame]);

  return (
    <group ref={groupRef} name={`cad-link-${linkIndex}`}>
      {bundles.map((bundle) => {
        const prims = getCachedGlbBundle(bundle.path) ?? [];
        return prims.map((prim) => (
          <GlbPrimitiveMesh
            key={prim.key}
            prim={prim}
            material={materials[prim.materialRole ?? 'aluminum']}
          />
        ));
      })}
      {children}
    </group>
  );
};

interface SingularityJointHaloProps {
  jointNumber: number; // 1..6
  axisFrame: Mat4;
  dMm: number;
  color: string;
}

const HALO_RADII: Record<number, number> = {
  1: 74,
  2: 60,
  3: 50,
  4: 42,
  5: 40,
  6: 34,
};

const SingularityJointHalo: React.FC<SingularityJointHaloProps> = ({
  jointNumber,
  axisFrame,
  dMm,
  color,
}) => {
  const groupRef = useRef<THREE.Group>(null);

  useLayoutEffect(() => {
    const grp = groupRef.current;
    if (!grp) return;
    grp.matrixAutoUpdate = false;
    applyRowMajorMat4(grp.matrix, axisFrame);
    grp.matrixWorldNeedsUpdate = true;
  }, [axisFrame]);

  const zOffset = useMemo(() => {
    if (jointNumber === 1) return dMm * 0.52;
    if (jointNumber === 4) return dMm * 0.45;
    if (jointNumber === 6) return dMm * 0.65;
    return 0;
  }, [jointNumber, dMm]);

  const radius = HALO_RADII[jointNumber] ?? 44;

  return (
    <group ref={groupRef}>
      <group position={[0, 0, zOffset]}>
        {/* Outer glowing warning halo concentric with joint rotation axis Z_{i-1} */}
        <mesh>
          <torusGeometry args={[radius, 3.0, 16, 56]} />
          <meshBasicMaterial color={color} transparent opacity={0.9} />
        </mesh>
        <mesh>
          <torusGeometry args={[radius + 8, 1.4, 12, 56]} />
          <meshBasicMaterial color={color} transparent opacity={0.45} />
        </mesh>
      </group>
    </group>
  );
};

interface TcpOffsetIndicatorProps {
  tcpOffset: Vec3;
}

const TcpOffsetIndicator: React.FC<TcpOffsetIndicatorProps> = ({ tcpOffset }) => {
  const [tx, ty, tz] = tcpOffset;
  const length = Math.hypot(tx, ty, tz);

  const rodTransform = useMemo(() => {
    if (length < 0.01) return null;
    const dir = new THREE.Vector3(tx / length, ty / length, tz / length);
    const quat = new THREE.Quaternion().setFromUnitVectors(UP_Y, dir);
    return {
      position: [tx * 0.5, ty * 0.5, tz * 0.5] as [number, number, number],
      quaternion: [quat.x, quat.y, quat.z, quat.w] as [number, number, number, number],
    };
  }, [tx, ty, tz, length]);

  if (!rodTransform) return null;

  return (
    <group name="cad-tcp-offset-indicator">
      {/* Small collar mounted at Frame {6} flange origin */}
      <mesh rotation={[Math.PI / 2, 0, 0]} castShadow>
        <cylinderGeometry args={[7, 9, 5, 20]} />
        <meshStandardMaterial color="#3b4758" metalness={0.75} roughness={0.3} />
      </mesh>
      {/* Pointer rod from (0,0,0) to tcpOffset */}
      <mesh position={rodTransform.position} quaternion={rodTransform.quaternion} castShadow>
        <cylinderGeometry args={[2.5, 3.2, length, 16]} />
        <meshStandardMaterial
          color="#7dd3fc"
          metalness={0.55}
          roughness={0.28}
          emissive="#0284c7"
          emissiveIntensity={0.35}
        />
      </mesh>
      {/* Glowing TCP tip sphere */}
      <mesh position={[tx, ty, tz]}>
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
  );
};

// ============================================================================
// Main Real AR4-MK5 CAD Mesh Rig Component
// ============================================================================

const LINK_INDICES: readonly LinkIndex[] = [0, 1, 2, 3, 4, 5, 6];

export const CadRobotArm: React.FC = () => {
  // Triggers React Suspense once until all compressed GLB link bundles are loaded & cached.
  ensureArmGlbBundlesLoaded();

  const fk = useRobotStore((s) => s.fk);
  const config = useRobotStore((s) => s.config);
  const showCots = useRobotStore((s) => s.showCots);
  const jacobian = useRobotStore((s) => s.jacobian);
  const collision = useRobotStore((s) => s.collision);
  const floorClampActive = useRobotStore((s) => s.floorClampActive);
  const eoatType = useRobotStore((s) => s.eoatType);

  // Group compressed GLB bundles by linkIndex (0..6), filtering out COTS when !showCots.
  const bundlesByLink = useMemo(() => {
    const grouped: Record<LinkIndex, GlbLinkBundle[]> = {
      0: [],
      1: [],
      2: [],
      3: [],
      4: [],
      5: [],
      6: [],
    };
    for (const bundle of AR4_GLB_BUNDLES) {
      if (bundle.isCots && !showCots) continue;
      grouped[bundle.linkIndex].push(bundle);
    }
    return grouped;
  }, [showCots]);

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

  // Determine per-link highlight state combining self-collision, floor clamping, and singularities
  const getJointHighlight = (jointNum: number): HighlightState => {
    if (jointNum < 1) return 'none';
    if (selfCollisionSet.has(jointNum)) return 'crimson';
    if ((collision.floor.violated || floorClampActive) && (collisionAffectedSet.has(jointNum) || jointNum >= 5)) {
      return collision.floor.violated ? 'crimson' : 'amber';
    }
    if (singularitySet.has(jointNum)) {
      return isSevereSingularity ? 'crimson' : 'amber';
    }
    return 'none';
  };

  // Deduplicated joint warning halos (singularity + self-collision)
  const haloEntries = useMemo(() => {
    const map = new Map<number, string>();
    for (const j of jacobian.singularities.affectedJoints) {
      if (j >= 1 && j <= 6) {
        map.set(j, isSevereSingularity ? '#ef4444' : '#f59e0b');
      }
    }
    for (const j of collision.affectedJoints) {
      if (j >= 1 && j <= 6) {
        map.set(j, selfCollisionSet.has(j) || collision.floor.violated ? '#ef4444' : '#f59e0b');
      }
    }
    return Array.from(map.entries());
  }, [
    jacobian.singularities.affectedJoints,
    isSevereSingularity,
    collision.affectedJoints,
    collision.floor.violated,
    selfCollisionSet,
  ]);

  return (
    <group name="cad-robot-arm">
      {LINK_INDICES.map((linkIndex) => {
        const highlight = getJointHighlight(linkIndex);
        return (
          <CadLinkGroup
            key={linkIndex}
            linkIndex={linkIndex}
            frame={fk.frames[linkIndex]}
            bundles={bundlesByLink[linkIndex]}
            highlight={highlight}
          >
            {/* Show custom TCP rod only on Bare Flange; mounted EOAT renders its own geometry + TCP dot */}
            {linkIndex === 6 && eoatType === 'none' && <TcpOffsetIndicator tcpOffset={config.tcpOffset} />}
          </CadLinkGroup>
        );
      })}

      {/* Singularity & collision warning halos rendered around affected joint rotation axes Z_{i-1} */}
      {haloEntries.map(([jointNum, color]) => (
        <SingularityJointHalo
          key={`warning-halo-${jointNum}`}
          jointNumber={jointNum}
          axisFrame={fk.frames[jointNum - 1]}
          dMm={config.joints[jointNum - 1]?.dMm ?? 0}
          color={color}
        />
      ))}
    </group>
  );
};
