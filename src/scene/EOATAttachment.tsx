import React, { Component, Suspense, useLayoutEffect, useMemo, useRef } from 'react';
import * as THREE from 'three';
import { useFrame } from '@react-three/fiber';
import { SG1_GRIPPER_MANIFEST, type EoatStaticPartEntry } from './eoatManifest';
import { SG1_GLB_BUNDLE } from './glbManifest';
import {
  ensureSg1GlbLoaded,
  getCachedGlbBundle,
  type ExtractedGlbPrimitive,
} from './glbLoader';
import { EOAT_CATALOG, type Quaternion, type Vec3, type WorkpieceObject } from '../kinematics';
import { useRobotStore } from '../store/useRobotStore';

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
// Helper: Held Object Clamping Width Along Local Y_6 (Jaw Slide Axis)
// ============================================================================

function computeHeldClampingWidthMm(held: WorkpieceObject): number {
  if (held.radiusMm !== undefined) {
    return held.radiusMm * 2;
  }
  // Exact oriented bounding box projection onto local Y_6 using attachQuatLocal
  const q: Quaternion = held.attachQuatLocal;
  const r10 = 2 * (q.x * q.y + q.w * q.z);
  const r11 = 1 - 2 * (q.x * q.x + q.z * q.z);
  const r12 = 2 * (q.y * q.z - q.w * q.x);
  const [dx, dy, dz] = held.dimensionsMm;
  return Math.abs(r10) * dx + Math.abs(r11) * dy + Math.abs(r12) * dz;
}

// ============================================================================
// SG1 Static Body STLs + Procedural Fallback
// ============================================================================

const sg1MaterialCache = new Map<string, THREE.MeshStandardMaterial>();
function getSg1PartMaterial(part: EoatStaticPartEntry): THREE.MeshStandardMaterial {
  let mat = sg1MaterialCache.get(part.id);
  if (!mat) {
    mat = new THREE.MeshStandardMaterial({
      color: part.color,
      metalness: part.metalness,
      roughness: part.roughness,
    });
    sg1MaterialCache.set(part.id, mat);
  }
  return mat;
}

const SG1_PART_BY_ID = new Map<string, EoatStaticPartEntry>(
  SG1_GRIPPER_MANIFEST.staticParts.map((p) => [p.id, p])
);

const Sg1GlbPrimitiveMesh: React.FC<{ prim: ExtractedGlbPrimitive }> = React.memo(({ prim }) => {
  const meshRef = useRef<THREE.Mesh>(null);
  const partId = prim.name.startsWith('sg1:') ? prim.name.slice(4) : prim.name;
  const partSpec = SG1_PART_BY_ID.get(partId);
  const material = partSpec
    ? getSg1PartMaterial(partSpec)
    : prim.defaultMaterial ?? undefined;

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
      name={partId}
      geometry={prim.geometry}
      material={material}
      dispose={null}
      castShadow
      receiveShadow
    />
  );
});
Sg1GlbPrimitiveMesh.displayName = 'Sg1GlbPrimitiveMesh';

const Sg1CadBody: React.FC = () => {
  ensureSg1GlbLoaded();
  const prims = getCachedGlbBundle(SG1_GLB_BUNDLE.path) ?? [];
  return (
    <group name="sg1-cad-body">
      {prims.map((prim) => (
        <Sg1GlbPrimitiveMesh key={prim.key} prim={prim} />
      ))}
    </group>
  );
};

const ProceduralSg1BodyFallback: React.FC = () => (
  <group name="sg1-procedural-body-fallback">
    <mesh position={[0, 0, 13.2]} castShadow receiveShadow>
      <boxGeometry args={[34, 60, 26.4]} />
      <meshStandardMaterial color="#2b3544" metalness={0.32} roughness={0.6} />
    </mesh>
    <mesh position={[0, 0, 36.5]} castShadow receiveShadow>
      <boxGeometry args={[28, 66, 20.3]} />
      <meshStandardMaterial color="#384659" metalness={0.45} roughness={0.48} />
    </mesh>
    <mesh rotation={[Math.PI / 2, 0, 0]} position={[0, 0, 35.4]} castShadow>
      <cylinderGeometry args={[10, 10, 6, 24]} />
      <meshStandardMaterial color="#d4a017" metalness={0.8} roughness={0.28} />
    </mesh>
  </group>
);

interface EoatErrorBoundaryProps {
  fallback: React.ReactNode;
  children: React.ReactNode;
}

interface EoatErrorBoundaryState {
  hasError: boolean;
}

class EoatErrorBoundary extends Component<EoatErrorBoundaryProps, EoatErrorBoundaryState> {
  constructor(props: EoatErrorBoundaryProps) {
    super(props);
    this.state = { hasError: false };
  }
  static getDerivedStateFromError(): EoatErrorBoundaryState {
    return { hasError: true };
  }
  componentDidCatch(err: Error): void {
    console.warn('[EOATAttachment] SG1 STL error, using procedural body fallback:', err);
  }
  render(): React.ReactNode {
    return this.state.hasError ? this.props.fallback : this.props.children;
  }
}

// ============================================================================
// 1. AR4-SG1 Parallel Servo Gripper (Real CAD Body + CNC Wide-Stroke L-Fingers)
// ============================================================================

interface ParallelGripperToolProps {
  gripperClosure: number;
  toolEnergized: boolean;
  heldObject: WorkpieceObject | null;
}

const ParallelGripperTool: React.FC<ParallelGripperToolProps> = ({
  gripperClosure,
  toolEnergized,
  heldObject,
}) => {
  const { carriageTopZMm, graspTcpZMm, totalLengthMm, maxOpeningMm, minOpeningMm } =
    SG1_GRIPPER_MANIFEST;

  const targetHalfGap = useMemo(() => {
    const t = Math.max(0, Math.min(1, gripperClosure / 100));
    const rawGap = maxOpeningMm - t * (maxOpeningMm - minOpeningMm);
    if (heldObject) {
      const clampWidth = Math.min(maxOpeningMm, computeHeldClampingWidthMm(heldObject));
      return Math.max(clampWidth, rawGap) * 0.5;
    }
    return rawGap * 0.5;
  }, [gripperClosure, heldObject, maxOpeningMm, minOpeningMm]);

  const animatedHalfGapRef = useRef(targetHalfGap);
  const jawPosRef = useRef<THREE.Group>(null);
  const jawNegRef = useRef<THREE.Group>(null);

  // Smooth mechanical finger actuation along ±Y_6
  useFrame((_, delta) => {
    const dt = Math.min(delta, 0.05);
    const alpha = 1 - Math.exp(-18 * dt);
    animatedHalfGapRef.current += (targetHalfGap - animatedHalfGapRef.current) * alpha;
    const h = animatedHalfGapRef.current;
    if (jawPosRef.current) jawPosRef.current.position.y = h;
    if (jawNegRef.current) jawNegRef.current.position.y = -h;
  });

  // Finger geometry dimensions in local finger coordinates (where inner pad face is at y = 0)
  const padThickness = 3.0;
  const bladeThickness = 6.0;
  const railHeight = 3.8; // Wide-stroke CNC linear guide rail adapter sitting on carriageTopZMm (46.75..50.55)
  const bracketHeight = 5.2; // Sliding jaw carriage foot (50.55..55.75)
  const bladeStartZ = carriageTopZMm + railHeight + bracketHeight; // 55.75 mm
  const bladeLength = totalLengthMm - bladeStartZ; // 36.25 mm -> reaches Z_6 = 92 mm
  const padLength = (totalLengthMm - graspTcpZMm) * 2; // 24 mm -> Z_6 = 68 .. 92 mm, centered at 80 mm

  const renderFinger = (sign: 1 | -1, refObj: React.RefObject<THREE.Group>) => (
    <group ref={refObj} position={[0, sign * targetHalfGap, 0]} name={sign > 0 ? 'sg1-jaw-pos' : 'sg1-jaw-neg'}>
      {/* Horizontal CNC rail slider block riding flush on wide-stroke linear rail (no overlap at 8 mm closed) */}
      <mesh
        position={[
          0,
          sign * (padThickness + bladeThickness * 0.5 - 0.5),
          carriageTopZMm + railHeight + bracketHeight * 0.5,
        ]}
        castShadow
        receiveShadow
      >
        <boxGeometry args={[18, 11, bracketHeight]} />
        <meshStandardMaterial color="#475569" metalness={0.68} roughness={0.35} />
      </mesh>

      {/* Machined aluminum vertical finger blade (Z_6 = 54.25..92.0 mm) */}
      <mesh
        position={[0, sign * (padThickness + bladeThickness * 0.5), bladeStartZ + bladeLength * 0.5]}
        castShadow
        receiveShadow
      >
        <boxGeometry args={[16, bladeThickness, bladeLength]} />
        <meshStandardMaterial color="#cbd5e1" metalness={0.78} roughness={0.28} />
      </mesh>

      {/* Anodized slate reinforcement rib on outer spine */}
      <mesh
        position={[0, sign * (padThickness + bladeThickness + 1.1), bladeStartZ + bladeLength * 0.42]}
        castShadow
      >
        <boxGeometry args={[10, 2.2, bladeLength * 0.72]} />
        <meshStandardMaterial color="#334155" metalness={0.65} roughness={0.38} />
      </mesh>

      {/* Rubberized dark elastomer grip pad on inner face (centered at graspTcpZMm = 80 mm) */}
      <mesh
        position={[0, sign * (padThickness * 0.5), graspTcpZMm]}
        castShadow
        receiveShadow
      >
        <boxGeometry args={[17.5, padThickness, padLength]} />
        <meshStandardMaterial color="#161c26" metalness={0.08} roughness={0.86} />
      </mesh>

      {/* Subtle cyan/slate machined jaw alignment notch at Z_6 = graspTcpZMm */}
      <mesh position={[8.3, sign * (padThickness + bladeThickness * 0.5), graspTcpZMm]}>
        <boxGeometry args={[1.0, bladeThickness * 0.65, 2.2]} />
        <meshStandardMaterial
          color={toolEnergized ? '#38bdf8' : '#64748b'}
          emissive={toolEnergized ? '#38bdf8' : '#000000'}
          emissiveIntensity={toolEnergized ? 1.1 : 0}
        />
      </mesh>
    </group>
  );

  return (
    <group name="eoat-parallel-gripper">
      {SG1_GRIPPER_MANIFEST.useStlGripper ? (
        <EoatErrorBoundary fallback={<ProceduralSg1BodyFallback />}>
          <Suspense fallback={<ProceduralSg1BodyFallback />}>
            <Sg1CadBody />
          </Suspense>
        </EoatErrorBoundary>
      ) : (
        <ProceduralSg1BodyFallback />
      )}

      {/* Subtle LED engagement strip on front of carriage */}
      <mesh position={[16.2, 0, 36.5]}>
        <boxGeometry args={[1.6, 18, 3.0]} />
        <meshStandardMaterial
          color={toolEnergized ? '#38bdf8' : '#334155'}
          emissive={toolEnergized ? '#38bdf8' : '#000000'}
          emissiveIntensity={toolEnergized ? 1.5 : 0}
        />
      </mesh>

      {/* CNC wide-stroke linear guide rail bolted atop the SG1 carriage (supports full 58 mm opening) */}
      <mesh position={[0, 0, carriageTopZMm + railHeight * 0.5]} castShadow receiveShadow>
        <boxGeometry args={[19, 80, railHeight]} />
        <meshStandardMaterial color="#2b3544" metalness={0.62} roughness={0.4} />
      </mesh>
      <mesh position={[7.2, 0, carriageTopZMm + railHeight + 0.4]}>
        <cylinderGeometry args={[1.3, 1.3, 78, 12]} />
        <meshStandardMaterial color="#cbd5e1" metalness={0.92} roughness={0.18} />
      </mesh>
      <mesh position={[-7.2, 0, carriageTopZMm + railHeight + 0.4]}>
        <cylinderGeometry args={[1.3, 1.3, 78, 12]} />
        <meshStandardMaterial color="#cbd5e1" metalness={0.92} roughness={0.18} />
      </mesh>

      {/* Opposing CNC wide-stroke L-fingers */}
      {renderFinger(1, jawPosRef)}
      {renderFinger(-1, jawNegRef)}
    </group>
  );
};

// ============================================================================
// 2. Industrial Vacuum Suction Cup (Length = 58 mm, Tip Flush at Z_6 = 58 mm)
// ============================================================================

const VacuumSuctionTool: React.FC<{ energized: boolean }> = ({ energized }) => {
  const haloRef = useRef<THREE.Mesh>(null);
  const innerHaloRef = useRef<THREE.Mesh>(null);

  useFrame((state) => {
    if (!energized) return;
    const t = state.clock.elapsedTime;
    const pulse = 1 + 0.14 * Math.sin(t * 7.5);
    if (haloRef.current) haloRef.current.scale.set(pulse, pulse, 1);
    if (innerHaloRef.current) {
      const p2 = 1 + 0.18 * Math.sin(t * 7.5 + 1.4);
      innerHaloRef.current.scale.set(p2, p2, 1);
    }
  });

  return (
    <group name="eoat-vacuum-suction">
      {/* Machined aluminum ISO flange adapter plate (Z_6 = 0..8 mm) */}
      <mesh rotation={[Math.PI / 2, 0, 0]} position={[0, 0, 4]} castShadow receiveShadow>
        <cylinderGeometry args={[21, 22, 8, 32]} />
        <meshStandardMaterial color="#b8c4d0" metalness={0.78} roughness={0.28} />
      </mesh>

      {/* Dark anodized pneumatic manifold collar (Z_6 = 8..22 mm) */}
      <mesh rotation={[Math.PI / 2, 0, 0]} position={[0, 0, 15]} castShadow receiveShadow>
        <cylinderGeometry args={[12.5, 14.5, 14, 28]} />
        <meshStandardMaterial color="#2b3544" metalness={0.62} roughness={0.4} />
      </mesh>

      {/* Side pneumatic push-to-connect fitting + blue release collet */}
      <mesh rotation={[0, 0, Math.PI / 2]} position={[16.5, 0, 15]} castShadow>
        <cylinderGeometry args={[4.2, 4.2, 8, 16]} />
        <meshStandardMaterial color="#94a3b8" metalness={0.82} roughness={0.24} />
      </mesh>
      <mesh rotation={[0, 0, Math.PI / 2]} position={[21, 0, 15]}>
        <cylinderGeometry args={[4.6, 4.6, 2.6, 16]} />
        <meshStandardMaterial color="#0ea5e9" metalness={0.2} roughness={0.45} />
      </mesh>

      {/* Glowing cyan vacuum indicator LED ring around manifold */}
      <mesh position={[0, 0, 15]}>
        <torusGeometry args={[13.6, 1.5, 12, 36]} />
        <meshStandardMaterial
          color={energized ? '#38bdf8' : '#334155'}
          emissive={energized ? '#38bdf8' : '#000000'}
          emissiveIntensity={energized ? 1.8 : 0}
        />
      </mesh>

      {/* Spring-loaded chrome pneumatic stem (Z_6 = 22..38 mm) */}
      <mesh rotation={[Math.PI / 2, 0, 0]} position={[0, 0, 30]} castShadow>
        <cylinderGeometry args={[6.2, 6.2, 16, 24]} />
        <meshStandardMaterial color="#cbd5e1" metalness={0.9} roughness={0.18} />
      </mesh>
      <mesh position={[0, 0, 26]}>
        <torusGeometry args={[7.8, 1.2, 10, 24]} />
        <meshStandardMaterial color="#64748b" metalness={0.8} roughness={0.3} />
      </mesh>
      <mesh position={[0, 0, 31]}>
        <torusGeometry args={[7.8, 1.2, 10, 24]} />
        <meshStandardMaterial color="#64748b" metalness={0.8} roughness={0.3} />
      </mesh>

      {/* Multi-rib elastomer bellows suction cup (Z_6 = 38..58 mm, tip flush at Z_6 = 58 mm) */}
      <mesh rotation={[Math.PI / 2, 0, 0]} position={[0, 0, 40.5]} castShadow>
        <cylinderGeometry args={[13.5, 8.8, 5, 28]} />
        <meshStandardMaterial color="#1f2937" metalness={0.1} roughness={0.78} />
      </mesh>
      <mesh rotation={[Math.PI / 2, 0, 0]} position={[0, 0, 45.0]} castShadow>
        <cylinderGeometry args={[11.2, 14.2, 4.2, 28]} />
        <meshStandardMaterial color="#1f2937" metalness={0.1} roughness={0.78} />
      </mesh>
      <mesh rotation={[Math.PI / 2, 0, 0]} position={[0, 0, 49.5]} castShadow>
        <cylinderGeometry args={[15.5, 11.2, 4.8, 28]} />
        <meshStandardMaterial color="#1f2937" metalness={0.1} roughness={0.78} />
      </mesh>
      {/* Flared bottom sealing skirt reaching exactly Z_6 = 58.0 mm */}
      <mesh rotation={[Math.PI / 2, 0, 0]} position={[0, 0, 55.0]} castShadow receiveShadow>
        <cylinderGeometry args={[18.2, 14.5, 6.0, 32]} />
        <meshStandardMaterial color="#18202c" metalness={0.08} roughness={0.82} />
      </mesh>
      {/* Sealing rim ring */}
      <mesh position={[0, 0, 57.6]}>
        <torusGeometry args={[17.2, 1.1, 10, 32]} />
        <meshStandardMaterial color="#111827" roughness={0.88} metalness={0.05} />
      </mesh>

      {/* Pulsing cyan suction airflow halo when Vacuum is ON */}
      {energized && (
        <group position={[0, 0, 58.4]}>
          <mesh ref={haloRef}>
            <torusGeometry args={[19.5, 1.4, 12, 40]} />
            <meshBasicMaterial color="#38bdf8" transparent opacity={0.82} />
          </mesh>
          <mesh ref={innerHaloRef} position={[0, 0, 2.2]}>
            <torusGeometry args={[12.5, 0.9, 10, 32]} />
            <meshBasicMaterial color="#7dd3fc" transparent opacity={0.55} />
          </mesh>
        </group>
      )}
    </group>
  );
};

// ============================================================================
// 3. 24V Industrial Electromagnet (Ø40 mm, Length = 52 mm, Pole Flush at Z_6 = 52 mm)
// ============================================================================

const ElectromagnetTool: React.FC<{ energized: boolean }> = ({ energized }) => {
  const fieldRingRef = useRef<THREE.Mesh>(null);

  useFrame((state) => {
    if (!energized || !fieldRingRef.current) return;
    const s = 1 + 0.12 * Math.sin(state.clock.elapsedTime * 6.5);
    fieldRingRef.current.scale.set(s, s, 1);
  });

  return (
    <group name="eoat-electromagnet">
      {/* Machined aluminum flange adapter plate (Z_6 = 0..8 mm) */}
      <mesh rotation={[Math.PI / 2, 0, 0]} position={[0, 0, 4]} castShadow receiveShadow>
        <cylinderGeometry args={[21, 22, 8, 32]} />
        <meshStandardMaterial color="#b8c4d0" metalness={0.78} roughness={0.28} />
      </mesh>

      {/* Insulated anodized standoff neck (Z_6 = 8..18 mm) */}
      <mesh rotation={[Math.PI / 2, 0, 0]} position={[0, 0, 13]} castShadow receiveShadow>
        <cylinderGeometry args={[14, 15.5, 10, 28]} />
        <meshStandardMaterial color="#1e2736" metalness={0.35} roughness={0.58} />
      </mesh>

      {/* Energized LED status collar at top of coil body */}
      <mesh position={[0, 0, 19.2]}>
        <torusGeometry args={[20.3, 1.6, 12, 40]} />
        <meshStandardMaterial
          color={energized ? '#f59e0b' : '#334155'}
          emissive={energized ? '#f59e0b' : '#000000'}
          emissiveIntensity={energized ? 2.0 : 0}
        />
      </mesh>

      {/* Compact cylindrical electromagnet coil housing (Ø40 mm, Z_6 = 18..50.5 mm) */}
      <mesh rotation={[Math.PI / 2, 0, 0]} position={[0, 0, 34.25]} castShadow receiveShadow>
        <cylinderGeometry args={[20, 20, 32.5, 36]} />
        <meshStandardMaterial color="#252f3f" metalness={0.76} roughness={0.32} />
      </mesh>

      {/* Recessed copper winding inspection band */}
      <mesh rotation={[Math.PI / 2, 0, 0]} position={[0, 0, 31]}>
        <cylinderGeometry args={[20.35, 20.35, 6.2, 36]} />
        <meshStandardMaterial
          color="#c87d3b"
          metalness={0.86}
          roughness={0.26}
          emissive={energized ? '#f59e0b' : '#000000'}
          emissiveIntensity={energized ? 0.25 : 0}
        />
      </mesh>

      {/* Polished ferromagnetic pole face flush at Z_6 = 52.0 mm */}
      <mesh rotation={[Math.PI / 2, 0, 0]} position={[0, 0, 51.25]} castShadow receiveShadow>
        <cylinderGeometry args={[19.6, 19.8, 1.5, 36]} />
        <meshStandardMaterial color="#c4d0de" metalness={0.92} roughness={0.18} />
      </mesh>
      {/* Concentric epoxy insulation ring on bottom pole face */}
      <mesh position={[0, 0, 52.05]}>
        <ringGeometry args={[9.5, 13.0, 32]} />
        <meshBasicMaterial color="#111827" side={THREE.DoubleSide} />
      </mesh>

      {/* Subtle energized magnetic flux halo when Magnet is ON */}
      {energized && (
        <group position={[0, 0, 52.5]}>
          <mesh ref={fieldRingRef}>
            <torusGeometry args={[21.5, 1.3, 12, 40]} />
            <meshBasicMaterial color="#22d3ee" transparent opacity={0.82} />
          </mesh>
          <mesh position={[0, 0, 0.2]}>
            <ringGeometry args={[13.2, 18.8, 36]} />
            <meshBasicMaterial color="#f59e0b" transparent opacity={0.28} side={THREE.DoubleSide} />
          </mesh>
        </group>
      )}
    </group>
  );
};

// ============================================================================
// 4. Bare Flange Subtle Interface Ring (`eoatType === 'none'`)
// ============================================================================

const BareFlangeMarker: React.FC = () => (
  <group name="eoat-bare-flange" position={[0, 0, 0.4]}>
    <mesh>
      <ringGeometry args={[12.5, 14.0, 32]} />
      <meshBasicMaterial color="#38bdf8" transparent opacity={0.55} side={THREE.DoubleSide} />
    </mesh>
    <mesh>
      <boxGeometry args={[10, 1.1, 0.4]} />
      <meshBasicMaterial color="#38bdf8" transparent opacity={0.65} />
    </mesh>
    <mesh>
      <boxGeometry args={[1.1, 10, 0.4]} />
      <meshBasicMaterial color="#38bdf8" transparent opacity={0.65} />
    </mesh>
  </group>
);

// ============================================================================
// Main Mounted EOAT Attachment Component (Frame {6} in Z-up mm root group)
// ============================================================================

export const EOATAttachment: React.FC = () => {
  const flangeTransform = useRobotStore((s) => s.fk.flangeTransform);
  const tcpOffset = useRobotStore((s) => s.config.tcpOffset);
  const eoatType = useRobotStore((s) => s.eoatType);
  const gripperClosure = useRobotStore((s) => s.gripperClosure);
  const toolEnergized = useRobotStore((s) => s.toolEnergized);
  const workpieces = useRobotStore((s) => s.workpieces);

  const groupRef = useRef<THREE.Group>(null);

  useLayoutEffect(() => {
    const grp = groupRef.current;
    if (!grp) return;
    grp.matrixAutoUpdate = false;
    applyRowMajorMat4(grp.matrix, flangeTransform);
    grp.matrixWorldNeedsUpdate = true;
  }, [flangeTransform]);

  const heldObject = useMemo(
    () => workpieces.find((w) => w.attachedToTcp) ?? null,
    [workpieces]
  );

  // Check if user manually offset TCP beyond the active EOAT's nominal TCP
  const customDelta = useMemo(() => {
    const nominal = EOAT_CATALOG[eoatType].tcpOffset;
    const dx = tcpOffset[0] - nominal[0];
    const dy = tcpOffset[1] - nominal[1];
    const dz = tcpOffset[2] - nominal[2];
    const len = Math.hypot(dx, dy, dz);
    if (eoatType === 'none' || len < 1.0) return null;
    const dir = new THREE.Vector3(dx / len, dy / len, dz / len);
    const quat = new THREE.Quaternion().setFromUnitVectors(UP_Y, dir);
    return {
      position: [nominal[0] + dx * 0.5, nominal[1] + dy * 0.5, nominal[2] + dz * 0.5] as Vec3,
      quaternion: [quat.x, quat.y, quat.z, quat.w] as [number, number, number, number],
      length: len,
    };
  }, [eoatType, tcpOffset]);

  return (
    <group ref={groupRef} name="eoat-attachment-root">
      {eoatType === 'none' && <BareFlangeMarker />}
      {eoatType === 'gripper' && (
        <ParallelGripperTool
          gripperClosure={gripperClosure}
          toolEnergized={toolEnergized}
          heldObject={heldObject}
        />
      )}
      {eoatType === 'suction' && <VacuumSuctionTool energized={toolEnergized} />}
      {eoatType === 'magnet' && <ElectromagnetTool energized={toolEnergized} />}

      {/* Subtle glowing pinpoint TCP marker when an EOAT is equipped */}
      {eoatType !== 'none' && (
        <group name="eoat-tcp-dot">
          {customDelta && (
            <mesh position={customDelta.position} quaternion={customDelta.quaternion}>
              <cylinderGeometry args={[1.2, 1.2, customDelta.length, 10]} />
              <meshBasicMaterial color="#38bdf8" transparent opacity={0.65} />
            </mesh>
          )}
          <mesh position={tcpOffset}>
            <sphereGeometry args={[2.6, 14, 14]} />
            <meshBasicMaterial color="#38bdf8" transparent opacity={0.9} />
          </mesh>
        </group>
      )}
    </group>
  );
};
