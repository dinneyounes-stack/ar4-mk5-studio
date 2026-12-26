import React, { useCallback, useEffect, useLayoutEffect, useMemo, useRef, useState } from 'react';
import * as THREE from 'three';
import { createPortal, useFrame, useThree } from '@react-three/fiber';
import { TransformControls } from '@react-three/drei';
import type { TransformControls as TransformControlsImpl } from 'three-stdlib';
import {
  eulerZYXToMat3,
  getSafeFloorTargetZ,
  mat4ToEulerZYX,
  mat4ToQuaternion,
  type IKStatus,
  type IKTarget,
  type Mat4,
} from '../kinematics';
import { useRobotStore } from '../store/useRobotStore';

export interface IKTargetGizmoProps {
  onDraggingChange: (dragging: boolean) => void;
}

const STATUS_COLORS: Record<IKStatus | 'idle', string> = {
  converged: '#10b981',
  near_limit: '#f59e0b',
  unreachable: '#f43f5e',
  idle: '#38bdf8',
};

function targetToQuaternion(target: IKTarget, out: THREE.Quaternion, tmpMat: THREE.Matrix4): void {
  if (target.quaternion) {
    out.set(target.quaternion.x, target.quaternion.y, target.quaternion.z, target.quaternion.w).normalize();
    return;
  }
  const r = eulerZYXToMat3(target.eulerZYX);
  tmpMat.set(
    r[0], r[1], r[2], 0,
    r[3], r[4], r[5], 0,
    r[6], r[7], r[8], 0,
    0, 0, 0, 1
  );
  out.setFromRotationMatrix(tmpMat);
}

const UNIT_SCALE = new THREE.Vector3(1, 1, 1);

function objectTransformToIKTarget(obj: THREE.Object3D, tmpMat: THREE.Matrix4): IKTarget {
  tmpMat.compose(obj.position, obj.quaternion, UNIT_SCALE);
  const e = tmpMat.elements; // Column-major in Three.js -> convert to row-major Mat4
  const rowMajor: Mat4 = [
    e[0], e[4], e[8], e[12],
    e[1], e[5], e[9], e[13],
    e[2], e[6], e[10], e[14],
    0, 0, 0, 1,
  ];
  return {
    position: [obj.position.x, obj.position.y, obj.position.z],
    eulerZYX: mat4ToEulerZYX(rowMajor),
    quaternion: mat4ToQuaternion(rowMajor),
  };
}

export const IKTargetGizmo: React.FC<IKTargetGizmoProps> = ({ onDraggingChange }) => {
  const showIkGizmo = useRobotStore((s) => s.showIkGizmo);
  const ikGizmoMode = useRobotStore((s) => s.ikGizmoMode);
  const ikTarget = useRobotStore((s) => s.ikTarget);
  const ikResult = useRobotStore((s) => s.ikResult);

  const scene = useThree((s) => s.scene);
  const [anchorObj, setAnchorObj] = useState<THREE.Group | null>(null);
  const [controlsInstance, setControlsInstance] = useState<TransformControlsImpl | null>(null);
  const pulseRingRef = useRef<THREE.Mesh>(null);

  const isDraggingRef = useRef(false);
  const pendingTargetRef = useRef<IKTarget | null>(null);
  const rafIdRef = useRef<number | null>(null);

  const tmpMat = useMemo(() => new THREE.Matrix4(), []);
  const tmpQuat = useMemo(() => new THREE.Quaternion(), []);

  const accentColor = STATUS_COLORS[ikResult?.status ?? 'idle'];

  // Flush throttled IK solve / target commit
  const commitTarget = useCallback((target: IKTarget) => {
    const state = useRobotStore.getState();
    if (state.liveIkGizmo) {
      state.runIkSolve(target, true);
    } else {
      state.setIkTarget(target);
    }
  }, []);

  // Cancel any pending RAF and release OrbitControls lock if hidden or unmounted
  useEffect(() => {
    if (!showIkGizmo) {
      isDraggingRef.current = false;
      onDraggingChange(false);
    }
    return () => {
      if (rafIdRef.current !== null) {
        cancelAnimationFrame(rafIdRef.current);
        rafIdRef.current = null;
      }
      isDraggingRef.current = false;
      onDraggingChange(false);
    };
  }, [showIkGizmo, onDraggingChange]);

  // Sync anchor object from store's `ikTarget` synchronously before paint whenever NOT actively dragging
  useLayoutEffect(() => {
    if (!showIkGizmo || !anchorObj || isDraggingRef.current) return;
    anchorObj.position.set(ikTarget.position[0], ikTarget.position[1], ikTarget.position[2]);
    targetToQuaternion(ikTarget, tmpQuat, tmpMat);
    anchorObj.quaternion.copy(tmpQuat);
    anchorObj.updateMatrixWorld();
  }, [showIkGizmo, anchorObj, ikTarget, tmpQuat, tmpMat]);

  const flushPendingTarget = useCallback(() => {
    if (rafIdRef.current !== null) {
      cancelAnimationFrame(rafIdRef.current);
      rafIdRef.current = null;
    }
    const finalTarget = pendingTargetRef.current;
    pendingTargetRef.current = null;
    if (finalTarget) {
      commitTarget(finalTarget);
    }
  }, [commitTarget]);

  // Subscribe to native TransformControls `dragging-changed` once portal instance mounts
  useEffect(() => {
    if (!controlsInstance || !showIkGizmo) return;

    const handleDraggingChanged = (event: { value: unknown }) => {
      const dragging = Boolean(event.value);
      isDraggingRef.current = dragging;
      onDraggingChange(dragging);
      if (!dragging) {
        flushPendingTarget();
      }
    };

    // eslint-disable-next-line @typescript-eslint/no-explicit-any
    (controlsInstance as any).addEventListener('dragging-changed', handleDraggingChanged);
    return () => {
      // eslint-disable-next-line @typescript-eslint/no-explicit-any
      (controlsInstance as any).removeEventListener('dragging-changed', handleDraggingChanged);
    };
  }, [showIkGizmo, controlsInstance, onDraggingChange, flushPendingTarget]);

  const handleMouseDown = useCallback(() => {
    isDraggingRef.current = true;
    onDraggingChange(true);
  }, [onDraggingChange]);

  const handleMouseUp = useCallback(() => {
    isDraggingRef.current = false;
    onDraggingChange(false);
    flushPendingTarget();
  }, [onDraggingChange, flushPendingTarget]);

  const handleObjectChange = useCallback(() => {
    if (!anchorObj || !isDraggingRef.current) return;

    // Hard physical ground-plane floor stop on the 3D IK gizmo when floorLimitEnabled is active
    const state = useRobotStore.getState();
    if (state.safety.floorLimitEnabled) {
      const heldObject = state.workpieces.find((w) => w.attachedToTcp) ?? null;
      const minSafeZ = getSafeFloorTargetZ(state.eoatType, state.safety, heldObject);
      if (anchorObj.position.z < minSafeZ) {
        anchorObj.position.z = minSafeZ;
        anchorObj.updateMatrixWorld();
      }
    }

    const nextTarget = objectTransformToIKTarget(anchorObj, tmpMat);
    pendingTargetRef.current = nextTarget;

    if (rafIdRef.current === null) {
      rafIdRef.current = requestAnimationFrame(() => {
        rafIdRef.current = null;
        const latest = pendingTargetRef.current;
        pendingTargetRef.current = null;
        if (latest) {
          commitTarget(latest);
        }
      });
    }
  }, [anchorObj, tmpMat, commitTarget]);

  // Subtle alive pulse on the outer target reticle
  useFrame((state) => {
    if (!showIkGizmo || !pulseRingRef.current) return;
    const s = 1 + 0.08 * Math.sin(state.clock.elapsedTime * 3.8);
    pulseRingRef.current.scale.set(s, s, s);
  });

  if (!showIkGizmo) return null;

  return (
    <>
      {/* Target anchor lives directly inside the Z-up mm root group */}
      <group ref={setAnchorObj} name="ik-target-anchor">
        {/* Translucent glowing octahedron core */}
        <mesh>
          <octahedronGeometry args={[10, 0]} />
          <meshStandardMaterial
            color={accentColor}
            emissive={accentColor}
            emissiveIntensity={0.85}
            transparent
            opacity={0.78}
            roughness={0.2}
            metalness={0.25}
          />
        </mesh>

        {/* Crisp wireframe outer target diamond */}
        <mesh>
          <octahedronGeometry args={[16, 0]} />
          <meshBasicMaterial color={accentColor} wireframe transparent opacity={0.75} />
        </mesh>

        {/* Subtle pulsing crosshair ring in tool XY plane */}
        <mesh ref={pulseRingRef}>
          <torusGeometry args={[21, 1.1, 10, 36]} />
          <meshBasicMaterial color={accentColor} transparent opacity={0.7} />
        </mesh>

        {/* Compact local tool-frame RGB orientation triad (X red, Y green, Z blue) */}
        <group name="ik-target-triad">
          <mesh position={[19, 0, 0]} rotation={[0, 0, -Math.PI / 2]}>
            <cylinderGeometry args={[1.1, 1.1, 38, 8]} />
            <meshBasicMaterial color="#ef4444" />
          </mesh>
          <mesh position={[39, 0, 0]} rotation={[0, 0, -Math.PI / 2]}>
            <coneGeometry args={[3.2, 8.5, 10]} />
            <meshBasicMaterial color="#ef4444" />
          </mesh>

          <mesh position={[0, 19, 0]}>
            <cylinderGeometry args={[1.1, 1.1, 38, 8]} />
            <meshBasicMaterial color="#22c55e" />
          </mesh>
          <mesh position={[0, 39, 0]}>
            <coneGeometry args={[3.2, 8.5, 10]} />
            <meshBasicMaterial color="#22c55e" />
          </mesh>

          <mesh position={[0, 0, 19]} rotation={[Math.PI / 2, 0, 0]}>
            <cylinderGeometry args={[1.1, 1.1, 38, 8]} />
            <meshBasicMaterial color="#3b82f6" />
          </mesh>
          <mesh position={[0, 0, 39]} rotation={[Math.PI / 2, 0, 0]}>
            <coneGeometry args={[3.2, 8.5, 10]} />
            <meshBasicMaterial color="#3b82f6" />
          </mesh>
        </group>
      </group>

      {/* TransformControls is portaled into the unscaled world Scene root so gizmo handles render at true screen scale */}
      {anchorObj &&
        createPortal(
          <TransformControls
            ref={setControlsInstance}
            object={anchorObj}
            mode={ikGizmoMode}
            space={ikGizmoMode === 'rotate' ? 'local' : 'world'}
            size={0.78}
            onMouseDown={handleMouseDown}
            onMouseUp={handleMouseUp}
            onObjectChange={handleObjectChange}
          />,
          scene
        )}
    </>
  );
};
