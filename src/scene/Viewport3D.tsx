import React, { Component, Suspense, useCallback, useEffect, useRef, useState } from 'react';
import * as THREE from 'three';
import { Canvas, useFrame, useThree } from '@react-three/fiber';
import { Grid, OrbitControls } from '@react-three/drei';
import type { OrbitControls as OrbitControlsImpl } from 'three-stdlib';
import type { CameraPreset } from '../kinematics';
import { useRobotStore } from '../store/useRobotStore';
import { CadRobotArm } from './CadRobotArm';
import { ProceduralRobotArm } from './ProceduralRobotArm';
import { DHFrameGizmos } from './DHFrameGizmos';
import { IKTargetGizmo } from './IKTargetGizmo';
import { WorkspacePointCloud } from './WorkspacePointCloud';
import { TrajectoryTrail } from './TrajectoryTrail';
import { useGlbLoadProgress } from './glbLoader';
import { EOATAttachment } from './EOATAttachment';
import { WorkcellEnvironment } from './WorkcellEnvironment';
import { WorkpieceMeshes } from './WorkpieceMeshes';
import { CollisionVisuals } from './CollisionVisuals';
import { TeleopController } from './TeleopController';
import { TeleopClickReticle } from './TeleopClickReticle';

// ============================================================================
// Camera Preset Coordinates (Three.js Y-up in meters)
// ============================================================================

interface CameraPose {
  position: [number, number, number];
  target: [number, number, number];
}

const CAMERA_PRESETS: Record<CameraPreset, CameraPose> = {
  isometric: {
    position: [1.34, 0.96, 1.18],
    target: [0.20, 0.13, 0.03],
  },
  front: {
    position: [0.18, 0.24, 1.60],
    target: [0.18, 0.16, 0],
  },
  side: {
    position: [1.60, 0.24, 0],
    target: [0.18, 0.16, 0],
  },
  top: {
    position: [0.18, 1.65, 0.001],
    target: [0.18, 0.0, 0],
  },
};

// ============================================================================
// Offline Procedural Studio Environment Map (Zero Network Requests!)
// ============================================================================

const StudioEnvironment: React.FC = () => {
  const gl = useThree((s) => s.gl);
  const scene = useThree((s) => s.scene);

  useEffect(() => {
    const pmrem = new THREE.PMREMGenerator(gl);

    const envScene = new THREE.Scene();
    envScene.background = new THREE.Color('#0e1522');

    const geometries: THREE.BufferGeometry[] = [];
    const materials: THREE.Material[] = [];

    const addSoftbox = (
      pos: [number, number, number],
      lookAt: [number, number, number],
      size: [number, number],
      colorHex: string,
      intensity: number
    ) => {
      const geom = new THREE.PlaneGeometry(size[0], size[1]);
      const col = new THREE.Color(colorHex).multiplyScalar(intensity);
      const mat = new THREE.MeshBasicMaterial({ color: col, side: THREE.DoubleSide });
      const mesh = new THREE.Mesh(geom, mat);
      mesh.position.set(pos[0], pos[1], pos[2]);
      mesh.lookAt(lookAt[0], lookAt[1], lookAt[2]);
      envScene.add(mesh);
      geometries.push(geom);
      materials.push(mat);
    };

    // Overhead cool-white main studio diffuser strip
    addSoftbox([0, 4.5, 0], [0, 0, 0], [5.5, 3.2], '#eef6ff', 2.4);
    // Warm key softbox (front-right-top)
    addSoftbox([4.0, 2.8, 3.5], [0, 0.4, 0], [3.6, 2.6], '#fff4e4', 2.1);
    // Cool cyan rim strip (back-left)
    addSoftbox([-4.2, 2.2, -3.4], [0, 0.4, 0], [3.8, 2.2], '#52d5ff', 1.9);
    // Soft neutral fill panel (front-left)
    addSoftbox([-3.6, 1.5, 3.6], [0, 0.4, 0], [3.4, 2.2], '#a8c2e0', 1.15);
    // Subtle dark floor bounce card so underside metals have clean gradient separation
    addSoftbox([0, -3.5, 0], [0, 0, 0], [7.0, 7.0], '#1e2c42', 0.85);

    const envRT = pmrem.fromScene(envScene, 0.04);
    const prevEnv = scene.environment;
    scene.environment = envRT.texture;
    if ('environmentIntensity' in scene) {
      (scene as THREE.Scene & { environmentIntensity: number }).environmentIntensity = 0.88;
    }

    return () => {
      scene.environment = prevEnv;
      envRT.dispose();
      pmrem.dispose();
      geometries.forEach((g) => g.dispose());
      materials.forEach((m) => m.dispose());
    };
  }, [gl, scene]);

  return null;
};

// ============================================================================
// Camera Rig + OrbitControls with Smooth Preset Transitions
// ============================================================================

interface CameraRigProps {
  orbitLocked: boolean;
}

const CameraRig: React.FC<CameraRigProps> = ({ orbitLocked }) => {
  const cameraPreset = useRobotStore((s) => s.cameraPreset);
  const cameraCommandId = useRobotStore((s) => s.cameraCommandId);

  const controlsRef = useRef<OrbitControlsImpl | null>(null);
  const { camera } = useThree();

  const animatingRef = useRef(false);
  const goalPosRef = useRef(new THREE.Vector3(...CAMERA_PRESETS.isometric.position));
  const goalTargetRef = useRef(new THREE.Vector3(...CAMERA_PRESETS.isometric.target));
  const lastCommandIdRef = useRef(cameraCommandId);

  // Trigger smooth camera interpolation whenever `cameraCommandId` changes
  useEffect(() => {
    if (cameraCommandId === lastCommandIdRef.current) return;
    lastCommandIdRef.current = cameraCommandId;
    const pose = CAMERA_PRESETS[cameraPreset] ?? CAMERA_PRESETS.isometric;
    goalPosRef.current.set(pose.position[0], pose.position[1], pose.position[2]);
    goalTargetRef.current.set(pose.target[0], pose.target[1], pose.target[2]);
    animatingRef.current = true;
  }, [cameraPreset, cameraCommandId]);

  const handleControlStart = useCallback(() => {
    animatingRef.current = false;
  }, []);

  useFrame((_, delta) => {
    const controls = controlsRef.current;
    if (!controls) return;

    if (animatingRef.current) {
      const alpha = 1 - Math.exp(-8.5 * Math.min(delta, 0.05));
      camera.position.lerp(goalPosRef.current, alpha);
      controls.target.lerp(goalTargetRef.current, alpha);
      controls.update();

      if (
        camera.position.distanceTo(goalPosRef.current) < 0.002 &&
        controls.target.distanceTo(goalTargetRef.current) < 0.002
      ) {
        camera.position.copy(goalPosRef.current);
        controls.target.copy(goalTargetRef.current);
        controls.update();
        animatingRef.current = false;
      }
    }
  });

  return (
    <OrbitControls
      ref={controlsRef}
      makeDefault
      enabled={!orbitLocked}
      target={CAMERA_PRESETS.isometric.target}
      enableDamping
      dampingFactor={0.08}
      minDistance={0.22}
      maxDistance={4.2}
      maxPolarAngle={Math.PI * 0.56}
      onStart={handleControlStart}
    />
  );
};

// ============================================================================
// Trajectory Playback Driver
// ============================================================================

const PlaybackDriver: React.FC = () => {
  useFrame((_, delta) => {
    const clamped = Math.min(delta, 0.05);
    const state = useRobotStore.getState();
    if (state.isPlaying) {
      state.stepPlayback(clamped);
    }
    state.stepWorkcellPhysics(clamped);
  });
  return null;
};

// ============================================================================
// Floor Workbench Pedestal, Shadow Catcher & Dual-Scale Metric Grid (Y = 0)
// ============================================================================

const WorkbenchFloor: React.FC = () => {
  const showGrid = useRobotStore((s) => s.showGrid);
  const showWorkcell = useRobotStore((s) => s.showWorkcell);

  return (
    <group name="workbench-floor">
      {/* Subtle shadow-receiving infinite floor surface beneath table / robot */}
      <mesh
        rotation={[-Math.PI / 2, 0, 0]}
        position={[0, showWorkcell ? -0.0185 : -0.0004, 0]}
        receiveShadow
      >
        <planeGeometry args={[12, 12]} />
        <shadowMaterial transparent opacity={0.48} color="#020617" />
      </mesh>

      {/* Circular mini-pedestal shown only when full industrial worktable is hidden */}
      {!showWorkcell && (
        <>
          <mesh position={[0, -0.0085, 0]} receiveShadow>
            <cylinderGeometry args={[0.215, 0.228, 0.016, 64]} />
            <meshStandardMaterial color="#101826" metalness={0.38} roughness={0.68} />
          </mesh>
          <mesh rotation={[-Math.PI / 2, 0, 0]} position={[0, 0.0003, 0]}>
            <ringGeometry args={[0.211, 0.215, 64]} />
            <meshBasicMaterial color="#254263" transparent opacity={0.85} />
          </mesh>
        </>
      )}

      {/* Dual-scale metric floor grid: 0.1 m (100 mm) minor cells, 0.5 m (500 mm) major sections */}
      {showGrid && (
        <group>
          <Grid
            position={[0, showWorkcell ? -0.018 : 0.0002, 0]}
            args={[8, 8]}
            cellSize={0.1}
            cellThickness={0.6}
            cellColor="#1c2a3f"
            sectionSize={0.5}
            sectionThickness={1.15}
            sectionColor="#2e466b"
            fadeDistance={4.4}
            fadeStrength={1.55}
            infiniteGrid
          />
          {/* Subtle floor orientation reference ticks (+X_robot forward red, +Y_robot left green) */}
          <mesh position={[0.42, 0.0006, 0]}>
            <boxGeometry args={[0.4, 0.0006, 0.0022]} />
            <meshBasicMaterial color="#ef4444" transparent opacity={0.45} />
          </mesh>
          <mesh position={[0, 0.0006, -0.42]}>
            <boxGeometry args={[0.0022, 0.0006, 0.4]} />
            <meshBasicMaterial color="#22c55e" transparent opacity={0.45} />
          </mesh>
        </group>
      )}
    </group>
  );
};

// ============================================================================
// Lightweight Error Boundary for CAD STL Rig (Falls Back to Procedural Arm)
// ============================================================================

interface CadErrorBoundaryProps {
  fallback: React.ReactNode;
  children: React.ReactNode;
}

interface CadErrorBoundaryState {
  hasError: boolean;
}

class CadErrorBoundary extends Component<CadErrorBoundaryProps, CadErrorBoundaryState> {
  constructor(props: CadErrorBoundaryProps) {
    super(props);
    this.state = { hasError: false };
  }

  static getDerivedStateFromError(): CadErrorBoundaryState {
    return { hasError: true };
  }

  componentDidCatch(error: Error): void {
    console.error('[Viewport3D] CAD arm rendering error, falling back to procedural rig:', error);
  }

  render(): React.ReactNode {
    if (this.state.hasError) {
      return this.props.fallback;
    }
    return this.props.children;
  }
}

// ============================================================================
// Main 3D Engineering Viewport Component
// ============================================================================

export const Viewport3D: React.FC = () => {
  const renderMode = useRobotStore((s) => s.renderMode);
  const [isGizmoDragging, setIsGizmoDragging] = useState(false);
  const glbProgress = useGlbLoadProgress();

  return (
    <div className="relative h-full w-full overflow-hidden bg-[#0b0f17] select-none">
      {/* Clean Streaming Progress Overlay while Compressed GLB CAD Meshes Load */}
      {renderMode === 'cad' && !glbProgress.done && (
        <div
          role="status"
          aria-live="polite"
          className="pointer-events-none absolute top-[62px] left-1/2 -translate-x-1/2 z-30 flex items-center gap-3 px-3.5 py-2 rounded-xl bg-[#0f172a]/90 backdrop-blur-md border border-sky-500/35 shadow-xl shadow-black/50"
        >
          <div className="flex flex-col gap-1 min-w-[180px]">
            <div className="flex items-center justify-between text-[10.5px]">
              <span className="font-medium text-slate-200">Loading AR4-MK5 CAD</span>
              <span className="font-mono tabular-nums text-sky-300 font-semibold">
                {glbProgress.percent}%
              </span>
            </div>
            <div className="h-1.5 w-full rounded-full bg-slate-900 border border-slate-800 overflow-hidden">
              <div
                className="h-full rounded-full bg-gradient-to-r from-sky-500 to-cyan-400 transition-all duration-150"
                style={{ width: `${Math.max(4, glbProgress.percent)}%` }}
              />
            </div>
          </div>
          <span className="text-[9.5px] font-mono tabular-nums text-slate-400">
            {glbProgress.loadedFiles}/{glbProgress.totalFiles}
          </span>
        </div>
      )}
      <Canvas
        shadows
        dpr={[1, 2]}
        camera={{
          position: CAMERA_PRESETS.isometric.position,
          fov: 38,
          near: 0.01,
          far: 40,
        }}
        gl={{
          antialias: true,
          toneMapping: THREE.ACESFilmicToneMapping,
          toneMappingExposure: 1.08,
          powerPreference: 'high-performance',
        }}
      >
        <color attach="background" args={['#0b0f17']} />
        <fog attach="fog" args={['#0b0f17', 3.4, 9.5]} />

        {/* 100% Offline Procedural Studio Environment Map for Realistic Brushed Metals */}
        <StudioEnvironment />

        {/* Studio 3-Point Lighting Rig */}
        <hemisphereLight args={['#c8dcff', '#161f30', 0.52]} />

        {/* Primary Warm Key Light with Crisp Soft Shadows */}
        <directionalLight
          position={[1.8, 2.9, 1.85]}
          intensity={2.15}
          color="#fff8ee"
          castShadow
          shadow-mapSize={[2048, 2048]}
          shadow-bias={-0.00025}
          shadow-normalBias={0.014}
          shadow-camera-left={-1.25}
          shadow-camera-right={1.25}
          shadow-camera-top={1.25}
          shadow-camera-bottom={-1.25}
          shadow-camera-near={0.4}
          shadow-camera-far={7.2}
        />

        {/* Cool Cyan Rim Light Separating Chamfered Aluminum Edges from Dark Backdrop */}
        <directionalLight position={[-1.9, 1.5, -1.65]} intensity={1.15} color="#38bdf8" />

        {/* Subtle Cool Fill Light Lifting Front-Left Shadows */}
        <directionalLight position={[-1.5, 0.95, 1.65]} intensity={0.55} color="#93c5fd" />

        {/* Floor Metric Grid, Shadow Plane & Dark Pedestal on Y = 0 */}
        <WorkbenchFloor />

        {/* Orbit Camera Controls & Smooth Preset Transitions */}
        <CameraRig orbitLocked={isGizmoDragging} />

        {/* Trajectory Playback Animation Frame Driver */}
        <PlaybackDriver />

        {/* Live Teleop Keyboard Jog & Alt+Click Interpolation Controller */}
        <TeleopController />

        {/*
          Single Coordinate Frame Root Group:
          Maps Robotics Z-up millimeters directly into Three.js Y-up meters.
        */}
        <group rotation={[-Math.PI / 2, 0, 0]} scale={[0.001, 0.001, 0.001]} name="robotics-zup-mm-root">
          {renderMode === 'cad' ? (
            <CadErrorBoundary fallback={<ProceduralRobotArm />}>
              <Suspense fallback={<ProceduralRobotArm />}>
                <CadRobotArm />
              </Suspense>
            </CadErrorBoundary>
          ) : (
            <ProceduralRobotArm />
          )}

          <EOATAttachment />
          <WorkcellEnvironment />
          <WorkpieceMeshes />
          <CollisionVisuals />
          <TeleopClickReticle />
          <DHFrameGizmos />
          <IKTargetGizmo onDraggingChange={setIsGizmoDragging} />
          <WorkspacePointCloud />
          <TrajectoryTrail />
        </group>
      </Canvas>
    </div>
  );
};
