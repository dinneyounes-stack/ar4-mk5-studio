import React, { useEffect, useMemo } from 'react';
import * as THREE from 'three';
import { useRobotStore } from '../store/useRobotStore';
import type { WorkspaceColorMode } from '../kinematics';

interface ColorStop {
  t: number;
  r: number;
  g: number;
  b: number;
}

function makeStop(t: number, hex: string): ColorStop {
  const c = new THREE.Color(hex);
  return { t, r: c.r, g: c.g, b: c.b };
}

// Vibrant linear-sRGB color ramps for Three.js vertex color buffers
const Z_STOPS: ColorStop[] = [
  makeStop(0.0, '#2563eb'), // blue
  makeStop(0.28, '#06b6d4'), // cyan
  makeStop(0.55, '#10b981'), // emerald
  makeStop(0.8, '#f59e0b'), // amber
  makeStop(1.0, '#ef4444'), // red
];

const RADIUS_STOPS: ColorStop[] = [
  makeStop(0.0, '#4f46e5'), // indigo
  makeStop(0.38, '#38bdf8'), // sky
  makeStop(0.72, '#14b8a6'), // teal
  makeStop(1.0, '#fbbf24'), // gold
];

const MANIP_STOPS: ColorStop[] = [
  makeStop(0.0, '#dc2626'), // deep crimson
  makeStop(0.35, '#f59e0b'), // amber
  makeStop(0.72, '#10b981'), // emerald
  makeStop(1.0, '#22d3ee'), // cyan
];

function sampleRamp(stops: ColorStop[], tRaw: number, out: Float32Array, offset: number): void {
  const t = tRaw <= 0 ? 0 : tRaw >= 1 ? 1 : tRaw;
  for (let i = 0; i < stops.length - 1; i++) {
    const a = stops[i];
    const b = stops[i + 1];
    if (t <= b.t || i === stops.length - 2) {
      const span = Math.max(1e-6, b.t - a.t);
      const u = (t - a.t) / span;
      out[offset] = a.r + (b.r - a.r) * u;
      out[offset + 1] = a.g + (b.g - a.g) * u;
      out[offset + 2] = a.b + (b.b - a.b) * u;
      return;
    }
  }
}

function getStopsForMode(mode: WorkspaceColorMode): ColorStop[] {
  if (mode === 'radius') return RADIUS_STOPS;
  if (mode === 'manipulability') return MANIP_STOPS;
  return Z_STOPS;
}

/** Generate an in-memory circular anti-aliased sprite texture (zero network requests). */
function createPointSpriteTexture(): THREE.CanvasTexture | null {
  if (typeof document === 'undefined') return null;
  const size = 64;
  const canvas = document.createElement('canvas');
  canvas.width = size;
  canvas.height = size;
  const ctx = canvas.getContext('2d');
  if (!ctx) return null;

  const half = size * 0.5;
  const grad = ctx.createRadialGradient(half, half, 0, half, half, half);
  grad.addColorStop(0.0, 'rgba(255,255,255,1.0)');
  grad.addColorStop(0.62, 'rgba(255,255,255,0.95)');
  grad.addColorStop(0.86, 'rgba(255,255,255,0.35)');
  grad.addColorStop(1.0, 'rgba(255,255,255,0.0)');
  ctx.fillStyle = grad;
  ctx.fillRect(0, 0, size, size);

  const tex = new THREE.CanvasTexture(canvas);
  tex.needsUpdate = true;
  return tex;
}

export const WorkspacePointCloud: React.FC = () => {
  const showWorkspace = useRobotStore((s) => s.showWorkspace);
  const workspaceData = useRobotStore((s) => s.workspaceData);
  const workspaceColorMode = useRobotStore((s) => s.workspaceColorMode);
  const workspacePointSize = useRobotStore((s) => s.workspacePointSize);
  const workspaceOpacity = useRobotStore((s) => s.workspaceOpacity);
  const workspaceSlice = useRobotStore((s) => s.workspaceSlice);

  const pointTexture = useMemo(() => createPointSpriteTexture(), []);
  useEffect(() => {
    return () => {
      pointTexture?.dispose();
    };
  }, [pointTexture]);

  // Normalize slice bounds safely even if user crosses min/max sliders
  const sliceBounds = useMemo(() => {
    const xMin = Math.min(workspaceSlice.xMin, workspaceSlice.xMax);
    const xMax = Math.max(workspaceSlice.xMin, workspaceSlice.xMax);
    const yMin = Math.min(workspaceSlice.yMin, workspaceSlice.yMax);
    const yMax = Math.max(workspaceSlice.yMin, workspaceSlice.yMax);
    const zMin = Math.min(workspaceSlice.zMin, workspaceSlice.zMax);
    const zMax = Math.max(workspaceSlice.zMin, workspaceSlice.zMax);
    return {
      enabled: workspaceSlice.enabled,
      xMin,
      xMax,
      yMin,
      yMax,
      zMin,
      zMax,
      cx: (xMin + xMax) * 0.5,
      cy: (yMin + yMax) * 0.5,
      cz: (zMin + zMax) * 0.5,
      sx: Math.max(1, xMax - xMin),
      sy: Math.max(1, yMax - yMin),
      sz: Math.max(1, zMax - zMin),
    };
  }, [workspaceSlice]);

  // Build filtered & vertex-colored BufferGeometry cleanly whenever cloud, colormap, or slice changes
  const pointsGeometry = useMemo(() => {
    if (!workspaceData || workspaceData.positions.length === 0) return null;

    const { positions, zValues, radii, manipulabilities, metrics } = workspaceData;
    const total = Math.floor(positions.length / 3);
    const stops = getStopsForMode(workspaceColorMode);

    const zLow = metrics.bounds.min[2];
    const zSpan = Math.max(1e-3, metrics.bounds.max[2] - zLow);
    const rSpan = Math.max(1e-3, metrics.maxHorizontalReachMm);

    const { enabled, xMin, xMax, yMin, yMax, zMin, zMax } = sliceBounds;

    // First pass: count kept points when slicing so buffers are tightly sized
    let keptCount = total;
    if (enabled) {
      keptCount = 0;
      for (let i = 0; i < total; i++) {
        const i3 = i * 3;
        const x = positions[i3];
        const y = positions[i3 + 1];
        const z = positions[i3 + 2];
        if (x >= xMin && x <= xMax && y >= yMin && y <= yMax && z >= zMin && z <= zMax) {
          keptCount++;
        }
      }
    }

    const outPos = new Float32Array(keptCount * 3);
    const outCol = new Float32Array(keptCount * 3);

    let writeIdx = 0;
    for (let i = 0; i < total; i++) {
      const i3 = i * 3;
      const x = positions[i3];
      const y = positions[i3 + 1];
      const z = positions[i3 + 2];

      if (enabled && (x < xMin || x > xMax || y < yMin || y > yMax || z < zMin || z > zMax)) {
        continue;
      }

      const w3 = writeIdx * 3;
      outPos[w3] = x;
      outPos[w3 + 1] = y;
      outPos[w3 + 2] = z;

      let norm = 0;
      if (workspaceColorMode === 'z') {
        norm = (zValues[i] - zLow) / zSpan;
      } else if (workspaceColorMode === 'radius') {
        norm = radii[i] / rSpan;
      } else {
        norm = manipulabilities[i];
      }

      sampleRamp(stops, norm, outCol, w3);
      writeIdx++;
    }

    const geom = new THREE.BufferGeometry();
    geom.setAttribute('position', new THREE.BufferAttribute(outPos, 3));
    geom.setAttribute('color', new THREE.BufferAttribute(outCol, 3));
    if (keptCount > 0) {
      geom.computeBoundingSphere();
    }
    return geom;
  }, [workspaceData, workspaceColorMode, sliceBounds]);

  useEffect(() => {
    return () => {
      pointsGeometry?.dispose();
    };
  }, [pointsGeometry]);

  // Wireframe edges geometry for active cross-section slice bounds box
  const sliceEdgesGeom = useMemo(() => {
    if (!sliceBounds.enabled) return null;
    const box = new THREE.BoxGeometry(sliceBounds.sx, sliceBounds.sy, sliceBounds.sz);
    const edges = new THREE.EdgesGeometry(box);
    box.dispose();
    return edges;
  }, [sliceBounds.enabled, sliceBounds.sx, sliceBounds.sy, sliceBounds.sz]);

  useEffect(() => {
    return () => {
      sliceEdgesGeom?.dispose();
    };
  }, [sliceEdgesGeom]);

  if (!showWorkspace || !workspaceData || !pointsGeometry) return null;

  // Convert mm slider value into world-meter point sprite size
  const worldPointSize = Math.max(0.003, workspacePointSize * 0.0022);

  return (
    <group name="workspace-point-cloud">
      <points geometry={pointsGeometry} frustumCulled={false}>
        <pointsMaterial
          vertexColors
          map={pointTexture ?? undefined}
          size={worldPointSize}
          sizeAttenuation
          transparent
          opacity={workspaceOpacity}
          alphaTest={0.12}
          depthWrite={false}
        />
      </points>

      {/* Translucent cyan slice-bounds wireframe box when cross-section slicing is enabled */}
      {sliceBounds.enabled && sliceEdgesGeom && (
        <group position={[sliceBounds.cx, sliceBounds.cy, sliceBounds.cz]} name="workspace-slice-box">
          <mesh>
            <boxGeometry args={[sliceBounds.sx, sliceBounds.sy, sliceBounds.sz]} />
            <meshBasicMaterial
              color="#38bdf8"
              transparent
              opacity={0.035}
              side={THREE.DoubleSide}
              depthWrite={false}
            />
          </mesh>
          <lineSegments geometry={sliceEdgesGeom}>
            <lineBasicMaterial color="#38bdf8" transparent opacity={0.55} />
          </lineSegments>
        </group>
      )}
    </group>
  );
};
