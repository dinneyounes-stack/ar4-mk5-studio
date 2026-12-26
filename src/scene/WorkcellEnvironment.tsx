import React, { useCallback, useEffect, useMemo } from 'react';
import * as THREE from 'three';
import type { ThreeEvent } from '@react-three/fiber';
import {
  TELEOP_DEFAULTS,
  WORKCELL_FIXTURES,
  WORKCELL_PERIMETER,
  type FixtureZone,
} from '../kinematics';
import { useRobotStore } from '../store/useRobotStore';

/**
 * Converts a Three.js world-space raycast hit (`e.point`, Y-up meters) into
 * Robotics Z-up millimeters, inverting `<group rotation={[-Math.PI / 2, 0, 0]} scale={[0.001, 0.001, 0.001]}>`:
 *   xMm = e.point.x * 1000
 *   yMm = -e.point.z * 1000
 *   zMm = max(0, e.point.y * 1000)
 */
function handleTeleopSurfaceClick(e: ThreeEvent<MouseEvent>, label: string): void {
  if (!e.altKey) return;
  const state = useRobotStore.getState();
  if (!state.teleopEnabled) return;
  e.stopPropagation();

  const xMm = e.point.x * 1000;
  const yMm = -e.point.z * 1000;
  const zMm = Math.max(0, e.point.y * 1000);
  state.setClickTarget({
    position: [xMm, yMm, zMm],
    targetTcpPos: [xMm, yMm, zMm + TELEOP_DEFAULTS.clickHoverOffsetMm],
    label,
    createdAtMs: Date.now(),
  });
}

// ============================================================================
// In-Memory Procedural Canvas Textures (Zero Network Fetches)
// ============================================================================

/** Creates a subtle anodized optical-breadboard tabletop texture (M6 hole grid + fine metallic grain). */
function createBreadboardTexture(): THREE.CanvasTexture | null {
  if (typeof document === 'undefined') return null;
  const w = 1024;
  const h = 1024;
  const canvas = document.createElement('canvas');
  canvas.width = w;
  canvas.height = h;
  const ctx = canvas.getContext('2d');
  if (!ctx) return null;

  // Base dark satin anodized aluminum slab
  ctx.fillStyle = '#141d2c';
  ctx.fillRect(0, 0, w, h);

  // Subtle horizontal brushed-aluminum micro lines
  ctx.strokeStyle = 'rgba(148, 163, 184, 0.03)';
  ctx.lineWidth = 1;
  for (let y = 0; y < h; y += 4) {
    ctx.beginPath();
    ctx.moveTo(0, y);
    ctx.lineTo(w, y);
    ctx.stroke();
  }

  // Subtle 50 mm optical breadboard grid lines & tapped M6 mounting holes
  const cols = 16;
  const rows = 16;
  const dx = w / cols;
  const dy = h / rows;

  ctx.strokeStyle = 'rgba(56, 189, 248, 0.045)';
  ctx.lineWidth = 1;
  for (let i = 1; i < cols; i++) {
    ctx.beginPath();
    ctx.moveTo(i * dx, 0);
    ctx.lineTo(i * dx, h);
    ctx.stroke();
  }
  for (let j = 1; j < rows; j++) {
    ctx.beginPath();
    ctx.moveTo(0, j * dy);
    ctx.lineTo(w, j * dy);
    ctx.stroke();
  }

  for (let i = 0; i < cols; i++) {
    for (let j = 0; j < rows; j++) {
      const cx = (i + 0.5) * dx;
      const cy = (j + 0.5) * dy;
      // Outer countersink chamfer highlight
      ctx.beginPath();
      ctx.arc(cx, cy, 3.6, 0, Math.PI * 2);
      ctx.fillStyle = 'rgba(148, 163, 184, 0.14)';
      ctx.fill();
      // Inner tapped bore shadow
      ctx.beginPath();
      ctx.arc(cx, cy, 2.2, 0, Math.PI * 2);
      ctx.fillStyle = '#090e17';
      ctx.fill();
    }
  }

  const tex = new THREE.CanvasTexture(canvas);
  tex.anisotropy = 8;
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.needsUpdate = true;
  return tex;
}

/** Creates a crisp laser-etched monospace decal texture for fixture tray headers & slot codes. */
function createLaserLabelTexture(
  text: string,
  color: string,
  widthPx = 512,
  heightPx = 128,
  fontSizePx = 58
): THREE.CanvasTexture | null {
  if (typeof document === 'undefined') return null;
  const canvas = document.createElement('canvas');
  canvas.width = widthPx;
  canvas.height = heightPx;
  const ctx = canvas.getContext('2d');
  if (!ctx) return null;

  ctx.clearRect(0, 0, widthPx, heightPx);
  ctx.font = `700 ${fontSizePx}px 'JetBrains Mono', ui-monospace, SFMono-Regular, Menlo, monospace`;
  ctx.fillStyle = color;
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.fillText(text, widthPx * 0.5, heightPx * 0.52);

  const tex = new THREE.CanvasTexture(canvas);
  tex.anisotropy = 8;
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.needsUpdate = true;
  return tex;
}

// ============================================================================
// Recessed Fixture Tray Subcomponent (Infeed Pick Tray & Outfeed Place Pallet)
// ============================================================================

const FixtureTrayMesh: React.FC<{ zone: FixtureZone }> = ({ zone }) => {
  const isPick = zone.id === 'pick';
  const accentHex = isPick ? '#38bdf8' : '#10b981';
  const headerText = isPick ? 'INFEED TRAY' : 'OUTFEED PALLET';
  const [sx, sy, sz] = zone.sizeMm;
  const [cx, cy] = zone.center;

  const headerTex = useMemo(
    () => createLaserLabelTexture(headerText, accentHex, 512, 96, 44),
    [headerText, accentHex]
  );

  const slotTextures = useMemo(
    () => zone.slots.map((s) => createLaserLabelTexture(s.id, accentHex, 192, 96, 56)),
    [zone.slots, accentHex]
  );

  useEffect(() => {
    return () => {
      headerTex?.dispose();
      slotTextures.forEach((t) => t?.dispose());
    };
  }, [headerTex, slotTextures]);

  // Place headers & slot codes along the camera-facing (-Y) edge of both trays so labels stay readable even with parts placed
  const labelSideSign = -1;

  const handleTrayClick = useCallback(
    (e: ThreeEvent<MouseEvent>) => {
      handleTeleopSurfaceClick(e, isPick ? 'Infeed Tray' : 'Outfeed Pallet');
    },
    [isPick]
  );

  return (
    <group position={[cx, cy, 0]} name={`workcell-zone-${zone.id}`} onClick={handleTrayClick}>
      {/* Machined low-profile anodized fixture pad (Z = 0..8 mm) */}
      <mesh position={[0, 0, sz * 0.5]} castShadow receiveShadow>
        <boxGeometry args={[sx, sy, sz]} />
        <meshStandardMaterial color="#1b2638" metalness={0.62} roughness={0.38} />
      </mesh>

      {/* Perimeter anodized accent trim strips flush along top edge */}
      <mesh position={[0, sy * 0.5 - 1.2, sz + 0.15]}>
        <boxGeometry args={[sx, 2.4, 0.5]} />
        <meshStandardMaterial color={accentHex} emissive={accentHex} emissiveIntensity={0.45} />
      </mesh>
      <mesh position={[0, -sy * 0.5 + 1.2, sz + 0.15]}>
        <boxGeometry args={[sx, 2.4, 0.5]} />
        <meshStandardMaterial color={accentHex} emissive={accentHex} emissiveIntensity={0.45} />
      </mesh>
      <mesh position={[sx * 0.5 - 1.2, 0, sz + 0.15]}>
        <boxGeometry args={[2.4, sy, 0.5]} />
        <meshStandardMaterial color={accentHex} emissive={accentHex} emissiveIntensity={0.45} />
      </mesh>
      <mesh position={[-sx * 0.5 + 1.2, 0, sz + 0.15]}>
        <boxGeometry args={[2.4, sy, 0.5]} />
        <meshStandardMaterial color={accentHex} emissive={accentHex} emissiveIntensity={0.45} />
      </mesh>

      {/* Corner socket mounting screws securing tray to worktable */}
      {[
        [-sx * 0.5 + 8, -sy * 0.5 + 8],
        [sx * 0.5 - 8, -sy * 0.5 + 8],
        [-sx * 0.5 + 8, sy * 0.5 - 8],
        [sx * 0.5 - 8, sy * 0.5 - 8],
      ].map(([bx, by], idx) => (
        <mesh key={idx} rotation={[Math.PI / 2, 0, 0]} position={[bx, by, sz + 0.3]}>
          <cylinderGeometry args={[2.6, 2.6, 1.0, 12]} />
          <meshStandardMaterial color="#94a3b8" metalness={0.85} roughness={0.25} />
        </mesh>
      ))}

      {/* Tray Header Laser Etch */}
      {headerTex && (
        <mesh position={[0, labelSideSign * (sy * 0.5 + 13), 0.35]}>
          <planeGeometry args={[128, 22]} />
          <meshBasicMaterial map={headerTex} transparent depthWrite={false} opacity={0.9} />
        </mesh>
      )}

      {/* 3 Precision Recessed Pockets / Target Fiducial Slots */}
      {zone.slots.map((slot, idx) => {
        const localX = slot.position[0] - cx;
        const localY = slot.position[1] - cy;
        const [pw, pd] = slot.pocketSizeMm;
        const hw = pw * 0.5;
        const hd = pd * 0.5;
        const tex = slotTextures[idx];

        return (
          <group key={slot.id} position={[localX, localY, sz]} name={`fixture-slot-${slot.id}`}>
            {/* Recessed dark anodized pocket seat */}
            <mesh position={[0, 0, 0.08]} receiveShadow>
              <boxGeometry args={[pw - 2, pd - 2, 0.2]} />
              <meshStandardMaterial color="#0f1724" metalness={0.45} roughness={0.62} />
            </mesh>

            {/* 4 Corner L-Bracket Alignment Bumpers / Fiducials */}
            {[
              [-1, -1],
              [1, -1],
              [-1, 1],
              [1, 1],
            ].map(([sxSign, sySign], cIdx) => (
              <group key={cIdx} position={[sxSign * hw, sySign * hd, 0.9]}>
                <mesh position={[-sxSign * 5.5, 0, 0]} castShadow>
                  <boxGeometry args={[11, 2.2, 1.8]} />
                  <meshStandardMaterial
                    color={accentHex}
                    metalness={0.5}
                    roughness={0.35}
                    emissive={accentHex}
                    emissiveIntensity={0.25}
                  />
                </mesh>
                <mesh position={[0, -sySign * 5.5, 0]} castShadow>
                  <boxGeometry args={[2.2, 11, 1.8]} />
                  <meshStandardMaterial
                    color={accentHex}
                    metalness={0.5}
                    roughness={0.35}
                    emissive={accentHex}
                    emissiveIntensity={0.25}
                  />
                </mesh>
              </group>
            ))}

            {/* Subtle center crosshair inside pocket */}
            <mesh position={[0, 0, 0.22]}>
              <boxGeometry args={[14, 1.0, 0.12]} />
              <meshBasicMaterial color={accentHex} transparent opacity={0.45} />
            </mesh>
            <mesh position={[0, 0, 0.22]}>
              <boxGeometry args={[1.0, 14, 0.12]} />
              <meshBasicMaterial color={accentHex} transparent opacity={0.45} />
            </mesh>

            {/* Slot ID Silkscreen Label (P1–P3 / D1–D3) */}
            {tex && (
              <mesh position={[0, labelSideSign * (hd + 9.5), 0.26]}>
                <planeGeometry args={[28, 14]} />
                <meshBasicMaterial map={tex} transparent depthWrite={false} opacity={0.95} />
              </mesh>
            )}
          </group>
        );
      })}
    </group>
  );
};

// ============================================================================
// Toggleable Dashed Amber/Yellow Safety Perimeter (`WORKCELL_PERIMETER`)
// ============================================================================

const SafetyPerimeterOverlay: React.FC = () => {
  const { xMin, xMax, yMin, yMax } = WORKCELL_PERIMETER;
  const z = 0.65;
  const stripeWidth = 4.8;
  const dashLen = 28;
  const gapLen = 18;
  const pitch = dashLen + gapLen;

  // Build dashed strips along all 4 perimeter edges
  const dashes = useMemo(() => {
    const items: Array<{ pos: [number, number, number]; size: [number, number] }> = [];

    // Horizontal edges (along X at yMin and yMax)
    const xStart = xMin + 24;
    const xEnd = xMax - 24;
    for (let x = xStart; x < xEnd; x += pitch) {
      const segLen = Math.min(dashLen, xEnd - x);
      if (segLen < 4) break;
      const cx = x + segLen * 0.5;
      items.push({ pos: [cx, yMin, z], size: [segLen, stripeWidth] });
      items.push({ pos: [cx, yMax, z], size: [segLen, stripeWidth] });
    }

    // Vertical edges (along Y at xMin and xMax)
    const yStart = yMin + 24;
    const yEnd = yMax - 24;
    for (let y = yStart; y < yEnd; y += pitch) {
      const segLen = Math.min(dashLen, yEnd - y);
      if (segLen < 4) break;
      const cy = y + segLen * 0.5;
      items.push({ pos: [xMin, cy, z], size: [stripeWidth, segLen] });
      items.push({ pos: [xMax, cy, z], size: [stripeWidth, segLen] });
    }

    return items;
  }, [xMin, xMax, yMin, yMax]);

  const corners: Array<[number, number, number, number]> = [
    [xMin, yMin, 1, 1],
    [xMax, yMin, -1, 1],
    [xMin, yMax, 1, -1],
    [xMax, yMax, -1, -1],
  ];

  return (
    <group name="workcell-safety-perimeter">
      {dashes.map((d, idx) => (
        <mesh key={idx} position={d.pos}>
          <planeGeometry args={d.size} />
          <meshBasicMaterial color="#f59e0b" transparent opacity={0.78} depthWrite={false} />
        </mesh>
      ))}

      {/* Crisp solid corner brackets */}
      {corners.map(([cx, cy, sx, sy], idx) => (
        <group key={`corner-${idx}`} position={[cx, cy, z + 0.1]}>
          <mesh position={[sx * 14, 0, 0]}>
            <planeGeometry args={[28, 7.5]} />
            <meshBasicMaterial color="#fbbf24" transparent opacity={0.95} depthWrite={false} />
          </mesh>
          <mesh position={[0, sy * 14, 0]}>
            <planeGeometry args={[7.5, 28]} />
            <meshBasicMaterial color="#fbbf24" transparent opacity={0.95} depthWrite={false} />
          </mesh>
        </group>
      ))}
    </group>
  );
};

// ============================================================================
// Main Industrial Workcell Environment Component
// ============================================================================

export const WorkcellEnvironment: React.FC = () => {
  const showWorkcell = useRobotStore((s) => s.showWorkcell);
  const showSafetyPerimeter = useRobotStore((s) => s.showSafetyPerimeter);

  const breadboardTex = useMemo(() => createBreadboardTexture(), []);
  useEffect(() => {
    return () => {
      breadboardTex?.dispose();
    };
  }, [breadboardTex]);

  const handleWorktableClick = useCallback((e: ThreeEvent<MouseEvent>) => {
    handleTeleopSurfaceClick(e, 'Worktable');
  }, []);

  if (!showWorkcell && !showSafetyPerimeter) return null;

  // Machined optical-breadboard slab: X = [-280, +560] (840 mm), Y = [-400, +400] (800 mm), Z = [-18, 0]
  const tableW = 840;
  const tableD = 800;
  const tableH = 18;
  const tableCenterX = 140;

  return (
    <group name="workcell-environment">
      {showWorkcell && (
        <group name="workcell-table-and-fixtures">
          {/* Main industrial worktable slab (Z = -18..0 mm) */}
          <mesh position={[tableCenterX, 0, -tableH * 0.5]} receiveShadow onClick={handleWorktableClick}>
            <boxGeometry args={[tableW, tableD, tableH]} />
            <meshStandardMaterial color="#121a28" metalness={0.45} roughness={0.58} />
          </mesh>

          {/* Optical breadboard top surface plate flush at Z = 0 */}
          <mesh position={[tableCenterX, 0, 0.04]} receiveShadow onClick={handleWorktableClick}>
            <planeGeometry args={[tableW - 14, tableD - 14]} />
            <meshStandardMaterial
              map={breadboardTex ?? undefined}
              color="#dce6f5"
              metalness={0.42}
              roughness={0.56}
            />
          </mesh>

          {/* Chamfered metallic trim frame around the 4 outer edges of the worktable */}
          <mesh position={[tableCenterX, tableD * 0.5 - 3, -tableH * 0.5]} receiveShadow>
            <boxGeometry args={[tableW + 2, 6, tableH + 0.6]} />
            <meshStandardMaterial color="#2b3a52" metalness={0.72} roughness={0.34} />
          </mesh>
          <mesh position={[tableCenterX, -tableD * 0.5 + 3, -tableH * 0.5]} receiveShadow>
            <boxGeometry args={[tableW + 2, 6, tableH + 0.6]} />
            <meshStandardMaterial color="#2b3a52" metalness={0.72} roughness={0.34} />
          </mesh>
          <mesh position={[tableCenterX + tableW * 0.5 - 3, 0, -tableH * 0.5]} receiveShadow>
            <boxGeometry args={[6, tableD + 2, tableH + 0.6]} />
            <meshStandardMaterial color="#2b3a52" metalness={0.72} roughness={0.34} />
          </mesh>
          <mesh position={[tableCenterX - tableW * 0.5 + 3, 0, -tableH * 0.5]} receiveShadow>
            <boxGeometry args={[6, tableD + 2, tableH + 0.6]} />
            <meshStandardMaterial color="#2b3a52" metalness={0.72} roughness={0.34} />
          </mesh>

          {/* Robot base mounting bolt-circle collar flush on Z = 0 */}
          <mesh position={[-35, 0, 0.25]} receiveShadow>
            <boxGeometry args={[284, 174, 0.5]} />
            <meshStandardMaterial color="#182233" metalness={0.55} roughness={0.48} />
          </mesh>
          {[
            [-168, -78],
            [98, -78],
            [-168, 78],
            [98, 78],
          ].map(([bx, by], idx) => (
            <mesh key={`base-bolt-${idx}`} rotation={[Math.PI / 2, 0, 0]} position={[bx, by, 1.4]}>
              <cylinderGeometry args={[4.2, 4.2, 2.4, 14]} />
              <meshStandardMaterial color="#94a3b8" metalness={0.88} roughness={0.22} />
            </mesh>
          ))}

          {/* Pick Zone (Infeed Tray) & Place Zone (Outfeed Pallet) */}
          {WORKCELL_FIXTURES.map((zone) => (
            <FixtureTrayMesh key={zone.id} zone={zone} />
          ))}
        </group>
      )}

      {/* Toggleable Amber/Yellow Dashed Floor Safety Boundary */}
      {showSafetyPerimeter && <SafetyPerimeterOverlay />}
    </group>
  );
};
