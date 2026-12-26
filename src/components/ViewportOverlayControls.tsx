import React, { useEffect, useRef, useState } from 'react';
import {
  Activity,
  Axis3d,
  Box,
  ChevronDown,
  Eye,
  Grid3x3,
  Move3d,
  Tag,
  Wrench,
} from 'lucide-react';
import { EOAT_CATALOG, type CameraPreset } from '../kinematics';
import { useRobotStore } from '../store/useRobotStore';
import { ToggleSwitch } from './ui';

const CAMERA_PRESETS: { key: CameraPreset; label: string; title: string }[] = [
  { key: 'isometric', label: 'Iso', title: 'Isometric 3D View' },
  { key: 'front', label: 'Front', title: 'Front Elevation (XZ Plane)' },
  { key: 'side', label: 'Side', title: 'Side Elevation (YZ Plane)' },
  { key: 'top', label: 'Top', title: 'Top Plan View (XY Plane)' },
];

export const ViewportOverlayControls: React.FC = () => {
  const cameraPreset = useRobotStore((s) => s.cameraPreset);
  const triggerCameraPreset = useRobotStore((s) => s.triggerCameraPreset);

  const renderMode = useRobotStore((s) => s.renderMode);
  const setRenderMode = useRobotStore((s) => s.setRenderMode);
  const showGrid = useRobotStore((s) => s.showGrid);
  const showFrames = useRobotStore((s) => s.showFrames);
  const showLabels = useRobotStore((s) => s.showLabels);
  const showCots = useRobotStore((s) => s.showCots);
  const showIkGizmo = useRobotStore((s) => s.showIkGizmo);
  const showWorkcell = useRobotStore((s) => s.showWorkcell);
  const toggleOverlay = useRobotStore((s) => s.toggleOverlay);
  const setShowIkGizmo = useRobotStore((s) => s.setShowIkGizmo);

  const rightPanelOpen = useRobotStore((s) => s.rightPanelOpen);
  const bottomPanelOpen = useRobotStore((s) => s.bottomPanelOpen);
  const setRightPanelOpen = useRobotStore((s) => s.setRightPanelOpen);

  const fk = useRobotStore((s) => s.fk);
  const eoatType = useRobotStore((s) => s.eoatType);
  const collision = useRobotStore((s) => s.collision);
  const safety = useRobotStore((s) => s.safety);
  const floorClampActive = useRobotStore((s) => s.floorClampActive);
  const hasSingularity = useRobotStore((s) => s.jacobian.singularities.any);

  const [displayOpen, setDisplayOpen] = useState(false);
  const displayRef = useRef<HTMLDivElement>(null);

  useEffect(() => {
    if (!displayOpen) return;
    const handleOutside = (e: MouseEvent) => {
      if (displayRef.current && !displayRef.current.contains(e.target as Node)) {
        setDisplayOpen(false);
      }
    };
    const handleEsc = (e: KeyboardEvent) => {
      if (e.key === 'Escape') setDisplayOpen(false);
    };
    window.addEventListener('mousedown', handleOutside);
    window.addEventListener('keydown', handleEsc);
    return () => {
      window.removeEventListener('mousedown', handleOutside);
      window.removeEventListener('keydown', handleEsc);
    };
  }, [displayOpen]);

  const rightOffsetClass = rightPanelOpen ? 'right-[344px]' : 'right-3.5';
  const bottomOffsetClass = bottomPanelOpen ? 'bottom-[228px]' : 'bottom-[52px]';
  const isProcedural = renderMode === 'procedural';

  const atFloorStop =
    safety.floorLimitEnabled &&
    collision.floor.minZMm <= safety.floorZMm + safety.floorMarginMm + 0.5;
  const hasSafetyAlert = floorClampActive || collision.floor.violated || collision.selfCollision || atFloorStop;

  return (
    <>
      {/* TOP-RIGHT OF 3D CANVAS: Camera Views + Display Popover */}
      <div
        className={`fixed top-[60px] ${rightOffsetClass} z-20 flex items-center gap-1.5 transition-[right] duration-200 pointer-events-auto`}
      >
        {/* Camera Presets Floating Pill */}
        <div
          className="flex items-center bg-[#0f172a]/82 backdrop-blur-md border border-slate-800/85 rounded-lg p-0.5 shadow-lg shadow-black/35"
          role="group"
          aria-label="Camera views"
        >
          {CAMERA_PRESETS.map((cam) => {
            const active = cameraPreset === cam.key;
            return (
              <button
                key={cam.key}
                type="button"
                title={cam.title}
                onClick={() => triggerCameraPreset(cam.key)}
                className={`px-2 py-1 rounded-md text-[10.5px] font-medium transition-colors ${
                  active
                    ? 'bg-sky-500/20 text-sky-200 border border-sky-400/35'
                    : 'text-slate-400 hover:text-slate-100 border border-transparent'
                }`}
              >
                {cam.label}
              </button>
            );
          })}
        </div>

        {/* Display Options Floating Pill + Popover */}
        <div className="relative" ref={displayRef}>
          <button
            type="button"
            onClick={() => setDisplayOpen((v) => !v)}
            aria-expanded={displayOpen}
            title="Viewport display & overlay options"
            className={`flex items-center gap-1.5 h-[30px] px-2.5 rounded-lg text-[10.5px] font-medium backdrop-blur-md border shadow-lg shadow-black/35 transition-colors ${
              displayOpen || showIkGizmo
                ? 'bg-sky-500/20 text-sky-200 border-sky-400/45'
                : 'bg-[#0f172a]/82 text-slate-300 hover:text-white border-slate-800/85'
            }`}
          >
            <Eye className="h-3.5 w-3.5 text-sky-400" />
            <span>Display</span>
            <ChevronDown className="h-3 w-3 text-slate-400" />
          </button>

          {displayOpen && (
            <div className="absolute right-0 top-9 w-[244px] rounded-xl bg-[#0f172a]/96 backdrop-blur-lg border border-slate-700/80 shadow-2xl p-3 flex flex-col gap-2.5 z-50">
              {/* CAD Mesh vs Procedural Model */}
              <div>
                <div className="text-[10px] font-semibold uppercase tracking-wider text-slate-400 mb-1.5">
                  3D Arm Geometry
                </div>
                <div className="grid grid-cols-2 gap-1 bg-slate-950/85 border border-slate-800 rounded-lg p-0.5">
                  <button
                    type="button"
                    onClick={() => setRenderMode('cad')}
                    className={`flex items-center justify-center gap-1.5 py-1 rounded-md text-[10.5px] font-medium transition-all ${
                      renderMode === 'cad'
                        ? 'bg-sky-500/20 text-sky-200 border border-sky-400/40'
                        : 'text-slate-400 hover:text-slate-200 border border-transparent'
                    }`}
                  >
                    <Box className="h-3 w-3" />
                    <span>CAD Mesh</span>
                  </button>
                  <button
                    type="button"
                    onClick={() => setRenderMode('procedural')}
                    className={`flex items-center justify-center gap-1.5 py-1 rounded-md text-[10.5px] font-medium transition-all ${
                      renderMode === 'procedural'
                        ? 'bg-sky-500/20 text-sky-200 border border-sky-400/40'
                        : 'text-slate-400 hover:text-slate-200 border border-transparent'
                    }`}
                  >
                    <Axis3d className="h-3 w-3" />
                    <span>Procedural</span>
                  </button>
                </div>
              </div>

              <div className="border-t border-slate-800/80 pt-2 flex flex-col gap-2">
                <div className="flex items-center justify-between text-[11px]">
                  <span className="flex items-center gap-2 text-slate-200">
                    <Move3d className="h-3.5 w-3.5 text-sky-400" />
                    <span>3D IK Gizmo</span>
                  </span>
                  <ToggleSwitch
                    checked={showIkGizmo}
                    onChange={setShowIkGizmo}
                    label="Toggle 3D IK Gizmo"
                  />
                </div>

                <div className="flex items-center justify-between text-[11px]">
                  <span className="flex items-center gap-2 text-slate-200">
                    <Grid3x3 className="h-3.5 w-3.5 text-slate-400" />
                    <span>Metric Grid</span>
                  </span>
                  <ToggleSwitch
                    checked={showGrid}
                    onChange={() => toggleOverlay('showGrid')}
                    label="Toggle Metric Grid"
                  />
                </div>

                <div className="flex items-center justify-between text-[11px]">
                  <span className="flex items-center gap-2 text-slate-200">
                    <Axis3d className="h-3.5 w-3.5 text-slate-400" />
                    <span>DH Frames</span>
                    <kbd className="text-[9px] font-mono px-1 rounded bg-slate-900 text-slate-400 border border-slate-700/80">
                      F
                    </kbd>
                  </span>
                  <ToggleSwitch
                    checked={showFrames}
                    onChange={() => toggleOverlay('showFrames')}
                    label="Toggle DH Coordinate Frames"
                  />
                </div>

                <div className="flex items-center justify-between text-[11px]">
                  <span className="flex items-center gap-2 text-slate-200">
                    <Tag className="h-3.5 w-3.5 text-slate-400" />
                    <span>Joint Labels</span>
                  </span>
                  <ToggleSwitch
                    checked={showLabels}
                    onChange={() => toggleOverlay('showLabels')}
                    label="Toggle Joint Labels"
                  />
                </div>

                <div className={`flex items-center justify-between text-[11px] ${isProcedural ? 'opacity-45' : ''}`}>
                  <span className="flex items-center gap-2 text-slate-200">
                    <Wrench className="h-3.5 w-3.5 text-slate-400" />
                    <span>COTS Hardware</span>
                  </span>
                  <ToggleSwitch
                    checked={showCots && !isProcedural}
                    onChange={() => {
                      if (!isProcedural) toggleOverlay('showCots');
                    }}
                    label="Toggle COTS Hardware Meshes"
                  />
                </div>

                <div className="flex items-center justify-between text-[11px]">
                  <span className="flex items-center gap-2 text-slate-200">
                    <Box className="h-3.5 w-3.5 text-slate-400" />
                    <span>Workcell Fixtures</span>
                  </span>
                  <ToggleSwitch
                    checked={showWorkcell}
                    onChange={() => toggleOverlay('showWorkcell')}
                    label="Toggle Workcell Fixtures"
                  />
                </div>
              </div>
            </div>
          )}
        </div>
      </div>

      {/* BOTTOM-RIGHT OF 3D CANVAS: Minimal Floating TCP X / Y / Z Readout Badge */}
      <div
        className={`fixed ${bottomOffsetClass} ${rightOffsetClass} z-20 transition-[right,bottom] duration-200 pointer-events-auto`}
      >
        <div className="flex items-center gap-2.5 px-3 py-1.5 rounded-lg bg-[#0f172a]/82 backdrop-blur-md border border-slate-800/85 shadow-lg shadow-black/35">
          <div className="flex items-center gap-1.5 pr-2 border-r border-slate-800">
            <span className="text-[9.5px] font-semibold uppercase tracking-wider text-slate-400">
              TCP
            </span>
            <span className="text-[9.5px] font-mono text-sky-300/90">
              {EOAT_CATALOG[eoatType].shortName}
            </span>
          </div>

          <div className="flex items-center gap-2.5 text-[11px] font-mono tabular-nums">
            <span>
              <span className="text-rose-400 font-semibold mr-1">X</span>
              <span className="text-slate-100">{fk.position[0].toFixed(1)}</span>
            </span>
            <span>
              <span className="text-emerald-400 font-semibold mr-1">Y</span>
              <span className="text-slate-100">{fk.position[1].toFixed(1)}</span>
            </span>
            <span>
              <span className="text-sky-400 font-semibold mr-1">Z</span>
              <span className="text-slate-100">{fk.position[2].toFixed(1)}</span>
            </span>
            <span className="text-[9.5px] text-slate-500">mm</span>
          </div>

          {!rightPanelOpen && (
            <button
              type="button"
              onClick={() => setRightPanelOpen(true)}
              title="Open Analyze Inspector (Telemetry, Singularity, Workcell, Workspace, DH)"
              className="ml-0.5 pl-2 border-l border-slate-800 flex items-center gap-1 text-[10px] font-medium text-slate-400 hover:text-sky-300 transition-colors"
            >
              <Activity className="h-3 w-3" />
              <span>Inspect</span>
              {(hasSafetyAlert || hasSingularity) && (
                <span className="h-1.5 w-1.5 rounded-full bg-rose-500 animate-pulse" />
              )}
            </button>
          )}
        </div>
      </div>
    </>
  );
};
