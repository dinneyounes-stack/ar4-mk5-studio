import React, { useEffect, useRef, useState } from 'react';
import {
  Activity,
  ChevronDown,
  Cpu,
  Download,
  Gamepad2,
  HelpCircle,
  Home,
  Keyboard,
  Layers,
  MoreHorizontal,
  Play,
  RotateCcw,
  Route,
  Scan,
  Shield,
  ShieldAlert,
  Sliders,
  Upload,
  Wrench,
} from 'lucide-react';
import { useRobotStore } from '../store/useRobotStore';
import {
  EOAT_CATALOG,
  type EOATType,
  type ExportPayload,
  type StudioMode,
} from '../kinematics';
import { ToggleSwitch, type ToastMessage } from './ui';

interface TopToolbarProps {
  onToast: (type: ToastMessage['type'], message: string) => void;
}

const STUDIO_MODES: { key: StudioMode; label: string; title: string; icon: React.ReactNode }[] = [
  {
    key: 'control',
    label: 'Control',
    title: 'Control Mode — FK, IK, Teleop & End-of-Arm Tooling',
    icon: <Sliders className="h-3.5 w-3.5" />,
  },
  {
    key: 'program',
    label: 'Program',
    title: 'Program Mode — Trajectory Sequencer & Automated Pick-and-Place',
    icon: <Route className="h-3.5 w-3.5" />,
  },
  {
    key: 'analyze',
    label: 'Analyze',
    title: 'Analyze Mode — Telemetry, Singularity, Workspace & DH Config',
    icon: <Activity className="h-3.5 w-3.5" />,
  },
];

const EOAT_OPTIONS: { value: EOATType; label: string }[] = [
  { value: 'gripper', label: 'Gripper' },
  { value: 'suction', label: 'Suction' },
  { value: 'magnet', label: 'Magnet' },
  { value: 'none', label: 'Flange' },
];

type OpenMenu = 'demo' | 'safety' | 'more' | null;

export const TopToolbar: React.FC<TopToolbarProps> = ({ onToast }) => {
  const studioMode = useRobotStore((s) => s.studioMode);
  const setStudioMode = useRobotStore((s) => s.setStudioMode);

  const teleopEnabled = useRobotStore((s) => s.teleopEnabled);
  const toggleTeleop = useRobotStore((s) => s.toggleTeleop);

  const eoatType = useRobotStore((s) => s.eoatType);
  const setEoatType = useRobotStore((s) => s.setEoatType);

  const safety = useRobotStore((s) => s.safety);
  const collision = useRobotStore((s) => s.collision);
  const floorClampActive = useRobotStore((s) => s.floorClampActive);
  const showSafetyPerimeter = useRobotStore((s) => s.showSafetyPerimeter);
  const toggleFloorLimit = useRobotStore((s) => s.toggleFloorLimit);
  const toggleSelfCollision = useRobotStore((s) => s.toggleSelfCollision);
  const toggleOverlay = useRobotStore((s) => s.toggleOverlay);

  const activeDemo = useRobotStore((s) => s.cycleStats.activeDemo);
  const loadSinglePickPlaceDemo = useRobotStore((s) => s.loadSinglePickPlaceDemo);
  const loadPalletizeDemo = useRobotStore((s) => s.loadPalletizeDemo);
  const resetWorkcell = useRobotStore((s) => s.resetWorkcell);

  const applyPreset = useRobotStore((s) => s.applyPreset);
  const clearClickTarget = useRobotStore((s) => s.clearClickTarget);
  const exportPayload = useRobotStore((s) => s.exportPayload);
  const importPayload = useRobotStore((s) => s.importPayload);

  const keyboardLayout = useRobotStore((s) => s.keyboardLayout);
  const setKeyboardLayout = useRobotStore((s) => s.setKeyboardLayout);
  const setQuickGuideOpen = useRobotStore((s) => s.setQuickGuideOpen);

  const [openMenu, setOpenMenu] = useState<OpenMenu>(null);
  const headerRef = useRef<HTMLElement>(null);
  const fileInputRef = useRef<HTMLInputElement>(null);

  useEffect(() => {
    if (!openMenu) return;
    const handleClickOutside = (e: MouseEvent) => {
      if (headerRef.current && !headerRef.current.contains(e.target as Node)) {
        setOpenMenu(null);
      }
    };
    const handleEsc = (e: KeyboardEvent) => {
      if (e.key === 'Escape') setOpenMenu(null);
    };
    window.addEventListener('mousedown', handleClickOutside);
    window.addEventListener('keydown', handleEsc);
    return () => {
      window.removeEventListener('mousedown', handleClickOutside);
      window.removeEventListener('keydown', handleEsc);
    };
  }, [openMenu]);

  const handleExportJson = () => {
    setOpenMenu(null);
    try {
      const payload = exportPayload();
      const json = JSON.stringify(payload, null, 2);
      const blob = new Blob([json], { type: 'application/json' });
      const url = URL.createObjectURL(blob);
      const a = document.createElement('a');
      a.href = url;
      a.download = 'ar4-mk5-session.json';
      document.body.appendChild(a);
      a.click();
      document.body.removeChild(a);
      URL.revokeObjectURL(url);
      onToast('success', 'Exported ar4-mk5-session.json');
    } catch (err) {
      onToast('error', err instanceof Error ? err.message : 'Failed to export session JSON.');
    }
  };

  const handleImportFile = async (e: React.ChangeEvent<HTMLInputElement>) => {
    const file = e.target.files?.[0];
    e.target.value = '';
    setOpenMenu(null);
    if (!file) return;
    try {
      const text = await file.text();
      const parsed = JSON.parse(text) as ExportPayload;
      const result = importPayload(parsed);
      if (result.ok) {
        onToast('success', `Imported ${file.name}`);
      } else {
        onToast('error', result.error ?? 'Invalid AR4-MK5 session JSON.');
      }
    } catch {
      onToast('error', `Invalid JSON file: ${file.name}`);
    }
  };

  const atFloorStop =
    safety.floorLimitEnabled &&
    collision.floor.minZMm <= safety.floorZMm + safety.floorMarginMm + 0.5;
  const floorAlert = floorClampActive || collision.floor.violated || atFloorStop;
  const selfColAlert = collision.selfCollision;
  const anySafetyAlert = floorAlert || selfColAlert;
  const allGuardsOn = safety.floorLimitEnabled && safety.selfCollisionEnabled;

  const safetyLabel = selfColAlert
    ? 'Self-Col'
    : floorAlert
      ? 'Floor Limit'
      : allGuardsOn
        ? 'Safety ON'
        : safety.floorLimitEnabled || safety.selfCollisionEnabled
          ? 'Partial'
          : 'Safety OFF';

  return (
    <header
      ref={headerRef}
      className="fixed top-0 left-0 right-0 z-30 h-12 px-3.5 flex items-center justify-between gap-4 bg-[#0e1420]/90 backdrop-blur-md border-b border-slate-800/80 shadow-sm"
    >
      {/* LEFT: Brand + Mode Switcher */}
      <div className="flex items-center gap-3.5 shrink-0">
        <div className="flex items-center gap-2">
          <div className="h-7 w-7 rounded-lg bg-sky-500/15 border border-sky-400/35 flex items-center justify-center text-sky-400 shrink-0">
            <Cpu className="h-3.5 w-3.5" />
          </div>
          <div className="flex items-baseline gap-1.5 leading-none">
            <span className="text-[12.5px] font-semibold tracking-tight text-slate-100 whitespace-nowrap">
              AR4-MK5
            </span>
            <span className="text-[11px] font-medium text-slate-400 whitespace-nowrap">
              Studio
            </span>
          </div>
        </div>

        <div className="h-5 w-px bg-slate-800/90" />

        {/* Mode Switcher: Control / Program / Analyze */}
        <div
          className="flex items-center bg-slate-950/75 border border-slate-800/80 rounded-lg p-0.5 gap-0.5"
          role="tablist"
          aria-label="Studio workspace mode"
        >
          {STUDIO_MODES.map((m) => {
            const active = studioMode === m.key;
            return (
              <button
                key={m.key}
                type="button"
                role="tab"
                aria-selected={active}
                title={m.title}
                onClick={() => setStudioMode(m.key)}
                className={`flex items-center gap-1.5 px-2.5 py-1 rounded-md text-[11.5px] font-medium whitespace-nowrap transition-all ${
                  active
                    ? 'bg-sky-500/20 text-sky-200 shadow-sm border border-sky-400/35'
                    : 'text-slate-400 hover:text-slate-200 hover:bg-slate-800/40 border border-transparent'
                }`}
              >
                {m.icon}
                <span>{m.label}</span>
              </button>
            );
          })}
        </div>
      </div>

      {/* CENTER: Primary Quick Actions (Teleop, Tooling, Quick Demo) */}
      <div className="flex items-center gap-2 shrink-0">
        {/* Teleop (T) Toggle */}
        <button
          type="button"
          onClick={toggleTeleop}
          aria-pressed={teleopEnabled}
          title="Toggle Live Teleop / Teach Pendant (T)"
          className={`flex items-center gap-1.5 px-2.5 py-1.5 rounded-lg text-[11.5px] font-semibold border whitespace-nowrap transition-all ${
            teleopEnabled
              ? 'bg-cyan-500/20 border-cyan-400/70 text-cyan-100 shadow-sm shadow-cyan-500/20'
              : 'bg-slate-900/70 text-slate-200 hover:text-cyan-200 hover:bg-slate-800/80 border-slate-800'
          }`}
        >
          {teleopEnabled ? (
            <span className="h-2 w-2 rounded-full bg-cyan-400 animate-pulse shrink-0" />
          ) : (
            <Gamepad2 className="h-3.5 w-3.5 text-cyan-400 shrink-0" />
          )}
          <span>Teleop</span>
          <kbd className="text-[9.5px] font-mono px-1 py-0.2 rounded bg-slate-950/75 text-slate-400 border border-slate-700/80">
            T
          </kbd>
        </button>

        {/* Active Tooling Dropdown */}
        <div
          title={`End-of-Arm Tooling: ${EOAT_CATALOG[eoatType].name} (+${EOAT_CATALOG[eoatType].tcpOffset[2]} mm Z)`}
          className="flex items-center gap-1.5 h-[30px] bg-slate-900/75 border border-slate-800 hover:border-slate-700 rounded-lg pl-2.5 pr-2 transition-colors"
        >
          <Wrench className="h-3.5 w-3.5 text-sky-400 shrink-0" />
          <select
            aria-label="Active End-of-Arm Tooling"
            value={eoatType}
            onChange={(e) => setEoatType(e.target.value as EOATType)}
            className="bg-transparent text-[11.5px] font-medium text-slate-200 focus:outline-none cursor-pointer pr-1"
          >
            {EOAT_OPTIONS.map((opt) => (
              <option key={opt.value} value={opt.value} className="bg-slate-900 text-slate-100">
                {opt.label}
              </option>
            ))}
          </select>
        </div>

        {/* Single Quick Demo Dropdown */}
        <div className="relative">
          <button
            type="button"
            onClick={() => setOpenMenu(openMenu === 'demo' ? null : 'demo')}
            aria-expanded={openMenu === 'demo'}
            className={`flex items-center gap-1.5 h-[30px] px-2.5 rounded-lg text-[11.5px] font-medium border whitespace-nowrap transition-all ${
              openMenu === 'demo' || activeDemo !== 'none'
                ? 'bg-emerald-500/15 text-emerald-200 border-emerald-500/45'
                : 'bg-slate-900/75 text-slate-200 hover:bg-slate-800/80 border-slate-800'
            }`}
          >
            <Play className="h-3 w-3 text-emerald-400 shrink-0" />
            <span>Quick Demo</span>
            <ChevronDown className="h-3 w-3 text-slate-400" />
          </button>

          {openMenu === 'demo' && (
            <div className="absolute left-0 top-10 w-[224px] rounded-xl bg-[#0f172a] border border-slate-700/90 shadow-2xl shadow-black/70 p-1.5 z-50">
              <button
                type="button"
                onClick={() => {
                  setOpenMenu(null);
                  loadSinglePickPlaceDemo();
                }}
                className="w-full flex items-center gap-2.5 px-2.5 py-2 rounded-lg text-left hover:bg-sky-500/15 transition-colors"
              >
                <Play className="h-3.5 w-3.5 text-sky-400 shrink-0" />
                <div className="min-w-0">
                  <div className="text-[11.5px] font-semibold text-slate-100">Pick &amp; Place</div>
                  <div className="text-[10px] text-slate-400">Steel Cube P1 → D1 (7-step)</div>
                </div>
              </button>

              <button
                type="button"
                onClick={() => {
                  setOpenMenu(null);
                  loadPalletizeDemo();
                }}
                className="w-full flex items-center gap-2.5 px-2.5 py-2 rounded-lg text-left hover:bg-emerald-500/15 transition-colors"
              >
                <Layers className="h-3.5 w-3.5 text-emerald-400 shrink-0" />
                <div className="min-w-0">
                  <div className="text-[11.5px] font-semibold text-slate-100">Palletize 3</div>
                  <div className="text-[10px] text-slate-400">Transfer all 3 parts P1–P3 → D1–D3</div>
                </div>
              </button>

              <div className="my-1 border-t border-slate-800" />

              <button
                type="button"
                onClick={() => {
                  setOpenMenu(null);
                  resetWorkcell();
                  onToast('info', 'Workcell reset to 3 parts in Pick Tray P1–P3');
                }}
                className="w-full flex items-center gap-2.5 px-2.5 py-1.5 rounded-lg text-left text-[11.5px] font-medium text-slate-300 hover:bg-slate-800/80 hover:text-white transition-colors"
              >
                <RotateCcw className="h-3.5 w-3.5 text-slate-400 shrink-0" />
                <span>Reset Workcell</span>
              </button>
            </div>
          )}
        </div>
      </div>

      {/* RIGHT: Home (R), Safety Status Pill, ... File/Settings Menu */}
      <div className="flex items-center gap-2 shrink-0">
        {/* Home (R) */}
        <button
          type="button"
          onClick={() => {
            clearClickTarget();
            applyPreset('home');
          }}
          title="Reset robot to Home pose (R)"
          className="flex items-center gap-1.5 h-[30px] px-2.5 rounded-lg text-[11.5px] font-medium bg-slate-900/75 hover:bg-slate-800 text-slate-200 border border-slate-800 hover:border-slate-700 whitespace-nowrap transition-colors"
        >
          <Home className="h-3.5 w-3.5 text-sky-400 shrink-0" />
          <span>Home</span>
          <kbd className="text-[9.5px] font-mono px-1 rounded bg-slate-950/75 text-slate-400 border border-slate-700/80">
            R
          </kbd>
        </button>

        {/* Single Safety Status Pill + Popover */}
        <div className="relative">
          <button
            type="button"
            onClick={() => setOpenMenu(openMenu === 'safety' ? null : 'safety')}
            aria-expanded={openMenu === 'safety'}
            title="Safety guards: Floor Limit (Z ≥ 0), Self-Collision & Perimeter"
            className={`flex items-center gap-1.5 h-[30px] px-2.5 rounded-lg text-[11.5px] font-medium border whitespace-nowrap transition-all ${
              anySafetyAlert
                ? 'bg-rose-500/20 text-rose-200 border-rose-500/60 animate-pulse'
                : allGuardsOn
                  ? 'bg-emerald-500/12 text-emerald-300 border-emerald-500/35 hover:bg-emerald-500/20'
                  : 'bg-amber-500/12 text-amber-300 border-amber-500/35 hover:bg-amber-500/20'
            }`}
          >
            {anySafetyAlert ? (
              <ShieldAlert className="h-3.5 w-3.5 shrink-0" />
            ) : (
              <Shield className="h-3.5 w-3.5 shrink-0" />
            )}
            <span>{safetyLabel}</span>
            <ChevronDown className="h-3 w-3 opacity-70" />
          </button>

          {openMenu === 'safety' && (
            <div className="absolute right-0 top-10 w-[256px] rounded-xl bg-[#0f172a] border border-slate-700/90 shadow-2xl shadow-black/70 p-3 z-50 flex flex-col gap-2.5">
              <div className="flex items-center justify-between pb-1.5 border-b border-slate-800">
                <span className="text-[10.5px] font-semibold uppercase tracking-wider text-slate-300">
                  Workcell Safety Guards
                </span>
                <span className="text-[10px] font-mono tabular-nums text-slate-400">
                  min Z {collision.floor.minZMm.toFixed(1)} mm
                </span>
              </div>

              <div className="flex items-center justify-between gap-2">
                <div>
                  <div className="text-[11.5px] font-medium text-slate-200">Floor Limit (Z ≥ 0)</div>
                  <div className="text-[10px] text-slate-400">
                    Clamps arm &amp; tool above worktable
                  </div>
                </div>
                <ToggleSwitch
                  checked={safety.floorLimitEnabled}
                  onChange={toggleFloorLimit}
                  label="Toggle Floor Limit Z>=0"
                />
              </div>

              <div className="flex items-center justify-between gap-2">
                <div>
                  <div className="text-[11.5px] font-medium text-slate-200">Self-Collision</div>
                  <div className="text-[10px] text-slate-400">Capsule overlap check on links</div>
                </div>
                <ToggleSwitch
                  checked={safety.selfCollisionEnabled}
                  onChange={toggleSelfCollision}
                  label="Toggle Self-Collision"
                />
              </div>

              <div className="flex items-center justify-between gap-2">
                <div className="flex items-center gap-1.5">
                  <Scan className="h-3.5 w-3.5 text-amber-400 shrink-0" />
                  <div>
                    <div className="text-[11.5px] font-medium text-slate-200">Safety Perimeter</div>
                    <div className="text-[10px] text-slate-400">Dashed floor boundary lines</div>
                  </div>
                </div>
                <ToggleSwitch
                  checked={showSafetyPerimeter}
                  onChange={() => toggleOverlay('showSafetyPerimeter')}
                  label="Toggle Safety Perimeter"
                />
              </div>
            </div>
          )}
        </div>

        {/* ... File / Settings Menu */}
        <div className="relative">
          <button
            type="button"
            onClick={() => setOpenMenu(openMenu === 'more' ? null : 'more')}
            aria-expanded={openMenu === 'more'}
            aria-label="File, Keyboard Layout and Help Menu"
            title="File, Keyboard Layout & Quick Guide"
            className={`flex items-center justify-center h-[30px] w-[32px] rounded-lg border transition-colors ${
              openMenu === 'more'
                ? 'bg-sky-500/20 text-sky-200 border-sky-400/50'
                : 'bg-slate-900/75 hover:bg-slate-800 text-slate-300 hover:text-white border-slate-800'
            }`}
          >
            <MoreHorizontal className="h-4 w-4" />
          </button>

          {openMenu === 'more' && (
            <div className="absolute right-0 top-10 w-[238px] rounded-xl bg-[#0f172a] border border-slate-700/90 shadow-2xl shadow-black/70 p-1.5 z-50">
              <button
                type="button"
                onClick={handleExportJson}
                className="w-full flex items-center gap-2.5 px-2.5 py-1.5 rounded-lg text-[11.5px] text-slate-200 hover:bg-slate-800/80 transition-colors"
              >
                <Download className="h-3.5 w-3.5 text-emerald-400 shrink-0" />
                <span>Export Session (.json)</span>
              </button>

              <button
                type="button"
                onClick={() => fileInputRef.current?.click()}
                className="w-full flex items-center gap-2.5 px-2.5 py-1.5 rounded-lg text-[11.5px] text-slate-200 hover:bg-slate-800/80 transition-colors"
              >
                <Upload className="h-3.5 w-3.5 text-amber-400 shrink-0" />
                <span>Import Session (.json)</span>
              </button>

              <div className="my-1.5 border-t border-slate-800" />

              {/* Keyboard Layout Toggle */}
              <div className="px-2.5 py-1.5 flex items-center justify-between gap-2">
                <div className="flex items-center gap-1.5 text-[11px] text-slate-300">
                  <Keyboard className="h-3.5 w-3.5 text-cyan-400 shrink-0" />
                  <span>Keyboard</span>
                </div>
                <div
                  className="flex items-center bg-slate-950 border border-slate-800 rounded-md p-0.5"
                  role="group"
                  aria-label="Keyboard layout"
                >
                  {(['azerty', 'qwerty'] as const).map((layout) => (
                    <button
                      key={layout}
                      type="button"
                      onClick={() => {
                        setKeyboardLayout(layout, true);
                        onToast('info', `Keyboard layout set to ${layout.toUpperCase()}`);
                      }}
                      className={`px-1.5 py-0.5 rounded text-[9.5px] font-mono font-semibold uppercase transition-colors ${
                        keyboardLayout === layout
                          ? 'bg-cyan-500/25 text-cyan-200 border border-cyan-400/50'
                          : 'text-slate-400 hover:text-slate-200 border border-transparent'
                      }`}
                    >
                      {layout}
                    </button>
                  ))}
                </div>
              </div>

              <div className="my-1.5 border-t border-slate-800" />

              <button
                type="button"
                onClick={() => {
                  setOpenMenu(null);
                  setQuickGuideOpen(true);
                }}
                className="w-full flex items-center gap-2.5 px-2.5 py-1.5 rounded-lg text-[11.5px] text-slate-200 hover:bg-sky-500/15 hover:text-sky-200 transition-colors"
              >
                <HelpCircle className="h-3.5 w-3.5 text-sky-400 shrink-0" />
                <span>Quick Guide &amp; Shortcuts</span>
              </button>
            </div>
          )}

          <input
            ref={fileInputRef}
            type="file"
            accept=".json,application/json"
            onChange={handleImportFile}
            className="hidden"
          />
        </div>
      </div>
    </header>
  );
};
