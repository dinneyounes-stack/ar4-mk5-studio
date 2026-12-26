import React from 'react';
import {
  Crosshair,
  Hand,
  Unlock,
  X,
} from 'lucide-react';
import { EOAT_CATALOG, getTeleopGraspFeedback } from '../kinematics';
import { useRobotStore } from '../store/useRobotStore';
import { getKeyLabels } from '../utils/keyboardLayout';
import { formatSigned, JOINT_COLORS } from './ui';

const TELEOP_SPEEDS: { label: string; value: number }[] = [
  { label: '25%', value: 0.25 },
  { label: '50%', value: 0.5 },
  { label: '100%', value: 1.0 },
  { label: '150%', value: 1.5 },
];

export const TeleopHudPill: React.FC = () => {
  const teleopEnabled = useRobotStore((s) => s.teleopEnabled);
  const teleopSpeed = useRobotStore((s) => s.teleopSpeed);
  const teleopPrecision = useRobotStore((s) => s.teleopPrecision);
  const selectedJogJoint = useRobotStore((s) => s.selectedJogJoint);
  const clickTarget = useRobotStore((s) => s.clickTarget);
  const activeKeys = useRobotStore((s) => s.activeKeys);
  const keyboardLayout = useRobotStore((s) => s.keyboardLayout);
  const setKeyboardLayout = useRobotStore((s) => s.setKeyboardLayout);

  const eoatType = useRobotStore((s) => s.eoatType);
  const fk = useRobotStore((s) => s.fk);
  const joints = useRobotStore((s) => s.joints);
  const workpieces = useRobotStore((s) => s.workpieces);

  const leftPanelOpen = useRobotStore((s) => s.leftPanelOpen);
  const bottomPanelOpen = useRobotStore((s) => s.bottomPanelOpen);

  const setTeleopEnabled = useRobotStore((s) => s.setTeleopEnabled);
  const setTeleopSpeed = useRobotStore((s) => s.setTeleopSpeed);
  const setSelectedJogJoint = useRobotStore((s) => s.setSelectedJogJoint);
  const clearClickTarget = useRobotStore((s) => s.clearClickTarget);
  const teleopGrip = useRobotStore((s) => s.teleopGrip);
  const teleopRelease = useRobotStore((s) => s.teleopRelease);

  if (!teleopEnabled) return null;

  const keys = getKeyLabels(keyboardLayout);
  const feedback = getTeleopGraspFeedback(eoatType, fk.position, workpieces);
  const eoatShortName = EOAT_CATALOG[eoatType].shortName;
  const selectedJointAngle = joints[selectedJogJoint - 1] ?? 0;

  // activeKeys stores canonical physical labels ('W','S','A','D','Q','E','↑','↓','←','→','Shift')
  const isActiveKey = (canonical: string) => activeKeys.includes(canonical);

  const leftPosClass = leftPanelOpen ? 'left-[320px]' : 'left-3.5';
  const bottomPosClass = bottomPanelOpen ? 'bottom-[228px]' : 'bottom-[52px]';

  const feedbackBadge = (() => {
    if (feedback.state === 'holding') {
      return {
        text: `HOLDING: ${feedback.objectName ?? 'Workpiece'}`,
        className: 'bg-cyan-500/20 border-cyan-400/60 text-cyan-200',
      };
    }
    if (feedback.state === 'in_range') {
      return {
        text: `IN RANGE: ${feedback.objectName ?? 'Workpiece'}`,
        className: 'bg-emerald-500/20 border-emerald-400/65 text-emerald-200 animate-pulse',
      };
    }
    if (feedback.state === 'incompatible') {
      return {
        text: `INCOMPATIBLE: ${feedback.objectName ?? 'Workpiece'}`,
        className: 'bg-amber-500/20 border-amber-400/60 text-amber-200',
      };
    }
    return {
      text: `READY · ${eoatShortName}`,
      className: 'bg-slate-900/85 border-slate-700/80 text-slate-300',
    };
  })();

  return (
    <div
      role="region"
      aria-label="Live Teleop Teach Pendant"
      className={`fixed ${leftPosClass} ${bottomPosClass} z-30 pointer-events-auto w-[282px] max-w-[calc(100vw-28px)] rounded-xl bg-[#0f172a]/90 backdrop-blur-md border border-cyan-500/35 shadow-2xl shadow-black/60 p-2.5 flex flex-col gap-2 transition-[left,bottom] duration-200`}
    >
      {/* Header Strip: Live Dot + Speed + AZERTY/QWERTY Toggle + Close */}
      <div className="flex items-center justify-between gap-1 pb-1.5 border-b border-slate-800/85">
        <div className="flex items-center gap-1.5 min-w-0">
          <span className="h-1.5 w-1.5 rounded-full bg-cyan-400 animate-pulse shrink-0 shadow-[0_0_8px_rgba(34,211,238,0.8)]" />
          <span className="text-[10px] font-mono font-bold tracking-wider text-cyan-200">
            TELEOP
          </span>
          {teleopPrecision && (
            <span className="px-1 py-0 rounded text-[8.5px] font-mono font-semibold bg-amber-500/20 text-amber-200 border border-amber-400/55 whitespace-nowrap">
              25%
            </span>
          )}
        </div>

        <div className="flex items-center gap-1 shrink-0">
          {/* Compact AZERTY | QWERTY Toggle */}
          <div
            className="flex items-center bg-slate-950/90 border border-slate-800 rounded p-0.5"
            role="group"
            aria-label="Teleop keyboard layout"
          >
            {(['azerty', 'qwerty'] as const).map((layout) => (
              <button
                key={layout}
                type="button"
                onClick={() => setKeyboardLayout(layout, true)}
                title={`Switch keyboard labels to ${layout.toUpperCase()}`}
                className={`px-1 py-0 rounded text-[8px] font-mono font-semibold uppercase transition-colors ${
                  keyboardLayout === layout
                    ? 'bg-cyan-500/25 text-cyan-200 border border-cyan-400/50'
                    : 'text-slate-500 hover:text-slate-300 border border-transparent'
                }`}
              >
                {layout === 'azerty' ? 'AZ' : 'QW'}
              </button>
            ))}
          </div>

          <button
            type="button"
            onClick={() => setTeleopEnabled(false)}
            title="Exit Teleop Mode (T)"
            aria-label="Close Teleop HUD"
            className="p-0.5 rounded text-slate-400 hover:text-white hover:bg-slate-800/80 transition-colors"
          >
            <X className="h-3 w-3" />
          </button>
        </div>
      </div>

      {/* Live Grasp Feedback + Grip / Release Actions */}
      <div className="flex flex-col gap-1.5">
        <div
          title={feedback.reason}
          className={`flex items-center justify-between gap-1.5 px-2 py-1 rounded-md border text-[9.5px] font-mono font-semibold ${feedbackBadge.className}`}
        >
          <span className="truncate">{feedbackBadge.text}</span>
          {feedback.distanceMm !== undefined && feedback.state !== 'holding' && (
            <span className="shrink-0 tabular-nums opacity-80">
              {feedback.distanceMm.toFixed(0)} mm
            </span>
          )}
        </div>

        <div className="grid grid-cols-2 gap-1.5">
          <button
            type="button"
            onClick={() => teleopGrip()}
            className={`flex items-center justify-center gap-1 py-1 px-2 rounded-md text-[10.5px] font-semibold border transition-all ${
              feedback.state === 'in_range'
                ? 'bg-emerald-500/25 hover:bg-emerald-500/35 text-emerald-100 border-emerald-400/70 shadow-sm shadow-emerald-500/20'
                : feedback.state === 'holding'
                  ? 'bg-cyan-500/20 text-cyan-200 border-cyan-400/55'
                  : 'bg-slate-900/85 hover:bg-slate-800 text-slate-200 border-slate-700/85'
            }`}
          >
            <Hand className="h-3 w-3" />
            <span>Grip</span>
            <kbd className="text-[8.5px] font-mono px-1 rounded bg-slate-950/80 text-slate-300 border border-slate-700">
              G
            </kbd>
          </button>

          <button
            type="button"
            onClick={() => teleopRelease()}
            className={`flex items-center justify-center gap-1 py-1 px-2 rounded-md text-[10.5px] font-semibold border transition-all ${
              feedback.state === 'holding'
                ? 'bg-amber-500/20 hover:bg-rose-500/25 text-amber-100 hover:text-rose-100 border-amber-400/60 hover:border-rose-400/65'
                : 'bg-slate-900/85 hover:bg-slate-800 text-slate-300 border-slate-700/85'
            }`}
          >
            <Unlock className="h-3 w-3" />
            <span>Release</span>
            <kbd className="text-[8.5px] font-mono px-1 rounded bg-slate-950/80 text-slate-300 border border-slate-700">
              X
            </kbd>
          </button>
        </div>
      </div>

      {/* Speed & Joint Selector Row */}
      <div className="flex flex-col gap-1">
        <div className="flex items-center justify-between gap-1">
          <span className="text-[9px] font-semibold uppercase tracking-wider text-slate-400">
            Speed
          </span>
          <div
            className="flex items-center bg-slate-950/85 border border-slate-800 rounded p-0.5"
            role="group"
            aria-label="Teleop speed"
          >
            {TELEOP_SPEEDS.map((sp) => {
              const active = Math.abs(teleopSpeed - sp.value) < 0.01;
              return (
                <button
                  key={sp.label}
                  type="button"
                  onClick={() => setTeleopSpeed(sp.value)}
                  className={`px-1.5 py-0 rounded text-[8.5px] font-mono tabular-nums font-medium transition-colors ${
                    active
                      ? 'bg-cyan-500/25 text-cyan-200 border border-cyan-400/50'
                      : 'text-slate-400 hover:text-slate-200 border border-transparent'
                  }`}
                >
                  {sp.label}
                </button>
              );
            })}
          </div>
        </div>

        <div className="flex items-center justify-between gap-1 rounded bg-slate-950/65 border border-slate-800/85 px-1.5 py-0.5">
          <div className="flex items-center gap-0.5">
            {[1, 2, 3, 4, 5, 6].map((jNum) => {
              const selected = selectedJogJoint === jNum;
              const dotColor = JOINT_COLORS[jNum - 1];
              return (
                <button
                  key={jNum}
                  type="button"
                  onClick={() => setSelectedJogJoint(jNum)}
                  title={`Select Joint J${jNum} for ←/→ jogging (Top row key ${jNum})`}
                  className={`flex items-center gap-0.5 px-1 py-0.5 rounded text-[9px] font-mono font-semibold border transition-colors ${
                    selected
                      ? 'bg-cyan-500/20 text-cyan-100 border-cyan-400/65 shadow-sm'
                      : 'bg-slate-900/70 text-slate-400 hover:text-slate-200 border-slate-800'
                  }`}
                >
                  <span
                    className="inline-block h-1.5 w-1.5 rounded-full"
                    style={{ backgroundColor: dotColor }}
                  />
                  <span>J{jNum}</span>
                </button>
              );
            })}
          </div>

          <span className="text-[9.5px] font-mono tabular-nums font-semibold text-cyan-300 w-[38px] text-right shrink-0">
            {formatSigned(selectedJointAngle, 1)}°
          </span>
        </div>
      </div>

      {/* Dynamic AZERTY/QWERTY Keybind Legend with Live activeKeys Highlights */}
      <div className="flex flex-wrap items-center gap-x-1.5 gap-y-1 text-[8.5px] text-slate-400">
        <span className="inline-flex items-center gap-0.5">
          <KeyCap active={isActiveKey('W')}>{keys.forward}</KeyCap>
          <KeyCap active={isActiveKey('S')}>{keys.back}</KeyCap>
          <span className="ml-0.5 font-mono text-slate-400">±X</span>
        </span>

        <span className="inline-flex items-center gap-0.5">
          <KeyCap active={isActiveKey('A')}>{keys.left}</KeyCap>
          <KeyCap active={isActiveKey('D')}>{keys.right}</KeyCap>
          <span className="ml-0.5 font-mono text-slate-400">±Y</span>
        </span>

        <span className="inline-flex items-center gap-0.5">
          <KeyCap active={isActiveKey('↑')}>↑</KeyCap>
          <KeyCap active={isActiveKey('↓')}>↓</KeyCap>
          <span className="ml-0.5 font-mono text-slate-400">±Z</span>
        </span>

        <span className="inline-flex items-center gap-0.5">
          <KeyCap active={isActiveKey('Q')}>{keys.rollMinus}</KeyCap>
          <KeyCap active={isActiveKey('E')}>{keys.rollPlus}</KeyCap>
          <span className="ml-0.5 font-mono text-slate-400">Roll</span>
        </span>

        <span className="inline-flex items-center gap-0.5">
          <KeyCap active={isActiveKey('←')}>←</KeyCap>
          <KeyCap active={isActiveKey('→')}>→</KeyCap>
          <span className="ml-0.5 font-mono text-cyan-300/90">J{selectedJogJoint}</span>
        </span>

        <span className="inline-flex items-center gap-0.5">
          <KeyCap active={isActiveKey('Shift')}>Shift</KeyCap>
          <span className="ml-0.5 text-slate-400">25%</span>
        </span>

        <span className="inline-flex items-center gap-0.5">
          <KeyCap active={false}>Alt+Click</KeyCap>
          <span className="ml-0.5 text-slate-400">Aim</span>
        </span>
      </div>

      {/* Active Alt+Click Target Strip */}
      {clickTarget && (
        <div className="flex items-center justify-between gap-1.5 px-2 py-1 rounded-md bg-cyan-500/12 border border-cyan-500/35 text-[9.5px] font-mono text-cyan-200">
          <span className="inline-flex items-center gap-1 min-w-0 truncate">
            <Crosshair className="h-3 w-3 text-cyan-400 shrink-0" />
            <span className="truncate">
              {clickTarget.label} → [{clickTarget.targetTcpPos.map((v) => v.toFixed(0)).join(', ')}]
            </span>
          </span>
          <button
            type="button"
            onClick={clearClickTarget}
            title="Cancel Click Target"
            aria-label="Cancel click target"
            className="p-0.5 rounded text-cyan-300/80 hover:text-white hover:bg-cyan-500/20 shrink-0"
          >
            <X className="h-2.5 w-2.5" />
          </button>
        </div>
      )}
    </div>
  );
};

interface KeyCapProps {
  active: boolean;
  children: React.ReactNode;
}

const KeyCap: React.FC<KeyCapProps> = ({ active, children }) => (
  <kbd
    className={`px-1 py-0 rounded font-mono text-[8.5px] font-semibold border transition-colors ${
      active
        ? 'bg-cyan-500/30 border-cyan-400 text-cyan-100 shadow-sm shadow-cyan-500/30'
        : 'bg-slate-950/85 border-slate-700/80 text-slate-300'
    }`}
  >
    {children}
  </kbd>
);
