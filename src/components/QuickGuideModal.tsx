import React, { useEffect } from 'react';
import {
  Activity,
  Gamepad2,
  Keyboard,
  Move3d,
  Play,
  Sparkles,
  X,
} from 'lucide-react';
import { useRobotStore } from '../store/useRobotStore';
import { getKeyLabels } from '../utils/keyboardLayout';

export const QuickGuideModal: React.FC = () => {
  const quickGuideOpen = useRobotStore((s) => s.quickGuideOpen);
  const dismissQuickGuide = useRobotStore((s) => s.dismissQuickGuide);
  const keyboardLayout = useRobotStore((s) => s.keyboardLayout);
  const setKeyboardLayout = useRobotStore((s) => s.setKeyboardLayout);
  const leftPanelOpen = useRobotStore((s) => s.leftPanelOpen);

  useEffect(() => {
    if (!quickGuideOpen) return;
    const handleEsc = (e: KeyboardEvent) => {
      if (e.key === 'Escape') dismissQuickGuide();
    };
    window.addEventListener('keydown', handleEsc);
    return () => window.removeEventListener('keydown', handleEsc);
  }, [quickGuideOpen, dismissQuickGuide]);

  if (!quickGuideOpen) return null;

  const keys = getKeyLabels(keyboardLayout);
  const leftOffset = leftPanelOpen ? 'left-[324px]' : 'left-4';

  const steps = [
    {
      num: '1',
      icon: <Move3d className="h-3.5 w-3.5 text-sky-400" />,
      title: 'Drag directly in 3D',
      body: (
        <>
          Enable <strong className="text-slate-100">3D IK Gizmo</strong> in the top-right{' '}
          <strong className="text-slate-200">Display</strong> pill (or press{' '}
          <kbd className="px-1 rounded bg-slate-900 border border-slate-700 font-mono text-[10px] text-sky-300">
            {keys.gizmoTranslate}
          </kbd>{' '}
          /{' '}
          <kbd className="px-1 rounded bg-slate-900 border border-slate-700 font-mono text-[10px] text-sky-300">
            {keys.gizmoRotate}
          </kbd>
          ) to drag and orient the tool tip live.
        </>
      ),
    },
    {
      num: '2',
      icon: <Gamepad2 className="h-3.5 w-3.5 text-cyan-400" />,
      title: 'Drive live with Teleop',
      body: (
        <>
          Press{' '}
          <kbd className="px-1 rounded bg-slate-900 border border-slate-700 font-mono text-[10px] text-cyan-300">
            T
          </kbd>
          , steer with <strong className="font-mono text-slate-100">{keys.moveSummary}</strong> +{' '}
          <strong className="font-mono text-slate-100">↑/↓</strong>, roll with{' '}
          <strong className="font-mono text-slate-100">{keys.rollSummary}</strong>,{' '}
          <strong className="text-slate-100">Alt+Click</strong> to hover over parts, and press{' '}
          <strong className="font-mono text-slate-100">G / X</strong> to grip &amp; release.
        </>
      ),
    },
    {
      num: '3',
      icon: <Play className="h-3.5 w-3.5 text-emerald-400" />,
      title: 'Run automated workcell cycles',
      body: (
        <>
          Open <strong className="text-slate-100">Quick Demo</strong> in the top bar (or use the
          bottom playback bar) to launch <strong className="text-slate-200">Pick &amp; Place</strong>{' '}
          or <strong className="text-slate-200">Palletize 3</strong>.
        </>
      ),
    },
    {
      num: '4',
      icon: <Activity className="h-3.5 w-3.5 text-amber-400" />,
      title: 'Inspect kinematics in Analyze',
      body: (
        <>
          Switch to <strong className="text-slate-100">Analyze</strong> in the top bar for live{' '}
          <span className="font-mono text-slate-200">⁰T₆</span> telemetry, Yoshikawa singularity
          warnings, reachable workspace clouds, and editable DH parameters.
        </>
      ),
    },
  ];

  return (
    <div
      role="dialog"
      aria-label="AR4-MK5 Studio Quick Guide"
      className={`fixed top-[60px] ${leftOffset} z-40 w-[356px] max-w-[calc(100vw-28px)] rounded-xl bg-[#0f172a]/94 backdrop-blur-lg border border-sky-500/35 shadow-2xl shadow-black/60 p-3.5 transition-[left] duration-200`}
    >
      {/* Header */}
      <div className="flex items-center justify-between gap-2 pb-2.5 border-b border-slate-800/90">
        <div className="flex items-center gap-2">
          <div className="h-6 w-6 rounded-md bg-sky-500/15 border border-sky-400/35 flex items-center justify-center text-sky-400">
            <Sparkles className="h-3.5 w-3.5" />
          </div>
          <div>
            <h2 className="text-[12px] font-semibold text-slate-100 leading-tight">
              Quick Guide — AR4-MK5 Studio
            </h2>
            <p className="text-[10px] text-slate-400">
              6-DOF kinematics, safety guards &amp; pick-and-place workcell
            </p>
          </div>
        </div>
        <button
          type="button"
          onClick={dismissQuickGuide}
          aria-label="Dismiss Quick Guide"
          className="p-1 rounded-md text-slate-400 hover:text-white hover:bg-slate-800/80 transition-colors"
        >
          <X className="h-3.5 w-3.5" />
        </button>
      </div>

      {/* 4 Plain-English Bullets */}
      <ol className="mt-2.5 flex flex-col gap-2.5">
        {steps.map((step) => (
          <li key={step.num} className="flex items-start gap-2.5">
            <div className="mt-0.5 h-5 w-5 rounded-md bg-slate-900 border border-slate-800 flex items-center justify-center shrink-0">
              {step.icon}
            </div>
            <div className="min-w-0 text-[11px] leading-relaxed text-slate-300">
              <div className="font-semibold text-slate-100 leading-snug mb-0.5">
                {step.num}. {step.title}
              </div>
              <div>{step.body}</div>
            </div>
          </li>
        ))}
      </ol>

      {/* Footer: Keyboard Layout Toggle + Got It */}
      <div className="mt-3 pt-2.5 border-t border-slate-800/90 flex items-center justify-between gap-2">
        <div className="flex items-center gap-1.5">
          <Keyboard className="h-3.5 w-3.5 text-slate-400" />
          <div
            className="flex items-center bg-slate-950 border border-slate-800 rounded-md p-0.5"
            role="group"
            aria-label="Keyboard layout"
          >
            {(['azerty', 'qwerty'] as const).map((layout) => (
              <button
                key={layout}
                type="button"
                onClick={() => setKeyboardLayout(layout, true)}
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

        <button
          type="button"
          onClick={dismissQuickGuide}
          className="px-3 py-1 rounded-md text-[11px] font-semibold bg-sky-500 hover:bg-sky-400 text-slate-950 transition-colors"
        >
          Got it
        </button>
      </div>
    </div>
  );
};
