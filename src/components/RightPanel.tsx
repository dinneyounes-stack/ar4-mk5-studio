import React from 'react';
import {
  Activity,
  Boxes,
  ChevronRight,
  Cloud,
  Gauge,
  Table2,
} from 'lucide-react';
import type { RightPanelTab } from '../kinematics';
import { useRobotStore } from '../store/useRobotStore';
import { TelemetryPanel } from './TelemetryPanel';
import { SingularityPanel } from './SingularityPanel';
import { WorkcellPanel } from './WorkcellPanel';
import { WorkspacePanel } from './WorkspacePanel';
import { DHConfigPanel } from './DHConfigPanel';

const TABS: { key: RightPanelTab; label: string; title: string; icon: React.ReactNode }[] = [
  {
    key: 'telemetry',
    label: 'Telem',
    title: 'Live TCP Position, Orientation, ⁰T₆ Matrix & Stepper Counts',
    icon: <Gauge className="h-3 w-3 shrink-0" />,
  },
  {
    key: 'singularity',
    label: 'Singul',
    title: 'Jacobian Matrix, Yoshikawa Manipulability & Singularity Warnings',
    icon: <Activity className="h-3 w-3 shrink-0" />,
  },
  {
    key: 'workcell',
    label: 'Cell',
    title: 'Workcell Fixtures, Object Spawner & Safety Guards',
    icon: <Boxes className="h-3 w-3 shrink-0" />,
  },
  {
    key: 'workspace',
    label: 'Space',
    title: 'Monte Carlo Reachable Workspace Cloud & Cross-Section Slicer',
    icon: <Cloud className="h-3 w-3 shrink-0" />,
  },
  {
    key: 'dh',
    label: 'DH',
    title: 'Standard Denavit-Hartenberg Parameters & Custom TCP Offset',
    icon: <Table2 className="h-3 w-3 shrink-0" />,
  },
];

export const RightPanel: React.FC = () => {
  const rightPanelOpen = useRobotStore((s) => s.rightPanelOpen);
  const setRightPanelOpen = useRobotStore((s) => s.setRightPanelOpen);
  const rightTab = useRobotStore((s) => s.rightTab);
  const setRightTab = useRobotStore((s) => s.setRightTab);
  const bottomPanelOpen = useRobotStore((s) => s.bottomPanelOpen);

  const hasSingularity = useRobotStore((s) => s.jacobian.singularities.any);
  const hasSafetyAlert = useRobotStore(
    (s) =>
      s.floorClampActive ||
      s.collision.floor.violated ||
      s.collision.selfCollision ||
      (s.safety.floorLimitEnabled &&
        s.collision.floor.minZMm <= s.safety.floorZMm + s.safety.floorMarginMm + 0.5)
  );
  const workspaceGenerating = useRobotStore((s) => s.workspaceGenerating);
  const activeDemo = useRobotStore((s) => s.cycleStats.activeDemo);

  const bottomOffsetClass = bottomPanelOpen ? 'bottom-[216px]' : 'bottom-[40px]';

  // Collapsed cleanly by default — opened via top-bar "Analyze" mode or bottom-right "Inspect" button
  if (!rightPanelOpen) {
    return null;
  }

  return (
    <aside
      aria-label="Engineering Analysis Inspector"
      className={`fixed right-0 top-12 ${bottomOffsetClass} z-20 w-[332px] flex flex-col bg-[#0e1420]/90 backdrop-blur-md border-l border-slate-800/80 shadow-xl transition-[bottom] duration-200`}
    >
      {/* 5-Tab Header */}
      <div className="flex items-center justify-between px-2 py-2 border-b border-slate-800/80 shrink-0">
        <button
          type="button"
          onClick={() => setRightPanelOpen(false)}
          title="Collapse Inspector"
          className="mr-1 p-1 rounded-md text-slate-500 hover:text-slate-200 hover:bg-slate-800/70 transition-colors shrink-0"
        >
          <ChevronRight className="h-3.5 w-3.5" />
        </button>

        <div className="grid grid-cols-5 gap-0.5 flex-1 min-w-0" role="tablist" aria-label="Inspector tabs">
          {TABS.map((tab) => {
            const active = rightTab === tab.key;
            const showSafetyDot = tab.key === 'telemetry' && hasSafetyAlert;
            const showSingDot = tab.key === 'singularity' && hasSingularity;
            const showCellDot = tab.key === 'workcell' && activeDemo !== 'none';
            const showWorkDot = tab.key === 'workspace' && workspaceGenerating;
            return (
              <button
                key={tab.key}
                type="button"
                role="tab"
                title={tab.title}
                aria-selected={active}
                onClick={() => setRightTab(tab.key)}
                className={`relative flex items-center justify-center gap-1 py-1.5 px-1 rounded-md text-[10px] font-medium transition-all border whitespace-nowrap ${
                  active
                    ? 'bg-sky-500/15 text-sky-200 border-sky-400/40 shadow-sm'
                    : 'text-slate-400 hover:text-slate-200 hover:bg-slate-800/45 border-transparent'
                }`}
              >
                {tab.icon}
                <span>{tab.label}</span>
                {showSafetyDot && (
                  <span className="h-1.5 w-1.5 rounded-full bg-amber-400 animate-pulse shrink-0" />
                )}
                {showSingDot && (
                  <span className="h-1.5 w-1.5 rounded-full bg-rose-500 animate-pulse shrink-0" />
                )}
                {showCellDot && (
                  <span className="h-1.5 w-1.5 rounded-full bg-emerald-400 shrink-0" />
                )}
                {showWorkDot && (
                  <span className="h-1.5 w-1.5 rounded-full bg-sky-400 animate-pulse shrink-0" />
                )}
              </button>
            );
          })}
        </div>
      </div>

      {/* Scrollable Body */}
      <div className="flex-1 overflow-y-auto cad-scroll">
        {rightTab === 'telemetry' && <TelemetryPanel />}
        {rightTab === 'singularity' && <SingularityPanel />}
        {rightTab === 'workcell' && <WorkcellPanel />}
        {rightTab === 'workspace' && <WorkspacePanel />}
        {rightTab === 'dh' && <DHConfigPanel />}
      </div>
    </aside>
  );
};
