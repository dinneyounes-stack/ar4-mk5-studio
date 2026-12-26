import React from 'react';
import {
  ChevronLeft,
  ChevronRight,
  Crosshair,
  Sliders,
  Wrench,
} from 'lucide-react';
import type { LeftPanelTab } from '../kinematics';
import { useRobotStore } from '../store/useRobotStore';
import { FKPanel } from './FKPanel';
import { IKPanel } from './IKPanel';
import { ToolsPanel } from './ToolsPanel';

const TABS: { key: LeftPanelTab; label: string; title: string; icon: React.ReactNode }[] = [
  {
    key: 'fk',
    label: 'Joints (FK)',
    title: 'Forward Kinematics — Direct joint angle sliders & presets',
    icon: <Sliders className="h-3.5 w-3.5 shrink-0" />,
  },
  {
    key: 'ik',
    label: 'Target (IK)',
    title: 'Inverse Kinematics — Damped Least Squares (DLS) Cartesian targeting',
    icon: <Crosshair className="h-3.5 w-3.5 shrink-0" />,
  },
  {
    key: 'tools',
    label: 'Tools',
    title: 'End-of-Arm Tooling — Gripper, Suction Cup & Electromagnet',
    icon: <Wrench className="h-3.5 w-3.5 shrink-0" />,
  },
];

export const LeftPanel: React.FC = () => {
  const leftPanelOpen = useRobotStore((s) => s.leftPanelOpen);
  const setLeftPanelOpen = useRobotStore((s) => s.setLeftPanelOpen);
  const leftTab = useRobotStore((s) => s.leftTab);
  const setLeftTab = useRobotStore((s) => s.setLeftTab);
  const bottomPanelOpen = useRobotStore((s) => s.bottomPanelOpen);
  const toolEnergized = useRobotStore((s) => s.toolEnergized);
  const hasHeldObject = useRobotStore((s) => s.workpieces.some((w) => w.attachedToTcp));

  const bottomOffsetClass = bottomPanelOpen ? 'bottom-[216px]' : 'bottom-[40px]';
  const activeTab: LeftPanelTab = leftTab === 'dh' ? 'fk' : leftTab;

  if (!leftPanelOpen) {
    return (
      <button
        type="button"
        onClick={() => setLeftPanelOpen(true)}
        title="Expand Control Panel (FK / IK / Tools)"
        className="fixed left-3 top-[60px] z-20 flex items-center gap-1.5 px-2.5 py-1.5 rounded-lg bg-[#0f172a]/85 backdrop-blur-md border border-slate-800/85 text-slate-300 hover:text-sky-300 hover:border-sky-500/40 shadow-lg text-[11px] font-medium transition-colors"
      >
        <Sliders className="h-3.5 w-3.5 text-sky-400" />
        <span>Controls</span>
        <ChevronRight className="h-3.5 w-3.5 text-slate-500" />
      </button>
    );
  }

  return (
    <aside
      aria-label="Robot Control Panel"
      className={`fixed left-0 top-12 ${bottomOffsetClass} z-20 w-[308px] flex flex-col bg-[#0e1420]/88 backdrop-blur-md border-r border-slate-800/80 shadow-xl transition-[bottom] duration-200`}
    >
      {/* Clean 3-Tab Header */}
      <div className="flex items-center justify-between px-2.5 py-2 border-b border-slate-800/80 shrink-0">
        <div className="grid grid-cols-3 gap-1 flex-1 min-w-0" role="tablist" aria-label="Control tabs">
          {TABS.map((tab) => {
            const active = activeTab === tab.key;
            const showToolDot = tab.key === 'tools' && (toolEnergized || hasHeldObject);
            return (
              <button
                key={tab.key}
                type="button"
                role="tab"
                title={tab.title}
                aria-selected={active}
                onClick={() => setLeftTab(tab.key)}
                className={`relative flex items-center justify-center gap-1.5 py-1.5 px-1.5 rounded-md text-[11px] font-medium transition-all border whitespace-nowrap ${
                  active
                    ? 'bg-sky-500/15 text-sky-200 border-sky-400/40 shadow-sm'
                    : 'text-slate-400 hover:text-slate-200 hover:bg-slate-800/45 border-transparent'
                }`}
              >
                {tab.icon}
                <span>{tab.label}</span>
                {showToolDot && (
                  <span className="h-1.5 w-1.5 rounded-full bg-emerald-400 shrink-0" />
                )}
              </button>
            );
          })}
        </div>
        <button
          type="button"
          onClick={() => setLeftPanelOpen(false)}
          title="Collapse Control Panel"
          className="ml-1.5 p-1 rounded-md text-slate-500 hover:text-slate-200 hover:bg-slate-800/70 transition-colors shrink-0"
        >
          <ChevronLeft className="h-3.5 w-3.5" />
        </button>
      </div>

      {/* Scrollable Body */}
      <div className="flex-1 overflow-y-auto cad-scroll">
        {activeTab === 'fk' && <FKPanel />}
        {activeTab === 'ik' && <IKPanel />}
        {activeTab === 'tools' && <ToolsPanel />}
      </div>
    </aside>
  );
};
