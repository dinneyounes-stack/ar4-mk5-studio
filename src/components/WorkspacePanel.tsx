import React from 'react';
import {
  Box,
  Eye,
  EyeOff,
  Loader2,
  Palette,
  RotateCcw,
  Scissors,
  Sparkles,
  XCircle,
} from 'lucide-react';
import type { WorkspaceColorMode } from '../kinematics';
import { useRobotStore } from '../store/useRobotStore';
import { useWorkspaceWorker } from '../workers/useWorkspaceWorker';
import { ToggleSwitch } from './ui';

const SAMPLE_COUNTS = [5000, 15000, 30000] as const;

const COLOR_MODES: {
  key: WorkspaceColorMode;
  label: string;
  gradient: string;
}[] = [
  {
    key: 'z',
    label: 'Z-Height',
    gradient:
      'linear-gradient(to right, #2563eb 0%, #06b6d4 28%, #10b981 55%, #f59e0b 80%, #ef4444 100%)',
  },
  {
    key: 'radius',
    label: 'Radial',
    gradient:
      'linear-gradient(to right, #4f46e5 0%, #38bdf8 38%, #14b8a6 72%, #fbbf24 100%)',
  },
  {
    key: 'manipulability',
    label: 'Manipulability',
    gradient:
      'linear-gradient(to right, #dc2626 0%, #f59e0b 35%, #10b981 72%, #22d3ee 100%)',
  },
];

export const WorkspacePanel: React.FC = () => {
  const { generateWorkspace, cancelWorkspace } = useWorkspaceWorker();

  const workspaceData = useRobotStore((s) => s.workspaceData);
  const workspaceGenerating = useRobotStore((s) => s.workspaceGenerating);
  const workspaceProgress = useRobotStore((s) => s.workspaceProgress);
  const workspaceSampleCount = useRobotStore((s) => s.workspaceSampleCount);
  const workspaceColorMode = useRobotStore((s) => s.workspaceColorMode);
  const workspacePointSize = useRobotStore((s) => s.workspacePointSize);
  const workspaceOpacity = useRobotStore((s) => s.workspaceOpacity);
  const workspaceSlice = useRobotStore((s) => s.workspaceSlice);
  const workspaceError = useRobotStore((s) => s.workspaceError);
  const showWorkspace = useRobotStore((s) => s.showWorkspace);

  const setWorkspaceSampleCount = useRobotStore((s) => s.setWorkspaceSampleCount);
  const setWorkspaceColorMode = useRobotStore((s) => s.setWorkspaceColorMode);
  const setWorkspacePointSize = useRobotStore((s) => s.setWorkspacePointSize);
  const setWorkspaceOpacity = useRobotStore((s) => s.setWorkspaceOpacity);
  const setWorkspaceSlice = useRobotStore((s) => s.setWorkspaceSlice);
  const resetWorkspaceSlice = useRobotStore((s) => s.resetWorkspaceSlice);
  const toggleOverlay = useRobotStore((s) => s.toggleOverlay);

  const activeColorMeta =
    COLOR_MODES.find((m) => m.key === workspaceColorMode) ?? COLOR_MODES[0];

  const legendMinMax = React.useMemo(() => {
    const metrics = workspaceData?.metrics;
    if (workspaceColorMode === 'z') {
      return {
        minLabel: metrics ? `${metrics.minZMm.toFixed(0)} mm` : '-200 mm',
        maxLabel: metrics ? `${metrics.maxVerticalReachMm.toFixed(0)} mm` : '850 mm',
      };
    }
    if (workspaceColorMode === 'radius') {
      return {
        minLabel: '0 mm',
        maxLabel: metrics ? `${metrics.maxHorizontalReachMm.toFixed(0)} mm` : '750 mm',
      };
    }
    return {
      minLabel: '0.00 (Singular)',
      maxLabel: '1.00 (Dexterous)',
    };
  }, [workspaceColorMode, workspaceData]);

  return (
    <div className="flex flex-col gap-3 p-3">
      {/* Monte Carlo Cloud Generator */}
      <div className="rounded-lg border border-slate-800/90 bg-slate-900/55 p-2.5 flex flex-col gap-2.5">
        <div className="flex items-center justify-between">
          <span className="text-[10px] font-semibold uppercase tracking-wider text-slate-400">
            Monte Carlo Envelope
          </span>
          {workspaceData && !workspaceGenerating && (
            <span className="text-[10px] font-mono tabular-nums text-emerald-400">
              {workspaceData.metrics.sampleCount.toLocaleString('en-US')} pts
            </span>
          )}
        </div>

        {/* Sample Count Segmented Buttons */}
        <div className="grid grid-cols-3 gap-1 bg-slate-950/80 border border-slate-800 rounded-md p-0.5">
          {SAMPLE_COUNTS.map((count) => {
            const active = workspaceSampleCount === count;
            return (
              <button
                key={count}
                type="button"
                disabled={workspaceGenerating}
                onClick={() => setWorkspaceSampleCount(count)}
                className={`py-1 rounded text-[11px] font-mono tabular-nums font-medium transition-all disabled:opacity-50 ${
                  active
                    ? 'bg-sky-500/20 text-sky-300 border border-sky-400/45'
                    : 'text-slate-400 hover:text-slate-200 border border-transparent'
                }`}
              >
                {count.toLocaleString('en-US')}
              </button>
            );
          })}
        </div>

        {/* Generate / Cancel Primary Action */}
        <div className="flex items-center gap-1.5">
          {!workspaceGenerating ? (
            <button
              type="button"
              onClick={() => generateWorkspace(workspaceSampleCount)}
              className="flex-1 flex items-center justify-center gap-1.5 py-2 px-3 rounded-lg bg-sky-500 hover:bg-sky-400 active:bg-sky-600 text-slate-950 font-semibold text-[11.5px] shadow-md shadow-sky-500/15 transition-colors"
            >
              <Sparkles className="h-3.5 w-3.5" />
              <span>Generate Cloud</span>
            </button>
          ) : (
            <button
              type="button"
              onClick={cancelWorkspace}
              className="flex-1 flex items-center justify-center gap-1.5 py-2 px-3 rounded-lg bg-rose-500/20 hover:bg-rose-500/30 text-rose-200 border border-rose-500/50 font-semibold text-[11.5px] transition-colors"
            >
              <XCircle className="h-3.5 w-3.5" />
              <span>Cancel ({Math.round(workspaceProgress)}%)</span>
            </button>
          )}

          <button
            type="button"
            onClick={() => toggleOverlay('showWorkspace')}
            title={showWorkspace ? 'Hide Workspace Cloud' : 'Show Workspace Cloud'}
            className={`h-[34px] w-9 flex items-center justify-center rounded-lg border transition-colors ${
              showWorkspace
                ? 'bg-sky-500/15 text-sky-300 border-sky-400/45'
                : 'bg-slate-950/80 text-slate-500 border-slate-800 hover:text-slate-300'
            }`}
          >
            {showWorkspace ? <Eye className="h-4 w-4" /> : <EyeOff className="h-4 w-4" />}
          </button>
        </div>

        {/* Live Progress Bar */}
        {workspaceGenerating && (
          <div className="flex flex-col gap-1">
            <div className="flex items-center justify-between text-[10px] font-mono tabular-nums text-sky-300">
              <span className="flex items-center gap-1">
                <Loader2 className="h-3 w-3 animate-spin" />
                Sampling FK + Manipulability...
              </span>
              <span>{Math.round(workspaceProgress)}%</span>
            </div>
            <div className="h-1.5 w-full rounded-full bg-slate-950 border border-slate-800 overflow-hidden">
              <div
                className="h-full bg-sky-400 transition-all duration-100"
                style={{ width: `${Math.max(3, Math.min(100, workspaceProgress))}%` }}
              />
            </div>
          </div>
        )}

        {workspaceError && (
          <div className="rounded bg-rose-950/40 border border-rose-500/50 px-2 py-1.5 text-[10.5px] text-rose-200">
            {workspaceError}
          </div>
        )}

        {/* Point Size & Opacity */}
        <div className="grid grid-cols-2 gap-2.5 pt-1 border-t border-slate-800/80">
          <div className="flex flex-col gap-1">
            <div className="flex items-center justify-between text-[10px]">
              <span className="text-slate-400">Point Size</span>
              <span className="font-mono tabular-nums text-slate-200">
                {workspacePointSize.toFixed(1)}
              </span>
            </div>
            <input
              type="range"
              min={2}
              max={12}
              step={0.5}
              value={workspacePointSize}
              onChange={(e) => setWorkspacePointSize(parseFloat(e.target.value))}
              className="cad-slider"
            />
          </div>
          <div className="flex flex-col gap-1">
            <div className="flex items-center justify-between text-[10px]">
              <span className="text-slate-400">Opacity</span>
              <span className="font-mono tabular-nums text-slate-200">
                {Math.round(workspaceOpacity * 100)}%
              </span>
            </div>
            <input
              type="range"
              min={0.1}
              max={1}
              step={0.02}
              value={workspaceOpacity}
              onChange={(e) => setWorkspaceOpacity(parseFloat(e.target.value))}
              className="cad-slider"
            />
          </div>
        </div>
      </div>

      {/* Color Mode & Legend */}
      <div className="rounded-lg border border-slate-800/90 bg-slate-900/55 p-2.5 flex flex-col gap-2">
        <div className="flex items-center gap-1.5">
          <Palette className="h-3.5 w-3.5 text-sky-400" />
          <span className="text-[10px] font-semibold uppercase tracking-wider text-slate-400">
            Color Mapping
          </span>
        </div>

        <div className="grid grid-cols-3 gap-1 bg-slate-950/80 border border-slate-800 rounded-md p-0.5">
          {COLOR_MODES.map((mode) => {
            const active = workspaceColorMode === mode.key;
            return (
              <button
                key={mode.key}
                type="button"
                onClick={() => setWorkspaceColorMode(mode.key)}
                className={`py-1 px-1 rounded text-[10.5px] font-medium transition-all ${
                  active
                    ? 'bg-sky-500/20 text-sky-300 border border-sky-400/45'
                    : 'text-slate-400 hover:text-slate-200 border border-transparent'
                }`}
              >
                {mode.label}
              </button>
            );
          })}
        </div>

        {/* Visual Gradient Legend Bar */}
        <div className="flex flex-col gap-1">
          <div
            className="h-2.5 w-full rounded-full border border-slate-700/80"
            style={{ background: activeColorMeta.gradient }}
          />
          <div className="flex items-center justify-between text-[9.5px] font-mono tabular-nums text-slate-400">
            <span>{legendMinMax.minLabel}</span>
            <span>{legendMinMax.maxLabel}</span>
          </div>
        </div>
      </div>

      {/* Cross-Section Slicer */}
      <div className="rounded-lg border border-slate-800/90 bg-slate-900/55 p-2.5 flex flex-col gap-2">
        <div className="flex items-center justify-between">
          <div className="flex items-center gap-1.5">
            <Scissors className="h-3.5 w-3.5 text-sky-400" />
            <span className="text-[10px] font-semibold uppercase tracking-wider text-slate-400">
              Cross-Section Slicer
            </span>
          </div>
          <div className="flex items-center gap-2">
            <button
              type="button"
              onClick={resetWorkspaceSlice}
              title="Reset slice planes"
              className="flex items-center gap-1 px-1.5 py-0.5 rounded text-[10px] text-slate-400 hover:text-slate-200 bg-slate-950/80 border border-slate-800 hover:border-slate-700 transition-colors"
            >
              <RotateCcw className="h-2.5 w-2.5" />
              <span>Reset</span>
            </button>
            <ToggleSwitch
              checked={workspaceSlice.enabled}
              onChange={(enabled) => setWorkspaceSlice({ enabled })}
              label="Enable Cross-Section Slicer"
            />
          </div>
        </div>

        <div className={`flex flex-col gap-2.5 transition-opacity ${workspaceSlice.enabled ? 'opacity-100' : 'opacity-45'}`}>
          <SliceAxisRow
            title="YZ Plane (X-Slice)"
            accent="text-rose-400"
            minLimit={-850}
            maxLimit={850}
            minVal={workspaceSlice.xMin}
            maxVal={workspaceSlice.xMax}
            disabled={!workspaceSlice.enabled}
            onChangeMin={(v) =>
              setWorkspaceSlice({ xMin: Math.min(v, workspaceSlice.xMax - 10) })
            }
            onChangeMax={(v) =>
              setWorkspaceSlice({ xMax: Math.max(v, workspaceSlice.xMin + 10) })
            }
          />
          <SliceAxisRow
            title="XZ Plane (Y-Slice)"
            accent="text-emerald-400"
            minLimit={-850}
            maxLimit={850}
            minVal={workspaceSlice.yMin}
            maxVal={workspaceSlice.yMax}
            disabled={!workspaceSlice.enabled}
            onChangeMin={(v) =>
              setWorkspaceSlice({ yMin: Math.min(v, workspaceSlice.yMax - 10) })
            }
            onChangeMax={(v) =>
              setWorkspaceSlice({ yMax: Math.max(v, workspaceSlice.yMin + 10) })
            }
          />
          <SliceAxisRow
            title="XY Plane (Z-Slice)"
            accent="text-sky-400"
            minLimit={-300}
            maxLimit={950}
            minVal={workspaceSlice.zMin}
            maxVal={workspaceSlice.zMax}
            disabled={!workspaceSlice.enabled}
            onChangeMin={(v) =>
              setWorkspaceSlice({ zMin: Math.min(v, workspaceSlice.zMax - 10) })
            }
            onChangeMax={(v) =>
              setWorkspaceSlice({ zMax: Math.max(v, workspaceSlice.zMin + 10) })
            }
          />
        </div>
      </div>

      {/* Bounding Metrics Grid */}
      {workspaceData && (
        <div className="rounded-lg border border-slate-800/90 bg-slate-900/55 p-2.5 flex flex-col gap-2">
          <div className="flex items-center gap-1.5">
            <Box className="h-3.5 w-3.5 text-sky-400" />
            <span className="text-[10px] font-semibold uppercase tracking-wider text-slate-400">
              Envelope Metrics
            </span>
          </div>

          <div className="grid grid-cols-2 gap-1.5">
            <MetricCard
              label="Max Horiz. Reach"
              value={workspaceData.metrics.maxHorizontalReachMm.toFixed(1)}
              unit="mm"
            />
            <MetricCard
              label="Max Vert. Reach"
              value={workspaceData.metrics.maxVerticalReachMm.toFixed(1)}
              unit="mm"
            />
            <MetricCard
              label="Min Z Height"
              value={workspaceData.metrics.minZMm.toFixed(1)}
              unit="mm"
            />
            <MetricCard
              label="Approx. Volume"
              value={workspaceData.metrics.approxVolumeLiters.toFixed(1)}
              unit="L"
              highlight
            />
          </div>
        </div>
      )}
    </div>
  );
};

interface SliceAxisRowProps {
  title: string;
  accent: string;
  minLimit: number;
  maxLimit: number;
  minVal: number;
  maxVal: number;
  disabled: boolean;
  onChangeMin: (val: number) => void;
  onChangeMax: (val: number) => void;
}

const SliceAxisRow: React.FC<SliceAxisRowProps> = ({
  title,
  accent,
  minLimit,
  maxLimit,
  minVal,
  maxVal,
  disabled,
  onChangeMin,
  onChangeMax,
}) => (
  <div className="flex flex-col gap-1">
    <div className="flex items-center justify-between text-[10px]">
      <span className={`font-medium ${accent}`}>{title}</span>
      <span className="font-mono tabular-nums text-slate-300">
        [{minVal.toFixed(0)}, {maxVal.toFixed(0)}] mm
      </span>
    </div>
    <div className="grid grid-cols-2 gap-2">
      <div className="flex items-center gap-1.5">
        <span className="text-[9px] font-mono text-slate-500 w-6">Min</span>
        <input
          type="range"
          min={minLimit}
          max={maxLimit}
          step={10}
          disabled={disabled}
          value={minVal}
          onChange={(e) => onChangeMin(parseFloat(e.target.value))}
          className="cad-slider"
        />
      </div>
      <div className="flex items-center gap-1.5">
        <span className="text-[9px] font-mono text-slate-500 w-6">Max</span>
        <input
          type="range"
          min={minLimit}
          max={maxLimit}
          step={10}
          disabled={disabled}
          value={maxVal}
          onChange={(e) => onChangeMax(parseFloat(e.target.value))}
          className="cad-slider"
        />
      </div>
    </div>
  </div>
);

interface MetricCardProps {
  label: string;
  value: string;
  unit: string;
  highlight?: boolean;
}

const MetricCard: React.FC<MetricCardProps> = ({ label, value, unit, highlight }) => (
  <div
    className={`rounded-md border px-2 py-1.5 ${
      highlight
        ? 'bg-sky-950/30 border-sky-500/35'
        : 'bg-slate-950/80 border-slate-800/80'
    }`}
  >
    <div className="text-[9.5px] text-slate-400">{label}</div>
    <div className="text-[12.5px] font-mono font-semibold tabular-nums text-slate-100 mt-0.5">
      {value}
      <span className="text-[9.5px] text-slate-400 ml-1 font-normal">{unit}</span>
    </div>
  </div>
);
