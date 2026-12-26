import React, { useEffect, useMemo, useRef, useState } from 'react';
import {
  AlertTriangle,
  ArrowDown,
  ArrowUp,
  ChevronDown,
  ChevronUp,
  Clock,
  Download,
  Layers,
  Navigation,
  Pause,
  Play,
  Plus,
  Repeat,
  Route,
  Trash2,
} from 'lucide-react';
import type { ToolAction, TrajectoryResult, Waypoint } from '../kinematics';
import { useRobotStore } from '../store/useRobotStore';
import { JOINT_COLORS, NumericInput, type ToastMessage } from './ui';

interface TrajectoryBarProps {
  onToast: (type: ToastMessage['type'], message: string) => void;
}

const SPEED_OPTIONS = [0.25, 0.5, 1, 1.5, 2] as const;

export const TrajectoryBar: React.FC<TrajectoryBarProps> = ({ onToast }) => {
  const bottomPanelOpen = useRobotStore((s) => s.bottomPanelOpen);
  const setBottomPanelOpen = useRobotStore((s) => s.setBottomPanelOpen);

  const waypoints = useRobotStore((s) => s.waypoints);
  const interpolationMode = useRobotStore((s) => s.interpolationMode);
  const trajectory = useRobotStore((s) => s.trajectory);
  const isPlaying = useRobotStore((s) => s.isPlaying);
  const isLooping = useRobotStore((s) => s.isLooping);
  const playbackSpeed = useRobotStore((s) => s.playbackSpeed);
  const playbackTimeSec = useRobotStore((s) => s.playbackTimeSec);
  const cycleStats = useRobotStore((s) => s.cycleStats);

  const addWaypoint = useRobotStore((s) => s.addWaypoint);
  const updateWaypoint = useRobotStore((s) => s.updateWaypoint);
  const removeWaypoint = useRobotStore((s) => s.removeWaypoint);
  const reorderWaypoint = useRobotStore((s) => s.reorderWaypoint);
  const clearWaypoints = useRobotStore((s) => s.clearWaypoints);
  const jumpToWaypoint = useRobotStore((s) => s.jumpToWaypoint);
  const setInterpolationMode = useRobotStore((s) => s.setInterpolationMode);
  const setPlaying = useRobotStore((s) => s.setPlaying);
  const setLooping = useRobotStore((s) => s.setLooping);
  const setPlaybackSpeed = useRobotStore((s) => s.setPlaybackSpeed);
  const setPlaybackTime = useRobotStore((s) => s.setPlaybackTime);
  const loadSinglePickPlaceDemo = useRobotStore((s) => s.loadSinglePickPlaceDemo);
  const loadPalletizeDemo = useRobotStore((s) => s.loadPalletizeDemo);

  const totalDurationSec = trajectory?.totalDurationSec ?? 0;
  const canPlay = waypoints.length >= 2 && totalDurationSec > 0;
  const hasSamples = Boolean(trajectory && trajectory.samples.length > 0);
  const allPlaced = cycleStats.totalParts > 0 && cycleStats.partsPlaced >= cycleStats.totalParts;

  const handleExportCsv = () => {
    if (!trajectory || trajectory.samples.length === 0) {
      onToast('error', 'No trajectory samples available to export.');
      return;
    }
    const header = 'time_s,j1_deg,j2_deg,j3_deg,j4_deg,j5_deg,j6_deg,x_mm,y_mm,z_mm';
    const rows = trajectory.samples.map((s) =>
      [
        s.timeSec.toFixed(4),
        ...s.joints.map((j) => j.toFixed(3)),
        ...s.position.map((p) => p.toFixed(3)),
      ].join(',')
    );
    const csv = [header, ...rows].join('\n');
    const blob = new Blob([csv], { type: 'text/csv;charset=utf-8' });
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = 'ar4-mk5-trajectory.csv';
    document.body.appendChild(a);
    a.click();
    document.body.removeChild(a);
    URL.revokeObjectURL(url);
    onToast('success', `Exported ${trajectory.samples.length} samples to ar4-mk5-trajectory.csv`);
  };

  return (
    <section
      aria-label="Trajectory Sequencer"
      className={`fixed bottom-0 left-0 right-0 z-20 flex flex-col bg-[#0e1420]/94 backdrop-blur-md border-t border-slate-800/85 shadow-2xl transition-[height] duration-200 ${
        bottomPanelOpen ? 'h-[216px]' : 'h-[40px]'
      }`}
    >
      {/* Slim 40px Playback Bar (Always Visible) */}
      <div className="h-[40px] shrink-0 px-3 flex items-center gap-2 border-b border-slate-800/60">
        {/* Transport Play / Pause */}
        <button
          type="button"
          disabled={!canPlay}
          onClick={() => setPlaying(!isPlaying)}
          title="Play / Pause Trajectory (Space)"
          className={`flex items-center gap-1.5 px-2.5 py-1 rounded-md text-[11px] font-semibold border whitespace-nowrap transition-colors disabled:opacity-35 disabled:cursor-not-allowed shrink-0 ${
            isPlaying
              ? 'bg-amber-500/20 text-amber-200 border-amber-500/50 hover:bg-amber-500/30'
              : 'bg-emerald-500/20 text-emerald-200 border-emerald-500/50 hover:bg-emerald-500/30'
          }`}
        >
          {isPlaying ? <Pause className="h-3 w-3" /> : <Play className="h-3 w-3" />}
          <span>{isPlaying ? 'Pause' : 'Play'}</span>
        </button>

        {/* Quick Automated Demos */}
        <button
          type="button"
          onClick={loadSinglePickPlaceDemo}
          title="Run automated Single Pick & Place demo (Steel Cube P1 → D1)"
          className={`flex items-center gap-1 px-2 py-1 rounded-md text-[11px] font-medium border whitespace-nowrap transition-colors shrink-0 ${
            cycleStats.activeDemo === 'single_pick_place'
              ? 'bg-sky-500/20 text-sky-200 border-sky-400/50'
              : 'bg-slate-900/70 hover:bg-slate-800 text-slate-200 border-slate-800'
          }`}
        >
          <Play className="h-2.5 w-2.5 text-sky-400" />
          <span>Pick &amp; Place</span>
        </button>

        <button
          type="button"
          onClick={loadPalletizeDemo}
          title="Run automated 3-Part Palletize demo (P1–P3 → D1–D3)"
          className={`flex items-center gap-1 px-2 py-1 rounded-md text-[11px] font-medium border whitespace-nowrap transition-colors shrink-0 ${
            cycleStats.activeDemo === 'palletize_3'
              ? 'bg-emerald-500/20 text-emerald-200 border-emerald-400/50'
              : 'bg-slate-900/70 hover:bg-slate-800 text-slate-200 border-slate-800'
          }`}
        >
          <Layers className="h-3 w-3 text-emerald-400" />
          <span>Palletize 3</span>
        </button>

        {/* Progressive Controls: only shown when Sequencer is expanded */}
        {bottomPanelOpen && (
          <>
            <div className="h-4 w-px bg-slate-800 shrink-0" />

            <button
              type="button"
              onClick={() => addWaypoint()}
              title="Append current joint pose as a new waypoint"
              className="flex items-center gap-1 px-2 py-1 rounded-md text-[10.5px] font-medium bg-sky-500/15 hover:bg-sky-500/25 text-sky-300 border border-sky-400/40 whitespace-nowrap transition-colors shrink-0"
            >
              <Plus className="h-3 w-3" />
              <span>Record</span>
            </button>

            {/* Joint (PTP) vs Cartesian (LIN) with hover tooltips */}
            <div
              className="flex items-center bg-slate-950/80 border border-slate-800 rounded-md p-0.5 shrink-0"
              role="group"
              aria-label="Interpolation mode"
            >
              <button
                type="button"
                title="PTP (Point-to-Point): Smooth minimum-jerk quintic interpolation in joint space — fastest, singularity-safe motion"
                onClick={() => setInterpolationMode('joint')}
                className={`px-1.5 py-0.5 rounded text-[10px] font-medium whitespace-nowrap transition-colors ${
                  interpolationMode === 'joint'
                    ? 'bg-sky-500/20 text-sky-300 border border-sky-400/40'
                    : 'text-slate-400 hover:text-slate-200 border border-transparent'
                }`}
              >
                Joint (PTP)
              </button>
              <button
                type="button"
                title="LIN (Linear): Straight-line Cartesian TCP path with quaternion SLERP orientation solved via IK at every step"
                onClick={() => setInterpolationMode('cartesian')}
                className={`px-1.5 py-0.5 rounded text-[10px] font-medium whitespace-nowrap transition-colors ${
                  interpolationMode === 'cartesian'
                    ? 'bg-sky-500/20 text-sky-300 border border-sky-400/40'
                    : 'text-slate-400 hover:text-slate-200 border border-transparent'
                }`}
              >
                Cart (LIN)
              </button>
            </div>

            <button
              type="button"
              onClick={() => setLooping(!isLooping)}
              title={isLooping ? 'Loop playback enabled' : 'Loop playback disabled'}
              className={`p-1 rounded-md border transition-colors shrink-0 ${
                isLooping
                  ? 'bg-sky-500/15 text-sky-300 border-sky-400/45'
                  : 'bg-slate-900/80 text-slate-500 hover:text-slate-300 border-slate-800'
              }`}
            >
              <Repeat className="h-3 w-3" />
            </button>

            <select
              aria-label="Playback speed"
              value={playbackSpeed}
              onChange={(e) => setPlaybackSpeed(parseFloat(e.target.value))}
              className="h-[24px] rounded-md bg-slate-950/90 border border-slate-800 px-1 text-[10px] font-mono tabular-nums text-slate-200 focus:outline-none focus:border-sky-400/70 shrink-0"
            >
              {SPEED_OPTIONS.map((sp) => (
                <option key={sp} value={sp}>
                  {sp}x
                </option>
              ))}
            </select>
          </>
        )}

        {/* Scrubber Slider & Time */}
        <div className="flex-1 flex items-center gap-2 min-w-[120px] px-1">
          <input
            type="range"
            min={0}
            max={Math.max(totalDurationSec, 0.01)}
            step={0.01}
            disabled={!canPlay}
            value={Math.min(playbackTimeSec, totalDurationSec)}
            aria-label="Trajectory timeline scrubber"
            onChange={(e) => {
              if (isPlaying) setPlaying(false);
              setPlaybackTime(parseFloat(e.target.value));
            }}
            className="cad-slider flex-1"
          />
          <span className="text-[10.5px] font-mono tabular-nums text-slate-300 whitespace-nowrap shrink-0">
            {playbackTimeSec.toFixed(1)}s
            <span className="text-slate-500"> / {totalDurationSec.toFixed(1)}s</span>
          </span>
        </div>

        {trajectory?.hasUnreachable && (
          <span
            title="Cartesian trajectory contains unreachable segments"
            className="inline-flex items-center gap-1 px-1.5 py-0.5 rounded text-[9.5px] font-mono font-semibold bg-rose-500/15 text-rose-300 border border-rose-500/45 shrink-0"
          >
            <AlertTriangle className="h-3 w-3" />
            <span>Unreachable</span>
          </span>
        )}

        {/* Live Cycle Status Pill */}
        <div
          className="flex items-center gap-1.5 bg-slate-950/75 border border-slate-800/85 rounded-md px-2 py-0.5 text-[10.5px] shrink-0"
          title="Live Pick & Place Cycle Progress (Phase | Cycle Time | Parts Placed)"
        >
          <span className="text-slate-300 max-w-[130px] truncate font-medium">
            {cycleStats.currentPhase}
          </span>
          <span className="text-slate-700">·</span>
          <span
            className={`font-mono tabular-nums font-semibold whitespace-nowrap ${
              allPlaced ? 'text-emerald-400' : 'text-sky-300'
            }`}
          >
            {cycleStats.partsPlaced}/{cycleStats.totalParts} parts
          </span>
        </div>

        {bottomPanelOpen && (
          <div className="flex items-center gap-1 shrink-0">
            <button
              type="button"
              disabled={!hasSamples}
              onClick={handleExportCsv}
              title="Export interpolated joint & Cartesian trajectory to CSV"
              className="flex items-center gap-1 px-1.5 py-1 rounded-md text-[10px] font-medium bg-slate-900/80 hover:bg-slate-800 text-slate-300 hover:text-slate-100 border border-slate-800 disabled:opacity-35 disabled:cursor-not-allowed transition-colors"
            >
              <Download className="h-3 w-3 text-emerald-400" />
              <span>CSV</span>
            </button>
            <button
              type="button"
              disabled={waypoints.length === 0}
              onClick={clearWaypoints}
              title="Clear all waypoints"
              className="p-1 rounded-md bg-slate-900/80 hover:bg-rose-950/60 text-slate-400 hover:text-rose-300 border border-slate-800 hover:border-rose-500/40 disabled:opacity-35 disabled:cursor-not-allowed transition-colors"
            >
              <Trash2 className="h-3 w-3" />
            </button>
          </div>
        )}

        {/* Expand / Collapse Sequencer Toggle */}
        <button
          type="button"
          onClick={() => setBottomPanelOpen(!bottomPanelOpen)}
          title={bottomPanelOpen ? 'Collapse Trajectory Sequencer' : 'Expand Waypoints & Joint Chart'}
          className="flex items-center gap-1.5 px-2.5 py-1 rounded-md text-[10.5px] font-medium bg-slate-900/80 hover:bg-slate-800 text-slate-200 hover:text-sky-200 border border-slate-800 whitespace-nowrap transition-colors shrink-0"
        >
          <Route className="h-3 w-3 text-sky-400" />
          <span>{bottomPanelOpen ? 'Collapse' : 'Expand Sequencer'}</span>
          {bottomPanelOpen ? (
            <ChevronDown className="h-3.5 w-3.5 text-slate-400" />
          ) : (
            <ChevronUp className="h-3.5 w-3.5 text-sky-400" />
          )}
        </button>
      </div>

      {/* Expanded 2-Column Body */}
      {bottomPanelOpen && (
        <div className="flex-1 min-h-0 flex divide-x divide-slate-800/90">
          {/* Left Column: Waypoints List */}
          <div className="w-[48%] min-w-[440px] max-w-[650px] flex flex-col min-h-0 bg-slate-950/35">
            {trajectory?.hasUnreachable && (
              <div className="px-2.5 py-1 bg-rose-950/40 border-b border-rose-500/35 flex items-center gap-1.5 text-[10px] text-rose-200 shrink-0">
                <AlertTriangle className="h-3 w-3 text-rose-400 shrink-0" />
                <span className="truncate">
                  Cartesian LIN path includes unreachable samples (marked red in 3D &amp; chart).
                </span>
              </div>
            )}

            <div className="flex-1 overflow-y-auto cad-scroll p-2 space-y-1">
              {waypoints.length === 0 ? (
                <div className="h-full flex flex-col items-center justify-center text-center gap-2 text-slate-500 py-4">
                  <span className="text-[11.5px]">No waypoints recorded yet.</span>
                  <button
                    type="button"
                    onClick={() => addWaypoint()}
                    className="flex items-center gap-1 px-2.5 py-1 rounded-md text-[11px] font-medium bg-sky-500/15 hover:bg-sky-500/25 text-sky-300 border border-sky-400/40"
                  >
                    <Plus className="h-3 w-3" />
                    <span>Record Current Pose</span>
                  </button>
                </div>
              ) : (
                waypoints.map((wp, idx) => (
                  <WaypointRow
                    key={wp.id}
                    wp={wp}
                    index={idx}
                    total={waypoints.length}
                    onJump={() => jumpToWaypoint(wp.id)}
                    onRename={(name) => updateWaypoint(wp.id, { name })}
                    onChangeDuration={(durationSec) => updateWaypoint(wp.id, { durationSec })}
                    onChangeToolAction={(toolAction) =>
                      updateWaypoint(wp.id, {
                        toolAction,
                        dwellSec:
                          toolAction === 'hold'
                            ? 0
                            : wp.dwellSec && wp.dwellSec > 0
                              ? wp.dwellSec
                              : 0.3,
                      })
                    }
                    onMoveUp={() => reorderWaypoint(wp.id, 'up')}
                    onMoveDown={() => reorderWaypoint(wp.id, 'down')}
                    onDelete={() => removeWaypoint(wp.id)}
                  />
                ))
              )}
            </div>
          </div>

          {/* Right Column: Live SVG Joint Angles vs Time Chart */}
          <div className="flex-1 min-w-0 flex flex-col min-h-0 bg-slate-950/50 px-3 py-1.5">
            <JointTrajectoryChart
              trajectory={trajectory}
              waypoints={waypoints}
              playbackTimeSec={playbackTimeSec}
              onScrub={(t) => {
                if (isPlaying) setPlaying(false);
                setPlaybackTime(t);
              }}
            />
          </div>
        </div>
      )}
    </section>
  );
};

interface WaypointRowProps {
  wp: Waypoint;
  index: number;
  total: number;
  onJump: () => void;
  onRename: (name: string) => void;
  onChangeDuration: (durationSec: number) => void;
  onChangeToolAction: (toolAction: ToolAction) => void;
  onMoveUp: () => void;
  onMoveDown: () => void;
  onDelete: () => void;
}

const WaypointRow: React.FC<WaypointRowProps> = ({
  wp,
  index,
  total,
  onJump,
  onRename,
  onChangeDuration,
  onChangeToolAction,
  onMoveUp,
  onMoveDown,
  onDelete,
}) => {
  const action: ToolAction = wp.toolAction ?? 'hold';
  const dwellSec = wp.dwellSec ?? 0;

  const actionColor =
    action === 'grab'
      ? 'text-emerald-300 border-emerald-500/45 bg-emerald-950/40'
      : action === 'release'
        ? 'text-amber-300 border-amber-500/45 bg-amber-950/35'
        : 'text-slate-400 border-slate-800 bg-slate-950/80';

  return (
    <div className="group flex items-center gap-1.5 rounded-md border border-slate-800/80 bg-slate-900/60 hover:border-slate-700/90 px-2 py-1 transition-colors">
      <button
        type="button"
        onClick={onJump}
        title={`Jump robot to ${wp.name}`}
        className="flex items-center gap-1 px-1.5 py-0.5 rounded bg-slate-950 hover:bg-sky-500/20 text-sky-400 border border-slate-800 hover:border-sky-400/50 text-[10px] font-mono tabular-nums shrink-0 transition-colors"
      >
        <Navigation className="h-2.5 w-2.5" />
        <span>#{index + 1}</span>
      </button>

      <input
        type="text"
        value={wp.name}
        aria-label={`Waypoint ${index + 1} name`}
        onChange={(e) => onRename(e.target.value)}
        className="flex-1 min-w-[78px] bg-transparent border border-transparent hover:border-slate-700/80 focus:border-sky-400/70 focus:bg-slate-950/90 rounded px-1 py-0.5 text-[11px] font-medium text-slate-200 focus:outline-none truncate"
      />

      {/* Tool Action Selector */}
      <select
        aria-label={`Tool action at ${wp.name}`}
        value={action}
        onChange={(e) => onChangeToolAction(e.target.value as ToolAction)}
        className={`h-[22px] rounded border px-1 text-[9.5px] font-mono font-medium focus:outline-none focus:border-sky-400/70 shrink-0 ${actionColor}`}
      >
        <option value="hold" className="bg-slate-900 text-slate-300">
          Hold
        </option>
        <option value="grab" className="bg-slate-900 text-emerald-300">
          Grab / ON
        </option>
        <option value="release" className="bg-slate-900 text-amber-300">
          Release / OFF
        </option>
      </select>

      {/* Dwell indicator pill when tool action is grab/release */}
      {action !== 'hold' && dwellSec > 0 && (
        <span
          title={`Dwell pause: ${dwellSec.toFixed(2)} s`}
          className="inline-flex items-center gap-0.5 px-1 py-0.5 rounded bg-sky-950/50 border border-sky-500/30 text-[9px] font-mono tabular-nums text-sky-300 shrink-0"
        >
          <Clock className="h-2.5 w-2.5" />
          {dwellSec.toFixed(1)}s
        </span>
      )}

      {/* Duration (s) */}
      <div className="flex items-center gap-0.5 shrink-0">
        {index === 0 ? (
          <span className="w-[46px] text-right text-[10px] font-mono text-slate-500 pr-1">
            Start
          </span>
        ) : (
          <>
            <NumericInput
              value={wp.durationSec}
              min={0.2}
              max={60}
              step={0.1}
              precision={1}
              ariaLabel={`Duration to ${wp.name} in seconds`}
              onChange={onChangeDuration}
              className="w-[42px] text-right text-[10px]"
            />
            <span className="text-[9.5px] font-mono text-slate-500">s</span>
          </>
        )}
      </div>

      {/* Reorder & Delete */}
      <div className="flex items-center gap-0.5 shrink-0">
        <button
          type="button"
          disabled={index === 0}
          onClick={onMoveUp}
          title="Move waypoint up"
          className="p-0.5 rounded text-slate-500 hover:text-slate-200 hover:bg-slate-800 disabled:opacity-25 disabled:cursor-not-allowed"
        >
          <ArrowUp className="h-3 w-3" />
        </button>
        <button
          type="button"
          disabled={index === total - 1}
          onClick={onMoveDown}
          title="Move waypoint down"
          className="p-0.5 rounded text-slate-500 hover:text-slate-200 hover:bg-slate-800 disabled:opacity-25 disabled:cursor-not-allowed"
        >
          <ArrowDown className="h-3 w-3" />
        </button>
        <button
          type="button"
          onClick={onDelete}
          title="Delete waypoint"
          className="p-0.5 rounded text-slate-500 hover:text-rose-400 hover:bg-rose-950/50"
        >
          <Trash2 className="h-3 w-3" />
        </button>
      </div>
    </div>
  );
};

interface JointTrajectoryChartProps {
  trajectory: TrajectoryResult | null;
  waypoints: Waypoint[];
  playbackTimeSec: number;
  onScrub: (timeSec: number) => void;
}

const PAD_L = 38;
const PAD_R = 14;
const PAD_T = 10;
const PAD_B = 20;

const JointTrajectoryChart: React.FC<JointTrajectoryChartProps> = ({
  trajectory,
  waypoints,
  playbackTimeSec,
  onScrub,
}) => {
  const containerRef = useRef<HTMLDivElement>(null);
  const svgRef = useRef<SVGSVGElement>(null);
  const [chartSize, setChartSize] = useState({ width: 640, height: 132 });
  const [dragging, setDragging] = useState(false);
  const [hiddenJoints, setHiddenJoints] = useState<boolean[]>([
    false,
    false,
    false,
    false,
    false,
    false,
  ]);

  useEffect(() => {
    const el = containerRef.current;
    if (!el) return;
    const update = () => {
      const rect = el.getBoundingClientRect();
      if (rect.width > 40 && rect.height > 40) {
        setChartSize({
          width: Math.round(rect.width),
          height: Math.round(rect.height),
        });
      }
    };
    update();
    if (typeof ResizeObserver === 'undefined') return;
    const ro = new ResizeObserver(update);
    ro.observe(el);
    return () => ro.disconnect();
  }, []);

  const chartW = chartSize.width;
  const chartH = chartSize.height;
  const plotW = Math.max(40, chartW - PAD_L - PAD_R);
  const plotH = Math.max(30, chartH - PAD_T - PAD_B);

  const samples = trajectory?.samples ?? [];
  const totalT = trajectory?.totalDurationSec ?? 0;

  const { minY, maxY, yTicks, xTicks, polylines, unreachableSpans, waypointTimes } = useMemo(() => {
    if (samples.length < 2 || totalT <= 0) {
      return {
        minY: -180,
        maxY: 180,
        yTicks: [-180, -90, 0, 90, 180],
        xTicks: [0],
        polylines: [] as string[],
        unreachableSpans: [] as { x1: number; x2: number }[],
        waypointTimes: [] as number[],
      };
    }

    let lo = Infinity;
    let hi = -Infinity;
    for (const s of samples) {
      for (let j = 0; j < 6; j++) {
        if (hiddenJoints[j]) continue;
        const v = s.joints[j];
        if (v < lo) lo = v;
        if (v > hi) hi = v;
      }
    }
    if (!Number.isFinite(lo) || !Number.isFinite(hi)) {
      lo = -90;
      hi = 90;
    }
    if (hi - lo < 20) {
      lo -= 15;
      hi += 15;
    }
    const yMin = Math.floor(lo / 30) * 30;
    const yMax = Math.ceil(hi / 30) * 30;
    const spanY = Math.max(1, yMax - yMin);

    const toX = (t: number) => PAD_L + (t / totalT) * plotW;
    const toY = (deg: number) => PAD_T + ((yMax - deg) / spanY) * plotH;

    const stride = Math.max(1, Math.floor(samples.length / 240));
    const lines: string[] = [];
    for (let j = 0; j < 6; j++) {
      const pts: string[] = [];
      for (let i = 0; i < samples.length; i += stride) {
        const s = samples[i];
        pts.push(`${toX(s.timeSec).toFixed(1)},${toY(s.joints[j]).toFixed(1)}`);
      }
      const last = samples[samples.length - 1];
      pts.push(`${toX(last.timeSec).toFixed(1)},${toY(last.joints[j]).toFixed(1)}`);
      lines.push(pts.join(' '));
    }

    const spans: { x1: number; x2: number }[] = [];
    let spanStart: number | null = null;
    for (let i = 0; i < samples.length; i++) {
      const s = samples[i];
      if (!s.reachable && spanStart === null) {
        spanStart = s.timeSec;
      } else if (s.reachable && spanStart !== null) {
        spans.push({ x1: toX(spanStart), x2: toX(s.timeSec) });
        spanStart = null;
      }
    }
    if (spanStart !== null) {
      spans.push({ x1: toX(spanStart), x2: toX(totalT) });
    }

    // Include waypoint travel & dwell timestamps accurately
    const wpTimes: number[] = [];
    let acc = 0;
    waypoints.forEach((w, idx) => {
      if (idx > 0) acc += Math.max(0.1, w.durationSec || 0.1);
      wpTimes.push(Math.min(acc, totalT));
      if (idx > 0 && w.dwellSec && w.dwellSec > 0) {
        acc += w.dwellSec;
      }
    });

    const yTickCount = 4;
    const computedYTicks: number[] = [];
    for (let k = 0; k <= yTickCount; k++) {
      computedYTicks.push(Math.round(yMin + (spanY * k) / yTickCount));
    }

    const xTickCount = 5;
    const computedXTicks: number[] = [];
    for (let k = 0; k <= xTickCount; k++) {
      computedXTicks.push((totalT * k) / xTickCount);
    }

    return {
      minY: yMin,
      maxY: yMax,
      yTicks: computedYTicks,
      xTicks: computedXTicks,
      polylines: lines,
      unreachableSpans: spans,
      waypointTimes: wpTimes,
    };
  }, [samples, totalT, hiddenJoints, waypoints, plotW, plotH]);

  const scrubFromClientX = (clientX: number) => {
    const svg = svgRef.current;
    if (!svg || totalT <= 0) return;
    const rect = svg.getBoundingClientRect();
    const relX = ((clientX - rect.left) / rect.width) * chartW;
    const frac = Math.max(0, Math.min(1, (relX - PAD_L) / plotW));
    onScrub(frac * totalT);
  };

  const playheadX = totalT > 0 ? PAD_L + (Math.min(playbackTimeSec, totalT) / totalT) * plotW : PAD_L;

  const toggleJoint = (idx: number) => {
    setHiddenJoints((prev) => prev.map((v, i) => (i === idx ? !v : v)));
  };

  return (
    <div className="flex flex-col h-full min-h-0">
      {/* Header & Interactive Joint Legend */}
      <div className="flex items-center justify-between gap-2 mb-1 shrink-0">
        <span className="text-[10px] font-semibold uppercase tracking-wider text-slate-400">
          Joint Angles vs. Time (deg)
        </span>
        <div className="flex items-center gap-1.5">
          {JOINT_COLORS.map((color, idx) => {
            const hidden = hiddenJoints[idx];
            return (
              <button
                key={idx}
                type="button"
                onClick={() => toggleJoint(idx)}
                title={hidden ? `Show J${idx + 1} curve` : `Hide J${idx + 1} curve`}
                className={`flex items-center gap-1 px-1.5 py-0.5 rounded text-[9.5px] font-mono border transition-opacity ${
                  hidden
                    ? 'opacity-35 border-slate-800 bg-slate-950/60 text-slate-500'
                    : 'border-slate-800 bg-slate-900/80 text-slate-200 hover:border-slate-700'
                }`}
              >
                <span
                  className="inline-block h-1.5 w-2.5 rounded-full"
                  style={{ backgroundColor: color }}
                />
                <span>J{idx + 1}</span>
              </button>
            );
          })}
        </div>
      </div>

      {/* SVG Plot Area */}
      <div ref={containerRef} className="flex-1 min-h-0 relative">
        {samples.length < 2 || totalT <= 0 ? (
          <div className="h-full w-full flex items-center justify-center rounded-md border border-dashed border-slate-800/90 text-[11px] text-slate-500">
            Record at least 2 waypoints to visualize joint trajectories.
          </div>
        ) : (
          <svg
            ref={svgRef}
            viewBox={`0 0 ${chartW} ${chartH}`}
            onPointerDown={(e) => {
              e.currentTarget.setPointerCapture(e.pointerId);
              setDragging(true);
              scrubFromClientX(e.clientX);
            }}
            onPointerMove={(e) => {
              if (!dragging) return;
              scrubFromClientX(e.clientX);
            }}
            onPointerUp={() => setDragging(false)}
            onPointerCancel={() => setDragging(false)}
            className="w-full h-full cursor-ew-resize select-none"
          >
            {/* Plot Background */}
            <rect
              x={PAD_L}
              y={PAD_T}
              width={plotW}
              height={plotH}
              rx={3}
              fill="#0b0f17"
              stroke="#1e293b"
              strokeWidth={1}
            />

            {/* Unreachable Cartesian Bands */}
            {unreachableSpans.map((span, idx) => (
              <rect
                key={idx}
                x={span.x1}
                y={PAD_T}
                width={Math.max(2, span.x2 - span.x1)}
                height={plotH}
                fill="rgba(244, 63, 94, 0.18)"
              />
            ))}

            {/* Horizontal Grid Lines & Y Labels */}
            {yTicks.map((deg) => {
              const y = PAD_T + ((maxY - deg) / Math.max(1, maxY - minY)) * plotH;
              const isZero = deg === 0;
              return (
                <g key={deg}>
                  <line
                    x1={PAD_L}
                    y1={y}
                    x2={PAD_L + plotW}
                    y2={y}
                    stroke={isZero ? '#334155' : '#1e293b'}
                    strokeWidth={isZero ? 1 : 0.75}
                    strokeDasharray={isZero ? undefined : '2 3'}
                  />
                  <text
                    x={PAD_L - 6}
                    y={y + 3}
                    textAnchor="end"
                    fill="#64748b"
                    fontSize={9}
                    fontFamily="JetBrains Mono, monospace"
                  >
                    {deg}°
                  </text>
                </g>
              );
            })}

            {/* Waypoint Vertical Ticks */}
            {waypointTimes.map((t, idx) => {
              const x = PAD_L + (t / totalT) * plotW;
              return (
                <line
                  key={idx}
                  x1={x}
                  y1={PAD_T}
                  x2={x}
                  y2={PAD_T + plotH}
                  stroke="#334155"
                  strokeWidth={0.85}
                  strokeDasharray="2 2"
                />
              );
            })}

            {/* X-Axis Labels */}
            {xTicks.map((t, idx) => {
              const x = PAD_L + (t / totalT) * plotW;
              return (
                <text
                  key={idx}
                  x={x}
                  y={chartH - 5}
                  textAnchor={idx === 0 ? 'start' : idx === xTicks.length - 1 ? 'end' : 'middle'}
                  fill="#64748b"
                  fontSize={9}
                  fontFamily="JetBrains Mono, monospace"
                >
                  {t.toFixed(1)}s
                </text>
              );
            })}

            {/* J1–J6 Polylines */}
            {polylines.map((points, jIdx) =>
              hiddenJoints[jIdx] ? null : (
                <polyline
                  key={jIdx}
                  points={points}
                  fill="none"
                  stroke={JOINT_COLORS[jIdx]}
                  strokeWidth={1.75}
                  strokeLinejoin="round"
                  strokeLinecap="round"
                  opacity={0.92}
                />
              )
            )}

            {/* Live Vertical Playhead Cursor */}
            <line
              x1={playheadX}
              y1={PAD_T}
              x2={playheadX}
              y2={PAD_T + plotH}
              stroke="#38bdf8"
              strokeWidth={1.5}
            />
            <polygon
              points={`${playheadX - 4},${PAD_T} ${playheadX + 4},${PAD_T} ${playheadX},${PAD_T + 6}`}
              fill="#38bdf8"
            />
          </svg>
        )}
      </div>
    </div>
  );
};
