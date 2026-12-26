import React from 'react';
import {
  AlertTriangle,
  CheckCircle2,
  Crosshair,
  Move3d,
  RefreshCw,
  RotateCw,
  ShieldCheck,
  XCircle,
} from 'lucide-react';
import { useRobotStore } from '../store/useRobotStore';
import { EOAT_CATALOG, getSafeFloorTargetZ, type Vec3 } from '../kinematics';
import { getKeyLabels } from '../utils/keyboardLayout';
import { NumericInput, ToggleSwitch } from './ui';

export const IKPanel: React.FC = () => {
  const ikTarget = useRobotStore((s) => s.ikTarget);
  const ikResult = useRobotStore((s) => s.ikResult);
  const showIkGizmo = useRobotStore((s) => s.showIkGizmo);
  const liveIkGizmo = useRobotStore((s) => s.liveIkGizmo);
  const ikGizmoMode = useRobotStore((s) => s.ikGizmoMode);
  const safety = useRobotStore((s) => s.safety);
  const eoatType = useRobotStore((s) => s.eoatType);
  const workpieces = useRobotStore((s) => s.workpieces);
  const keyboardLayout = useRobotStore((s) => s.keyboardLayout);
  const keys = getKeyLabels(keyboardLayout);

  const setIkTarget = useRobotStore((s) => s.setIkTarget);
  const syncIkTargetFromFk = useRobotStore((s) => s.syncIkTargetFromFk);
  const runIkSolve = useRobotStore((s) => s.runIkSolve);
  const setShowIkGizmo = useRobotStore((s) => s.setShowIkGizmo);
  const setLiveIkGizmo = useRobotStore((s) => s.setLiveIkGizmo);
  const setIkGizmoMode = useRobotStore((s) => s.setIkGizmoMode);

  const heldObject = workpieces.find((w) => w.attachedToTcp) ?? null;
  const safeMinZ = getSafeFloorTargetZ(eoatType, safety, heldObject);

  const updatePosAxis = (axisIdx: 0 | 1 | 2, val: number) => {
    const nextPos: Vec3 = [...ikTarget.position] as Vec3;
    nextPos[axisIdx] = val;
    setIkTarget({ position: nextPos });
  };

  const updateEulerAxis = (axis: 'rz' | 'ry' | 'rx', val: number) => {
    setIkTarget({
      eulerZYX: {
        ...ikTarget.eulerZYX,
        [axis]: val,
      },
    });
  };

  return (
    <div className="flex flex-col gap-3 p-3">
      {/* Interactive 3D Gizmo Card */}
      <div className="rounded-lg border border-slate-800/90 bg-slate-900/55 p-2.5 flex flex-col gap-2.5">
        <div className="flex items-center justify-between">
          <span className="text-[10px] font-semibold uppercase tracking-wider text-slate-400">
            3D Target Gizmo
          </span>
          <button
            type="button"
            onClick={syncIkTargetFromFk}
            className="flex items-center gap-1 px-2 py-0.5 rounded text-[10.5px] font-medium bg-slate-800/90 hover:bg-slate-700 text-sky-300 border border-slate-700/80 transition-colors"
          >
            <RefreshCw className="h-3 w-3" />
            <span>Sync from TCP</span>
          </button>
        </div>

        <div className="flex items-center justify-between text-[11.5px]">
          <span className="text-slate-300">Show 3D IK Gizmo</span>
          <ToggleSwitch
            checked={showIkGizmo}
            onChange={setShowIkGizmo}
            label="Toggle 3D IK Gizmo"
          />
        </div>

        <div className="flex items-center justify-between text-[11.5px]">
          <span className="text-slate-300">Live Drag Solve</span>
          <ToggleSwitch
            checked={liveIkGizmo}
            onChange={setLiveIkGizmo}
            label="Toggle Live Drag Solve"
          />
        </div>

        {/* Gizmo Mode Segmented Control */}
        <div className="grid grid-cols-2 gap-1 bg-slate-950/80 border border-slate-800 rounded-md p-0.5">
          <button
            type="button"
            onClick={() => {
              setIkGizmoMode('translate');
              if (!showIkGizmo) setShowIkGizmo(true);
            }}
            className={`flex items-center justify-center gap-1.5 py-1 rounded text-[11px] font-medium transition-all ${
              ikGizmoMode === 'translate'
                ? 'bg-sky-500/20 text-sky-300 border border-sky-400/45'
                : 'text-slate-400 hover:text-slate-200 border border-transparent'
            }`}
          >
            <Move3d className="h-3 w-3" />
            <span>Translate</span>
            <kbd className="text-[9px] font-mono px-1 rounded bg-slate-900 text-slate-400 border border-slate-700/70">
              {keys.gizmoTranslate}
            </kbd>
          </button>
          <button
            type="button"
            onClick={() => {
              setIkGizmoMode('rotate');
              if (!showIkGizmo) setShowIkGizmo(true);
            }}
            className={`flex items-center justify-center gap-1.5 py-1 rounded text-[11px] font-medium transition-all ${
              ikGizmoMode === 'rotate'
                ? 'bg-sky-500/20 text-sky-300 border border-sky-400/45'
                : 'text-slate-400 hover:text-slate-200 border border-transparent'
            }`}
          >
            <RotateCw className="h-3 w-3" />
            <span>Rotate</span>
            <kbd className="text-[9px] font-mono px-1 rounded bg-slate-900 text-slate-400 border border-slate-700/70">
              {keys.gizmoRotate}
            </kbd>
          </button>
        </div>
      </div>

      {/* Target Position (mm) */}
      <div className="rounded-lg border border-slate-800/90 bg-slate-900/55 p-2.5 flex flex-col gap-2">
        <div className="flex items-center justify-between">
          <span className="text-[10px] font-semibold uppercase tracking-wider text-slate-400">
            Target Position
          </span>
          <span className="text-[10px] font-mono text-slate-500">mm (Base Frame)</span>
        </div>
        <div className="grid grid-cols-3 gap-2">
          {(
            [
              { idx: 0 as const, label: 'X', color: 'text-rose-400' },
              { idx: 1 as const, label: 'Y', color: 'text-emerald-400' },
              { idx: 2 as const, label: 'Z', color: 'text-sky-400' },
            ] as const
          ).map((axis) => (
            <label key={axis.label} className="flex flex-col gap-1">
              <span className={`text-[10px] font-mono font-semibold ${axis.color}`}>
                {axis.label}
              </span>
              <NumericInput
                value={ikTarget.position[axis.idx]}
                min={axis.idx === 2 && safety.floorLimitEnabled ? safeMinZ : undefined}
                step={1}
                precision={2}
                ariaLabel={`Target ${axis.label} in mm`}
                onChange={(v) => updatePosAxis(axis.idx, v)}
                className="w-full text-right text-[11.5px] py-1"
              />
            </label>
          ))}
        </div>

        {safety.floorLimitEnabled && (
          <div className="flex items-center gap-1.5 rounded bg-emerald-950/25 border border-emerald-500/30 px-2 py-1 text-[10px] text-emerald-300/90">
            <ShieldCheck className="h-3 w-3 text-emerald-400 shrink-0" />
            <span className="truncate">
              Floor guard active: target Z clamped ≥{' '}
              <strong className="font-mono tabular-nums">{safeMinZ.toFixed(1)} mm</strong> (
              {EOAT_CATALOG[eoatType].shortName})
            </span>
          </div>
        )}
      </div>

      {/* Target Orientation (ZYX Euler deg) */}
      <div className="rounded-lg border border-slate-800/90 bg-slate-900/55 p-2.5">
        <div className="flex items-center justify-between mb-2">
          <span className="text-[10px] font-semibold uppercase tracking-wider text-slate-400">
            Target Orientation (ZYX)
          </span>
          <span className="text-[10px] font-mono text-slate-500">deg</span>
        </div>
        <div className="grid grid-cols-3 gap-2">
          {(
            [
              { key: 'rz' as const, label: 'Rz (Yaw)', color: 'text-sky-400' },
              { key: 'ry' as const, label: 'Ry (Pitch)', color: 'text-emerald-400' },
              { key: 'rx' as const, label: 'Rx (Roll)', color: 'text-rose-400' },
            ] as const
          ).map((axis) => (
            <label key={axis.key} className="flex flex-col gap-1">
              <span className={`text-[10px] font-mono font-medium truncate ${axis.color}`}>
                {axis.label}
              </span>
              <NumericInput
                value={ikTarget.eulerZYX[axis.key]}
                min={-180}
                max={180}
                step={1}
                precision={1}
                ariaLabel={`Target ${axis.label} in degrees`}
                onChange={(v) => updateEulerAxis(axis.key, v)}
                className="w-full text-right text-[11.5px] py-1"
              />
            </label>
          ))}
        </div>
      </div>

      {/* Primary Solve IK Button */}
      <button
        type="button"
        onClick={() => runIkSolve(ikTarget, true)}
        title="DLS IK (Damped Least Squares / Levenberg-Marquardt): Iterative numerical inverse kinematics with adaptive singularity damping and Floor Z>=0 barrier"
        className="w-full flex items-center justify-center gap-2 py-2 px-3 rounded-lg bg-sky-500 hover:bg-sky-400 active:bg-sky-600 text-slate-950 font-semibold text-[12px] shadow-md shadow-sky-500/15 transition-colors"
      >
        <Crosshair className="h-4 w-4" />
        <span>Solve DLS IK</span>
      </button>

      {/* Solver Status Card */}
      <div className="rounded-lg border border-slate-800/80 bg-slate-900/45 p-2.5">
        <div className="flex items-center justify-between mb-2">
          <span
            title="Damped Least Squares (DLS) solver error & convergence status"
            className="text-[10px] font-semibold uppercase tracking-wider text-slate-400 border-b border-dotted border-slate-600 cursor-help"
          >
            DLS Solver Telemetry
          </span>
          {ikResult ? (
            <IKStatusBadge status={ikResult.status} />
          ) : (
            <span className="text-[10px] font-mono px-1.5 py-0.5 rounded bg-slate-800 text-slate-400 border border-slate-700/70">
              IDLE
            </span>
          )}
        </div>

        {ikResult ? (
          <div className="flex flex-col gap-2">
            <div className="grid grid-cols-3 gap-1.5">
              <div className="rounded bg-slate-950/80 border border-slate-800/90 px-2 py-1.5">
                <div className="text-[9.5px] text-slate-500">Pos Error</div>
                <div className="text-[11.5px] font-mono tabular-nums text-slate-100 mt-0.5">
                  {ikResult.positionErrorMm.toFixed(3)}
                  <span className="text-[9.5px] text-slate-500 ml-0.5">mm</span>
                </div>
              </div>
              <div className="rounded bg-slate-950/80 border border-slate-800/90 px-2 py-1.5">
                <div className="text-[9.5px] text-slate-500">Ori Error</div>
                <div className="text-[11.5px] font-mono tabular-nums text-slate-100 mt-0.5">
                  {ikResult.orientationErrorDeg.toFixed(3)}
                  <span className="text-[9.5px] text-slate-500 ml-0.5">°</span>
                </div>
              </div>
              <div className="rounded bg-slate-950/80 border border-slate-800/90 px-2 py-1.5">
                <div className="text-[9.5px] text-slate-500">Iterations</div>
                <div className="text-[11.5px] font-mono tabular-nums text-slate-100 mt-0.5">
                  {ikResult.iterations}
                </div>
              </div>
            </div>

            {ikResult.nearLimitJoints.length > 0 && (
              <div className="flex items-center justify-between gap-2 rounded bg-amber-950/25 border border-amber-500/35 px-2 py-1.5">
                <span className="text-[10.5px] text-amber-300 font-medium">Near Limit Joints</span>
                <div className="flex items-center gap-1 flex-wrap justify-end">
                  {ikResult.nearLimitJoints.map((j) => (
                    <span
                      key={j}
                      className="px-1.5 py-0.5 rounded bg-amber-500/20 text-amber-200 border border-amber-500/45 text-[10px] font-mono font-semibold"
                    >
                      J{j}
                    </span>
                  ))}
                </div>
              </div>
            )}

            {ikResult.status === 'unreachable' && (
              <p className="text-[10.5px] text-rose-300/90 leading-snug">
                Target pose exceeds AR4-MK5 kinematic envelope, floor clearance, or travel limits. Robot pose preserved.
              </p>
            )}
          </div>
        ) : (
          <p className="text-[11px] text-slate-500 leading-relaxed">
            Adjust target coordinates or enable the 3D IK Gizmo, then click <strong className="text-slate-300">Solve IK</strong> to compute Levenberg-Marquardt joint angles.
          </p>
        )}
      </div>
    </div>
  );
};

const IKStatusBadge: React.FC<{ status: 'converged' | 'near_limit' | 'unreachable' }> = ({
  status,
}) => {
  if (status === 'converged') {
    return (
      <span className="inline-flex items-center gap-1 px-1.5 py-0.5 rounded text-[10px] font-mono font-semibold bg-emerald-500/15 text-emerald-300 border border-emerald-500/45">
        <CheckCircle2 className="h-3 w-3" />
        Converged
      </span>
    );
  }
  if (status === 'near_limit') {
    return (
      <span className="inline-flex items-center gap-1 px-1.5 py-0.5 rounded text-[10px] font-mono font-semibold bg-amber-500/15 text-amber-300 border border-amber-500/45">
        <AlertTriangle className="h-3 w-3" />
        Near Limit
      </span>
    );
  }
  return (
    <span className="inline-flex items-center gap-1 px-1.5 py-0.5 rounded text-[10px] font-mono font-semibold bg-rose-500/15 text-rose-300 border border-rose-500/45">
      <XCircle className="h-3 w-3" />
      Unreachable
    </span>
  );
};
