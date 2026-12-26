import React, { useState } from 'react';
import {
  AlertOctagon,
  AlertTriangle,
  ChevronDown,
  ChevronRight,
  Compass,
  Cpu,
  Grid,
  ShieldCheck,
} from 'lucide-react';
import { EOAT_CATALOG } from '../kinematics';
import { useRobotStore } from '../store/useRobotStore';
import { formatSigned, JOINT_COLORS } from './ui';

export const TelemetryPanel: React.FC = () => {
  const config = useRobotStore((s) => s.config);
  const joints = useRobotStore((s) => s.joints);
  const fk = useRobotStore((s) => s.fk);
  const eoatType = useRobotStore((s) => s.eoatType);
  const safety = useRobotStore((s) => s.safety);
  const collision = useRobotStore((s) => s.collision);
  const floorClampActive = useRobotStore((s) => s.floorClampActive);

  const [matrixOpen, setMatrixOpen] = useState(true);
  const [matrixTarget, setMatrixTarget] = useState<'tcp' | 'flange'>('tcp');

  const [x, y, z] = fk.position;
  const rXY = Math.hypot(x, y);
  const dist3D = Math.hypot(x, y, z);

  const hasTcpOffset =
    Math.abs(config.tcpOffset[0]) > 1e-4 ||
    Math.abs(config.tcpOffset[1]) > 1e-4 ||
    Math.abs(config.tcpOffset[2]) > 1e-4;

  const activeMatrix =
    hasTcpOffset && matrixTarget === 'tcp' ? fk.tcpTransform : fk.flangeTransform;
  const activeMatrixLabel =
    hasTcpOffset && matrixTarget === 'tcp' ? '⁰T_TCP' : '⁰T₆';

  const atFloorStop =
    safety.floorLimitEnabled &&
    collision.floor.minZMm <= safety.floorZMm + safety.floorMarginMm + 0.5;
  const floorAlertActive = floorClampActive || collision.floor.violated || atFloorStop;
  const clearanceMm = collision.floor.minZMm - safety.floorZMm;
  const clearanceTone =
    collision.floor.violated || clearanceMm < 3
      ? 'text-rose-400 border-rose-500/40 bg-rose-950/25'
      : floorAlertActive || clearanceMm < 15
        ? 'text-amber-300 border-amber-500/40 bg-amber-950/20'
        : 'text-emerald-300 border-slate-800/80 bg-slate-950/75';

  return (
    <div className="flex flex-col gap-3 p-3">
      {/* Live Safety Banners (Floor Limit & Self-Collision) */}
      {(floorAlertActive || collision.selfCollision) && (
        <div className="flex flex-col gap-1.5">
          {floorAlertActive && (
            <div className="rounded-lg border border-amber-500/65 bg-amber-950/40 p-2 flex flex-col gap-1 shadow-sm">
              <div className="flex items-center justify-between gap-2">
                <span className="inline-flex items-center gap-1.5 text-[10.5px] font-mono font-bold uppercase tracking-wide text-amber-200">
                  <AlertTriangle className="h-3.5 w-3.5 text-amber-400 animate-pulse shrink-0" />
                  <span>FLOOR LIMIT</span>
                </span>
                <span className="px-1.5 py-0.5 rounded bg-rose-500/20 border border-rose-500/50 text-[9.5px] font-mono tabular-nums font-semibold text-rose-200">
                  min Z {collision.floor.minZMm.toFixed(1)} mm
                </span>
              </div>
              <div className="text-[10px] text-amber-100/90 leading-snug">
                {collision.floor.violated
                  ? 'Below floor margin — '
                  : 'Clamped above worktable — '}
                <strong className="font-mono text-amber-200">
                  {collision.floor.offendingPart}
                </strong>
              </div>
            </div>
          )}

          {collision.selfCollision && (
            <div className="rounded-lg border border-rose-500/75 bg-rose-950/45 p-2 flex flex-col gap-1 shadow-sm">
              <div className="flex items-center justify-between gap-2">
                <span className="inline-flex items-center gap-1.5 text-[10.5px] font-mono font-bold uppercase tracking-wide text-rose-200">
                  <AlertOctagon className="h-3.5 w-3.5 text-rose-400 animate-pulse shrink-0" />
                  <span>SELF-COLLISION</span>
                </span>
                <span className="px-1.5 py-0.5 rounded bg-rose-500/25 border border-rose-500/55 text-[9.5px] font-mono font-semibold text-rose-100">
                  {collision.selfCollisionPairs.length} pair
                  {collision.selfCollisionPairs.length === 1 ? '' : 's'}
                </span>
              </div>
              <ul className="space-y-0.5 text-[10px] font-mono text-rose-200/95">
                {collision.selfCollisionPairs.map((pair, idx) => (
                  <li key={idx} className="flex items-center justify-between gap-2">
                    <span className="truncate">
                      {pair.linkA} ↔ {pair.linkB}
                    </span>
                    <span className="shrink-0 tabular-nums text-rose-300 font-semibold">
                      {Math.abs(pair.clearanceMm).toFixed(1)} mm
                    </span>
                  </li>
                ))}
              </ul>
            </div>
          )}
        </div>
      )}

      {/* TCP Position */}
      <div className="rounded-lg border border-slate-800/90 bg-slate-900/55 p-2.5 flex flex-col gap-2">
        <div className="flex items-center justify-between gap-2">
          <span className="text-[10px] font-semibold uppercase tracking-wider text-slate-400 truncate">
            {hasTcpOffset ? `TCP (${EOAT_CATALOG[eoatType].shortName})` : 'TCP / Flange Position'}
          </span>
          <span className="text-[10px] font-mono text-slate-500 shrink-0">mm</span>
        </div>

        <div className="grid grid-cols-3 gap-1.5">
          {[
            { label: 'X', value: x, accent: 'text-rose-400', border: 'border-rose-500/25' },
            { label: 'Y', value: y, accent: 'text-emerald-400', border: 'border-emerald-500/25' },
            { label: 'Z', value: z, accent: 'text-sky-400', border: 'border-sky-500/25' },
          ].map((axis) => (
            <div
              key={axis.label}
              className={`rounded-md bg-slate-950/85 border ${axis.border} px-2 py-1.5`}
            >
              <div className={`text-[9.5px] font-mono font-semibold ${axis.accent}`}>
                {axis.label}
              </div>
              <div className="text-[13px] font-mono font-semibold tabular-nums text-slate-100 mt-0.5">
                {formatSigned(axis.value, 2)}
              </div>
            </div>
          ))}
        </div>

        <div className="grid grid-cols-2 gap-1.5">
          <div className="flex items-center justify-between rounded bg-slate-950/75 border border-slate-800/80 px-2 py-1">
            <span className="text-[10px] text-slate-400">
              Planar <span className="font-mono text-slate-300">R_xy</span>
            </span>
            <span className="text-[11px] font-mono tabular-nums text-slate-200">
              {rXY.toFixed(2)} <span className="text-[9.5px] text-slate-500">mm</span>
            </span>
          </div>
          <div className="flex items-center justify-between rounded bg-slate-950/75 border border-slate-800/80 px-2 py-1">
            <span className="text-[10px] text-slate-400">
              Base <span className="font-mono text-slate-300">‖p‖</span>
            </span>
            <span className="text-[11px] font-mono tabular-nums text-slate-200">
              {dist3D.toFixed(2)} <span className="text-[9.5px] text-slate-500">mm</span>
            </span>
          </div>
        </div>

        {/* Compact Floor Clearance Metric */}
        <div
          className={`flex items-center justify-between rounded border px-2 py-1 text-[10px] ${clearanceTone}`}
        >
          <span className="flex items-center gap-1.5 min-w-0">
            <ShieldCheck className="h-3 w-3 shrink-0" />
            <span className="text-slate-300">Floor Clearance</span>
            <span className="font-mono text-[9px] text-slate-500 truncate">
              ({collision.floor.offendingPart})
            </span>
          </span>
          <span className="font-mono font-semibold tabular-nums shrink-0 ml-1">
            {clearanceMm.toFixed(1)} mm
          </span>
        </div>
      </div>

      {/* Orientation (ZYX Euler + Unit Quaternion) */}
      <div className="rounded-lg border border-slate-800/90 bg-slate-900/55 p-2.5 flex flex-col gap-2">
        <div className="flex items-center justify-between">
          <div className="flex items-center gap-1.5">
            <Compass className="h-3.5 w-3.5 text-sky-400" />
            <span className="text-[10px] font-semibold uppercase tracking-wider text-slate-400">
              Orientation
            </span>
          </div>
          <span className="text-[10px] font-mono text-slate-500">ZYX / Quat</span>
        </div>

        {/* ZYX Euler */}
        <div>
          <div className="text-[9.5px] font-mono text-slate-500 mb-1">
            Intrinsic ZYX Euler (deg)
          </div>
          <div className="grid grid-cols-3 gap-1.5">
            {[
              { label: 'Rz (Yaw)', value: fk.eulerZYX.rz, color: 'text-sky-400' },
              { label: 'Ry (Pitch)', value: fk.eulerZYX.ry, color: 'text-emerald-400' },
              { label: 'Rx (Roll)', value: fk.eulerZYX.rx, color: 'text-rose-400' },
            ].map((item) => (
              <div
                key={item.label}
                className="rounded bg-slate-950/85 border border-slate-800/80 px-2 py-1"
              >
                <div className={`text-[9px] font-mono ${item.color}`}>{item.label}</div>
                <div className="text-[11.5px] font-mono tabular-nums text-slate-100 mt-0.5">
                  {formatSigned(item.value, 2)}°
                </div>
              </div>
            ))}
          </div>
        </div>

        {/* Unit Quaternion */}
        <div>
          <div className="text-[9.5px] font-mono text-slate-500 mb-1">Unit Quaternion</div>
          <div className="grid grid-cols-4 gap-1">
            {(
              [
                { k: 'w', v: fk.quaternion.w },
                { k: 'x', v: fk.quaternion.x },
                { k: 'y', v: fk.quaternion.y },
                { k: 'z', v: fk.quaternion.z },
              ] as const
            ).map((q) => (
              <div
                key={q.k}
                className="rounded bg-slate-950/85 border border-slate-800/80 px-1.5 py-1 text-center"
              >
                <div className="text-[9px] font-mono text-slate-500 uppercase">{q.k}</div>
                <div className="text-[10.5px] font-mono tabular-nums text-slate-200 mt-0.5">
                  {formatSigned(q.v, 4)}
                </div>
              </div>
            ))}
          </div>
        </div>
      </div>

      {/* Collapsible 4x4 Homogeneous Transformation Matrix */}
      <div className="rounded-lg border border-slate-800/90 bg-slate-900/55 overflow-hidden">
        <div className="flex items-center justify-between px-2.5 py-2 bg-slate-950/40 border-b border-slate-800/70">
          <button
            type="button"
            onClick={() => setMatrixOpen((v) => !v)}
            className="flex items-center gap-1.5 text-left text-[10px] font-semibold uppercase tracking-wider text-slate-300 hover:text-white transition-colors"
          >
            {matrixOpen ? (
              <ChevronDown className="h-3.5 w-3.5 text-sky-400" />
            ) : (
              <ChevronRight className="h-3.5 w-3.5 text-slate-500" />
            )}
            <Grid className="h-3 w-3 text-sky-400" />
            <span>
              Transform Matrix <span className="font-mono text-sky-300">{activeMatrixLabel}</span>
            </span>
          </button>

          {hasTcpOffset && (
            <div className="flex items-center bg-slate-950 border border-slate-800 rounded p-0.5">
              <button
                type="button"
                onClick={() => setMatrixTarget('flange')}
                className={`px-1.5 py-0.5 rounded text-[9.5px] font-mono transition-colors ${
                  matrixTarget === 'flange'
                    ? 'bg-sky-500/20 text-sky-300'
                    : 'text-slate-500 hover:text-slate-300'
                }`}
              >
                ⁰T₆
              </button>
              <button
                type="button"
                onClick={() => setMatrixTarget('tcp')}
                className={`px-1.5 py-0.5 rounded text-[9.5px] font-mono transition-colors ${
                  matrixTarget === 'tcp'
                    ? 'bg-sky-500/20 text-sky-300'
                    : 'text-slate-500 hover:text-slate-300'
                }`}
              >
                TCP
              </button>
            </div>
          )}
        </div>

        {matrixOpen && (
          <div className="p-2">
            <div className="grid grid-cols-4 gap-1">
              {[0, 1, 2, 3].map((row) =>
                [0, 1, 2, 3].map((col) => {
                  const val = activeMatrix[row * 4 + col];
                  const isTranslation = row < 3 && col === 3;
                  const isBottomRow = row === 3;
                  const cellClass = isBottomRow
                    ? 'bg-slate-950/50 text-slate-500 border-slate-800/50'
                    : isTranslation
                      ? 'bg-emerald-950/30 text-emerald-300 border-emerald-500/25'
                      : 'bg-slate-950/90 text-sky-200/95 border-slate-800/80';

                  return (
                    <div
                      key={`${row}-${col}`}
                      title={`Row ${row + 1}, Col ${col + 1}: ${val.toFixed(6)}`}
                      className={`rounded border px-1 py-1 text-right font-mono tabular-nums text-[10.5px] ${cellClass}`}
                    >
                      {isBottomRow
                        ? val.toFixed(0)
                        : isTranslation
                          ? formatSigned(val, 2)
                          : formatSigned(val, 4)}
                    </div>
                  );
                })
              )}
            </div>
            <div className="flex items-center justify-between mt-1.5 px-0.5 text-[9.5px] font-mono text-slate-500">
              <span className="flex items-center gap-1">
                <span className="inline-block h-1.5 w-1.5 rounded-sm bg-sky-300/70" />
                Rotation R (3×3)
              </span>
              <span className="flex items-center gap-1">
                <span className="inline-block h-1.5 w-1.5 rounded-sm bg-emerald-400/80" />
                Translation p (mm)
              </span>
            </div>
          </div>
        )}
      </div>

      {/* Stepper Motor Counts Table */}
      <div className="rounded-lg border border-slate-800/90 bg-slate-900/55 p-2.5">
        <div className="flex items-center justify-between mb-2">
          <div className="flex items-center gap-1.5">
            <Cpu className="h-3.5 w-3.5 text-sky-400" />
            <span className="text-[10px] font-semibold uppercase tracking-wider text-slate-400">
              Stepper Motor Counts
            </span>
          </div>
          <span className="text-[9.5px] font-mono text-slate-500">microsteps</span>
        </div>

        <table className="w-full text-[10.5px] border-collapse">
          <thead>
            <tr className="border-b border-slate-800 text-[9.5px] font-mono text-slate-500">
              <th className="text-left font-medium pb-1">Joint</th>
              <th className="text-right font-medium pb-1">Angle (°)</th>
              <th className="text-right font-medium pb-1">Stp/°</th>
              <th className="text-right font-medium pb-1">Steps</th>
            </tr>
          </thead>
          <tbody className="divide-y divide-slate-800/60 font-mono tabular-nums">
            {config.joints.map((joint, idx) => (
              <tr key={joint.joint} className="hover:bg-slate-800/35">
                <td className="py-1 text-left">
                  <span className="inline-flex items-center gap-1.5 font-semibold text-slate-200">
                    <span
                      className="inline-block h-1.5 w-1.5 rounded-full"
                      style={{ backgroundColor: JOINT_COLORS[idx] }}
                    />
                    J{joint.joint}
                  </span>
                </td>
                <td className="py-1 text-right text-slate-300">
                  {formatSigned(joints[idx], 1)}°
                </td>
                <td className="py-1 text-right text-slate-500">
                  {joint.stepsPerDeg.toFixed(2)}
                </td>
                <td className="py-1 text-right text-sky-300 font-medium">
                  {fk.stepCounts[idx].toLocaleString('en-US')}
                </td>
              </tr>
            ))}
          </tbody>
        </table>
      </div>
    </div>
  );
};
