import React, { useState } from 'react';
import {
  Activity,
  AlertOctagon,
  CheckCircle2,
  ChevronDown,
  ChevronRight,
  Gauge,
  Sigma,
} from 'lucide-react';
import { useRobotStore } from '../store/useRobotStore';
import { formatSigned } from './ui';

const JACOBIAN_ROWS: { label: string; unit: string; isLinear: boolean }[] = [
  { label: 'vx', unit: 'mm/rad', isLinear: true },
  { label: 'vy', unit: 'mm/rad', isLinear: true },
  { label: 'vz', unit: 'mm/rad', isLinear: true },
  { label: 'ωx', unit: 'rad/rad', isLinear: false },
  { label: 'ωy', unit: 'rad/rad', isLinear: false },
  { label: 'ωz', unit: 'rad/rad', isLinear: false },
];

export const SingularityPanel: React.FC = () => {
  const jacobian = useRobotStore((s) => s.jacobian);
  const [jacobianOpen, setJacobianOpen] = useState(false);

  const normManip = Math.max(0, Math.min(1, jacobian.normalizedManipulability));
  const normPct = Math.round(normManip * 100);

  const manipLevel: 'good' | 'warn' | 'crit' =
    normManip >= 0.35 ? 'good' : normManip >= 0.12 ? 'warn' : 'crit';

  const manipBarColor =
    manipLevel === 'good'
      ? 'bg-emerald-500'
      : manipLevel === 'warn'
        ? 'bg-amber-400'
        : 'bg-rose-500';

  const manipTextColor =
    manipLevel === 'good'
      ? 'text-emerald-400'
      : manipLevel === 'warn'
        ? 'text-amber-400'
        : 'text-rose-400';

  const cond = jacobian.conditionNumber;
  const condText = !Number.isFinite(cond) || cond > 1e6 ? '> 10⁶' : cond >= 1000 ? cond.toExponential(2) : cond.toFixed(2);
  const condColor =
    !Number.isFinite(cond) || cond > 100
      ? 'text-rose-400'
      : cond > 25
        ? 'text-amber-400'
        : 'text-emerald-400';

  const singularValues = jacobian.singularValues;
  const maxSigma = Math.max(singularValues[0] ?? 1, 1e-6);
  const { singularities } = jacobian;

  const formattedW =
    jacobian.manipulability < 1e-4 && jacobian.manipulability > 0
      ? jacobian.manipulability.toExponential(2)
      : jacobian.manipulability.toFixed(4);

  return (
    <div className="flex flex-col gap-3 p-3">
      {/* Yoshikawa Manipulability Gauge */}
      <div className="rounded-lg border border-slate-800/90 bg-slate-900/55 p-2.5 flex flex-col gap-2">
        <div className="flex items-center justify-between">
          <div
            className="flex items-center gap-1.5 cursor-help"
            title="Yoshikawa Manipulability Index w = √det(JJᵀ): measures overall arm dexterity across all 6 DOFs. Drops toward 0 when approaching a kinematic singularity."
          >
            <Gauge className="h-3.5 w-3.5 text-sky-400" />
            <span className="text-[10px] font-semibold uppercase tracking-wider text-slate-400 border-b border-dotted border-slate-600">
              Yoshikawa Manipulability
            </span>
          </div>
          <span className={`text-[12px] font-mono font-semibold tabular-nums ${manipTextColor}`}>
            {normPct}%
          </span>
        </div>

        <div className="relative h-2.5 w-full rounded-full bg-slate-950 border border-slate-800 overflow-hidden">
          <div
            className={`h-full rounded-full ${manipBarColor} transition-all duration-150`}
            style={{ width: `${Math.max(2, normPct)}%` }}
          />
        </div>

        <div className="flex items-center justify-between text-[10.5px] font-mono tabular-nums">
          <span className="text-slate-400">
            w = √det(JJᵀ) = <span className="text-slate-100 font-medium">{formattedW}</span>
          </span>
          <span className="text-slate-500">
            {manipLevel === 'good'
              ? 'Well-Conditioned'
              : manipLevel === 'warn'
                ? 'Reduced Dexterity'
                : 'Near Singular'}
          </span>
        </div>
      </div>

      {/* Condition Number & Singular Values */}
      <div className="rounded-lg border border-slate-800/90 bg-slate-900/55 p-2.5 flex flex-col gap-2">
        <div className="flex items-center justify-between">
          <div className="flex items-center gap-1.5">
            <Activity className="h-3.5 w-3.5 text-sky-400" />
            <span className="text-[10px] font-semibold uppercase tracking-wider text-slate-400">
              Singular Values (σ₁–σ₆)
            </span>
          </div>
          <div
            className="flex items-center gap-1 text-[10.5px] font-mono tabular-nums cursor-help"
            title="Condition Number κ(J) = σ₁ / σ₆: ratio of largest to smallest Jacobian singular value. Values near 1 indicate isotropic dexterity; spikes > 100 signal proximity to a singularity."
          >
            <span className="text-slate-500 border-b border-dotted border-slate-600">κ(J) =</span>
            <span className={`font-semibold ${condColor}`}>{condText}</span>
          </div>
        </div>

        <div className="flex flex-col gap-1.5">
          {singularValues.slice(0, 6).map((sv, idx) => {
            const pct = Math.max(0, Math.min(100, (sv / maxSigma) * 100));
            const isCritical = sv < 0.04;
            const isLow = !isCritical && sv < 0.15;
            const barTone = isCritical
              ? 'bg-rose-500'
              : isLow
                ? 'bg-amber-400'
                : 'bg-sky-400';

            return (
              <div key={idx} className="flex items-center gap-2">
                <span className="w-5 text-[10px] font-mono text-slate-400 shrink-0">
                  σ{idx + 1}
                </span>
                <div className="flex-1 h-2 rounded-full bg-slate-950 border border-slate-800/80 overflow-hidden">
                  <div
                    className={`h-full rounded-full ${barTone} transition-all duration-150`}
                    style={{ width: `${Math.max(1.5, pct)}%` }}
                  />
                </div>
                <span
                  className={`w-14 text-right text-[10.5px] font-mono tabular-nums shrink-0 ${
                    isCritical
                      ? 'text-rose-400 font-semibold'
                      : isLow
                        ? 'text-amber-300'
                        : 'text-slate-200'
                  }`}
                >
                  {sv.toFixed(4)}
                </span>
              </div>
            );
          })}
        </div>
      </div>

      {/* Singularity Diagnostics */}
      <div className="rounded-lg border border-slate-800/90 bg-slate-900/55 p-2.5 flex flex-col gap-2">
        <div className="flex items-center justify-between">
          <span className="text-[10px] font-semibold uppercase tracking-wider text-slate-400">
            Singularity Diagnostics
          </span>
          {singularities.any ? (
            <span className="inline-flex items-center gap-1 px-1.5 py-0.5 rounded text-[9.5px] font-mono font-semibold bg-rose-500/20 text-rose-300 border border-rose-500/50">
              <AlertOctagon className="h-3 w-3" />
              ACTIVE
            </span>
          ) : (
            <span className="inline-flex items-center gap-1 px-1.5 py-0.5 rounded text-[9.5px] font-mono font-semibold bg-emerald-500/15 text-emerald-300 border border-emerald-500/40">
              <CheckCircle2 className="h-3 w-3" />
              CLEAR
            </span>
          )}
        </div>

        <div className="flex flex-col gap-1.5">
          <SingularityRow
            name="Wrist Singularity"
            condition="q₅ ≈ 0° (J4 & J6 collinear)"
            active={singularities.wrist}
          />
          <SingularityRow
            name="Elbow Singularity"
            condition="q₃ ≈ ±90° (arm extended/folded)"
            active={singularities.elbow}
          />
          <SingularityRow
            name="Shoulder Singularity"
            condition="Wrist center near J1 Z-axis"
            active={singularities.shoulder}
          />
        </div>

        {singularities.any && (
          <div className="mt-0.5 rounded-md bg-rose-950/35 border border-rose-500/50 p-2 flex flex-col gap-1.5">
            {singularities.affectedJoints.length > 0 && (
              <div className="flex items-center justify-between gap-2">
                <span className="text-[10px] font-semibold uppercase tracking-wider text-rose-300">
                  Affected Joints
                </span>
                <div className="flex items-center gap-1 flex-wrap justify-end">
                  {singularities.affectedJoints.map((j) => (
                    <span
                      key={j}
                      className="px-1.5 py-0.5 rounded bg-rose-500/25 text-rose-200 border border-rose-500/50 text-[10px] font-mono font-semibold"
                    >
                      J{j}
                    </span>
                  ))}
                </div>
              </div>
            )}
            {singularities.warnings.length > 0 && (
              <ul className="space-y-1 text-[10.5px] text-rose-200/90 leading-snug">
                {singularities.warnings.map((w, idx) => (
                  <li key={idx} className="flex items-start gap-1.5">
                    <span className="text-rose-400 mt-0.5">•</span>
                    <span>{w}</span>
                  </li>
                ))}
              </ul>
            )}
          </div>
        )}
      </div>

      {/* Collapsible 6x6 Geometric Jacobian Matrix */}
      <div className="rounded-lg border border-slate-800/90 bg-slate-900/55 overflow-hidden">
        <button
          type="button"
          onClick={() => setJacobianOpen((v) => !v)}
          className="w-full flex items-center justify-between px-2.5 py-2 bg-slate-950/40 border-b border-slate-800/70 text-[10px] font-semibold uppercase tracking-wider text-slate-300 hover:text-white transition-colors"
        >
          <span className="flex items-center gap-1.5">
            {jacobianOpen ? (
              <ChevronDown className="h-3.5 w-3.5 text-sky-400" />
            ) : (
              <ChevronRight className="h-3.5 w-3.5 text-slate-500" />
            )}
            <Sigma className="h-3 w-3 text-sky-400" />
            <span>6×6 Geometric Jacobian J(q)</span>
          </span>
          <span className="text-[9.5px] font-mono text-slate-500">mm/rad · rad/rad</span>
        </button>

        {jacobianOpen && (
          <div className="p-2 overflow-x-auto cad-scroll">
            <table className="w-full border-collapse font-mono tabular-nums text-[9.5px]">
              <thead>
                <tr className="text-slate-500 border-b border-slate-800">
                  <th className="text-left pb-1 pr-1 font-medium">Row</th>
                  {[1, 2, 3, 4, 5, 6].map((j) => (
                    <th key={j} className="text-right pb-1 px-0.5 font-medium">
                      J{j}
                    </th>
                  ))}
                </tr>
              </thead>
              <tbody className="divide-y divide-slate-800/50">
                {JACOBIAN_ROWS.map((rowMeta, rIdx) => {
                  const row = jacobian.matrix[rIdx] ?? [0, 0, 0, 0, 0, 0];
                  return (
                    <tr key={rowMeta.label} className="hover:bg-slate-800/30">
                      <td
                        title={`${rowMeta.label} (${rowMeta.unit})`}
                        className={`py-1 pr-1 font-semibold whitespace-nowrap ${
                          rowMeta.isLinear ? 'text-sky-400' : 'text-amber-300'
                        }`}
                      >
                        {rowMeta.label}
                      </td>
                      {row.slice(0, 6).map((val, cIdx) => (
                        <td
                          key={cIdx}
                          title={`J[${rowMeta.label}, J${cIdx + 1}] = ${val.toFixed(5)} ${rowMeta.unit}`}
                          className={`py-1 px-0.5 text-right whitespace-nowrap ${
                            Math.abs(val) < 1e-3
                              ? 'text-slate-600'
                              : rowMeta.isLinear
                                ? 'text-slate-200'
                                : 'text-amber-100/90'
                          }`}
                        >
                          {rowMeta.isLinear ? formatSigned(val, 1) : formatSigned(val, 2)}
                        </td>
                      ))}
                    </tr>
                  );
                })}
              </tbody>
            </table>
            <div className="flex items-center justify-between mt-1.5 pt-1 border-t border-slate-800/70 text-[9px] font-mono text-slate-500">
              <span className="text-sky-400/90">vx..vz: mm/rad</span>
              <span className="text-amber-300/90">ωx..ωz: rad/rad</span>
            </div>
          </div>
        )}
      </div>
    </div>
  );
};

interface SingularityRowProps {
  name: string;
  condition: string;
  active: boolean;
}

const SingularityRow: React.FC<SingularityRowProps> = ({ name, condition, active }) => (
  <div
    className={`flex items-center justify-between rounded-md border px-2 py-1.5 transition-colors ${
      active
        ? 'bg-rose-950/30 border-rose-500/55'
        : 'bg-slate-950/75 border-slate-800/80'
    }`}
  >
    <div className="min-w-0">
      <div className={`text-[11px] font-medium ${active ? 'text-rose-200' : 'text-slate-200'}`}>
        {name}
      </div>
      <div className="text-[9.5px] font-mono text-slate-500 truncate">{condition}</div>
    </div>
    <span
      className={`shrink-0 px-1.5 py-0.5 rounded text-[9px] font-mono font-semibold uppercase border ${
        active
          ? 'bg-rose-500/20 text-rose-300 border-rose-500/50'
          : 'bg-emerald-500/10 text-emerald-400/90 border-emerald-500/30'
      }`}
    >
      {active ? 'Singular' : 'Nominal'}
    </span>
  </div>
);
