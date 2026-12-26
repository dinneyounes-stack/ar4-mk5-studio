import React from 'react';
import { AlertTriangle, RotateCcw } from 'lucide-react';
import { AR4_PRESET_POSES, type PosePresetKey } from '../kinematics';
import { useRobotStore } from '../store/useRobotStore';
import { JOINT_COLORS, NumericInput } from './ui';

const PRESET_ORDER: PosePresetKey[] = ['home', 'zero', 'candle', 'ready', 'wrist_singularity'];

export const FKPanel: React.FC = () => {
  const config = useRobotStore((s) => s.config);
  const joints = useRobotStore((s) => s.joints);
  const activePreset = useRobotStore((s) => s.activePreset);
  const setJoint = useRobotStore((s) => s.setJoint);
  const applyPreset = useRobotStore((s) => s.applyPreset);
  const affectedJoints = useRobotStore((s) => s.jacobian.singularities.affectedJoints);

  return (
    <div className="flex flex-col gap-3 p-3">
      {/* Pose Presets */}
      <div>
        <div className="flex items-center justify-between mb-1.5">
          <span className="text-[10px] font-semibold uppercase tracking-wider text-slate-400">
            Pose Presets
          </span>
          {activePreset && (
            <span className="text-[10px] font-mono text-sky-400">
              {AR4_PRESET_POSES[activePreset].label}
            </span>
          )}
        </div>
        <div className="flex flex-wrap gap-1.5">
          {PRESET_ORDER.map((key) => {
            const preset = AR4_PRESET_POSES[key];
            const isActive = activePreset === key;
            const isSingularityPreset = key === 'wrist_singularity';
            return (
              <button
                key={key}
                type="button"
                onClick={() => applyPreset(key)}
                title={preset.description}
                className={`px-2 py-1 rounded text-[11px] font-medium border transition-all ${
                  isActive
                    ? isSingularityPreset
                      ? 'bg-rose-500/20 text-rose-300 border-rose-500/60 shadow-sm'
                      : 'bg-sky-500/20 text-sky-300 border-sky-400/60 shadow-sm'
                    : isSingularityPreset
                      ? 'bg-slate-900/70 text-amber-300/90 hover:bg-rose-950/40 hover:text-rose-200 border-amber-500/30 hover:border-rose-500/50'
                      : 'bg-slate-900/70 text-slate-300 hover:bg-slate-800 hover:text-white border-slate-800'
                }`}
              >
                {preset.label}
              </button>
            );
          })}
        </div>
      </div>

      {/* 6 Joint Rows (Clean Divider Layout) */}
      <div className="flex flex-col divide-y divide-slate-800/65">
        <div className="flex items-center justify-between pb-1.5">
          <span className="text-[10px] font-semibold uppercase tracking-wider text-slate-400">
            Joint Actuators (J1–J6)
          </span>
          <span className="text-[10px] font-mono text-slate-500">deg</span>
        </div>

        {config.joints.map((joint, idx) => {
          const angle = joints[idx];
          const span = Math.max(1e-6, joint.maxDeg - joint.minDeg);
          const margin = span * 0.05;
          const distMin = angle - joint.minDeg;
          const distMax = joint.maxDeg - angle;
          const atLimit = distMin <= 0.05 || distMax <= 0.05;
          const nearLimit = !atLimit && (distMin <= margin || distMax <= margin);
          const isSingularJoint = affectedJoints.includes(joint.joint);

          const pct = Math.max(0, Math.min(100, ((angle - joint.minDeg) / span) * 100));
          const zeroInRange = joint.minDeg <= 0 && joint.maxDeg >= 0;
          const zeroPct = zeroInRange ? ((0 - joint.minDeg) / span) * 100 : null;

          const cardTone = atLimit
            ? 'bg-rose-950/25 px-2 -mx-2 rounded-lg border border-rose-500/50 my-1'
            : nearLimit
              ? 'bg-amber-950/20 px-2 -mx-2 rounded-lg border border-amber-500/45 my-1'
              : 'py-2.5';

          const sliderTone = atLimit
            ? 'cad-slider-rose'
            : nearLimit
              ? 'cad-slider-amber'
              : '';

          const barFill = atLimit
            ? 'bg-rose-500'
            : nearLimit
              ? 'bg-amber-400'
              : 'bg-sky-400';

          return (
            <div
              key={joint.joint}
              className={`transition-all ${cardTone}`}
            >
              {/* Header Row */}
              <div className="flex items-start justify-between gap-2 mb-1.5">
                <div className="min-w-0">
                  <div className="flex items-center gap-1.5">
                    <span
                      className="inline-block h-2 w-2 rounded-full shrink-0"
                      style={{ backgroundColor: JOINT_COLORS[idx] }}
                    />
                    <span className="text-[11.5px] font-semibold text-slate-100 truncate">
                      {joint.name}
                    </span>
                    {atLimit && (
                      <span className="inline-flex items-center gap-0.5 px-1.5 py-0.5 rounded text-[9px] font-mono font-semibold uppercase bg-rose-500/20 text-rose-300 border border-rose-500/45">
                        <AlertTriangle className="h-2.5 w-2.5" />
                        Limit
                      </span>
                    )}
                    {nearLimit && (
                      <span className="inline-flex items-center gap-0.5 px-1.5 py-0.5 rounded text-[9px] font-mono font-semibold uppercase bg-amber-500/20 text-amber-300 border border-amber-500/45">
                        <AlertTriangle className="h-2.5 w-2.5" />
                        Near
                      </span>
                    )}
                    {isSingularJoint && !atLimit && !nearLimit && (
                      <span
                        title="Joint involved in active singularity"
                        className="px-1 py-0.5 rounded text-[9px] font-mono uppercase bg-rose-500/15 text-rose-300 border border-rose-500/35"
                      >
                        Sing
                      </span>
                    )}
                  </div>
                  <div className="text-[9.5px] font-mono text-slate-500 truncate pl-3.5">
                    {joint.subassembly}
                  </div>
                </div>

                {/* Numeric Input + Quick Zero */}
                <div className="flex items-center gap-1 shrink-0">
                  {zeroInRange && Math.abs(angle) > 0.05 && (
                    <button
                      type="button"
                      onClick={() => setJoint(idx, 0)}
                      title={`Zero J${joint.joint} (0°)`}
                      className="p-0.5 rounded text-slate-500 hover:text-sky-300 hover:bg-slate-800 transition-colors"
                    >
                      <RotateCcw className="h-2.5 w-2.5" />
                    </button>
                  )}
                  <NumericInput
                    value={angle}
                    min={joint.minDeg}
                    max={joint.maxDeg}
                    step={0.1}
                    precision={1}
                    ariaLabel={`${joint.name} angle in degrees`}
                    onChange={(v) => setJoint(idx, v)}
                    className={`w-[62px] text-right text-[11px] ${
                      atLimit
                        ? 'border-rose-500/70 text-rose-200'
                        : nearLimit
                          ? 'border-amber-500/60 text-amber-200'
                          : ''
                    }`}
                  />
                  <span className="text-[10px] font-mono text-slate-500">°</span>
                </div>
              </div>

              {/* Range Slider */}
              <input
                type="range"
                min={joint.minDeg}
                max={joint.maxDeg}
                step={0.1}
                value={angle}
                aria-label={`${joint.name} slider`}
                onChange={(e) => setJoint(idx, parseFloat(e.target.value))}
                className={`cad-slider ${sliderTone}`}
              />

              {/* Limit Progress Bar & Travel Bounds */}
              <div className="mt-1.5">
                <div className="relative h-1.5 w-full rounded-full bg-slate-950/90 border border-slate-800/80 overflow-hidden">
                  {/* 5% mechanical warning end-zones */}
                  <div className="absolute left-0 top-0 bottom-0 w-[5%] bg-amber-500/25" />
                  <div className="absolute right-0 top-0 bottom-0 w-[5%] bg-amber-500/25" />
                  {/* Active fill from zero (if in range) or min */}
                  {zeroPct !== null ? (
                    <div
                      className={`absolute top-0 bottom-0 ${barFill} opacity-85 transition-all duration-75`}
                      style={{
                        left: `${Math.min(zeroPct, pct)}%`,
                        width: `${Math.max(1.2, Math.abs(pct - zeroPct))}%`,
                      }}
                    />
                  ) : (
                    <div
                      className={`absolute left-0 top-0 bottom-0 ${barFill} opacity-85 transition-all duration-75`}
                      style={{ width: `${pct}%` }}
                    />
                  )}
                  {/* Zero tick */}
                  {zeroPct !== null && (
                    <div
                      className="absolute top-0 bottom-0 w-px bg-slate-400/70"
                      style={{ left: `${zeroPct}%` }}
                    />
                  )}
                </div>
                <div className="flex items-center justify-between mt-0.5 text-[9.5px] font-mono tabular-nums text-slate-500">
                  <span>{joint.minDeg}°</span>
                  {zeroInRange && <span>0°</span>}
                  <span>+{joint.maxDeg}°</span>
                </div>
              </div>
            </div>
          );
        })}
      </div>
    </div>
  );
};
