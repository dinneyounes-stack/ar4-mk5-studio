import React from 'react';
import { RotateCcw, Wrench } from 'lucide-react';
import { AR4_MK5_DEFAULT_CONFIG, EOAT_CATALOG, type Vec3 } from '../kinematics';
import { useRobotStore } from '../store/useRobotStore';
import { JOINT_COLORS, NumericInput } from './ui';

const TCP_PRESETS: { label: string; offset: Vec3 }[] = [
  { label: 'Flange [0,0,0]', offset: [0, 0, 0] },
  { label: 'Pointer [+65mm Z]', offset: [0, 0, 65] },
  { label: 'Gripper [+95mm Z]', offset: [0, 0, 95] },
];

export const DHConfigPanel: React.FC = () => {
  const config = useRobotStore((s) => s.config);
  const eoatType = useRobotStore((s) => s.eoatType);
  const updateDHParam = useRobotStore((s) => s.updateDHParam);
  const setTcpOffset = useRobotStore((s) => s.setTcpOffset);
  const resetConfig = useRobotStore((s) => s.resetConfig);

  const isModified = React.useMemo(() => {
    const def = AR4_MK5_DEFAULT_CONFIG;
    const expectedTcp = EOAT_CATALOG[eoatType].tcpOffset;
    for (let i = 0; i < 3; i++) {
      if (Math.abs(config.tcpOffset[i] - expectedTcp[i]) > 1e-4) return true;
    }
    for (let i = 0; i < 6; i++) {
      const a = config.joints[i];
      const b = def.joints[i];
      if (
        Math.abs(a.thetaOffsetDeg - b.thetaOffsetDeg) > 1e-4 ||
        Math.abs(a.alphaDeg - b.alphaDeg) > 1e-4 ||
        Math.abs(a.aMm - b.aMm) > 1e-4 ||
        Math.abs(a.dMm - b.dMm) > 1e-4 ||
        Math.abs(a.minDeg - b.minDeg) > 1e-4 ||
        Math.abs(a.maxDeg - b.maxDeg) > 1e-4
      ) {
        return true;
      }
    }
    return false;
  }, [config, eoatType]);

  const updateTcpAxis = (idx: 0 | 1 | 2, val: number) => {
    const next: Vec3 = [...config.tcpOffset] as Vec3;
    next[idx] = val;
    setTcpOffset(next);
  };

  return (
    <div className="flex flex-col gap-3 p-3">
      {/* Custom TCP Offset */}
      <div className="rounded-lg border border-slate-800/90 bg-slate-900/55 p-2.5 flex flex-col gap-2">
        <div className="flex items-center justify-between">
          <div className="flex items-center gap-1.5">
            <Wrench className="h-3.5 w-3.5 text-sky-400" />
            <span className="text-[10px] font-semibold uppercase tracking-wider text-slate-300">
              TCP Offset (J6 Flange Frame)
            </span>
          </div>
          <span className="text-[10px] font-mono text-sky-400">
            {EOAT_CATALOG[eoatType].shortName} · mm
          </span>
        </div>

        <div className="grid grid-cols-3 gap-2">
          {(
            [
              { idx: 0 as const, label: 'tx', color: 'text-rose-400' },
              { idx: 1 as const, label: 'ty', color: 'text-emerald-400' },
              { idx: 2 as const, label: 'tz', color: 'text-sky-400' },
            ] as const
          ).map((axis) => (
            <label key={axis.label} className="flex flex-col gap-0.5">
              <span className={`text-[10px] font-mono font-semibold ${axis.color}`}>
                {axis.label}
              </span>
              <NumericInput
                value={config.tcpOffset[axis.idx]}
                step={1}
                precision={2}
                ariaLabel={`TCP ${axis.label} offset in mm`}
                onChange={(v) => updateTcpAxis(axis.idx, v)}
                className="w-full text-right text-[11px] py-1"
              />
            </label>
          ))}
        </div>

        <div className="flex flex-wrap gap-1 pt-0.5">
          {TCP_PRESETS.map((preset) => {
            const active =
              Math.abs(config.tcpOffset[0] - preset.offset[0]) < 1e-3 &&
              Math.abs(config.tcpOffset[1] - preset.offset[1]) < 1e-3 &&
              Math.abs(config.tcpOffset[2] - preset.offset[2]) < 1e-3;
            return (
              <button
                key={preset.label}
                type="button"
                onClick={() => setTcpOffset(preset.offset)}
                className={`px-2 py-0.5 rounded text-[10px] font-mono border transition-colors ${
                  active
                    ? 'bg-sky-500/20 text-sky-300 border-sky-400/50'
                    : 'bg-slate-950/70 text-slate-400 hover:text-slate-200 border-slate-800 hover:border-slate-700'
                }`}
              >
                {preset.label}
              </button>
            );
          })}
        </div>
      </div>

      {/* Standard DH Parameters Table/Cards */}
      <div className="flex flex-col gap-2">
        <div className="flex items-center justify-between">
          <span className="text-[10px] font-semibold uppercase tracking-wider text-slate-400">
            Standard DH Parameters
          </span>
          <span className="text-[9.5px] font-mono text-slate-500">
            Rz(θ) Tz(d) Tx(a) Rx(α)
          </span>
        </div>

        {config.joints.map((joint, idx) => (
          <div
            key={joint.joint}
            className="rounded-lg border border-slate-800/90 bg-slate-900/55 p-2 flex flex-col gap-1.5"
          >
            <div className="flex items-center justify-between">
              <div className="flex items-center gap-1.5">
                <span
                  className="inline-block h-2 w-2 rounded-full"
                  style={{ backgroundColor: JOINT_COLORS[idx] }}
                />
                <span className="text-[11px] font-semibold text-slate-200">
                  {joint.name}
                </span>
              </div>
              <span className="text-[9.5px] font-mono text-slate-500">
                {joint.stepsPerDeg.toFixed(1)} stp/°
              </span>
            </div>

            <div className="grid grid-cols-3 gap-1.5">
              <DHField
                label="θ₀ (°)"
                value={joint.thetaOffsetDeg}
                step={1}
                precision={1}
                onChange={(v) => updateDHParam(idx, { thetaOffsetDeg: v })}
              />
              <DHField
                label="α (°)"
                value={joint.alphaDeg}
                step={1}
                precision={1}
                onChange={(v) => updateDHParam(idx, { alphaDeg: v })}
              />
              <DHField
                label="a (mm)"
                value={joint.aMm}
                step={0.5}
                precision={2}
                onChange={(v) => updateDHParam(idx, { aMm: v })}
              />
              <DHField
                label="d (mm)"
                value={joint.dMm}
                step={0.5}
                precision={2}
                onChange={(v) => updateDHParam(idx, { dMm: v })}
              />
              <DHField
                label="Min (°)"
                value={joint.minDeg}
                max={joint.maxDeg - 1}
                step={1}
                precision={1}
                onChange={(v) => updateDHParam(idx, { minDeg: Math.min(v, joint.maxDeg - 1) })}
              />
              <DHField
                label="Max (°)"
                value={joint.maxDeg}
                min={joint.minDeg + 1}
                step={1}
                precision={1}
                onChange={(v) => updateDHParam(idx, { maxDeg: Math.max(v, joint.minDeg + 1) })}
              />
            </div>
          </div>
        ))}
      </div>

      {/* Reset Button */}
      <button
        type="button"
        onClick={resetConfig}
        className={`w-full flex items-center justify-center gap-1.5 py-2 px-3 rounded-lg text-[11.5px] font-medium border transition-colors ${
          isModified
            ? 'bg-amber-500/15 hover:bg-amber-500/25 text-amber-200 border-amber-500/50'
            : 'bg-slate-900/80 hover:bg-slate-800 text-slate-300 border-slate-700/90'
        }`}
      >
        <RotateCcw className="h-3.5 w-3.5" />
        <span>Reset to AR4-MK5 Default</span>
      </button>
    </div>
  );
};

interface DHFieldProps {
  label: string;
  value: number;
  min?: number;
  max?: number;
  step?: number;
  precision?: number;
  onChange: (value: number) => void;
}

const DHField: React.FC<DHFieldProps> = ({
  label,
  value,
  min,
  max,
  step = 0.5,
  precision = 2,
  onChange,
}) => (
  <label className="flex flex-col gap-0.5">
    <span className="text-[9.5px] font-mono text-slate-400">{label}</span>
    <NumericInput
      value={value}
      min={min}
      max={max}
      step={step}
      precision={precision}
      ariaLabel={label}
      onChange={onChange}
      className="w-full text-right text-[11px] py-0.5"
    />
  </label>
);
