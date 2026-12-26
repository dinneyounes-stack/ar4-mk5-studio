import React from 'react';
import {
  AlertTriangle,
  CircleDot,
  Disc,
  Magnet,
  Package,
  Power,
  ShieldCheck,
  Unlock,
  Wrench,
} from 'lucide-react';
import {
  EOAT_CATALOG,
  getSafeFloorTargetZ,
  type EOATType,
} from '../kinematics';
import { useRobotStore } from '../store/useRobotStore';

const EOAT_ORDER: EOATType[] = ['none', 'gripper', 'suction', 'magnet'];

function getEoatIcon(type: EOATType, className = 'h-3.5 w-3.5') {
  switch (type) {
    case 'gripper':
      return <Wrench className={className} />;
    case 'suction':
      return <Disc className={className} />;
    case 'magnet':
      return <Magnet className={className} />;
    default:
      return <CircleDot className={className} />;
  }
}

export const ToolsPanel: React.FC = () => {
  const eoatType = useRobotStore((s) => s.eoatType);
  const gripperClosure = useRobotStore((s) => s.gripperClosure);
  const toolEnergized = useRobotStore((s) => s.toolEnergized);
  const config = useRobotStore((s) => s.config);
  const safety = useRobotStore((s) => s.safety);
  const collision = useRobotStore((s) => s.collision);
  const workpieces = useRobotStore((s) => s.workpieces);

  const setEoatType = useRobotStore((s) => s.setEoatType);
  const setGripperClosure = useRobotStore((s) => s.setGripperClosure);
  const setToolEnergized = useRobotStore((s) => s.setToolEnergized);

  const activeSpec = EOAT_CATALOG[eoatType];
  const heldObject = workpieces.find((w) => w.attachedToTcp) ?? null;

  const maxOpeningMm = activeSpec.maxOpeningMm ?? 58;
  const minOpeningMm = 8;
  const currentOpeningMm = maxOpeningMm - (gripperClosure / 100) * (maxOpeningMm - minOpeningMm);

  const safeMinTcpZ = getSafeFloorTargetZ(eoatType, safety, heldObject);
  const clearanceMm = collision.floor.minZMm - safety.floorZMm;
  const clearanceColor =
    collision.floor.violated || clearanceMm < 3
      ? 'text-rose-400'
      : clearanceMm < 15
        ? 'text-amber-300'
        : 'text-emerald-400';

  return (
    <div className="flex flex-col gap-3 p-3">
      {/* EOAT Selector Cards */}
      <div className="flex flex-col gap-1.5">
        <div className="flex items-center justify-between">
          <span className="text-[10px] font-semibold uppercase tracking-wider text-slate-400">
            End-of-Arm Tooling (EOAT)
          </span>
          <span className="text-[10px] font-mono text-sky-400">{activeSpec.shortName}</span>
        </div>

        <div className="flex flex-col gap-1.5">
          {EOAT_ORDER.map((type) => {
            const spec = EOAT_CATALOG[type];
            const active = eoatType === type;
            return (
              <button
                key={type}
                type="button"
                onClick={() => setEoatType(type)}
                className={`w-full text-left rounded-lg border px-2.5 py-2 transition-all ${
                  active
                    ? 'bg-sky-500/15 border-sky-400/60 ring-1 ring-sky-400/35 shadow-sm'
                    : 'bg-slate-900/55 border-slate-800/90 hover:border-slate-700 hover:bg-slate-900/80'
                }`}
              >
                <div className="flex items-center justify-between gap-2">
                  <div className="flex items-center gap-2 min-w-0">
                    <span
                      className={`h-6 w-6 rounded-md flex items-center justify-center shrink-0 border ${
                        active
                          ? 'bg-sky-500/20 text-sky-300 border-sky-400/45'
                          : 'bg-slate-950/80 text-slate-400 border-slate-800'
                      }`}
                    >
                      {getEoatIcon(type)}
                    </span>
                    <div className="min-w-0">
                      <div
                        className={`text-[11.5px] font-semibold truncate ${
                          active ? 'text-white' : 'text-slate-200'
                        }`}
                      >
                        {spec.name}
                      </div>
                      <div className="flex items-center gap-1.5 mt-0.5">
                        <span className="text-[9.5px] font-mono tabular-nums text-sky-300/90">
                          +{spec.tcpOffset[2]} mm Z
                        </span>
                        <span className="text-slate-600">·</span>
                        {type === 'none' ? (
                          <span className="text-[9.5px] font-mono text-slate-500">Flange Only</span>
                        ) : spec.ferrousOnly ? (
                          <span className="px-1 py-0 rounded text-[9px] font-mono font-medium bg-amber-500/15 text-amber-300 border border-amber-500/35">
                            Ferrous Only
                          </span>
                        ) : (
                          <span className="px-1 py-0 rounded text-[9px] font-mono font-medium bg-emerald-500/10 text-emerald-300/90 border border-emerald-500/30">
                            All Parts
                          </span>
                        )}
                      </div>
                    </div>
                  </div>

                  {active && (
                    <span className="shrink-0 px-1.5 py-0.5 rounded text-[9px] font-mono font-semibold uppercase bg-sky-500/20 text-sky-300 border border-sky-400/45">
                      Active
                    </span>
                  )}
                </div>
              </button>
            );
          })}
        </div>
      </div>

      {/* Contextual Actuator Control */}
      <div className="rounded-lg border border-slate-800/90 bg-slate-900/55 p-2.5 flex flex-col gap-2.5">
        <div className="flex items-center justify-between">
          <span className="text-[10px] font-semibold uppercase tracking-wider text-slate-400">
            Actuator Control
          </span>
          {eoatType !== 'none' && (
            <span
              className={`px-1.5 py-0.5 rounded text-[9.5px] font-mono font-semibold uppercase border ${
                toolEnergized
                  ? 'bg-sky-500/20 text-sky-300 border-sky-400/50'
                  : 'bg-slate-950/80 text-slate-500 border-slate-800'
              }`}
            >
              {eoatType === 'gripper'
                ? gripperClosure >= 65
                  ? 'Gripping'
                  : 'Open'
                : toolEnergized
                  ? 'Energized'
                  : 'Standby'}
            </span>
          )}
        </div>

        {eoatType === 'gripper' && (
          <div className="flex flex-col gap-2">
            <div className="flex items-center justify-between text-[11px] font-mono tabular-nums">
              <span className="text-slate-400">
                Closure: <strong className="text-slate-100">{gripperClosure.toFixed(0)}%</strong>
              </span>
              <span className="text-sky-300">
                {currentOpeningMm.toFixed(1)} mm <span className="text-slate-500">gap</span>
              </span>
            </div>

            <input
              type="range"
              min={0}
              max={100}
              step={1}
              value={gripperClosure}
              aria-label="Gripper closure percentage"
              onChange={(e) => setGripperClosure(parseFloat(e.target.value))}
              className="cad-slider"
            />

            <div className="flex items-center justify-between text-[9.5px] font-mono tabular-nums text-slate-500 -mt-1">
              <span>58 mm (Open)</span>
              <span>8 mm (Closed)</span>
            </div>

            <div className="grid grid-cols-2 gap-1.5 pt-0.5">
              <button
                type="button"
                onClick={() => setGripperClosure(0)}
                className={`py-1.5 px-2 rounded-md text-[11px] font-semibold border transition-colors ${
                  gripperClosure < 40
                    ? 'bg-slate-800 text-sky-300 border-sky-400/45'
                    : 'bg-slate-950/80 hover:bg-slate-800 text-slate-300 border-slate-800'
                }`}
              >
                Open (0%)
              </button>
              <button
                type="button"
                onClick={() => setGripperClosure(100)}
                className={`py-1.5 px-2 rounded-md text-[11px] font-semibold border transition-colors ${
                  gripperClosure >= 65
                    ? 'bg-sky-500/25 text-sky-200 border-sky-400/60'
                    : 'bg-sky-500/15 hover:bg-sky-500/25 text-sky-300 border-sky-400/40'
                }`}
              >
                Close (100%)
              </button>
            </div>
          </div>
        )}

        {eoatType === 'suction' && (
          <div className="flex flex-col gap-2">
            <button
              type="button"
              onClick={() => setToolEnergized(!toolEnergized)}
              className={`w-full flex items-center justify-center gap-2 py-2.5 px-3 rounded-lg font-semibold text-[12px] border transition-all ${
                toolEnergized
                  ? 'bg-sky-500/25 text-sky-200 border-sky-400/70 shadow-md shadow-sky-500/20'
                  : 'bg-slate-950/80 hover:bg-slate-800 text-slate-300 border-slate-700'
              }`}
            >
              <Power
                className={`h-4 w-4 ${toolEnergized ? 'text-sky-300 animate-pulse' : 'text-slate-500'}`}
              />
              <span>{toolEnergized ? 'Vacuum ON — Active Suction' : 'Vacuum OFF — Click to Engage'}</span>
            </button>
            <div className="flex items-center justify-between text-[10px] font-mono text-slate-400">
              <span>Top-face bellows seal</span>
              <span>Capture ≤ {activeSpec.graspToleranceMm} mm</span>
            </div>
          </div>
        )}

        {eoatType === 'magnet' && (
          <div className="flex flex-col gap-2">
            <button
              type="button"
              onClick={() => setToolEnergized(!toolEnergized)}
              className={`w-full flex items-center justify-center gap-2 py-2.5 px-3 rounded-lg font-semibold text-[12px] border transition-all ${
                toolEnergized
                  ? 'bg-amber-500/25 text-amber-200 border-amber-400/70 shadow-md shadow-amber-500/20'
                  : 'bg-slate-950/80 hover:bg-slate-800 text-slate-300 border-slate-700'
              }`}
            >
              <Magnet
                className={`h-4 w-4 ${toolEnergized ? 'text-amber-300 animate-pulse' : 'text-slate-500'}`}
              />
              <span>{toolEnergized ? 'Magnet ON — 24V Coil Active' : 'Magnet OFF — Click to Energize'}</span>
            </button>
            <div className="flex items-center gap-1.5 rounded bg-amber-950/30 border border-amber-500/35 px-2 py-1 text-[10px] text-amber-200/90">
              <AlertTriangle className="h-3 w-3 text-amber-400 shrink-0" />
              <span>Ferrous materials only (Steel Cube). Rejects Aluminum &amp; Polymer.</span>
            </div>
          </div>
        )}

        {eoatType === 'none' && (
          <p className="text-[11px] text-slate-400 leading-relaxed">
            No active end-effector mounted. TCP sits directly on Part #26 J6 tool flange (<span className="font-mono text-slate-300">Z = 0 mm</span>). Equip Gripper, Suction, or Electromagnet above to manipulate workpieces.
          </p>
        )}
      </div>

      {/* Live Held Workpiece Card */}
      <div
        className={`rounded-lg border p-2.5 transition-colors ${
          heldObject
            ? 'bg-sky-950/30 border-sky-500/50'
            : 'bg-slate-900/55 border-slate-800/90'
        }`}
      >
        <div className="flex items-center justify-between mb-1.5">
          <div className="flex items-center gap-1.5">
            <Package className={`h-3.5 w-3.5 ${heldObject ? 'text-sky-400' : 'text-slate-500'}`} />
            <span className="text-[10px] font-semibold uppercase tracking-wider text-slate-400">
              Held Workpiece
            </span>
          </div>
          {heldObject && (
            <button
              type="button"
              onClick={() => setToolEnergized(false)}
              className="flex items-center gap-1 px-2 py-0.5 rounded text-[10px] font-semibold bg-rose-500/20 hover:bg-rose-500/30 text-rose-200 border border-rose-500/45 transition-colors"
            >
              <Unlock className="h-2.5 w-2.5" />
              <span>Release</span>
            </button>
          )}
        </div>

        {heldObject ? (
          <div className="flex items-center justify-between gap-2">
            <div className="flex items-center gap-2 min-w-0">
              <span
                className="h-3 w-3 rounded-sm border border-white/25 shrink-0"
                style={{ backgroundColor: heldObject.color }}
              />
              <div className="min-w-0">
                <div className="text-[11.5px] font-semibold text-sky-100 truncate">
                  {heldObject.name}
                </div>
                <div className="text-[9.5px] font-mono tabular-nums text-slate-400">
                  {heldObject.dimensionsMm.join('×')} mm ·{' '}
                  {heldObject.ferrous ? 'Ferrous' : 'Non-Ferrous'}
                </div>
              </div>
            </div>
            <span className="shrink-0 px-1.5 py-0.5 rounded text-[9px] font-mono font-semibold uppercase bg-sky-500/25 text-sky-200 border border-sky-400/50">
              Attached
            </span>
          </div>
        ) : (
          <p className="text-[10.5px] text-slate-500 leading-snug">
            {eoatType === 'none'
              ? 'No object gripped — select an EOAT tool above.'
              : `No object gripped — position TCP within ${activeSpec.graspToleranceMm} mm tolerance and engage tool.`}
          </p>
        )}
      </div>

      {/* Dynamic TCP & Floor Clearance Readout */}
      <div className="rounded-lg border border-slate-800/90 bg-slate-900/55 p-2.5 flex flex-col gap-1.5">
        <div className="flex items-center gap-1.5">
          <ShieldCheck className="h-3.5 w-3.5 text-emerald-400" />
          <span className="text-[10px] font-semibold uppercase tracking-wider text-slate-400">
            Dynamic TCP &amp; Floor Clearance
          </span>
        </div>

        <div className="grid grid-cols-2 gap-1.5">
          <div className="rounded bg-slate-950/85 border border-slate-800/80 px-2 py-1.5">
            <div className="text-[9.5px] text-slate-500">Active TCP Offset</div>
            <div className="text-[10.5px] font-mono tabular-nums text-sky-300 mt-0.5">
              [{config.tcpOffset.map((v) => v.toFixed(0)).join(', ')}] mm
            </div>
          </div>
          <div className="rounded bg-slate-950/85 border border-slate-800/80 px-2 py-1.5">
            <div className="text-[9.5px] text-slate-500">Min Floor Clearance</div>
            <div className={`text-[11px] font-mono font-semibold tabular-nums mt-0.5 ${clearanceColor}`}>
              {clearanceMm.toFixed(1)} mm
            </div>
          </div>
        </div>

        <div className="flex items-center justify-between text-[9.5px] font-mono text-slate-500 pt-0.5">
          <span className="truncate">Lowest: {collision.floor.offendingPart}</span>
          <span className="shrink-0 tabular-nums">
            Safe Z ≥ {safeMinTcpZ.toFixed(0)} mm
          </span>
        </div>
      </div>
    </div>
  );
};
