import React from 'react';
import {
  Boxes,
  Layers,
  MapPin,
  Play,
  Plus,
  RotateCcw,
  Shield,
  Trash2,
} from 'lucide-react';
import {
  WORKCELL_FIXTURES,
  type WorkpieceKind,
  type WorkpieceObject,
} from '../kinematics';
import { useRobotStore } from '../store/useRobotStore';
import { NumericInput, ToggleSwitch } from './ui';

const SPAWN_BUTTONS: {
  kind: WorkpieceKind;
  label: string;
  ferrous: boolean;
  swatch: string;
}[] = [
  { kind: 'steel_cube', label: 'Steel Cube', ferrous: true, swatch: '#8b9bb0' },
  { kind: 'aluminum_cylinder', label: 'Al Cylinder', ferrous: false, swatch: '#cbd5e1' },
  { kind: 'polymer_block', label: 'Polymer Block', ferrous: false, swatch: '#f59e0b' },
];

function getWorkpieceStatus(obj: WorkpieceObject): {
  label: string;
  className: string;
} {
  if (obj.attachedToTcp) {
    return {
      label: 'HELD',
      className: 'bg-sky-500/20 text-sky-300 border-sky-400/50',
    };
  }
  if (obj.placedInTarget) {
    return {
      label: `PLACED${obj.slotId ? ` ${obj.slotId}` : ''}`,
      className: 'bg-emerald-500/20 text-emerald-300 border-emerald-500/45',
    };
  }
  if (Math.abs(obj.velocityZ) > 1.0) {
    return {
      label: 'AIRBORNE',
      className: 'bg-amber-500/20 text-amber-300 border-amber-500/45',
    };
  }
  if (obj.slotId) {
    return {
      label: `PICK ${obj.slotId}`,
      className: 'bg-slate-800 text-slate-300 border-slate-700',
    };
  }
  return {
    label: 'TABLE',
    className: 'bg-slate-900 text-slate-400 border-slate-800',
  };
}

export const WorkcellPanel: React.FC = () => {
  const workpieces = useRobotStore((s) => s.workpieces);
  const showWorkcell = useRobotStore((s) => s.showWorkcell);
  const showSafetyPerimeter = useRobotStore((s) => s.showSafetyPerimeter);
  const safety = useRobotStore((s) => s.safety);
  const cycleStats = useRobotStore((s) => s.cycleStats);

  const loadSinglePickPlaceDemo = useRobotStore((s) => s.loadSinglePickPlaceDemo);
  const loadPalletizeDemo = useRobotStore((s) => s.loadPalletizeDemo);
  const resetWorkcell = useRobotStore((s) => s.resetWorkcell);
  const toggleOverlay = useRobotStore((s) => s.toggleOverlay);
  const toggleFloorLimit = useRobotStore((s) => s.toggleFloorLimit);
  const toggleSelfCollision = useRobotStore((s) => s.toggleSelfCollision);
  const setSafety = useRobotStore((s) => s.setSafety);
  const spawnWorkpiece = useRobotStore((s) => s.spawnWorkpiece);
  const removeWorkpiece = useRobotStore((s) => s.removeWorkpiece);

  return (
    <div className="flex flex-col gap-3 p-3">
      {/* Automated Cycle Demos */}
      <div className="rounded-lg border border-slate-800/90 bg-slate-900/55 p-2.5 flex flex-col gap-2">
        <div className="flex items-center justify-between">
          <div className="flex items-center gap-1.5">
            <Play className="h-3.5 w-3.5 text-sky-400" />
            <span className="text-[10px] font-semibold uppercase tracking-wider text-slate-400">
              Automated Cycle Demos
            </span>
          </div>
          <span className="text-[10px] font-mono tabular-nums text-emerald-400">
            {cycleStats.partsPlaced}/{cycleStats.totalParts} placed
          </span>
        </div>

        <div className="grid grid-cols-1 gap-1.5">
          <button
            type="button"
            onClick={loadSinglePickPlaceDemo}
            className={`w-full flex items-center justify-between gap-2 px-2.5 py-2 rounded-lg border text-left transition-all ${
              cycleStats.activeDemo === 'single_pick_place'
                ? 'bg-sky-500/20 border-sky-400/60 text-sky-100 shadow-sm'
                : 'bg-sky-500/10 hover:bg-sky-500/20 border-sky-500/35 text-sky-200'
            }`}
          >
            <div>
              <div className="text-[11.5px] font-semibold">Single Pick &amp; Place</div>
              <div className="text-[9.5px] font-mono text-sky-300/75">
                Steel Cube P1 → D1 · 7-step cycle
              </div>
            </div>
            <Play className="h-3.5 w-3.5 text-sky-300 shrink-0" />
          </button>

          <button
            type="button"
            onClick={loadPalletizeDemo}
            className={`w-full flex items-center justify-between gap-2 px-2.5 py-2 rounded-lg border text-left transition-all ${
              cycleStats.activeDemo === 'palletize_3'
                ? 'bg-emerald-500/20 border-emerald-400/60 text-emerald-100 shadow-sm'
                : 'bg-emerald-500/10 hover:bg-emerald-500/20 border-emerald-500/35 text-emerald-200'
            }`}
          >
            <div>
              <div className="text-[11.5px] font-semibold">3-Part Palletize</div>
              <div className="text-[9.5px] font-mono text-emerald-300/75">
                P1–P3 → D1–D3 · Multi-part transfer
              </div>
            </div>
            <Layers className="h-3.5 w-3.5 text-emerald-300 shrink-0" />
          </button>
        </div>

        <div className="flex items-center justify-between rounded bg-slate-950/80 border border-slate-800/80 px-2 py-1 text-[10px]">
          <span className="text-slate-400 truncate pr-2">
            Phase: <strong className="text-slate-200 font-medium">{cycleStats.currentPhase}</strong>
          </span>
          <span className="font-mono tabular-nums text-sky-300 shrink-0">
            {cycleStats.cycleTimeSec.toFixed(1)}s
          </span>
        </div>
      </div>

      {/* Active Workpieces List */}
      <div className="rounded-lg border border-slate-800/90 bg-slate-900/55 p-2.5 flex flex-col gap-2">
        <div className="flex items-center justify-between">
          <div className="flex items-center gap-1.5">
            <Boxes className="h-3.5 w-3.5 text-sky-400" />
            <span className="text-[10px] font-semibold uppercase tracking-wider text-slate-400">
              Active Workpieces
            </span>
          </div>
          <span className="text-[10px] font-mono tabular-nums text-slate-500">
            {workpieces.length} obj
          </span>
        </div>

        {workpieces.length === 0 ? (
          <p className="text-[10.5px] text-slate-500 text-center py-2">
            No workpieces in workcell. Spawn one below or click Reset Workcell.
          </p>
        ) : (
          <div className="flex flex-col gap-1.5">
            {workpieces.map((obj) => {
              const status = getWorkpieceStatus(obj);
              return (
                <div
                  key={obj.id}
                  className="rounded-md border border-slate-800/85 bg-slate-950/75 px-2 py-1.5 flex items-start justify-between gap-2"
                >
                  <div className="min-w-0 flex-1">
                    <div className="flex items-center gap-1.5 flex-wrap">
                      <span
                        className="inline-block h-2.5 w-2.5 rounded-sm border border-white/20 shrink-0"
                        style={{ backgroundColor: obj.color }}
                      />
                      <span className="text-[11px] font-semibold text-slate-200 truncate">
                        {obj.name}
                      </span>
                      <span
                        className={`px-1 py-0 rounded text-[8.5px] font-mono border ${
                          obj.ferrous
                            ? 'bg-sky-500/10 text-sky-300 border-sky-500/30'
                            : 'bg-slate-900 text-slate-500 border-slate-800'
                        }`}
                      >
                        {obj.ferrous ? 'Fe' : 'Non-Fe'}
                      </span>
                      <span
                        className={`px-1.5 py-0 rounded text-[8.5px] font-mono font-semibold border ${status.className}`}
                      >
                        {status.label}
                      </span>
                    </div>
                    <div className="text-[9.5px] font-mono tabular-nums text-slate-500 mt-0.5 pl-4">
                      ({obj.position[0].toFixed(1)}, {obj.position[1].toFixed(1)},{' '}
                      {obj.position[2].toFixed(1)}) mm
                    </div>
                  </div>

                  <button
                    type="button"
                    onClick={() => removeWorkpiece(obj.id)}
                    title={`Remove ${obj.name}`}
                    className="p-1 rounded text-slate-500 hover:text-rose-400 hover:bg-rose-950/50 transition-colors shrink-0"
                  >
                    <Trash2 className="h-3 w-3" />
                  </button>
                </div>
              );
            })}
          </div>
        )}
      </div>

      {/* Workcell & Safety Guard Controls */}
      <div className="rounded-lg border border-slate-800/90 bg-slate-900/55 p-2.5 flex flex-col gap-2">
        <div className="flex items-center justify-between">
          <div className="flex items-center gap-1.5">
            <Shield className="h-3.5 w-3.5 text-emerald-400" />
            <span className="text-[10px] font-semibold uppercase tracking-wider text-slate-400">
              Workcell &amp; Safety Guard
            </span>
          </div>
          <button
            type="button"
            onClick={resetWorkcell}
            title="Reset all workpieces to Pick Tray P1–P3"
            className="flex items-center gap-1 px-2 py-0.5 rounded text-[10px] font-medium bg-slate-800 hover:bg-slate-700 text-slate-200 border border-slate-700 transition-colors"
          >
            <RotateCcw className="h-2.5 w-2.5 text-sky-400" />
            <span>Reset Workcell</span>
          </button>
        </div>

        <div className="space-y-1.5 text-[11px]">
          <div className="flex items-center justify-between">
            <span className="text-slate-300">Show Workcell Fixtures</span>
            <ToggleSwitch
              checked={showWorkcell}
              onChange={() => toggleOverlay('showWorkcell')}
              label="Toggle Workcell Fixtures"
            />
          </div>
          <div className="flex items-center justify-between">
            <span className="text-slate-300">Safety Perimeter</span>
            <ToggleSwitch
              checked={showSafetyPerimeter}
              onChange={() => toggleOverlay('showSafetyPerimeter')}
              label="Toggle Safety Perimeter"
            />
          </div>
          <div className="pt-1 border-t border-slate-800/80 flex items-center justify-between">
            <span className="text-slate-200 font-medium">Floor Limit (Z ≥ 0 mm)</span>
            <ToggleSwitch
              checked={safety.floorLimitEnabled}
              onChange={toggleFloorLimit}
              label="Toggle Floor Limit"
            />
          </div>
          <div className="flex items-center justify-between">
            <span className="text-slate-400 text-[10.5px]">Floor Clearance Margin</span>
            <div className="flex items-center gap-1">
              <NumericInput
                value={safety.floorMarginMm}
                min={0}
                max={50}
                step={0.5}
                precision={1}
                disabled={!safety.floorLimitEnabled}
                ariaLabel="Floor clearance margin in mm"
                onChange={(v) => setSafety({ floorMarginMm: v })}
                className="w-[54px] text-right text-[10.5px]"
              />
              <span className="text-[10px] font-mono text-slate-500">mm</span>
            </div>
          </div>
          <div className="flex items-center justify-between">
            <span className="text-slate-200 font-medium">Self-Collision Detection</span>
            <ToggleSwitch
              checked={safety.selfCollisionEnabled}
              onChange={toggleSelfCollision}
              label="Toggle Self-Collision Detection"
            />
          </div>
        </div>
      </div>

      {/* Spawn Workpiece */}
      <div className="rounded-lg border border-slate-800/90 bg-slate-900/55 p-2.5 flex flex-col gap-2">
        <div className="flex items-center gap-1.5">
          <Plus className="h-3.5 w-3.5 text-sky-400" />
          <span className="text-[10px] font-semibold uppercase tracking-wider text-slate-400">
            Spawn Workpiece
          </span>
        </div>

        <div className="grid grid-cols-1 gap-1.5">
          {SPAWN_BUTTONS.map((btn) => (
            <button
              key={btn.kind}
              type="button"
              onClick={() => spawnWorkpiece(btn.kind)}
              className="flex items-center justify-between px-2 py-1.5 rounded-md bg-slate-950/80 hover:bg-slate-800/90 border border-slate-800 hover:border-slate-700 text-[11px] transition-colors"
            >
              <span className="flex items-center gap-1.5 font-medium text-slate-200">
                <Plus className="h-3 w-3 text-sky-400" />
                <span
                  className="inline-block h-2.5 w-2.5 rounded-sm border border-white/20"
                  style={{ backgroundColor: btn.swatch }}
                />
                <span>{btn.label}</span>
              </span>
              <span
                className={`px-1.5 py-0.5 rounded text-[9px] font-mono border ${
                  btn.ferrous
                    ? 'bg-sky-500/15 text-sky-300 border-sky-500/35'
                    : 'bg-slate-900 text-slate-400 border-slate-700/80'
                }`}
              >
                {btn.ferrous ? 'Ferrous' : 'Non-Ferrous'}
              </span>
            </button>
          ))}
        </div>
      </div>

      {/* Fixture Layout Reference */}
      <div className="rounded-lg border border-slate-800/90 bg-slate-900/55 p-2.5 flex flex-col gap-2">
        <div className="flex items-center gap-1.5">
          <MapPin className="h-3.5 w-3.5 text-sky-400" />
          <span className="text-[10px] font-semibold uppercase tracking-wider text-slate-400">
            Fixture Layout (mm)
          </span>
        </div>

        <div className="grid grid-cols-2 gap-1.5">
          {WORKCELL_FIXTURES.map((zone) => (
            <div
              key={zone.id}
              className="rounded bg-slate-950/80 border border-slate-800/80 p-1.5"
            >
              <div
                className={`text-[9.5px] font-semibold mb-1 ${
                  zone.id === 'pick' ? 'text-sky-400' : 'text-emerald-400'
                }`}
              >
                {zone.id === 'pick' ? 'Pick Tray' : 'Place Pallet'}
              </div>
              <div className="space-y-0.5 font-mono tabular-nums text-[9px] text-slate-400">
                {zone.slots.map((slot) => (
                  <div key={slot.id} className="flex items-center justify-between gap-1">
                    <span className="text-slate-300 font-semibold">{slot.id}</span>
                    <span>
                      {slot.position[0]},{slot.position[1]},{slot.position[2]}
                    </span>
                  </div>
                ))}
              </div>
            </div>
          ))}
        </div>
      </div>
    </div>
  );
};
