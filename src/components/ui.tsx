import React, { useEffect, useState } from 'react';

export interface ToastMessage {
  id: number;
  type: 'success' | 'error' | 'info';
  message: string;
}

/** Distinct color coding for J1–J6 across joint cards, tables, and trajectory charts. */
export const JOINT_COLORS = [
  '#38bdf8', // J1 - Sky
  '#34d399', // J2 - Emerald
  '#fbbf24', // J3 - Amber
  '#c084fc', // J4 - Purple
  '#fb7185', // J5 - Rose
  '#fb923c', // J6 - Orange
] as const;

interface NumericInputProps {
  value: number;
  onChange: (value: number) => void;
  min?: number;
  max?: number;
  step?: number;
  precision?: number;
  disabled?: boolean;
  className?: string;
  ariaLabel?: string;
  onCommit?: (value: number) => void;
}

/**
 * Controlled numeric input optimized for CAD telemetry editing:
 * - Preserves partial edits ("-", "-12.", "") while focused without snapping.
 * - Commits valid numeric values immediately and clamps/formats on blur or Enter.
 * - Always renders with monospace tabular numerals.
 */
export const NumericInput: React.FC<NumericInputProps> = ({
  value,
  onChange,
  min,
  max,
  step = 0.1,
  precision = 2,
  disabled = false,
  className = '',
  ariaLabel,
  onCommit,
}) => {
  const formatVal = (n: number) => {
    if (!Number.isFinite(n)) return '0';
    const fixed = n.toFixed(precision);
    return fixed === '-0.00' || fixed === '-0.0' || fixed === '-0'
      ? Number(0).toFixed(precision)
      : fixed;
  };

  const [focused, setFocused] = useState(false);
  const [draft, setDraft] = useState<string>(() => formatVal(value));

  useEffect(() => {
    if (!focused) {
      setDraft(formatVal(value));
    }
  }, [value, focused, precision]);

  const clampValue = (n: number) => {
    let v = n;
    if (min !== undefined) v = Math.max(min, v);
    if (max !== undefined) v = Math.min(max, v);
    return v;
  };

  const handleChange = (e: React.ChangeEvent<HTMLInputElement>) => {
    const raw = e.target.value;
    setDraft(raw);
    if (raw === '' || raw === '-' || raw === '.' || raw === '-.' || raw.endsWith('.')) {
      return;
    }
    const parsed = Number(raw);
    if (Number.isFinite(parsed)) {
      const next = clampValue(parsed);
      onChange(next);
    }
  };

  const commitDraft = () => {
    const parsed = Number(draft);
    if (draft.trim() !== '' && Number.isFinite(parsed)) {
      const next = clampValue(parsed);
      onChange(next);
      onCommit?.(next);
      setDraft(formatVal(next));
    } else {
      setDraft(formatVal(value));
    }
  };

  return (
    <input
      type="number"
      step={step}
      min={min}
      max={max}
      disabled={disabled}
      aria-label={ariaLabel}
      value={focused ? draft : formatVal(value)}
      onFocus={(e) => {
        setFocused(true);
        setDraft(formatVal(value));
        e.currentTarget.select();
      }}
      onBlur={() => {
        commitDraft();
        setFocused(false);
      }}
      onKeyDown={(e) => {
        if (e.key === 'Enter') {
          commitDraft();
          e.currentTarget.blur();
        } else if (e.key === 'Escape') {
          setDraft(formatVal(value));
          setFocused(false);
          e.currentTarget.blur();
        }
      }}
      onChange={handleChange}
      className={`font-mono tabular-nums bg-slate-950/90 border border-slate-800 rounded px-1.5 py-0.5 text-slate-100 focus:outline-none focus:border-sky-400/80 focus:ring-1 focus:ring-sky-400/30 disabled:opacity-45 transition-colors ${className}`}
    />
  );
};

interface ToggleSwitchProps {
  checked: boolean;
  onChange: (checked: boolean) => void;
  disabled?: boolean;
  label?: string;
}

export const ToggleSwitch: React.FC<ToggleSwitchProps> = ({
  checked,
  onChange,
  disabled = false,
  label,
}) => (
  <button
    type="button"
    role="switch"
    aria-checked={checked}
    aria-label={label}
    disabled={disabled}
    onClick={() => onChange(!checked)}
    className={`relative inline-flex h-4 w-7 shrink-0 items-center rounded-full border transition-colors focus:outline-none focus:ring-1 focus:ring-sky-400/50 disabled:opacity-40 disabled:cursor-not-allowed ${
      checked
        ? 'bg-sky-500/80 border-sky-400/80'
        : 'bg-slate-800/90 border-slate-700'
    }`}
  >
    <span
      className={`inline-block h-2.5 w-2.5 transform rounded-full bg-white shadow transition-transform ${
        checked ? 'translate-x-3.5' : 'translate-x-0.5'
      }`}
    />
  </button>
);

export function formatSigned(val: number, decimals = 2): string {
  if (!Number.isFinite(val)) return '0.00';
  const cleaned = Math.abs(val) < Math.pow(10, -decimals) * 0.5 ? 0 : val;
  return cleaned.toFixed(decimals);
}
