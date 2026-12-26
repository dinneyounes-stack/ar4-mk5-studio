import type { KeyboardLayout } from '../kinematics';

const STORAGE_KEY = 'ar4_studio_keyboard_layout';

export interface KeyboardKeyLabels {
  layout: KeyboardLayout;
  forward: string;
  back: string;
  left: string;
  right: string;
  rollMinus: string;
  rollPlus: string;
  moveSummary: string;
  rollSummary: string;
  gizmoTranslate: string;
  gizmoRotate: string;
}

const KEY_LABELS: Record<KeyboardLayout, KeyboardKeyLabels> = {
  qwerty: {
    layout: 'qwerty',
    forward: 'W',
    back: 'S',
    left: 'A',
    right: 'D',
    rollMinus: 'Q',
    rollPlus: 'E',
    moveSummary: 'WASD',
    rollSummary: 'Q/E',
    gizmoTranslate: 'W',
    gizmoRotate: 'E',
  },
  azerty: {
    layout: 'azerty',
    forward: 'Z',
    back: 'S',
    left: 'Q',
    right: 'D',
    rollMinus: 'A',
    rollPlus: 'E',
    moveSummary: 'ZQSD',
    rollSummary: 'A/E',
    gizmoTranslate: 'Z',
    gizmoRotate: 'E',
  },
};

export function getKeyLabels(layout: KeyboardLayout): KeyboardKeyLabels {
  return KEY_LABELS[layout];
}

export function getSavedKeyboardLayout(): KeyboardLayout | null {
  if (typeof window === 'undefined') return null;
  try {
    const raw = window.localStorage.getItem(STORAGE_KEY);
    if (raw === 'azerty' || raw === 'qwerty') return raw;
  } catch {
    // Ignore storage access errors in restricted contexts
  }
  return null;
}

export function saveKeyboardLayout(layout: KeyboardLayout): void {
  if (typeof window === 'undefined') return;
  try {
    window.localStorage.setItem(STORAGE_KEY, layout);
  } catch {
    // Ignore storage access errors
  }
}

interface NavigatorKeyboardLike {
  getLayoutMap?: () => Promise<Map<string, string>>;
}

/**
 * Auto-detects AZERTY vs QWERTY using the Keyboard API (`navigator.keyboard.getLayoutMap()`),
 * inspecting the characters mapped to physical `KeyW` and `KeyA` (e.g. `'z'` / `'q'` -> AZERTY).
 * Falls back cleanly to `'qwerty'` when the API is unavailable.
 */
export async function detectKeyboardLayout(): Promise<KeyboardLayout> {
  if (typeof navigator === 'undefined') return 'qwerty';
  const kb = (navigator as Navigator & { keyboard?: NavigatorKeyboardLike }).keyboard;
  if (!kb?.getLayoutMap) return 'qwerty';

  try {
    const map = await kb.getLayoutMap();
    const keyW = map.get('KeyW')?.toLowerCase();
    const keyA = map.get('KeyA')?.toLowerCase();
    if (keyW === 'z' || keyA === 'q') {
      return 'azerty';
    }
  } catch {
    // Permission denied or cross-origin restriction -> fallback to QWERTY
  }
  return 'qwerty';
}
