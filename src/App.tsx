import React, { useCallback, useEffect, useRef, useState } from 'react';
import { AlertCircle, AlertTriangle, CheckCircle2, Info, X } from 'lucide-react';
import { Viewport3D } from './scene';
import {
  LeftPanel,
  QuickGuideModal,
  RightPanel,
  TeleopHudPill,
  TopToolbar,
  TrajectoryBar,
  ViewportOverlayControls,
  type ToastMessage,
} from './components';
import { useRobotStore } from './store/useRobotStore';
import { detectKeyboardLayout, getSavedKeyboardLayout } from './utils/keyboardLayout';

export default function App() {
  const [toast, setToast] = useState<ToastMessage | null>(null);
  const toastTimerRef = useRef<number | null>(null);
  const toastSeqRef = useRef(1);

  const statusNotice = useRobotStore((s) => s.cycleStats.statusNotice);
  const clearStatusNotice = useRobotStore((s) => s.clearStatusNotice);
  const setKeyboardLayout = useRobotStore((s) => s.setKeyboardLayout);

  const showToast = useCallback((type: ToastMessage['type'], message: string) => {
    if (toastTimerRef.current !== null) {
      window.clearTimeout(toastTimerRef.current);
    }
    const id = toastSeqRef.current++;
    setToast({ id, type, message });
    toastTimerRef.current = window.setTimeout(() => {
      setToast((current) => (current?.id === id ? null : current));
      toastTimerRef.current = null;
    }, 3600);
  }, []);

  useEffect(() => {
    return () => {
      if (toastTimerRef.current !== null) {
        window.clearTimeout(toastTimerRef.current);
      }
    };
  }, []);

  // Auto-detect AZERTY vs QWERTY on startup if user hasn't manually overridden in localStorage
  useEffect(() => {
    if (getSavedKeyboardLayout() !== null) return;
    let active = true;
    detectKeyboardLayout().then((detected) => {
      if (active) {
        setKeyboardLayout(detected, false);
      }
    });
    return () => {
      active = false;
    };
  }, [setKeyboardLayout]);

  // Auto-fade store workcell/EOAT statusNotice after 5s
  useEffect(() => {
    if (!statusNotice) return;
    const timer = window.setTimeout(() => {
      clearStatusNotice();
    }, 5000);
    return () => window.clearTimeout(timer);
  }, [statusNotice, clearStatusNotice]);

  // Global keyboard shortcuts using physical e.code (seamless AZERTY & QWERTY support)
  useEffect(() => {
    const handleKeyDown = (e: KeyboardEvent) => {
      if (e.metaKey || e.ctrlKey || e.altKey) return;

      const target = e.target as HTMLElement | null;
      if (
        target &&
        (target.tagName === 'INPUT' ||
          target.tagName === 'TEXTAREA' ||
          target.tagName === 'SELECT' ||
          target.isContentEditable)
      ) {
        return;
      }

      const store = useRobotStore.getState();

      if (e.code === 'Space') {
        e.preventDefault();
        store.setPlaying(!store.isPlaying);
        return;
      }

      if (e.code === 'KeyT') {
        if (!e.repeat) {
          store.toggleTeleop();
        }
        return;
      }

      if (e.code === 'KeyF') {
        store.toggleOverlay('showFrames');
        return;
      }

      if (e.code === 'KeyR') {
        store.clearClickTarget();
        store.applyPreset('home');
        return;
      }

      // CRITICAL CONFLICT GUARD: Physical KeyW/KeyE belong exclusively to TeleopController when Teleop is ON
      if (store.teleopEnabled) {
        return;
      }

      if (e.code === 'KeyW') {
        store.setIkGizmoMode('translate');
        store.setShowIkGizmo(true);
      } else if (e.code === 'KeyE') {
        store.setIkGizmoMode('rotate');
        store.setShowIkGizmo(true);
      }
    };

    window.addEventListener('keydown', handleKeyDown);
    return () => window.removeEventListener('keydown', handleKeyDown);
  }, []);

  const noticeIsWarning =
    statusNotice !== null &&
    /cannot|skipping|unable|reject|non-ferrous|equip/i.test(statusNotice);

  return (
    <div className="relative h-screen w-screen overflow-hidden bg-[#0b0f17] text-slate-100">
      {/* Full-bleed 3D CAD & Kinematics Viewport */}
      <main className="absolute inset-0 z-0">
        <Viewport3D />
      </main>

      {/* Studio Chrome Overlays */}
      <TopToolbar onToast={showToast} />
      <ViewportOverlayControls />
      <LeftPanel />
      <RightPanel />
      <TrajectoryBar onToast={showToast} />
      <TeleopHudPill />
      <QuickGuideModal />

      {/* Floating Status Toast Stack (Import/Export Feedback & Workcell/EOAT Notices) */}
      {(toast || statusNotice) && (
        <div className="fixed top-14 left-1/2 -translate-x-1/2 z-50 flex flex-col items-center gap-1.5 max-w-[600px] px-3 pointer-events-none">
          {statusNotice && (
            <div
              role="status"
              aria-live="polite"
              className={`pointer-events-auto flex items-center gap-2 px-3 py-1.5 rounded-lg backdrop-blur-md border shadow-2xl text-[11.5px] font-medium ${
                noticeIsWarning
                  ? 'bg-amber-950/90 border-amber-500/55 text-amber-200'
                  : 'bg-slate-900/92 border-sky-500/45 text-sky-200'
              }`}
            >
              {noticeIsWarning ? (
                <AlertTriangle className="h-3.5 w-3.5 text-amber-400 shrink-0" />
              ) : (
                <Info className="h-3.5 w-3.5 text-sky-400 shrink-0" />
              )}
              <span>{statusNotice}</span>
              <button
                type="button"
                onClick={clearStatusNotice}
                aria-label="Dismiss notice"
                className="ml-1 text-slate-400 hover:text-white transition-colors shrink-0"
              >
                <X className="h-3 w-3" />
              </button>
            </div>
          )}

          {toast && (
            <div
              role="status"
              aria-live="polite"
              className={`pointer-events-auto flex items-center gap-2 px-3 py-1.5 rounded-lg backdrop-blur-md border shadow-2xl text-[11.5px] font-medium ${
                toast.type === 'success'
                  ? 'bg-emerald-950/90 border-emerald-500/50 text-emerald-200'
                  : toast.type === 'error'
                    ? 'bg-rose-950/90 border-rose-500/50 text-rose-200'
                    : 'bg-slate-900/90 border-sky-500/45 text-sky-200'
              }`}
            >
              {toast.type === 'success' && (
                <CheckCircle2 className="h-3.5 w-3.5 text-emerald-400 shrink-0" />
              )}
              {toast.type === 'error' && (
                <AlertCircle className="h-3.5 w-3.5 text-rose-400 shrink-0" />
              )}
              {toast.type === 'info' && <Info className="h-3.5 w-3.5 text-sky-400 shrink-0" />}
              <span>{toast.message}</span>
              <button
                type="button"
                onClick={() => setToast(null)}
                aria-label="Dismiss notification"
                className="ml-1 text-slate-400 hover:text-white transition-colors shrink-0"
              >
                <X className="h-3 w-3" />
              </button>
            </div>
          )}
        </div>
      )}
    </div>
  );
}
