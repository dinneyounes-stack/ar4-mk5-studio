import React, { useEffect, useRef } from 'react';
import { useFrame } from '@react-three/fiber';
import {
  TELEOP_DEFAULTS,
  eulerZYXToQuaternion,
  getSafeFloorTargetZ,
  quaternionToEulerZYX,
  slerpQuaternion,
  solveIK,
  type Vec3,
} from '../kinematics';
import { useRobotStore } from '../store/useRobotStore';

const DEG2RAD = Math.PI / 180;
const RAD2DEG = 180 / Math.PI;

const CANONICAL_KEY_ORDER: ReadonlyArray<{ codes: readonly string[]; label: string }> = [
  { codes: ['KeyW'], label: 'W' },
  { codes: ['KeyS'], label: 'S' },
  { codes: ['KeyA'], label: 'A' },
  { codes: ['KeyD'], label: 'D' },
  { codes: ['ArrowUp'], label: '↑' },
  { codes: ['ArrowDown'], label: '↓' },
  { codes: ['KeyQ'], label: 'Q' },
  { codes: ['KeyE'], label: 'E' },
  { codes: ['ArrowLeft'], label: '←' },
  { codes: ['ArrowRight'], label: '→' },
  { codes: ['ShiftLeft', 'ShiftRight'], label: 'Shift' },
];

const TRACKED_CODES = new Set<string>(CANONICAL_KEY_ORDER.flatMap((entry) => entry.codes));
const ARROW_CODES = new Set<string>(['ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight']);

const DIGIT_CODE_TO_JOINT: Record<string, number> = {
  Digit1: 1,
  Digit2: 2,
  Digit3: 3,
  Digit4: 4,
  Digit5: 5,
  Digit6: 6,
  Numpad1: 1,
  Numpad2: 2,
  Numpad3: 3,
  Numpad4: 4,
  Numpad5: 5,
  Numpad6: 6,
};

function isEditableTarget(target: EventTarget | null): boolean {
  if (!(target instanceof HTMLElement)) return false;
  const tag = target.tagName;
  if (tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT') return true;
  if (target.isContentEditable) return true;
  return false;
}

function buildActiveKeyLabels(pressed: Set<string>): string[] {
  const labels: string[] = [];
  for (const entry of CANONICAL_KEY_ORDER) {
    if (entry.codes.some((c) => pressed.has(c))) {
      labels.push(entry.label);
    }
  }
  return labels;
}

/**
 * Headless R3F Live Teleop / Teach Pendant Controller mounted inside `<Canvas>`.
 * Drives 60 FPS keyboard Cartesian jog (W/S/A/D/↑/↓ + Q/E roll), single-joint jog
 * (1–6 + ←/→), one-shot Grip/Release (G/X), Shift 25% precision scaling, and smooth
 * Alt/Option+Click cursor approach interpolation.
 */
export const TeleopController: React.FC = () => {
  const teleopEnabled = useRobotStore((s) => s.teleopEnabled);

  const pressedRef = useRef<Set<string>>(new Set());
  const stallFramesRef = useRef(0);
  const lastClickTimestampRef = useRef<number | null>(null);

  useEffect(() => {
    const clearAllPressed = () => {
      pressedRef.current.clear();
      stallFramesRef.current = 0;
      const store = useRobotStore.getState();
      if (store.activeKeys.length > 0) {
        store.setActiveKeys([]);
      }
      if (store.teleopPrecision) {
        store.setTeleopPrecision(false);
      }
    };

    if (!teleopEnabled) {
      clearAllPressed();
      return;
    }

    const syncStoreKeys = (shiftHint?: boolean) => {
      const pressed = pressedRef.current;
      const shiftHeld =
        pressed.has('ShiftLeft') || pressed.has('ShiftRight') || Boolean(shiftHint);
      const labels = buildActiveKeyLabels(pressed);
      if (shiftHeld && !labels.includes('Shift')) {
        labels.push('Shift');
      }
      const store = useRobotStore.getState();
      store.setActiveKeys(labels);
      store.setTeleopPrecision(shiftHeld);
    };

    const handleKeyDown = (e: KeyboardEvent) => {
      if (isEditableTarget(e.target)) return;
      if (e.metaKey || e.ctrlKey) return;

      const code = e.code;

      if (ARROW_CODES.has(code)) {
        e.preventDefault();
      }

      // One-shot Teleop commands (non-repeating)
      if (!e.repeat) {
        if (code === 'KeyG') {
          useRobotStore.getState().teleopGrip();
          return;
        }
        if (code === 'KeyX') {
          useRobotStore.getState().teleopRelease();
          return;
        }
        const jointNum = DIGIT_CODE_TO_JOINT[code];
        if (jointNum !== undefined) {
          useRobotStore.getState().setSelectedJogJoint(jointNum);
          return;
        }
      }

      if (TRACKED_CODES.has(code)) {
        if (!pressedRef.current.has(code)) {
          pressedRef.current.add(code);
          syncStoreKeys(e.shiftKey);
        } else if (e.shiftKey && !useRobotStore.getState().teleopPrecision) {
          syncStoreKeys(true);
        }
      }
    };

    const handleKeyUp = (e: KeyboardEvent) => {
      const code = e.code;
      let changed = false;
      if (pressedRef.current.has(code)) {
        pressedRef.current.delete(code);
        changed = true;
      }
      if (!e.shiftKey && (pressedRef.current.has('ShiftLeft') || pressedRef.current.has('ShiftRight'))) {
        pressedRef.current.delete('ShiftLeft');
        pressedRef.current.delete('ShiftRight');
        changed = true;
      }
      if (changed) {
        syncStoreKeys(e.shiftKey);
      }
    };

    const handleVisibilityChange = () => {
      if (document.hidden) {
        clearAllPressed();
      }
    };

    window.addEventListener('keydown', handleKeyDown);
    window.addEventListener('keyup', handleKeyUp);
    window.addEventListener('blur', clearAllPressed);
    document.addEventListener('visibilitychange', handleVisibilityChange);

    return () => {
      window.removeEventListener('keydown', handleKeyDown);
      window.removeEventListener('keyup', handleKeyUp);
      window.removeEventListener('blur', clearAllPressed);
      document.removeEventListener('visibilitychange', handleVisibilityChange);
      clearAllPressed();
    };
  }, [teleopEnabled]);

  useFrame((_, rawDelta) => {
    const state = useRobotStore.getState();
    if (!state.teleopEnabled) return;

    const dt = Math.min(Math.max(rawDelta, 0), 0.05);
    if (dt <= 0) return;

    const pressed = pressedRef.current;
    const shiftHeld =
      pressed.has('ShiftLeft') || pressed.has('ShiftRight') || state.teleopPrecision;
    const speedScale = state.teleopSpeed * (shiftHeld ? TELEOP_DEFAULTS.precisionScale : 1.0);

    // 1. Cartesian XYZ + Tool-Z Roll Jog
    let dx = (pressed.has('KeyW') ? 1 : 0) - (pressed.has('KeyS') ? 1 : 0);
    let dy = (pressed.has('KeyA') ? 1 : 0) - (pressed.has('KeyD') ? 1 : 0);
    let dz = (pressed.has('ArrowUp') ? 1 : 0) - (pressed.has('ArrowDown') ? 1 : 0);
    const dRoll = (pressed.has('KeyE') ? 1 : 0) - (pressed.has('KeyQ') ? 1 : 0);

    const linMag = Math.hypot(dx, dy, dz);
    if (linMag > 1) {
      dx /= linMag;
      dy /= linMag;
      dz /= linMag;
    }

    const hasCartesianInput = linMag > 0 || dRoll !== 0;
    if (hasCartesianInput) {
      if (state.clickTarget) {
        state.clearClickTarget();
      }
      stallFramesRef.current = 0;

      const linStep = TELEOP_DEFAULTS.linearSpeedMmPerSec * speedScale * dt;
      const rollStep = TELEOP_DEFAULTS.rollSpeedDegPerSec * speedScale * dt;
      state.applyTeleopCartesianStep(
        [dx * linStep, dy * linStep, dz * linStep],
        dRoll * rollStep
      );
      return;
    }

    // 2. Selected Joint-by-Joint Jog (1–6 + ←/→)
    const dj = (pressed.has('ArrowRight') ? 1 : 0) - (pressed.has('ArrowLeft') ? 1 : 0);
    if (dj !== 0) {
      if (state.clickTarget) {
        state.clearClickTarget();
      }
      stallFramesRef.current = 0;

      const jointStep = dj * TELEOP_DEFAULTS.jointSpeedDegPerSec * speedScale * dt;
      state.applyTeleopJointStep(state.selectedJogJoint - 1, jointStep);
      return;
    }

    // 3. Smooth Alt/Option + Click Cursor Approach Interpolation
    const clickTarget = state.clickTarget;
    if (!clickTarget) {
      stallFramesRef.current = 0;
      lastClickTimestampRef.current = null;
      return;
    }

    if (lastClickTimestampRef.current !== clickTarget.createdAtMs) {
      lastClickTimestampRef.current = clickTarget.createdAtMs;
      stallFramesRef.current = 0;
    }

    const curPos = state.fk.position;
    const targetPos = clickTarget.targetTcpPos;
    const vx = targetPos[0] - curPos[0];
    const vy = targetPos[1] - curPos[1];
    const vz = targetPos[2] - curPos[2];
    const dist = Math.hypot(vx, vy, vz);

    if (dist <= 1.2) {
      stallFramesRef.current = 0;
      state.clearClickTarget();
      return;
    }

    const stepMm = TELEOP_DEFAULTS.clickApproachSpeedMmPerSec * speedScale * dt;
    const frac = Math.min(1, stepMm / dist);

    const held = state.workpieces.find((w) => w.attachedToTcp) ?? null;
    let nextZ = curPos[2] + vz * frac;
    if (state.safety.floorLimitEnabled) {
      const minSafeZ = getSafeFloorTargetZ(state.eoatType, state.safety, held);
      if (nextZ < minSafeZ) {
        nextZ = minSafeZ;
      }
    }

    const nextPos: Vec3 = [curPos[0] + vx * frac, curPos[1] + vy * frac, nextZ];

    // Gently SLERP orientation toward straight-down -Z while preserving current horizontal yaw so J6 doesn't spin wildly
    const tcpMat = state.fk.tcpTransform;
    const projX = tcpMat[0];
    const projY = tcpMat[4];
    const yawDeg = Math.hypot(projX, projY) > 0.15 ? Math.atan2(projY, projX) * RAD2DEG : 180;
    const downQuat = eulerZYXToQuaternion({ rz: yawDeg, ry: 0, rx: 180 });
    const rotAlpha = Math.min(1, Math.max(frac, dt * 4.5));
    const nextQuat = slerpQuaternion(state.fk.quaternion, downQuat, rotAlpha);
    const nextEuler = quaternionToEulerZYX(nextQuat);

    const ik = solveIK(
      {
        position: nextPos,
        eulerZYX: nextEuler,
        quaternion: nextQuat,
      },
      state.joints,
      state.config,
      {
        maxIterations: 60,
        posTolMm: 0.15,
        rotTolRad: 0.25 * DEG2RAD,
        dampingBase: 0.015,
        dampingMax: 1.5,
        randomRestarts: 0,
        safety: state.safety,
        eoatType: state.eoatType,
        heldObjectHalfHeightMm: held ? held.heightMm * 0.5 : undefined,
      }
    );

    if (ik.converged || ik.positionErrorMm < dist) {
      state.setJoints(ik.joints, true);
    }

    const afterPos = useRobotStore.getState().fk.position;
    const afterDist = Math.hypot(
      targetPos[0] - afterPos[0],
      targetPos[1] - afterPos[1],
      targetPos[2] - afterPos[2]
    );

    if (afterDist <= 1.2) {
      stallFramesRef.current = 0;
      useRobotStore.getState().clearClickTarget();
    } else if (afterDist >= dist - 0.15) {
      stallFramesRef.current += 1;
      if (stallFramesRef.current > 8) {
        stallFramesRef.current = 0;
        useRobotStore.getState().clearClickTarget();
      }
    } else {
      stallFramesRef.current = 0;
    }
  });

  return null;
};
