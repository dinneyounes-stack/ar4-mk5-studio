import { useCallback } from 'react';
import type { WorkspaceWorkerRequest, WorkspaceWorkerResponse } from '../kinematics/types';
import { useRobotStore } from '../store/useRobotStore';

/**
 * Module-level singleton controller managing the dedicated Workspace Web Worker.
 *
 * Ensures calling `useWorkspaceWorker()` across multiple UI components or
 * across panel/tab mount cycles never leaks duplicate Worker instances, while
 * guaranteeing clean cancellation and zero stale responses.
 */
let sharedWorker: Worker | null = null;
let isGenerating = false;
let activeRunToken = 0;

function terminateWorker(): void {
  if (sharedWorker !== null) {
    try {
      sharedWorker.terminate();
    } catch {
      // Ignore termination errors on already-closed workers
    }
    sharedWorker = null;
  }
  isGenerating = false;
}

function attachWorkerHandlers(worker: Worker, runToken: number): void {
  worker.onmessage = (event: MessageEvent<WorkspaceWorkerResponse>) => {
    if (worker !== sharedWorker || runToken !== activeRunToken) {
      return;
    }

    const msg = event.data;
    if (!msg || typeof msg !== 'object') {
      return;
    }

    const store = useRobotStore.getState();

    switch (msg.type) {
      case 'progress':
        store.setWorkspaceProgress(msg.percent);
        break;

      case 'complete':
        isGenerating = false;
        store.setWorkspaceData(msg.data);
        store.setOverlay('showWorkspace', true);
        break;

      case 'error':
        isGenerating = false;
        store.setWorkspaceError(msg.message);
        break;
    }
  };

  worker.onerror = (event: ErrorEvent) => {
    if (worker !== sharedWorker || runToken !== activeRunToken) {
      return;
    }
    terminateWorker();
    const message =
      event.message && event.message.trim().length > 0
        ? event.message
        : 'Workspace worker encountered an unexpected runtime error.';
    useRobotStore.getState().setWorkspaceError(message);
  };

  worker.onmessageerror = () => {
    if (worker !== sharedWorker || runToken !== activeRunToken) {
      return;
    }
    terminateWorker();
    useRobotStore.getState().setWorkspaceError('Failed to deserialize workspace worker payload.');
  };
}

function getOrCreateWorker(): Worker {
  if (sharedWorker !== null) {
    return sharedWorker;
  }
  sharedWorker = new Worker(new URL('./workspaceWorker.ts', import.meta.url), {
    type: 'module',
  });
  return sharedWorker;
}

function startWorkspaceGeneration(sampleCountOverride?: number): void {
  const store = useRobotStore.getState();

  if (typeof Worker === 'undefined') {
    store.setWorkspaceError('Web Workers are not supported in this browser environment.');
    return;
  }

  // Immediately interrupt any in-flight generation so stale progress/results cannot arrive
  if (isGenerating) {
    if (sharedWorker !== null) {
      try {
        const cancelReq: WorkspaceWorkerRequest = { type: 'cancel' };
        sharedWorker.postMessage(cancelReq);
      } catch {
        // Proceed to hard terminate
      }
    }
    terminateWorker();
  }

  const rawCount = sampleCountOverride ?? store.workspaceSampleCount;
  const sampleCount = Math.max(100, Math.floor(Number.isFinite(rawCount) ? rawCount : 15000));

  activeRunToken += 1;
  const runToken = activeRunToken;

  try {
    const worker = getOrCreateWorker();
    attachWorkerHandlers(worker, runToken);
    isGenerating = true;
    store.setWorkspaceGenerating(true, 0);

    const request: WorkspaceWorkerRequest = {
      type: 'generate',
      config: store.config,
      sampleCount,
    };
    worker.postMessage(request);
  } catch (err) {
    terminateWorker();
    store.setWorkspaceError(
      err instanceof Error ? err.message : 'Failed to launch workspace generator worker.'
    );
  }
}

function stopWorkspaceGeneration(): void {
  activeRunToken += 1;
  if (sharedWorker !== null) {
    try {
      const cancelReq: WorkspaceWorkerRequest = { type: 'cancel' };
      sharedWorker.postMessage(cancelReq);
    } catch {
      // Ignore postMessage failure before terminate
    }
    terminateWorker();
  } else {
    isGenerating = false;
  }

  useRobotStore.getState().setWorkspaceGenerating(false, 0);
}

/**
 * React hook exposing stable controls for the Monte Carlo Reachable Workspace Web Worker.
 */
export function useWorkspaceWorker(): {
  generateWorkspace: (sampleCountOverride?: number) => void;
  cancelWorkspace: () => void;
} {
  const generateWorkspace = useCallback((sampleCountOverride?: number) => {
    startWorkspaceGeneration(sampleCountOverride);
  }, []);

  const cancelWorkspace = useCallback(() => {
    stopWorkspaceGeneration();
  }, []);

  return {
    generateWorkspace,
    cancelWorkspace,
  };
}
