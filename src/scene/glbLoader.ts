import { useSyncExternalStore } from 'react';
import * as THREE from 'three';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';
import { MeshoptDecoder } from 'three/examples/jsm/libs/meshopt_decoder.module.js';
import type { CadMaterialRole } from './ar4CadManifest';
import { AR4_GLB_BUNDLES, SG1_GLB_BUNDLE } from './glbManifest';

/**
 * Resolves a static asset path relative to `import.meta.env.BASE_URL` so builds
 * work identically on root domains (Vercel) and subpaths (GitHub Pages `/repo/`).
 */
export function resolveAssetUrl(relPath: string): string {
  const base = import.meta.env.BASE_URL || './';
  const normalizedBase = base.endsWith('/') ? base : `${base}/`;
  return `${normalizedBase}${relPath.replace(/^\/+/, '')}`;
}

export interface ExtractedGlbPrimitive {
  readonly key: string;
  readonly name: string;
  readonly materialRole: CadMaterialRole | null;
  readonly geometry: THREE.BufferGeometry;
  readonly matrix: THREE.Matrix4;
  readonly defaultMaterial: THREE.Material | null;
}

export interface GlbLoadProgress {
  readonly loadedFiles: number;
  readonly totalFiles: number;
  readonly percent: number;
  readonly done: boolean;
}

// Shared GLTFLoader configured with Three.js's bundled offline MeshoptDecoder
const gltfLoader = new GLTFLoader();
gltfLoader.setMeshoptDecoder(MeshoptDecoder);

const bundleCache = new Map<string, ExtractedGlbPrimitive[]>();
const promiseCache = new Map<string, Promise<ExtractedGlbPrimitive[]>>();

const ALL_BUNDLES = [
  ...AR4_GLB_BUNDLES.map((b) => ({ path: b.path, sizeBytes: b.sizeBytes })),
  { path: SG1_GLB_BUNDLE.path, sizeBytes: SG1_GLB_BUNDLE.sizeBytes },
];

const TOTAL_FILES = ALL_BUNDLES.length;
const TOTAL_BYTES = Math.max(
  1,
  ALL_BUNDLES.reduce((sum, b) => sum + b.sizeBytes, 0)
);

const bytesPerPath = new Map<string, number>();
const completedPaths = new Set<string>();
const listeners = new Set<() => void>();

let progressSnapshot: GlbLoadProgress = {
  loadedFiles: 0,
  totalFiles: TOTAL_FILES,
  percent: 0,
  done: false,
};

function emitProgress(): void {
  let loadedBytes = 0;
  for (const v of bytesPerPath.values()) loadedBytes += v;
  const loadedFiles = completedPaths.size;
  const done = loadedFiles >= TOTAL_FILES;
  const percent = done ? 100 : Math.min(99, Math.round((loadedBytes / TOTAL_BYTES) * 100));

  if (
    progressSnapshot.loadedFiles === loadedFiles &&
    progressSnapshot.percent === percent &&
    progressSnapshot.done === done
  ) {
    return;
  }

  progressSnapshot = {
    loadedFiles,
    totalFiles: TOTAL_FILES,
    percent,
    done,
  };
  for (const fn of listeners) fn();
}

function subscribeProgress(cb: () => void): () => void {
  listeners.add(cb);
  return () => {
    listeners.delete(cb);
  };
}

function getProgressSnapshot(): GlbLoadProgress {
  return progressSnapshot;
}

export function useGlbLoadProgress(): GlbLoadProgress {
  return useSyncExternalStore(subscribeProgress, getProgressSnapshot, getProgressSnapshot);
}

const VALID_ROLES = new Set<CadMaterialRole>([
  'aluminum',
  'darkMetal',
  'motor',
  'pulley',
  'bearing',
  'accent',
  'polymer',
]);

function parseRoleFromName(name: string): CadMaterialRole | null {
  if (!name.startsWith('role:')) return null;
  const candidate = name.slice(5) as CadMaterialRole;
  return VALID_ROLES.has(candidate) ? candidate : null;
}

export function loadGlbBundle(relPath: string, expectedBytes = 0): Promise<ExtractedGlbPrimitive[]> {
  const cached = bundleCache.get(relPath);
  if (cached) return Promise.resolve(cached);

  const pending = promiseCache.get(relPath);
  if (pending) return pending;

  const url = resolveAssetUrl(relPath);
  const p = new Promise<ExtractedGlbPrimitive[]>((resolve) => {
    gltfLoader.load(
      url,
      (gltf) => {
        gltf.scene.updateMatrixWorld(true);
        const primitives: ExtractedGlbPrimitive[] = [];
        let idx = 0;

        gltf.scene.traverse((obj) => {
          if (obj instanceof THREE.Mesh && obj.geometry) {
            const name = obj.name || obj.parent?.name || `prim_${idx}`;
            const role =
              parseRoleFromName(name) ??
              (obj.parent?.name ? parseRoleFromName(obj.parent.name) : null);

            obj.geometry.computeBoundingBox();
            obj.geometry.computeBoundingSphere();

            const defaultMat = Array.isArray(obj.material)
              ? obj.material[0] ?? null
              : obj.material ?? null;

            primitives.push({
              key: `${relPath}#${idx++}`,
              name,
              materialRole: role,
              geometry: obj.geometry,
              matrix: obj.matrixWorld.clone(),
              defaultMaterial: defaultMat,
            });
          }
        });

        bundleCache.set(relPath, primitives);
        if (expectedBytes > 0) bytesPerPath.set(relPath, expectedBytes);
        completedPaths.add(relPath);
        emitProgress();
        resolve(primitives);
      },
      (evt) => {
        if (evt.loaded > 0) {
          const clamped = expectedBytes > 0 ? Math.min(evt.loaded, expectedBytes) : evt.loaded;
          bytesPerPath.set(relPath, clamped);
          emitProgress();
        }
      },
      (err) => {
        console.warn(`[glbLoader] Failed to load GLB "${url}":`, err);
        bundleCache.set(relPath, []);
        if (expectedBytes > 0) bytesPerPath.set(relPath, expectedBytes);
        completedPaths.add(relPath);
        emitProgress();
        resolve([]);
      }
    );
  });

  promiseCache.set(relPath, p);
  return p;
}

export function getCachedGlbBundle(relPath: string): ExtractedGlbPrimitive[] | undefined {
  return bundleCache.get(relPath);
}

let armBundleStatus: 'idle' | 'pending' | 'resolved' = 'idle';
let armBundlePromise: Promise<void> | null = null;

export function ensureArmGlbBundlesLoaded(): void {
  if (armBundleStatus === 'resolved') return;

  if (AR4_GLB_BUNDLES.every((b) => bundleCache.has(b.path))) {
    armBundleStatus = 'resolved';
    return;
  }

  if (!armBundlePromise) {
    armBundleStatus = 'pending';
    // Also kick off SG1 gripper body preload in parallel so total progress reaches 100% cleanly
    void loadGlbBundle(SG1_GLB_BUNDLE.path, SG1_GLB_BUNDLE.sizeBytes);
    armBundlePromise = Promise.all(
      AR4_GLB_BUNDLES.map((b) => loadGlbBundle(b.path, b.sizeBytes))
    ).then(() => {
      armBundleStatus = 'resolved';
    });
  }

  throw armBundlePromise;
}

let sg1Status: 'idle' | 'pending' | 'resolved' = 'idle';
let sg1Promise: Promise<void> | null = null;

export function ensureSg1GlbLoaded(): void {
  if (sg1Status === 'resolved') return;
  if (bundleCache.has(SG1_GLB_BUNDLE.path)) {
    sg1Status = 'resolved';
    return;
  }
  if (!sg1Promise) {
    sg1Status = 'pending';
    sg1Promise = loadGlbBundle(SG1_GLB_BUNDLE.path, SG1_GLB_BUNDLE.sizeBytes).then(() => {
      sg1Status = 'resolved';
    });
  }
  throw sg1Promise;
}
