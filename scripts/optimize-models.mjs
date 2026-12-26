#!/usr/bin/env node
/**
 * AR4-MK5 CAD Mesh Optimization Pipeline (STL -> Compressed GLB)
 *
 * Converts all 56 raw runtime .STL meshes (52 arm/COTS + 4 AR4-SG1 gripper body STLs)
 * into 15 per-link/role-grouped, creased-normal, welded, quantized, Meshopt-compressed
 * `.glb` bundles inside `public/models-glb/`, and generates `src/scene/glbManifest.ts`.
 *
 * Preserves:
 * - Exact verified 0.000000 mm rigid-body link transforms (baked at float64 precision)
 * - Separate Structural vs. COTS `.glb` bundles per link (so `COTS` toggle stays instant)
 * - Separate primitives per `materialRole` (for crisp PBR materials & singularity highlighting)
 */

import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import * as THREE from 'three';
import { STLLoader } from 'three/examples/jsm/loaders/STLLoader.js';
import { toCreasedNormals } from 'three/examples/jsm/utils/BufferGeometryUtils.js';
import { Document, NodeIO } from '@gltf-transform/core';
import { EXTMeshoptCompression, KHRMeshQuantization } from '@gltf-transform/extensions';
import { weld, quantize, meshopt } from '@gltf-transform/functions';
import { MeshoptEncoder } from 'meshoptimizer';

const __filename = fileURLToPath(import.meta.url);
const __dirname = path.dirname(__filename);
const ROOT = path.resolve(__dirname, '..');
const PUBLIC_DIR = path.join(ROOT, 'public');
const STL_DIR = path.join(PUBLIC_DIR, 'models');
const GLB_DIR = path.join(PUBLIC_DIR, 'models-glb');

const ROLE_MATERIAL_SPECS = {
  aluminum: { color: '#c8cdd4', metalness: 0.76, roughness: 0.30 },
  darkMetal: { color: '#3b4758', metalness: 0.68, roughness: 0.38 },
  motor: { color: '#1b2029', metalness: 0.32, roughness: 0.62 },
  pulley: { color: '#d4a017', metalness: 0.82, roughness: 0.28 },
  bearing: { color: '#9fb0c4', metalness: 0.90, roughness: 0.20 },
  accent: { color: '#e06d53', metalness: 0.55, roughness: 0.35 },
  polymer: { color: '#1e2736', metalness: 0.12, roughness: 0.74 },
};

function parseExportedConst(filePath, constName) {
  const src = fs.readFileSync(filePath, 'utf8');
  const startRe = new RegExp(`export const ${constName}[^=]*=\\s*`);
  const m = startRe.exec(src);
  if (!m) throw new Error(`Could not find export const ${constName} in ${filePath}`);
  const startIdx = m.index + m[0].length;
  const openChar = src[startIdx];
  const closeChar = openChar === '[' ? ']' : '}';
  let depth = 0;
  let inStr = false;
  let strChar = '';
  let endIdx = -1;
  for (let i = startIdx; i < src.length; i++) {
    const ch = src[i];
    if (inStr) {
      if (ch === '\\') {
        i++;
      } else if (ch === strChar) {
        inStr = false;
      }
      continue;
    }
    if (ch === "'" || ch === '"' || ch === '`') {
      inStr = true;
      strChar = ch;
      continue;
    }
    if (ch === openChar) depth++;
    else if (ch === closeChar) {
      depth--;
      if (depth === 0) {
        endIdx = i + 1;
        break;
      }
    }
  }
  if (endIdx < 0) throw new Error(`Unclosed literal for ${constName} in ${filePath}`);
  const expr = src.slice(startIdx, endIdx);
  return new Function(`return (${expr});`)();
}

function hexToLinearRgba(hex) {
  const c = new THREE.Color(hex);
  return [c.r, c.g, c.b, 1.0];
}

function loadAndTransformStl(stlUrl, rowMajorMat4) {
  const rel = stlUrl.replace(/^\/+/, '');
  const fullPath = path.join(PUBLIC_DIR, rel);
  const buf = fs.readFileSync(fullPath);
  const ab = buf.buffer.slice(buf.byteOffset, buf.byteOffset + buf.byteLength);

  const loader = new STLLoader();
  let geom = loader.parse(ab);

  // Apply exact row-major 4x4 transform into parent DH link frame (mm)
  const mat = new THREE.Matrix4().set(
    rowMajorMat4[0], rowMajorMat4[1], rowMajorMat4[2], rowMajorMat4[3],
    rowMajorMat4[4], rowMajorMat4[5], rowMajorMat4[6], rowMajorMat4[7],
    rowMajorMat4[8], rowMajorMat4[9], rowMajorMat4[10], rowMajorMat4[11],
    rowMajorMat4[12], rowMajorMat4[13], rowMajorMat4[14], rowMajorMat4[15]
  );
  geom.applyMatrix4(mat);

  // Precompute creased normals (~35 deg threshold) so CNC edges stay razor-sharp & fillets smooth
  const posCount = geom.attributes.position?.count ?? 0;
  if (posCount > 0 && posCount <= 150000) {
    const creased = toCreasedNormals(geom, Math.PI / 5.2);
    if (creased && creased.attributes.position) {
      geom = creased;
    } else {
      geom.computeVertexNormals();
    }
  } else {
    geom.computeVertexNormals();
  }

  // Ensure non-indexed Float32 positions & normals
  if (geom.index) {
    geom = geom.toNonIndexed();
  }
  const pos = new Float32Array(geom.attributes.position.array);
  const norm = new Float32Array(geom.attributes.normal.array);

  // Compute exact bounding box in link frame for post-compression precision check
  const min = [Infinity, Infinity, Infinity];
  const max = [-Infinity, -Infinity, -Infinity];
  for (let i = 0; i < pos.length; i += 3) {
    for (let k = 0; k < 3; k++) {
      const v = pos[i + k];
      if (v < min[k]) min[k] = v;
      if (v > max[k]) max[k] = v;
    }
  }

  return { pos, norm, min, max, triCount: pos.length / 9 };
}

function mergeBuffers(chunks) {
  let totalLen = 0;
  for (const c of chunks) totalLen += c.length;
  const out = new Float32Array(totalLen);
  let offset = 0;
  for (const c of chunks) {
    out.set(c, offset);
    offset += c.length;
  }
  return out;
}

async function buildCompressedGlb(io, bundleName, primitiveGroups) {
  const doc = new Document();
  const buffer = doc.createBuffer(bundleName);
  const scene = doc.createScene(bundleName);

  const expectedMin = [Infinity, Infinity, Infinity];
  const expectedMax = [-Infinity, -Infinity, -Infinity];
  let totalTris = 0;

  for (const group of primitiveGroups) {
    const pos = mergeBuffers(group.positions);
    const norm = mergeBuffers(group.normals);
    totalTris += pos.length / 9;

    for (let k = 0; k < 3; k++) {
      expectedMin[k] = Math.min(expectedMin[k], group.min[k]);
      expectedMax[k] = Math.max(expectedMax[k], group.max[k]);
    }

    const posAcc = doc.createAccessor(`${group.name}_pos`)
      .setType('VEC3')
      .setArray(pos)
      .setBuffer(buffer);
    const normAcc = doc.createAccessor(`${group.name}_norm`)
      .setType('VEC3')
      .setArray(norm)
      .setBuffer(buffer);

    const mat = doc.createMaterial(group.name)
      .setBaseColorFactor(hexToLinearRgba(group.material.color))
      .setMetallicFactor(group.material.metalness)
      .setRoughnessFactor(group.material.roughness);

    const prim = doc.createPrimitive()
      .setAttribute('POSITION', posAcc)
      .setAttribute('NORMAL', normAcc)
      .setMaterial(mat);

    const mesh = doc.createMesh(group.name).addPrimitive(prim);
    const node = doc.createNode(group.name).setMesh(mesh);
    scene.addChild(node);
  }

  // Deduplicate identical (position, normal) vertices, quantize to 14-bit pos / 10-bit norm,
  // and compress buffers with EXT_meshopt_compression
  await doc.transform(
    weld({ tolerance: 1e-4 }),
    quantize({
      quantizePosition: 14,
      quantizeNormal: 10,
      normalizePosition: true,
    }),
    meshopt({
      encoder: MeshoptEncoder,
      level: 'high',
    })
  );

  const outPath = path.join(GLB_DIR, `${bundleName}.glb`);
  await io.write(outPath, doc);

  // Verify post-compression bounding box precision (accounting for normalized quantized accessors)
  const actualMin = [Infinity, Infinity, Infinity];
  const actualMax = [-Infinity, -Infinity, -Infinity];
  for (const node of doc.getRoot().listNodes()) {
    const t = node.getTranslation();
    const s = node.getScale();
    const mesh = node.getMesh();
    if (!mesh) continue;
    for (const prim of mesh.listPrimitives()) {
      const pAcc = prim.getAttribute('POSITION');
      if (!pAcc) continue;
      const pMin = pAcc.getMinNormalized([]);
      const pMax = pAcc.getMaxNormalized([]);
      for (let k = 0; k < 3; k++) {
        actualMin[k] = Math.min(actualMin[k], pMin[k] * s[k] + t[k]);
        actualMax[k] = Math.max(actualMax[k], pMax[k] * s[k] + t[k]);
      }
    }
  }

  let maxBboxErrMm = 0;
  for (let k = 0; k < 3; k++) {
    maxBboxErrMm = Math.max(
      maxBboxErrMm,
      Math.abs(actualMin[k] - expectedMin[k]),
      Math.abs(actualMax[k] - expectedMax[k])
    );
  }

  const sizeBytes = fs.statSync(outPath).size;
  return {
    name: bundleName,
    relPath: `models-glb/${bundleName}.glb`,
    sizeBytes,
    totalTris,
    maxBboxErrMm,
  };
}

async function main() {
  await MeshoptEncoder.ready;

  fs.rmSync(GLB_DIR, { recursive: true, force: true });
  fs.mkdirSync(GLB_DIR, { recursive: true });

  const io = new NodeIO()
    .registerExtensions([KHRMeshQuantization, EXTMeshoptCompression])
    .registerDependencies({ 'meshopt.encoder': MeshoptEncoder });

  const armManifest = parseExportedConst(
    path.join(ROOT, 'src/scene/ar4CadManifest.ts'),
    'AR4_CAD_MANIFEST'
  );
  const sg1Manifest = parseExportedConst(
    path.join(ROOT, 'src/scene/eoatManifest.ts'),
    'SG1_GRIPPER_MANIFEST'
  );

  // Measure BEFORE (all raw .stl files inside public/models/)
  const rawStlFiles = fs.readdirSync(STL_DIR).filter((f) => f.toLowerCase().endsWith('.stl'));
  const rawTotalBytes = rawStlFiles.reduce(
    (sum, f) => sum + fs.statSync(path.join(STL_DIR, f)).size,
    0
  );

  const armBundles = [];
  let worstErrMm = 0;

  // Group arm entries by (linkIndex, isCots) -> sub-grouped by materialRole
  for (let linkIndex = 0; linkIndex <= 6; linkIndex++) {
    for (const isCots of [false, true]) {
      const entries = armManifest.filter(
        (e) => e.linkIndex === linkIndex && Boolean(e.isCots) === isCots
      );
      if (entries.length === 0) continue;

      const byRole = new Map();
      for (const entry of entries) {
        const geom = loadAndTransformStl(entry.url, entry.rawToLinkMatrix);
        let bucket = byRole.get(entry.materialRole);
        if (!bucket) {
          bucket = {
            name: `role:${entry.materialRole}`,
            materialRole: entry.materialRole,
            material: ROLE_MATERIAL_SPECS[entry.materialRole],
            positions: [],
            normals: [],
            min: [Infinity, Infinity, Infinity],
            max: [-Infinity, -Infinity, -Infinity],
          };
          byRole.set(entry.materialRole, bucket);
        }
        bucket.positions.push(geom.pos);
        bucket.normals.push(geom.norm);
        for (let k = 0; k < 3; k++) {
          bucket.min[k] = Math.min(bucket.min[k], geom.min[k]);
          bucket.max[k] = Math.max(bucket.max[k], geom.max[k]);
        }
      }

      const bundleName = `link${linkIndex}_${isCots ? 'cots' : 'struct'}`;
      const info = await buildCompressedGlb(io, bundleName, Array.from(byRole.values()));
      worstErrMm = Math.max(worstErrMm, info.maxBboxErrMm);
      armBundles.push({
        id: bundleName,
        linkIndex,
        isCots,
        path: info.relPath,
        roles: Array.from(byRole.keys()),
        sizeBytes: info.sizeBytes,
        partCount: entries.length,
      });
    }
  }

  // Build AR4-SG1 static body GLB bundle (4 parts in Frame {6})
  const sg1Groups = [];
  for (const part of sg1Manifest.staticParts) {
    const geom = loadAndTransformStl(part.url, part.rawToFlangeMatrix);
    sg1Groups.push({
      name: `sg1:${part.id}`,
      material: {
        color: part.color,
        metalness: part.metalness,
        roughness: part.roughness,
      },
      positions: [geom.pos],
      normals: [geom.norm],
      min: geom.min,
      max: geom.max,
    });
  }
  const sg1Info = await buildCompressedGlb(io, 'eoat_sg1_body', sg1Groups);
  worstErrMm = Math.max(worstErrMm, sg1Info.maxBboxErrMm);

  const glbFiles = fs.readdirSync(GLB_DIR).filter((f) => f.endsWith('.glb'));
  const glbTotalBytes = glbFiles.reduce(
    (sum, f) => sum + fs.statSync(path.join(GLB_DIR, f)).size,
    0
  );

  // Emit typed manifest `src/scene/glbManifest.ts`
  const manifestTs = `/**
 * AUTO-GENERATED by \`scripts/optimize-models.mjs\` — DO NOT HAND-EDIT.
 *
 * Pre-transformed, creased-normal, welded, quantized, Meshopt-compressed GLB bundles
 * built directly from the verified AR4-MK5 & AR4-SG1 STL manifests.
 * Max quantization bbox deviation: ${worstErrMm.toFixed(4)} mm.
 */

import type { CadMaterialRole, LinkIndex } from './ar4CadManifest';

export interface GlbLinkBundle {
  readonly id: string;
  readonly linkIndex: LinkIndex;
  readonly isCots: boolean;
  /** Relative path from \`import.meta.env.BASE_URL\` (no leading slash). */
  readonly path: string;
  readonly roles: readonly CadMaterialRole[];
  readonly sizeBytes: number;
  readonly partCount: number;
}

export const AR4_GLB_BUNDLES: readonly GlbLinkBundle[] = ${JSON.stringify(armBundles, null, 2)};

export const SG1_GLB_BUNDLE = {
  id: 'eoat_sg1_body',
  path: '${sg1Info.relPath}',
  sizeBytes: ${sg1Info.sizeBytes},
  partCount: ${sg1Manifest.staticParts.length},
} as const;

export const CAD_COMPRESSION_STATS = {
  rawStlCount: ${rawStlFiles.length},
  rawStlBytes: ${rawTotalBytes},
  glbCount: ${glbFiles.length},
  glbBytes: ${glbTotalBytes},
  maxBboxErrMm: ${Number(worstErrMm.toFixed(5))},
} as const;
`;

  fs.writeFileSync(path.join(ROOT, 'src/scene/glbManifest.ts'), manifestTs, 'utf8');

  const reductionPct = ((1 - glbTotalBytes / rawTotalBytes) * 100).toFixed(1);
  console.log('\n=== AR4-MK5 CAD Mesh Optimization Report ===');
  console.log(
    `BEFORE (raw .STL in public/models/):     ${rawStlFiles.length} files | ${(rawTotalBytes / (1024 * 1024)).toFixed(2)} MB (${rawTotalBytes.toLocaleString()} B)`
  );
  console.log(
    `AFTER  (.GLB in public/models-glb/):     ${glbFiles.length} files | ${(glbTotalBytes / (1024 * 1024)).toFixed(2)} MB (${glbTotalBytes.toLocaleString()} B)`
  );
  console.log(`SIZE REDUCTION:                          -${reductionPct}%  (max bbox quantization delta: ${worstErrMm.toFixed(4)} mm)\n`);
  for (const b of armBundles) {
    console.log(
      `  ${b.path.padEnd(32)} ${(b.sizeBytes / 1024).toFixed(1).padStart(7)} KB  (${b.partCount} parts, roles: ${b.roles.join(', ')})`
    );
  }
  console.log(
    `  ${sg1Info.relPath.padEnd(32)} ${(sg1Info.sizeBytes / 1024).toFixed(1).padStart(7)} KB  (${sg1Manifest.staticParts.length} SG1 body parts)`
  );
  console.log('\nGenerated src/scene/glbManifest.ts cleanly.');
}

main().catch((err) => {
  console.error(err);
  process.exit(1);
});
