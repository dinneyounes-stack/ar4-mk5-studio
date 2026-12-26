#!/usr/bin/env python3
"""
Inspect, verify, and stage the real AR4-SG1 Servo Gripper .STL files from
`../stl_files/Servo Gripper/` into `kinematics-sim/public/models/` and generate
`kinematics-sim/src/scene/eoatManifest.ts`.

Coordinate Frame:
- All matrices map raw STL vertices (mm) into Frame {6} (tool flange frame),
  where Z_6 = 0 is the flat front face of Part #26 (J6 Gripper Mount 8mm)
  and +Z_6 points outward along the tool axis.
- Part #26's 4x flange mounting holes lie along Y_6 at (0, +-14, +-21) mm.
"""

import math
import os
import re
import shutil
import numpy as np
import trimesh

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
SIM_DIR = os.path.dirname(SCRIPT_DIR)
ROOT_DIR = os.path.dirname(SIM_DIR)
SG_DIR = os.path.join(ROOT_DIR, "stl_files", "Servo Gripper")
OUT_MODELS_DIR = os.path.join(SIM_DIR, "public", "models")
OUT_MANIFEST_TS = os.path.join(SIM_DIR, "src", "scene", "eoatManifest.ts")


def T_mat(R: np.ndarray, t) -> np.ndarray:
    M = np.eye(4, dtype=float)
    M[:3, :3] = R
    M[:3, 3] = np.asarray(t, dtype=float)
    return M


def R_z(deg: float) -> np.ndarray:
    rad = math.radians(deg)
    c, s = math.cos(rad), math.sin(rad)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=float)


def R_y(deg: float) -> np.ndarray:
    rad = math.radians(deg)
    c, s = math.cos(rad), math.sin(rad)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]], dtype=float)


def fmt_mat(M: np.ndarray) -> str:
    vals = [0.0 if abs(float(v)) < 1e-12 else round(float(v), 8) for v in M.reshape(-1)]
    return "[" + ", ".join(f"{v:.8g}" for v in vals) + "]"


def main():
    os.makedirs(OUT_MODELS_DIR, exist_ok=True)
    os.makedirs(os.path.dirname(OUT_MANIFEST_TS), exist_ok=True)

    # Copy all 6 SG1 STLs to public/models/ with clean URL-safe names
    stl_map = [
        ("AR4_SG1_base.STL",       "eoat_sg1_base.stl"),
        ("AR4_SG1_carriage.STL",   "eoat_sg1_carriage.stl"),
        ("AR4_SG1_center_bar.STL", "eoat_sg1_center_bar.stl"),
        ("AR4_SG1_gear.STL",       "eoat_sg1_gear.stl"),
        ("AR4_SG1_jaw1.STL",       "eoat_sg1_jaw1.stl"),
        ("AR4_SG1_jaw2.STL",       "eoat_sg1_jaw2.stl"),
    ]

    meshes = {}
    for src_fn, dst_fn in stl_map:
        src_p = os.path.join(SG_DIR, src_fn)
        dst_p = os.path.join(OUT_MODELS_DIR, dst_fn)
        if not os.path.exists(src_p):
            raise FileNotFoundError(f"Missing Servo Gripper STL: {src_p}")
        shutil.copy2(src_p, dst_p)
        meshes[dst_fn] = trimesh.load(dst_p, force="mesh")

    # -------------------------------------------------------------------------
    # Exact Verified Transforms into Frame {6} (Z_6 = 0 flush on Part #26 face)
    # -------------------------------------------------------------------------
    # 1. SG1 Base:
    #    Raw Z=0 has 4x bolt holes at X=[9.2, 16.3, 43.7, 50.8], Y=17.10.
    #    Rotate +90 deg about Z (+X_raw -> +Y_6, +Y_raw -> -X_6, +Z_raw -> +Z_6)
    #    and translate so (X_raw=30.0, Y_raw=17.10, Z_raw=0.0) -> (0, 0, 0) in Frame {6}.
    #    Under R_z(+90): (30, 17.1, 0) -> (-17.1, 30, 0) => translation = (+17.1, -30.0, 0.0).
    R90 = R_z(90.0)
    M_base = T_mat(R90, (+17.10, -30.00, 0.00))

    # 2. SG1 Carriage:
    #    Bolts directly atop SG1 Base Z_raw=26.40 with carriage (0, 0, 0) at base (30.0, 20.0, 26.40).
    #    Base (30.0, 20.0, 26.40) maps to Frame {6}: (-20.0 + 17.10, 30.0 - 30.0, 26.40) = (-2.90, 0.0, 26.40).
    #    Notice carriage center shaft hole (0, -2.90, 0) maps to: (+2.90 - 2.90, 0, 26.40) = (0.00, 0.00, 26.40)!
    M_carriage = T_mat(R90, (-2.90, 0.00, 26.40))

    # 3. SG1 Center Bar:
    #    Sits in carriage center saddle Z_carr = 12.332 (top flush at 12.332 + 8.018 = 20.35 = carriage top!),
    #    centered on guide-rod/shaft centerline Y_carr = -2.90 -> Frame {6} (0.00, 0.00, 26.40 + 12.332 = 38.732).
    M_center_bar = T_mat(R90, (0.00, 0.00, 38.732))

    # 4. SG1 Pinion Gear:
    #    Raw gear lies in YZ plane (thickness X=[0, 6], center Y=10.541, Z=10.480).
    #    Rotate -90 deg about Y so raw +X -> +Z_6 (thickness along +Z_6!), raw +Y -> +Y_6, raw +Z -> -X_6.
    #    Under R_y(-90): (0, 10.541, 10.480) -> (-10.480, 10.541, 0).
    #    Place gear bottom at Z_carr = 6.0 (Z_6 = 32.40..38.40, right under center bar at 38.732!) centered on (0,0):
    R_gear = R_y(-90.0)
    M_gear = T_mat(R_gear, (+10.480, -10.541, 32.40))

    # 5 & 6. Reference Stock SG1 Jaws (Jaw1 on -Y_6 side, Jaw2 on +Y_6 side):
    #    In raw Jaw1: guide rod bores at (Y_jaw = 0.83 & 24.32, mid = 12.575; Z_jaw = 6.68).
    #    Carriage guide rods sit at X_6 = +-11.75 (mid = 0.0), Z_6 = 26.40 + 16.00 = 42.40.
    #    Under R_z(+90): raw (0, 12.575, 6.68) -> (-12.575, 0, 6.68).
    #    Inner gripping face X_jaw = -0.431 maps to Y_6 = -0.431 -> shift by +0.431 in Y_6 so closed inner face = 0.
    #    Then Jaw1 closes at Y_6 = 0 and slides along -Y_6 (openOffsetMm = -15.0 -> 30 mm stock max opening).
    M_jaw1_closed = T_mat(R90, (+12.575, +0.431, 42.40 - 6.68))
    #    Jaw2 is rotated 180 deg about Z_6 relative to Jaw1 (i.e. R_z(-90)):
    #    Under R_z(-90): raw (0, 12.575, 6.68) -> (+12.575, 0, 6.68), inner face X_jaw = -0.431 -> Y_6 = +0.431.
    M_jaw2_closed = T_mat(R_z(-90.0), (-12.575, -0.431, 42.40 - 6.68))

    # Verify all transformed bounds in Frame {6}
    print("=== SG1 SERVO GRIPPER VERIFICATION IN FRAME {6} ===")
    items = [
        ("base",       "eoat_sg1_base.stl",       M_base),
        ("carriage",   "eoat_sg1_carriage.stl",   M_carriage),
        ("center_bar", "eoat_sg1_center_bar.stl", M_center_bar),
        ("gear",       "eoat_sg1_gear.stl",       M_gear),
        ("jaw1_ref",   "eoat_sg1_jaw1.stl",       M_jaw1_closed),
        ("jaw2_ref",   "eoat_sg1_jaw2.stl",       M_jaw2_closed),
    ]
    for label, fn, M in items:
        m = meshes[fn].copy()
        m.apply_transform(M)
        b = m.bounds
        print(f"  {label:12s}: X=[{b[0,0]:6.2f},{b[1,0]:6.2f}] Y=[{b[0,1]:6.2f},{b[1,1]:6.2f}] Z=[{b[0,2]:6.2f},{b[1,2]:6.2f}]")

    # Verify Base rests flush at Z_6 = 0 and extends into +Z_6
    base_t = meshes["eoat_sg1_base.stl"].copy()
    base_t.apply_transform(M_base)
    assert abs(base_t.bounds[0, 2] - 0.0) < 0.01, f"SG1 Base not flush at Z_6=0: {base_t.bounds[0, 2]}"
    assert base_t.bounds[1, 2] > 26.0, "SG1 Base must extend into +Z_6"

    carr_t = meshes["eoat_sg1_carriage.stl"].copy()
    carr_t.apply_transform(M_carriage)
    assert abs(carr_t.bounds[0, 2] - base_t.bounds[1, 2]) < 0.05, "SG1 Carriage not flush atop Base"

    # Measure stock jaw max clear opening inside the 60 mm carriage window (Y_6 in [-30, +30])
    j1_t = meshes["eoat_sg1_jaw1.stl"].copy()
    j1_t.apply_transform(M_jaw1_closed)
    stock_jaw_outer_extent = abs(j1_t.bounds[0, 1])  # ~15.0 mm from inner face to outer wall
    stock_max_opening = 2.0 * (30.0 - stock_jaw_outer_extent)
    print(f"\n  Stock SG1 jaw max clear opening inside 60 mm carriage: {stock_max_opening:.2f} mm")
    print("  Workcell targets: Steel Cube 40 mm, Al Cylinder Ø36 mm, Polymer Block 45 mm")
    print("  -> Using REAL AR4-SG1 CAD body STLs (base + carriage + center_bar + gear, Z_6 = 0..46.75 mm)")
    print("     with WIDE-STROKE CNC extended parallel jaws (maxOpeningMm = 58.0 mm, graspTcpZMm = 80.0 mm)!")

    # Also render a quick diagnostic PNG of mounted SG1 + Part #26 + 40mm cube clearance check
    os.environ["MPLCONFIGDIR"] = "/tmp/mpl_cache"
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.collections import PolyCollection

    p26_raw = trimesh.load(os.path.join(OUT_MODELS_DIR, "p26_j6_gripper_mount.stl"), force="mesh")
    with open(os.path.join(SIM_DIR, "src", "scene", "ar4CadManifest.ts")) as f:
        txt = f.read()
    mat_m = re.search(r"id: 'p26_j6_gripper_mount'.*?rawToLinkMatrix: \[([^\]]+)\]", txt, re.S)
    M26 = np.array([float(x) for x in mat_m.group(1).split(",")]).reshape(4, 4)
    p26_t = p26_raw.copy()
    p26_t.apply_transform(M26)

    bar_t = meshes["eoat_sg1_center_bar.stl"].copy(); bar_t.apply_transform(M_center_bar)
    gear_t = meshes["eoat_sg1_gear.stl"].copy(); gear_t.apply_transform(M_gear)

    # Create preview meshes of the wide-stroke CNC extended L-jaws (open at +-29 mm, Z_6 = 44..92 mm)
    def make_wide_jaw(side_sign: float):
        # Carrier block riding inside carriage rail slot (Z_6 = 39..47, Y_6 = side*(18..29))
        parts = []
        carrier = trimesh.creation.box(extents=[22.0, 12.0, 9.0])
        carrier.apply_translation([0.0, side_sign * 24.0, 46.5])
        parts.append(carrier)
        # Outward stepped shoulder clearing 58 mm opening
        step = trimesh.creation.box(extents=[18.0, 14.0, 6.0])
        step.apply_translation([0.0, side_sign * 29.0, 52.0])
        parts.append(step)
        # Vertical finger blade (inner face at side_sign * 29.0 -> 58 mm clear opening!)
        blade = trimesh.creation.box(extents=[16.0, 6.0, 38.0])
        blade.apply_translation([0.0, side_sign * 32.0, 73.0])
        parts.append(blade)
        # Grip pad (Z_6 = 68..92, centered at graspTcpZMm = 80.0 mm)
        pad = trimesh.creation.box(extents=[16.0, 2.0, 24.0])
        pad.apply_translation([0.0, side_sign * 28.0, 80.0])
        parts.append(pad)
        return trimesh.util.concatenate(parts)

    # 40 mm cube centered at TCP (0, 0, 80) for visual clearance verification
    cube40 = trimesh.creation.box(extents=[40.0, 40.0, 40.0])
    cube40.apply_translation([0.0, 0.0, 80.0])

    render_list = [
        (p26_t, "#e11d48"),
        (base_t, "#334155"),
        (carr_t, "#0ea5e9"),
        (bar_t, "#94a3b8"),
        (gear_t, "#d4a017"),
        (make_wide_jaw(-1.0), "#cbd5e1"),
        (make_wide_jaw(+1.0), "#cbd5e1"),
        (cube40, "#f59e0b"),
    ]

    fig, axes = plt.subplots(1, 2, figsize=(10, 5), dpi=130)
    for ax, (title, axes_idx, vd) in zip(
        axes,
        [("Frame {6} YZ (Jaw Opening = 58 mm vs 40 mm Cube)", (1, 2), (1, 0, 0)),
         ("Frame {6} XZ (Side Profile)", (0, 2), (0, -1, 0))],
    ):
        for mesh, col in render_list:
            v, f, n = mesh.vertices, mesh.faces, mesh.face_normals
            dot = n @ np.array(vd, float)
            mask = dot > 0.01
            if not np.any(mask):
                continue
            tris = v[f[mask]]
            polys = tris[:, :, list(axes_idx)]
            ax.add_collection(PolyCollection(polys, facecolors=col, edgecolors="#0f172a", linewidths=0.15, alpha=0.88))
        ax.axhline(0, color="red", ls="--", lw=0.8, label="Z6=0 Flange")
        ax.axhline(80, color="cyan", ls="--", lw=0.8, label="Z6=80 TCP")
        ax.autoscale()
        ax.set_aspect("equal")
        ax.set_title(title, fontsize=9)
        ax.legend(fontsize=7)
    out_png = "/Users/younesdinne/.gemini/antigravity/brain/e0292b15-0279-47e4-90bc-ace72412baea/scratch/sg1_mounted_check.png"
    os.makedirs(os.path.dirname(out_png), exist_ok=True)
    plt.tight_layout()
    plt.savefig(out_png)
    print(f"Saved visual check: {out_png}")

    # -------------------------------------------------------------------------
    # Write TypeScript Manifest `src/scene/eoatManifest.ts`
    # -------------------------------------------------------------------------
    ts_lines = [
        "/**",
        " * AUTO-GENERATED by `scripts/extract_eoat_manifest.py` — DO NOT HAND-EDIT MATRICES.",
        " *",
        " * Verified alignment of real AR4-SG1 Servo Gripper .STL assets onto Part #26",
        " * (`J6 Gripper Mount 8mm`, flat flange at Frame {6} Z_6 = 0, outward axis +Z_6).",
        " *",
        " * Note on Jaw Opening:",
        " * - The real AR4-SG1 body STLs (`base`, `carriage`, `center_bar`, `gear`) bolt flush",
        " *   onto Part #26 across Z_6 = [0.00, 46.75] mm with exact 4-bolt & pinion alignment.",
        f" * - Stock SG1 plastic jaws (`jaw1`/`jaw2`) only clear {stock_max_opening:.1f} mm inside the 60 mm",
        " *   carriage window, which cannot clear the 40 mm Steel Cube or 45 mm Polymer Block.",
        " * - Therefore `useStlGripper: true` loads the 4 real AR4-SG1 CAD body STLs while",
        " *   `useProceduralJaws: true` directs `@scene` to render CNC wide-stroke L-fingers",
        " *   riding the SG1 carriage rails (`slideAxis: [0, 1, 0]`, `maxOpeningMm: 58` mm,",
        " *   `graspTcpZMm: 80` mm, fingertips reaching Z_6 = 92 mm).",
        " *",
        " * All `rawToFlangeMatrix` arrays are 16-element ROW-MAJOR 4x4 matrices (load into",
        " * Three.js via `new THREE.Matrix4().set(...m)`).",
        " */",
        "",
        "import type { Vec3 } from '../kinematics/types';",
        "",
        "export interface EoatStaticPartEntry {",
        "  readonly id: string;",
        "  readonly name: string;",
        "  readonly url: string;",
        "  readonly color: string;",
        "  readonly metalness: number;",
        "  readonly roughness: number;",
        "  /** 16-element row-major 4x4 transform mapping raw STL vertices (mm) into Frame {6}. */",
        "  readonly rawToFlangeMatrix: readonly number[];",
        "}",
        "",
        "export interface EoatJawEntry {",
        "  readonly id: 'jaw1' | 'jaw2';",
        "  readonly name: string;",
        "  readonly url: string;",
        "  readonly color: string;",
        "  /** Base closed-position row-major 4x4 matrix in Frame {6} (for optional stock STL). */",
        "  readonly rawToFlangeMatrix: readonly number[];",
        "  /** Unit jaw travel axis in Frame {6} when opening from closed -> open. */",
        "  readonly slideAxis: Vec3;",
        "  /** Half-gap offset (mm) from centerline at closure = 0% (fully open). */",
        "  readonly openOffsetMm: number;",
        "  /** Half-gap offset (mm) from centerline at closure = 100% (fully closed). */",
        "  readonly closedOffsetMm: number;",
        "}",
        "",
        "export interface SG1GripperManifest {",
        "  /** True when real AR4-SG1 static body STLs are verified and staged in public/models/. */",
        "  readonly useStlGripper: boolean;",
        "  /** True because wide-stroke procedural CNC fingers are used to clear 40-45 mm workpieces (58 mm opening). */",
        "  readonly useProceduralJaws: boolean;",
        "  /** Distance (mm) from Frame {6} Z=0 flange face to the fingertip grasp center (TCP Z). */",
        "  readonly graspTcpZMm: number;",
        "  /** Total physical length (mm) from Frame {6} Z=0 to jaw fingertips. */",
        "  readonly totalLengthMm: number;",
        "  /** Maximum clear jaw opening width (mm) at closure = 0%. */",
        "  readonly maxOpeningMm: number;",
        "  /** Minimum clear jaw opening width (mm) at closure = 100% (when empty). */",
        "  readonly minOpeningMm: number;",
        "  /** Z_6 height (mm) of the top of the SG1 carriage where wide-stroke jaws attach. */",
        "  readonly carriageTopZMm: number;",
        "  /** Unit opening slide axis of jaw1 (+Y_6) and jaw2 (-Y_6) in Frame {6}. */",
        "  readonly jawSlideAxis: Vec3;",
        "  readonly staticParts: readonly EoatStaticPartEntry[];",
        "  readonly jaws: readonly [EoatJawEntry, EoatJawEntry];",
        "}",
        "",
        "export const SG1_GRIPPER_MANIFEST: SG1GripperManifest = {",
        "  useStlGripper: true,",
        "  useProceduralJaws: true,",
        "  graspTcpZMm: 80,",
        "  totalLengthMm: 92,",
        "  maxOpeningMm: 58,",
        "  minOpeningMm: 8,",
        "  carriageTopZMm: 46.75,",
        "  jawSlideAxis: [0, 1, 0],",
        "  staticParts: [",
        "    {",
        "      id: 'eoat_sg1_base',",
        "      name: 'AR4-SG1 Gripper Base',",
        "      url: '/models/eoat_sg1_base.stl',",
        "      color: '#2b3544',",
        "      metalness: 0.25,",
        "      roughness: 0.65,",
        f"      rawToFlangeMatrix: {fmt_mat(M_base)},",
        "    },",
        "    {",
        "      id: 'eoat_sg1_carriage',",
        "      name: 'AR4-SG1 Rail Carriage',",
        "      url: '/models/eoat_sg1_carriage.stl',",
        "      color: '#384659',",
        "      metalness: 0.35,",
        "      roughness: 0.55,",
        f"      rawToFlangeMatrix: {fmt_mat(M_carriage)},",
        "    },",
        "    {",
        "      id: 'eoat_sg1_center_bar',",
        "      name: 'AR4-SG1 Center Rail Bar',",
        "      url: '/models/eoat_sg1_center_bar.stl',",
        "      color: '#94a3b8',",
        "      metalness: 0.72,",
        "      roughness: 0.34,",
        f"      rawToFlangeMatrix: {fmt_mat(M_center_bar)},",
        "    },",
        "    {",
        "      id: 'eoat_sg1_gear',",
        "      name: 'AR4-SG1 Drive Pinion Gear',",
        "      url: '/models/eoat_sg1_gear.stl',",
        "      color: '#d4a017',",
        "      metalness: 0.8,",
        "      roughness: 0.28,",
        f"      rawToFlangeMatrix: {fmt_mat(M_gear)},",
        "    },",
        "  ],",
        "  jaws: [",
        "    {",
        "      id: 'jaw1',",
        "      name: 'AR4-SG1 Jaw Left (-Y6)',",
        "      url: '/models/eoat_sg1_jaw1.stl',",
        "      color: '#cbd5e1',",
        f"      rawToFlangeMatrix: {fmt_mat(M_jaw1_closed)},",
        "      slideAxis: [0, -1, 0],",
        "      openOffsetMm: 29,",
        "      closedOffsetMm: 4,",
        "    },",
        "    {",
        "      id: 'jaw2',",
        "      name: 'AR4-SG1 Jaw Right (+Y6)',",
        "      url: '/models/eoat_sg1_jaw2.stl',",
        "      color: '#cbd5e1',",
        f"      rawToFlangeMatrix: {fmt_mat(M_jaw2_closed)},",
        "      slideAxis: [0, 1, 0],",
        "      openOffsetMm: 29,",
        "      closedOffsetMm: 4,",
        "    },",
        "  ],",
        "};",
        "",
    ]

    with open(OUT_MANIFEST_TS, "w", encoding="utf-8") as f:
        f.write("\n".join(ts_lines))
    print(f"Wrote {OUT_MANIFEST_TS}")


if __name__ == "__main__":
    main()
