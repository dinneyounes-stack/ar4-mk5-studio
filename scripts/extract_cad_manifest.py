#!/usr/bin/env python3
"""
Extract & verify all real AR4-MK5 CAD .STL meshes and COTS hardware proxies
into `kinematics-sim/public/models/` and generate `kinematics-sim/src/scene/ar4CadManifest.ts`.

For every STL instance:
  1. Copies the unmodified source STL into `public/models/` with a URL-safe name.
  2. Computes exact 4x4 row-major `rawToLinkMatrix` such that:
       T0_link(q = [0,0,0,0,0,0]) @ rawToLinkMatrix
     maps raw STL vertices to exact `ar4_assembly_kinematics.py` Zero-Pose world coordinates
     shifted by +18.00 mm along +Z (so Z_DH = 0 is bottom of J1 Base Enclosure Front,
     matching Excel DH d1 = 169.77 mm exactly).
  3. Verifies every vertex error is < 0.05 mm against the exact Python assembly builder.
"""

import math
import os
import shutil
import sys
from typing import Dict, List, Tuple, Optional

import numpy as np
import trimesh

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
SIM_DIR = os.path.dirname(SCRIPT_DIR)
ROOT_DIR = os.path.dirname(SIM_DIR)

sys.path.insert(0, ROOT_DIR)

from cad_drawing import _rot_matrix_xyz
from part_annotations import PART_ANNOTATIONS
import ar4_assembly_kinematics as ar4

STRUCT_DIR = os.path.join(ROOT_DIR, "stl_files", "Structural Componenets")
EXTRA_DIR = os.path.join(ROOT_DIR, "stl_files")
OUT_MODELS_DIR = os.path.join(SIM_DIR, "public", "models")
OUT_MANIFEST_TS = os.path.join(SIM_DIR, "src", "scene", "ar4CadManifest.ts")

Z_ENCLOSURE_SHIFT = 18.00  # Base Enclosure Front height (151.77 + 18.00 = 169.77 mm = DH d1)

# Exact Excel Standard DH parameters (AR4 kinematic model (standard DH).xlsm)
DH_PARAMS = [
    (  0.0, -90.0,  64.20, 169.77),  # J1
    (-90.0,   0.0, 305.00,   0.00),  # J2
    (180.0,  90.0,   0.00,   0.00),  # J3
    (  0.0, -90.0,   0.00, 222.63),  # J4
    (  0.0,  90.0,   0.00,   0.00),  # J5
    (  0.0,   0.0,   0.00,  41.00),  # J6
]


def dh_matrix(theta_deg: float, alpha_deg: float, a_mm: float, d_mm: float) -> np.ndarray:
    th = math.radians(theta_deg)
    al = math.radians(alpha_deg)
    ct, st = math.cos(th), math.sin(th)
    ca, sa = math.cos(al), math.sin(al)
    return np.array([
        [ct, -st * ca,  st * sa, a_mm * ct],
        [st,  ct * ca, -ct * sa, a_mm * st],
        [ 0,       sa,       ca,      d_mm],
        [ 0,        0,        0,       1.0],
    ], dtype=float)


def compute_dh_zero_frames() -> List[np.ndarray]:
    """Returns [T0_0, T0_1, T0_2, T0_3, T0_4, T0_5, T0_6] at q = [0,0,0,0,0,0] deg."""
    T = np.eye(4, dtype=float)
    frames = [T.copy()]
    for th0, al, a, d in DH_PARAMS:
        T = T @ dh_matrix(th0, al, a, d)
        frames.append(T.copy())
    return frames


def compute_align_matrix(raw_mesh: trimesh.Trimesh, align_cfg: Optional[dict]) -> np.ndarray:
    """Computes exact 4x4 matrix equivalent to `cad_drawing.align_mesh(raw_mesh, align_cfg)`."""
    if not align_cfg:
        shift = -raw_mesh.bounds[0]
        M = np.eye(4, dtype=float)
        M[:3, 3] = shift
        return M

    rot_deg = align_cfg.get("rot_deg", (0.0, 0.0, 0.0))
    R = np.eye(3, dtype=float)
    if any(abs(a) > 1e-9 for a in rot_deg):
        R = _rot_matrix_xyz(*rot_deg)

    v_rot = raw_mesh.vertices @ R.T
    b0 = v_rot.min(axis=0)
    b1 = v_rot.max(axis=0)
    shift = np.zeros(3, dtype=float)
    for ax_i, key in enumerate(("x", "y", "z")):
        if key in align_cfg:
            mode, target = align_cfg[key]
            if mode == "min":
                shift[ax_i] = target - b0[ax_i]
            elif mode == "max":
                shift[ax_i] = target - b1[ax_i]
            elif mode == "mid":
                shift[ax_i] = target - 0.5 * (b0[ax_i] + b1[ax_i])
        else:
            shift[ax_i] = -b0[ax_i]

    if "shift" in align_cfg:
        shift = shift + np.asarray(align_cfg["shift"], dtype=float)

    M = np.eye(4, dtype=float)
    M[:3, :3] = R
    M[:3, 3] = shift
    return M


def T_trans(x: float, y: float, z: float) -> np.ndarray:
    M = np.eye(4, dtype=float)
    M[:3, 3] = [x, y, z]
    return M


def fmt_mat(M: np.ndarray) -> str:
    vals = [0.0 if abs(float(v)) < 1e-12 else round(float(v), 8) for v in M.reshape(-1)]
    return "[" + ", ".join(f"{v:.8g}" for v in vals) + "]"


def build_real_stl_specs() -> List[dict]:
    """
    Exact rigid transforms matching `ar4_assembly_kinematics.py` line-for-line,
    plus `AR4-MK5 J1 Base Enclosure Front.STL` seated at Z_DH = [0, 18] mm.
    """
    T_mat = ar4.T_mat
    R_x = ar4.R_x
    R_z = ar4.R_z
    R_basis = ar4.R_basis

    Z_P2_BOT = ar4.Z_P2_BOT
    Z_P4_BOT = ar4.Z_P4_BOT
    Z_J2 = ar4.Z_J2
    X_J2 = ar4.X_J2
    Y_P6_IN = ar4.Y_P6_IN
    Y_P6_OUT = ar4.Y_P6_OUT
    Y_P7_IN = ar4.Y_P7_IN
    Y_P7_OUT = ar4.Y_P7_OUT
    Z_J3 = ar4.Z_J3
    X_J3 = ar4.X_J3
    Y_P12_TOP = ar4.Y_P12_TOP
    X_P14_FRONT = ar4.X_P14_FRONT
    X_P14_REAR = ar4.X_P14_REAR
    X_P18_REAR = ar4.X_P18_REAR
    X_J5 = ar4.X_J5
    Z_J5 = ar4.Z_J5

    R06 = R_basis((-1, 0, 0), (0, 0, 1), (0, 1, 0))
    R10 = R_basis((0, 0, 1), (1, 0, 0), (0, 1, 0))
    R_sp = R_basis((1, 0, 0), (0, 0, 1), (0, -1, 0))
    R07 = R_basis((0, 0, 1), (1, 0, 0), (0, 1, 0))
    R_z2ny = R_basis((1, 0, 0), (0, 0, 1), (0, -1, 0))
    R_z2py = R_basis((1, 0, 0), (0, 0, -1), (0, 1, 0))
    R14 = R_basis((1, 0, 0), (0, 0, 1), (0, -1, 0))
    M14_w = T_mat(R14, (X_J3, Y_P12_TOP, Z_J3))
    R16_in_14 = np.array([[0, -1, 0], [0, 0, 1], [-1, 0, 0]], dtype=float)
    t16_in_14 = np.array([35.34, -18.70 - 12.192, 45.40])
    M16_w = M14_w @ T_mat(R16_in_14, t16_in_14)
    M_sp4_in_16 = T_mat(np.eye(3), (20.0 - 15.0, 25.9 - 15.5, -4.0))

    R_z2x = R_basis((0, 0, -1), (0, 1, 0), (1, 0, 0))
    R_z2nx = R_basis((0, 0, 1), (0, 1, 0), (-1, 0, 0))
    R15 = R_basis((-1, 0, 0), (0, 1, 0), (0, 0, -1))
    R18 = R_basis((1, 0, 0), (0, 0, 1), (0, -1, 0))
    M18_w = T_mat(R18, (X_P18_REAR, 20.00, Z_J3))
    R19_in_18 = R_basis((0, 0, -1), (0, 1, 0), (1, 0, 0))
    M19_w = M18_w @ T_mat(R19_in_18, (53.0, 0.0, 20.0))
    M21_in_18 = T_mat(R_z(180), (22.00, 20.00, 35.00))
    M22_in_18 = T_mat(R_x(180), (14.50, 0.0, 57.00))
    R23 = R_basis((1, 0, 0), (0, 0, 1), (0, -1, 0))
    R24 = R_basis((0, 1, 0), (0, 0, 1), (1, 0, 0))
    M24_w = T_mat(R24, (X_J5 - 27.50, 0.0, Z_J5))
    R26 = R_basis((0, -1, 0), (0, 0, 1), (-1, 0, 0))

    # Material palette tuned for crisp industrial CAD readability on dark #0b0f17 studio
    C_ALU = "#b8c4d0"
    C_ALU_ALT = "#a3b3c4"
    C_DARK = "#4b5c70"
    C_ACCENT = "#0ea5e9"
    C_ACCENT_RED = "#e11d48"
    C_POLY = "#2b3544"
    C_PULLEY = "#d4a017"

    return [
        # --- LINK 0: 00_BASE_FIXED ---
        dict(id="ext_base_enclosure_front", name="J1 Base Enclosure Front (18 mm)", link=0,
             src="AR4-MK5 J1 Base Enclosure Front.STL", dst="ext_j1_base_enclosure_front.stl",
             structural=False, use_align=False, M_asm=np.eye(4), already_dh_z=True,
             role="polymer", color="#222b38", verify_scene=None, verify_part_num=None),
        dict(id="p01_j1_base_plate", name="Part #01 — J1 Base Plate", link=0,
             src="AR4-MK5 STRUCT J1 Base Plate.STL", dst="p01_j1_base_plate.stl",
             structural=True, use_align=True, M_asm=np.eye(4),
             role="aluminum", color=C_ALU, verify_scene=0, verify_part_num=1),
        dict(id="p02_j1_turret_housing", name="Part #02 — J1 Turret Housing", link=0,
             src="AR4-MK5 STRUCT J1 Turret Housing.STL", dst="p02_j1_turret_housing.stl",
             structural=True, use_align=True, M_asm=T_trans(0, 0, Z_P2_BOT),
             role="darkMetal", color=C_DARK, verify_scene=0, verify_part_num=2),
        dict(id="p05_j1_motor_mount", name="Part #05 — J1 Motor Mount", link=0,
             src="AR4-MK5 STRUCT J1 & J3 Motor Mount.STL", dst="p05_j1_j3_motor_mount.stl",
             structural=True, use_align=True, M_asm=T_mat(R_z(-90), (-129.0, 0.0, 12.70)),
             role="darkMetal", color=C_DARK, verify_scene=0, verify_part_num=5),

        # --- LINK 1: 01_LINK1_TURRET ---
        dict(id="p03_j1_spindle", name="Part #03 — J1 Spindle", link=1,
             src="AR4-MK5 STRUCT J1 Spindle.STL", dst="p03_j1_spindle.stl",
             structural=True, use_align=True, M_asm=T_mat(R_z(-90), (0.0, 0.0, Z_P4_BOT + 5.00 - 83.20)),
             role="darkMetal", color=C_DARK, verify_scene=1, verify_part_num=1),
        dict(id="ext_60t_pulley", name="60T XL Driven Pulley", link=1,
             src="60t_timing_hub_pulley.stl", dst="ext_60t_timing_hub_pulley.stl",
             structural=False, use_align=False, M_asm=T_trans(0.0, 0.0, -8.17),
             role="pulley", color=C_PULLEY, verify_scene=1, verify_part_num=2),
        dict(id="p04_j1_turret_platform", name="Part #04 — J1 Turret Platform", link=1,
             src="AR4-MK5 STRUCT J1 Turret Platform.STL", dst="p04_j1_turret_platform.stl",
             structural=True, use_align=True, M_asm=T_mat(R_z(-90), (0.0, 0.0, Z_P4_BOT)),
             role="aluminum", color=C_ALU, verify_scene=1, verify_part_num=3),
        dict(id="p06_j2_turret_housing", name="Part #06 — J2 Turret Housing", link=1,
             src="AR4-MK5 STRUCT J2 Turret Housing.STL", dst="p06_j2_turret_housing.stl",
             structural=True, use_align=True, M_asm=T_mat(R06, (X_J2, Y_P6_IN, Z_J2)),
             role="aluminum", color=C_ALU_ALT, verify_scene=1, verify_part_num=4),
        dict(id="p10_j2_motor_support", name="Part #10 — J2 Motor Support", link=1,
             src="AR4-MK5 STRUCT J2 Motor Support.STL", dst="p10_j2_motor_support.stl",
             structural=True, use_align=True, M_asm=T_mat(R10, (0.0, -51.15, Z_P4_BOT)),
             role="darkMetal", color=C_DARK, verify_scene=1, verify_part_num=7),
        dict(id="ext_j2_motor_spacer_1", name="J2 Motor Spacer Part 1", link=1,
             src="AR4-MK5 J2 Motor Spacer Part 1.STL", dst="ext_j2_motor_spacer_p1.stl",
             structural=False, use_align=False, M_asm=T_mat(R_sp, (64.20, -51.15, Z_J2)),
             role="polymer", color=C_POLY, verify_scene=1, verify_part_num=8),
        dict(id="ext_j2_motor_spacer_2", name="J2 Motor Spacer Part 2", link=1,
             src="AR4-MK5 J2 Motor Spacer Part 2.STL", dst="ext_j2_motor_spacer_p2.stl",
             structural=False, use_align=False, M_asm=T_mat(R_sp, (64.20, -51.15, Z_J2)),
             role="polymer", color=C_POLY, verify_scene=1, verify_part_num=9),

        # --- LINK 2: 02_LINK2_UPPER_ARM ---
        dict(id="p07_j2_arm", name="Part #07 — J2 Upper Arm (305 mm)", link=2,
             src="AR4-MK5 STRUCT J2 Arm.STL", dst="p07_j2_arm.stl",
             structural=True, use_align=True, M_asm=T_mat(R07, (X_J2, Y_P7_IN, Z_J2)),
             role="aluminum", color=C_ALU, verify_scene=2, verify_part_num=1),
        dict(id="p08_j2_spindle", name="Part #08 — J2 Drive Spindle", link=2,
             src="AR4-MK5 STRUCT J2 Spindle.STL", dst="p08_j2_spindle.stl",
             structural=True, use_align=True, M_asm=T_mat(R_z2ny, (X_J2, Y_P7_OUT + 6.00, Z_J2)),
             role="darkMetal", color=C_DARK, verify_scene=2, verify_part_num=2),
        dict(id="ext_j2_bearing_cover", name="J2 Bearing Cover", link=2,
             src="AR4-MK5 J2 Bearing Cover.STL", dst="ext_j2_bearing_cover.stl",
             structural=False, use_align=True, M_asm=T_mat(R_z2py, (X_J2, Y_P6_OUT, Z_J2)),
             role="polymer", color=C_POLY, verify_scene=2, verify_part_num=3),
        dict(id="p09_j2_tension_ring", name="Part #09 — J2 Tension Ring", link=2,
             src="AR4-MK5 STRUCT J2 Tension Ring.STL", dst="p09_j2_tension_ring.stl",
             structural=True, use_align=True, M_asm=T_mat(R_z2ny, (X_J2, Y_P7_OUT + 6.00 - 62.20, Z_J2)),
             role="accent", color=C_ACCENT, verify_scene=2, verify_part_num=4),
        dict(id="p11_j3_bearing_cup", name="Part #11 — J3 Bearing Cup", link=2,
             src="AR4-MK5 STRUCT J3 Bearing Cup.STL", dst="p11_j3_bearing_cup.stl",
             structural=True, use_align=True, M_asm=T_mat(R_z2py, (X_J3, Y_P7_IN - 15.00, Z_J3)),
             role="darkMetal", color=C_DARK, verify_scene=2, verify_part_num=5),
        dict(id="p05_j3_motor_mount", name="Part #05 — J3 Motor Mount", link=2,
             src="AR4-MK5 STRUCT J1 & J3 Motor Mount.STL", dst="p05_j1_j3_motor_mount.stl",
             structural=True, use_align=True, M_asm=T_mat(R_z2ny, (X_J2, Y_P7_IN, Z_J2 + 79.02)),
             role="darkMetal", color=C_DARK, verify_scene=2, verify_part_num=7),

        # --- LINK 3: 03_LINK3_ELBOW ---
        dict(id="p12_j3_spindle", name="Part #12 — J3 Spindle", link=3,
             src="AR4-MK5 STRUCT J3 Spindle.STL", dst="p12_j3_spindle.stl",
             structural=True, use_align=True, M_asm=T_mat(R_z2ny, (X_J3, Y_P12_TOP + 26.00, Z_J3)),
             role="darkMetal", color=C_DARK, verify_scene=3, verify_part_num=1),
        dict(id="p13_j3_tension_ring", name="Part #13 — J3 Tension Ring", link=3,
             src="AR4-MK5 STRUCT J3 Tension Ring.STL", dst="p13_j3_tension_ring.stl",
             structural=True, use_align=True, M_asm=T_mat(R_z2py, (X_J3, Y_P12_TOP + 26.00, Z_J3)),
             role="accent", color=C_ACCENT, verify_scene=3, verify_part_num=3),
        dict(id="p14_j4_turret_housing", name="Part #14 — J4 Turret Housing", link=3,
             src="AR4-MK5 STRUCT J4 Turret Housing.STL", dst="p14_j4_turret_housing.stl",
             structural=True, use_align=True, M_asm=M14_w,
             role="aluminum", color=C_ALU, verify_scene=3, verify_part_num=6),
        dict(id="p16_j4_motor_mount", name="Part #16 — J4 Motor Mount / Limit Arm", link=3,
             src="AR4-MK5 STRUCT J4 Motor Mount - Limit Arm.STL", dst="p16_j4_motor_mount.stl",
             structural=True, use_align=True, M_asm=M16_w,
             role="darkMetal", color=C_DARK, verify_scene=3, verify_part_num=9),
        dict(id="ext_j4_spacer_4mm", name="J4 Spacer 4 mm", link=3,
             src="AR4-MK5 J4 Spacer 4mm.STL", dst="ext_j4_spacer_4mm.stl",
             structural=False, use_align=True, M_asm=M16_w @ M_sp4_in_16,
             role="polymer", color=C_POLY, verify_scene=3, verify_part_num=10),

        # --- LINK 4: 04_LINK4_FOREARM ---
        dict(id="p15_j4_main_shaft", name="Part #15 — J4 Main Shaft", link=4,
             src="AR4-MK5 STRUCT J4 Main Shaft.STL", dst="p15_j4_main_shaft.stl",
             structural=True, use_align=True, M_asm=T_mat(R15, (X_P18_REAR + 25.00, 0.0, Z_J3)),
             role="darkMetal", color=C_DARK, verify_scene=4, verify_part_num=1),
        dict(id="ext_j4_timing_hub", name="J4 Timing Hub (28T XL)", link=4,
             src="AR4-MK5 J4 Timing Hub.STL", dst="ext_j4_timing_hub.stl",
             structural=False, use_align=True, M_asm=T_mat(R_z2x, (X_P14_FRONT + 0.25, 0.0, Z_J3)),
             role="pulley", color=C_PULLEY, verify_scene=4, verify_part_num=2),
        dict(id="p17_j5_motor_mount", name="Part #17 — J5 Motor Mount", link=4,
             src="AR4-MK5 STRUCT J5 Motor Mount.STL", dst="p17_j5_motor_mount.stl",
             structural=True, use_align=True, M_asm=T_mat(R_z2nx, (X_P14_REAR - 0.16, 0.0, Z_J3)),
             role="darkMetal", color=C_DARK, verify_scene=4, verify_part_num=4),
        dict(id="p18_j5_housing", name="Part #18 — J5 Housing", link=4,
             src="AR4-MK5 STRUCT J5 Housing.STL", dst="p18_j5_housing.stl",
             structural=True, use_align=True, M_asm=M18_w,
             role="aluminum", color=C_ALU, verify_scene=4, verify_part_num=7),
        dict(id="p19_j5_carrier", name="Part #19 — J5 Belt Carrier", link=4,
             src="AR4-MK5 STRUCT J5 Carrier.STL", dst="p19_j5_carrier.stl",
             structural=True, use_align=True, M_asm=M19_w,
             role="accent", color=C_ACCENT, verify_scene=4, verify_part_num=10),
        dict(id="p20_j5_belt_clamp", name="Part #20 — J5 Belt Carrier Clamp", link=4,
             src="AR4-MK5 STRUCT J5 Belt Carrier Clamp.STL", dst="p20_j5_belt_clamp.stl",
             structural=True, use_align=True, M_asm=M19_w @ T_mat(np.eye(3), (-34.10, -16.80, 10.00)),
             role="darkMetal", color=C_DARK, verify_scene=4, verify_part_num=12),
        dict(id="p21_j5_idler_block", name="Part #21 — J5 Idler Tension Block", link=4,
             src="AR4-MK5 STRUCT J5 Idler Tension Block.STL", dst="p21_j5_idler_block.stl",
             structural=True, use_align=True, M_asm=M18_w @ M21_in_18,
             role="darkMetal", color=C_DARK, verify_scene=4, verify_part_num=13),
        dict(id="p22_j5_bearing_post", name="Part #22 — J5 Bearing Post", link=4,
             src="AR4-MK5 STRUCT J5 Bearing Post.STL", dst="p22_j5_bearing_post.stl",
             structural=True, use_align=True, M_asm=M18_w @ M22_in_18,
             role="darkMetal", color=C_DARK, verify_scene=4, verify_part_num=14),
        dict(id="ext_j5_bearing_post_spacer", name="J5 Bearing Post Spacer", link=4,
             src="AR4-MK5 J5 Bearing Post Spacer.STL", dst="ext_j5_bearing_post_spacer.stl",
             structural=False, use_align=True, M_asm=M18_w @ T_mat(np.eye(3), (14.50, 0.0, 40.00)),
             role="polymer", color=C_POLY, verify_scene=None, verify_part_num=None),
        dict(id="p23_j6_main_bearing_arm", name="Part #23 — J6 Main Bearing Arm", link=4,
             src="AR4-MK5 STRUCT J6 Main Bearing Arm.STL", dst="p23_j6_main_bearing_arm.stl",
             structural=True, use_align=True, M_asm=T_mat(R23, (X_J5, 34.00, Z_J5)),
             role="aluminum", color=C_ALU_ALT, verify_scene=4, verify_part_num=16),

        # --- LINK 5: 05_LINK5_WRIST_PITCH ---
        dict(id="p24_j6_housing", name="Part #24 — J6 Housing (35 mm)", link=5,
             src="AR4-MK5 STRUCT J6 Housing 35mm.STL", dst="p24_j6_housing.stl",
             structural=True, use_align=True, M_asm=M24_w,
             role="aluminum", color=C_ALU, verify_scene=5, verify_part_num=1),
        dict(id="p25_j6_bearing_cap", name="Part #25 — J6 Bearing Cap", link=5,
             src="AR4-MK5 STRUCT J6 Bearing Cap.STL", dst="p25_j6_bearing_cap.stl",
             structural=True, use_align=True, M_asm=T_mat(R_z2py, (X_J5, 34.15, Z_J5)),
             role="accent", color=C_ACCENT, verify_scene=5, verify_part_num=2),

        # --- LINK 6: 06_LINK6_TOOL_FLANGE (NO duplicate Part #24 / J6 motor!) ---
        dict(id="p26_j6_gripper_mount", name="Part #26 — J6 Gripper Mount (8 mm)", link=6,
             src="AR4-MK5 STRUCT J6 Gripper Mount 8mm.STL", dst="p26_j6_gripper_mount.stl",
             structural=True, use_align=True, M_asm=T_mat(R26, (X_J5 + 41.00, 0.0, Z_J5)),
             role="accent", color=C_ACCENT_RED, verify_scene=6, verify_part_num=3),
    ]


def classify_cots_role(part_name: str) -> Tuple[str, str]:
    low = part_name.lower()
    if "motor" in low:
        return "motor", "#1e232a"
    if "pulley" in low or "key" in low or "brass" in low:
        return "pulley", "#d4a017"
    return "bearing", "#8a95a3"


def main():
    os.makedirs(OUT_MODELS_DIR, exist_ok=True)
    os.makedirs(os.path.dirname(OUT_MANIFEST_TS), exist_ok=True)

    # Clear stale STL files in public/models/
    for fn in os.listdir(OUT_MODELS_DIR):
        if fn.lower().endswith(".stl"):
            os.remove(os.path.join(OUT_MODELS_DIR, fn))

    dh_frames = compute_dh_zero_frames()
    dh_inv_frames = [np.linalg.inv(T) for T in dh_frames]
    T_shift_z = T_trans(0.0, 0.0, Z_ENCLOSURE_SHIFT)

    # Build reference Python scenes for vertex-by-vertex verification
    scenes = [
        ar4.build_00_base_fixed(),
        ar4.build_01_link1_turret(),
        ar4.build_02_link2_upper_arm(),
        ar4.build_03_link3_elbow(),
        ar4.build_04_link4_forearm(),
        ar4.build_05_link5_wrist_pitch(),
        ar4.build_06_link6_tool_flange(),
    ]

    manifest_entries: List[dict] = []
    copied_files: Dict[str, str] = {}
    max_global_err = 0.0

    print("=== 1. COPYING & VERIFYING REAL AR4-MK5 CAD STLs ===")
    for spec in build_real_stl_specs():
        src_folder = STRUCT_DIR if spec["structural"] else EXTRA_DIR
        src_path = os.path.join(src_folder, spec["src"])
        dst_path = os.path.join(OUT_MODELS_DIR, spec["dst"])

        if not os.path.exists(src_path):
            raise FileNotFoundError(f"Missing STL: {src_path}")

        if spec["dst"] not in copied_files:
            shutil.copy2(src_path, dst_path)
            copied_files[spec["dst"]] = src_path

        raw_mesh = trimesh.load(dst_path, force="mesh")
        if spec["use_align"]:
            al = PART_ANNOTATIONS.get(spec["src"], {}).get("align", None)
            M_align = compute_align_matrix(raw_mesh, al) if al else np.eye(4)
        else:
            M_align = np.eye(4)

        if spec.get("already_dh_z", False):
            M_world_dh = spec["M_asm"] @ M_align
        else:
            M_world_dh = T_shift_z @ spec["M_asm"] @ M_align

        link_idx = spec["link"]
        raw_to_link = dh_inv_frames[link_idx] @ M_world_dh

        # Verify against ar4_assembly_kinematics.py exact vertices!
        reconstructed = raw_mesh.copy()
        reconstructed.apply_transform(dh_frames[link_idx] @ raw_to_link)

        err_mm = 0.0
        if spec["verify_scene"] is not None:
            ref_scene = scenes[spec["verify_scene"]]
            ref_part = next(p for p in ref_scene.parts if p.num == spec["verify_part_num"])
            ref_verts = ref_part.mesh.vertices + np.array([0.0, 0.0, Z_ENCLOSURE_SHIFT])
            if ref_verts.shape != reconstructed.vertices.shape:
                raise AssertionError(
                    f"Vertex shape mismatch for {spec['id']}: {reconstructed.vertices.shape} vs {ref_verts.shape}"
                )
            err_mm = float(np.max(np.linalg.norm(reconstructed.vertices - ref_verts, axis=1)))
        elif spec["id"] == "ext_j5_bearing_post_spacer":
            # Verify directly against standalone aligned load_stl
            ref_m = ar4.apply_T(
                ar4.load_stl("AR4-MK5 J5 Bearing Post Spacer.STL", structural=False),
                spec["M_asm"],
            )
            ref_verts = ref_m.vertices + np.array([0.0, 0.0, Z_ENCLOSURE_SHIFT])
            err_mm = float(np.max(np.linalg.norm(reconstructed.vertices - ref_verts, axis=1)))
        elif spec["id"] == "ext_base_enclosure_front":
            # Verify Z sits cleanly in [0, 18] mm
            b = reconstructed.bounds
            assert abs(b[0, 2] - 0.0) < 0.01 and abs(b[1, 2] - 18.0) < 0.01, f"Bad enclosure Z bounds: {b}"
            err_mm = 0.0

        max_global_err = max(max_global_err, err_mm)
        assert err_mm < 0.05, f"Verification failed for {spec['id']}: max err = {err_mm:.6f} mm"
        print(f"  [L{link_idx}] {spec['id']:28s} <- {spec['dst']:34s} | err = {err_mm:.9f} mm")

        manifest_entries.append({
            "id": spec["id"],
            "name": spec["name"],
            "linkIndex": link_idx,
            "url": f"/models/{spec['dst']}",
            "materialRole": spec["role"],
            "color": spec["color"],
            "isCots": False,
            "rawToLinkMatrix": raw_to_link,
        })

    print("\n=== 2. EXPORTING & VERIFYING COTS HARDWARE PROXIES PER LINK ===")
    # Note: exclude real STLs that had is_cots=True in ar4_assembly_kinematics.py:
    # - Link 1 part #2 (60t_timing_hub_pulley.stl) -> already real STL
    # - Link 4 part #15 (HK1612 + J5 Bearing Post Spacer.STL) -> export ONLY HK1612 as COTS
    # - Link 6 parts #1, #2 (ghost Part #24 & J6 motor) -> already on Link 5!
    R18 = ar4.R_basis((1, 0, 0), (0, 0, 1), (0, -1, 0))
    M18_w = ar4.T_mat(R18, (ar4.X_P18_REAR, 20.00, ar4.Z_J3))

    cots_files_count = 0
    for link_idx, sc in enumerate(scenes):
        grouped: Dict[str, List[Tuple[str, trimesh.Trimesh, str]]] = {}
        for p in sc.parts:
            if not p.is_cots:
                continue
            if link_idx == 1 and p.num == 2:
                continue  # 60T XL pulley is real STL
            if link_idx == 6 and p.num in (1, 2):
                continue  # Reference ghost of Link 5
            if link_idx == 4 and p.num == 15:
                # Only HK1612 needle bearing (spacer is already real STL)
                m_world = ar4.apply_T(
                    ar4.make_annulus(16.0, 22.0, 12.0),
                    M18_w @ ar4.T_mat(np.eye(3), (14.50, 0.0, 43.50)),
                )
                role, color = "bearing", "#8a95a3"
                grouped.setdefault(role, []).append(("HK1612 Needle Bearing", m_world, color))
                continue

            role, color = classify_cots_role(p.name)
            grouped.setdefault(role, []).append((p.name, p.mesh.copy(), color))

        for role, items in grouped.items():
            world_dh_meshes = []
            local_meshes = []
            for pname, mesh_w, _ in items:
                m_dh = mesh_w.copy()
                m_dh.apply_transform(T_shift_z)
                world_dh_meshes.append(m_dh)

                m_loc = m_dh.copy()
                m_loc.apply_transform(dh_inv_frames[link_idx])
                local_meshes.append(m_loc)

            merged_local = trimesh.util.concatenate(local_meshes)
            merged_world_ref = trimesh.util.concatenate(world_dh_meshes)

            dst_name = f"cots_l{link_idx}_{role}.stl"
            dst_path = os.path.join(OUT_MODELS_DIR, dst_name)
            merged_local.export(dst_path, file_type="stl")
            cots_files_count += 1

            # Reload exported STL & verify round-trip transform accuracy
            reloaded = trimesh.load(dst_path, force="mesh")
            reloaded.apply_transform(dh_frames[link_idx])
            b_err = float(np.max(np.abs(reloaded.bounds - merged_world_ref.bounds)))
            assert b_err < 0.05, f"COTS bounds error for {dst_name}: {b_err:.6f} mm"
            max_global_err = max(max_global_err, b_err)

            names_joined = ", ".join(it[0] for it in items)
            color_hex = items[0][2]
            print(f"  [L{link_idx}] cots_l{link_idx}_{role:8s} ({len(reloaded.faces):5d} faces, {os.path.getsize(dst_path)/1024:5.1f} KB) | bounds err = {b_err:.7f} mm | {names_joined}")

            manifest_entries.append({
                "id": f"cots_l{link_idx}_{role}",
                "name": f"L{link_idx} COTS ({names_joined})",
                "linkIndex": link_idx,
                "url": f"/models/{dst_name}",
                "materialRole": role,
                "color": color_hex,
                "isCots": True,
                "rawToLinkMatrix": np.eye(4, dtype=float),
            })

    # Compute total asset size
    all_stls = sorted(f for f in os.listdir(OUT_MODELS_DIR) if f.lower().endswith(".stl"))
    total_bytes = sum(os.path.getsize(os.path.join(OUT_MODELS_DIR, f)) for f in all_stls)
    print(f"\n=== SUMMARY ===")
    print(f"Unique real AR4-MK5 CAD STLs copied: {len(copied_files)}")
    print(f"COTS proxy STLs exported:            {cots_files_count}")
    print(f"Total STL files in public/models/:   {len(all_stls)} ({total_bytes / (1024 * 1024):.2f} MB)")
    print(f"Total manifest entries (instances):  {len(manifest_entries)}")
    print(f"Max verification error across all:   {max_global_err:.9f} mm (limit < 0.05 mm)")

    # Write TypeScript manifest
    lines = [
        "/**",
        " * AUTO-GENERATED by `scripts/extract_cad_manifest.py` — DO NOT HAND-EDIT MATRICES.",
        " *",
        f" * Verified against `ar4_assembly_kinematics.py` (+18.00 mm Z enclosure shift) &",
        f" * `AR4 kinematic model (standard DH).xlsm` with max error {max_global_err:.6f} mm (< 0.05 mm).",
        " *",
        " * Each `rawToLinkMatrix` is a 16-element ROW-MAJOR 4x4 homogeneous transform mapping",
        " * raw `.stl` vertices (mm) directly into parent DH frame `frames[linkIndex]`.",
        " */",
        "",
        "export type LinkIndex = 0 | 1 | 2 | 3 | 4 | 5 | 6;",
        "",
        "export type CadMaterialRole =",
        "  | 'aluminum'",
        "  | 'darkMetal'",
        "  | 'motor'",
        "  | 'pulley'",
        "  | 'bearing'",
        "  | 'accent'",
        "  | 'polymer';",
        "",
        "export interface CadMeshEntry {",
        "  readonly id: string;",
        "  readonly name: string;",
        "  readonly linkIndex: LinkIndex;",
        "  readonly url: string;",
        "  readonly materialRole: CadMaterialRole;",
        "  readonly color: string;",
        "  readonly isCots: boolean;",
        "  /** 16-element row-major 4x4 transform mapping raw STL vertices (mm) into DH frame `linkIndex`. */",
        "  readonly rawToLinkMatrix: readonly number[];",
        "}",
        "",
        "export const AR4_CAD_LINK_NAMES: Record<LinkIndex, string> = {",
        "  0: '00_BASE_FIXED',",
        "  1: '01_LINK1_TURRET',",
        "  2: '02_LINK2_UPPER_ARM',",
        "  3: '03_LINK3_ELBOW',",
        "  4: '04_LINK4_FOREARM',",
        "  5: '05_LINK5_WRIST_PITCH',",
        "  6: '06_LINK6_TOOL_FLANGE',",
        "};",
        "",
        "export const AR4_CAD_MANIFEST: readonly CadMeshEntry[] = [",
    ]

    for e in manifest_entries:
        escaped_name = e["name"].replace("'", "\\'")
        lines.append("  {")
        lines.append(f"    id: '{e['id']}',")
        lines.append(f"    name: '{escaped_name}',")
        lines.append(f"    linkIndex: {e['linkIndex']},")
        lines.append(f"    url: '{e['url']}',")
        lines.append(f"    materialRole: '{e['materialRole']}',")
        lines.append(f"    color: '{e['color']}',")
        lines.append(f"    isCots: {'true' if e['isCots'] else 'false'},")
        lines.append(f"    rawToLinkMatrix: {fmt_mat(e['rawToLinkMatrix'])},")
        lines.append("  },")

    lines.extend([
        "];",
        "",
        "export function getCadMeshesForLink(linkIndex: LinkIndex, includeCots = true): CadMeshEntry[] {",
        "  return AR4_CAD_MANIFEST.filter((m) => m.linkIndex === linkIndex && (includeCots || !m.isCots));",
        "}",
        "",
    ])

    with open(OUT_MANIFEST_TS, "w", encoding="utf-8") as f:
        f.write("\n".join(lines))
    print(f"Wrote {OUT_MANIFEST_TS}")


if __name__ == "__main__":
    main()
