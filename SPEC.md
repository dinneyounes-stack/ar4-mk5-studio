# AR4-MK5 6-DOF Robotic Arm Kinematics & Workspace Simulator — Specification (`SPEC.md`)

---

## 1. System Overview & Tech Stack

An interactive, engineering-grade browser simulator for the **Annin Robotics AR4-MK5 6-DOF Robotic Arm**, built directly against the verified CATIA V5 CAD geometry, `AR4 kinematic model (standard DH).xlsm`, and `ar4_assembly_kinematics.py` rigid-body stackup.

### Core Capabilities
- **Exact Forward Kinematics (FK)** using Standard Denavit-Hartenberg (DH) parameters with live editable DH table, custom TCP offset (`[tx, ty, tz]` mm), and real-time stepper motor pulse readouts.
- **Damped Least-Squares Inverse Kinematics (IK)** with interactive 3D pose target, ZYX Euler angle controls, joint-limit enforcement, adaptive singularity damping, and multi-start restarts.
- **Geometric Jacobian, Manipulability & Singularity Diagnostics** (Yoshikawa manipulability index $w = \sqrt{\det(JJ^T)}$, singular values, condition number, and live wrist/elbow/shoulder singularity alerts).
- **Real AR4-MK5 CAD Mesh Rendering** loading all structural & functional `.STL` components + COTS hardware proxies via Three.js `STLLoader`, with instant toggling to a clean **Procedural / Kinematic Stick** mode for inspecting joint axes and DH frames.
- **3D Reachable Workspace Point Cloud** generated asynchronously in a dedicated Web Worker (up to 100k+ Monte Carlo samples), with Z-height / Radial Reach / Manipulability colormaps, live 3D cross-section slicing, and reach/volume metrics.
- **Waypoint Trajectory Planner & Playback** supporting both Joint-Space smoothstep/cubic interpolation and Cartesian-Space linear + SLERP interpolation with per-sample reachability checking and JSON config/program export & import.

### Technology Stack
| Layer | Package / Tool |
|---|---|
| Build & Bundler | Vite 6 (`worker: { format: 'es' }`) + TypeScript 5.7 (`strict: true`) |
| UI Framework | React 18.3 + Tailwind CSS 3.4 + Lucide Icons |
| 3D Graphics | Three.js 0.170 + `@react-three/fiber` v8 + `@react-three/drei` v9 (`STLLoader`) |
| State Store | Zustand 5 (`src/store/useRobotStore.ts`) |
| Async Compute | Native ES Module Web Worker (`src/workers/workspace.worker.ts`) |
| Automated Tests | Vitest 2 (`npm test`) |

---

## 2. Source-of-Truth Kinematic Model (AR4-MK5 Standard DH)

All default parameters match `AR4 kinematic model (standard DH).xlsm` and `github_repo/README.md` exactly.

### Standard DH Transformation Convention
For each joint $i \in \{1, \dots, 6\}$ with joint variable $q_i$ (deg), $\theta_i = q_i + \theta_{0,i}$:
$$A_i(q_i) = R_z(\theta_i)\, T_z(d_i)\, T_x(a_i)\, R_x(\alpha_i) = \begin{bmatrix}
\cos\theta_i & -\sin\theta_i\cos\alpha_i & \sin\theta_i\sin\alpha_i & a_i\cos\theta_i \\
\sin\theta_i & \cos\theta_i\cos\alpha_i & -\cos\theta_i\sin\alpha_i & a_i\sin\theta_i \\
0 & \sin\alpha_i & \cos\alpha_i & d_i \\
0 & 0 & 0 & 1
\end{bmatrix}$$

Full chain: $T_0^6(q) = A_1(q_1)\,A_2(q_2)\,A_3(q_3)\,A_4(q_4)\,A_5(q_5)\,A_6(q_6)$, and with TCP offset $\mathbf{p}_{\text{tcp}} = [t_x, t_y, t_z]^T$ in Frame 6:
$$T_0^{\text{TCP}}(q) = T_0^6(q) \cdot T(\mathbf{p}_{\text{tcp}})$$

### Exact AR4-MK5 Standard DH Parameter Table
| Joint | Sub-Assembly Link | $\theta_i$ (deg) | $\alpha_i$ (deg) | $a_i$ (mm) | $d_i$ (mm) | Travel Limits (deg) | Steps / deg |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **J1** | `01_LINK1_TURRET` | $q_1 + 0^\circ$ | $-90^\circ$ | `64.20` | `169.77`\* | `[-170, +170]` | `88.8889` |
| **J2** | `02_LINK2_UPPER_ARM` | $q_2 - 90^\circ$ | $0^\circ$ | `305.00` | `0.00` | `[-42, +90]` | `111.1111` |
| **J3** | `03_LINK3_ELBOW` | $q_3 + 180^\circ$ | $+90^\circ$ | `0.00` | `0.00` | `[-89, +52]` | `111.1111` |
| **J4** | `04_LINK4_FOREARM` | $q_4 + 0^\circ$ | $-90^\circ$ | `0.00` | `222.63`\*\* | `[-165, +165]` | `99.5556` |
| **J5** | `05_LINK5_WRIST_PITCH` | $q_5 + 0^\circ$ | $+90^\circ$ | `0.00` | `0.00` | `[-105, +105]` | `43.7205` |
| **J6** | `06_LINK6_TOOL_FLANGE` | $q_6 + 0^\circ$ | $0^\circ$ | `0.00` | `41.00` | `[-155, +155]` | `44.4444` |

- \*`d1 = 169.77 mm` includes the `18.00 mm` **J1 Base Enclosure Front** (`151.77 mm` from bottom of Part #01 J1 Base Plate).
- \*\*`d4 = 222.63 mm` is the official Excel DH value (STL stackup is `222.59 mm`, manual p. 373 drawing lists `222.94 mm`).

### Verified Reference Poses (Zero TCP Offset)
| Preset | Joint Angles $q$ (deg) | Flange Position `[X, Y, Z]` (mm) | ZYX Euler `(Rz, Ry, Rx)` | Tool Axis ($Z_6$) & Kinematic Notes |
| :--- | :--- | :---: | :---: | :--- |
| **Home Pose** *(Excel default)* | `[0, 0, 0, 0, 90, 0]` | `[286.83, 0.00, 433.77]` | `(180°, 0°, 180°)` | `[0, 0, -1]` straight down (`-Z`), non-singular |
| **CAD Zero / Wrist Singularity** | `[0, 0, 0, 0, 0, 0]` | `[327.83, 0.00, 474.77]` | `(0°, 90°, 0°)` | `[+1, 0, 0]` horizontally forward (`+X`), matches `AR4_MK5_MAIN` CAD zero-pose; **wrist singularity** ($q_5 = 0^\circ$ makes J4 & J6 axes collinear) |
| **Candle / Vertical** | `[0, 0, -89, 0, 0, 0]` | `[68.80, 0.00, 738.36]` | `(0°, 1°, 0°)` | Forearm nearly vertical (`+Z`), near elbow extension |
| **Ready Pose** | `[0, 15, -20, 0, 75, 0]` | `[378.95, 0.00, 445.25]` | `(180°, 20°, 180°)` | Comfortable forward-down operating configuration |

### Orientation Conventions
- **Intrinsic ZYX Euler Angles** $(R_z, R_y, R_x)$ matching `AR4 kinematic model (standard DH).xlsm` Sheet 2: $R = R_z(\psi)\, R_y(\theta)\, R_x(\phi)$.
- **Unit Quaternions** $\{w, x, y, z\}$ used internally for smooth orientation error computation in IK and SLERP interpolation in Cartesian trajectory planning.

---

## 3. Mathematical Solvers

### 3.1 Geometric Jacobian & Singularity Analysis (`src/kinematics/jacobian.ts`)
- Computes the exact $6 \times 6$ geometric Jacobian $J(q)$ in base frame coordinates for revolute joints:
  $$J_i = \begin{bmatrix} \mathbf{z}_{i-1} \times (\mathbf{p}_e - \mathbf{p}_{i-1}) \\ \mathbf{z}_{i-1} \end{bmatrix}$$
  where $\mathbf{p}_{i-1}$ and $\mathbf{z}_{i-1}$ are the origin and Z-axis of frame $T_0^{i-1}$, and $\mathbf{p}_e$ is the TCP position (scaled consistently in meters or with length-normalized angular/linear units when computing SVD, while preserving exact `mm/rad` and `rad/rad` entries in `matrix`).
- Computes singular values $\sigma_1 \ge \dots \ge \sigma_6 \ge 0$, Yoshikawa manipulability $w = \prod \sigma_i$, normalized manipulability $\in [0, 1]$, and condition number $\kappa = \sigma_1 / \max(\sigma_6, 10^{-9})$.
- **Singularity Detection:**
  - **Wrist Singularity:** Triggered when $|\sin(q_5)| < \sin(5^\circ)$ (i.e. $q_5 \approx 0^\circ$ under the exact Excel DH convention, making J4 and J6 rotation axes collinear!).
  - **Elbow Singularity:** Triggered when upper arm ($a_2$) and forearm ($d_4$) approach collinearity ($q_3 \approx -90^\circ$ straight up or $q_3 \approx +90^\circ$ folded; note J3 travel `[-89°, +52°]` approaches straight-out extension at $q_3 \le -82^\circ$).
  - **Shoulder Singularity:** Triggered when the wrist center $\mathbf{p}_w = \mathbf{p}_4$ approaches the J1 rotation axis ($\sqrt{x_w^2 + y_w^2} < 25\text{ mm}$).

### 3.2 Inverse Kinematics (`src/kinematics/ik.ts`)
- **Damped Least-Squares (Levenberg-Marquardt)** iterative solver:
  $$\Delta q = J^T (J J^T + \lambda^2 I_6)^{-1} \mathbf{e}$$
  where $\mathbf{e} = [\mathbf{p}_{\text{target}} - \mathbf{p}_{\text{cur}},\; \mathbf{e}_{\text{rot}}]^T$, and $\mathbf{e}_{\text{rot}}$ is extracted via quaternion orientation error $\mathbf{q}_{\text{err}} = \mathbf{q}_{\text{target}} \otimes \mathbf{q}_{\text{cur}}^{-1}$.
- Adaptive damping $\lambda$ increases smoothly when $\sigma_{\min}$ drops near singularities.
- Enforces hard joint limits `[minDeg, maxDeg]` every iteration with backtracking line search.
- Multi-start fallback: tries the current joint seed first (smooth branch continuity), followed by deterministic seeded restarts + preset seeds (`home`, `ready`, `candle`) if the initial seed stalls in a local minimum or joint limit.
- Status classification: `'converged'` (`posErr < 0.5 mm` and `rotErr < 0.5°`), `'near_limit'` (converged with any joint within `2°` of travel limit), or `'unreachable'`.

### 3.3 Trajectory Planning (`src/kinematics/trajectory.ts`)
- **Joint-Space Interpolation:** Minimum-jerk quintic polynomial $s(\tau) = 10\tau^3 - 15\tau^4 + 6\tau^5$ between consecutive waypoint joint vectors; guarantees zero velocity & acceleration at waypoint boundaries and respects joint limits.
- **Cartesian-Space Interpolation:** Minimum-jerk time scaling of linear TCP translation + quaternion SLERP between waypoint FK poses, solving continuous seeded IK at each sample and flagging unreachable segments (`reachable: false`) for red trajectory highlighting in the 3D scene.

---

## 4. 3D Visualization, Real AR4-MK5 CAD Pipeline & Workspace Cloud

### 4.1 Coordinate System Mapping (Robotics Z-Up ↔ Three.js Y-Up)
- All kinematics math runs in **Standard Robotics Z-Up right-handed coordinates in millimeters (mm)** (`+X` forward, `+Y` left, `+Z` up).
- The 3D scene root applies a single clean `-90°` X-rotation (`[-Math.PI / 2, 0, 0]`) and millimeter-to-scene scale (`0.001` = meters in Three.js world space) so that every DH frame matrix $T_0^i$ maps directly to a Three.js `Matrix4` without ad-hoc axis swaps inside link meshes.

### 4.2 Real AR4-MK5 `.STL` CAD Mesh Mode (Default) & Procedural Toggle
- **Default Mode (`cad`):** Loads real AR4-MK5 `.STL` meshes from `public/models/` using Three.js `STLLoader` (34 unique real CAD STLs — all 26 structural parts + 7 functional STLs + `J1 Base Enclosure Front` — plus lightweight link-grouped COTS hardware meshes for motors, gearboxes, bearings, pulleys, shafts, and guide rods).
- Each mesh entry in `src/scene/ar4CadManifest.ts` carries an exact Python-verified 4×4 `rawToLinkMatrix` mapping raw STL coordinates directly into its parent DH link frame `T0_link` (`linkIndex` `0` through `6`), mathematically verified against `ar4_assembly_kinematics.py` (shifted `+18.00 mm` in Z for the base enclosure) to **`< 0.05 mm` max vertex error**.
- **Procedural / Kinematic Stick Mode (`procedural`):** Viewport toggle renders clean anodized cylindrical links, spherical/cylindrical joint housings, and high-visibility kinematic bone lines for unobstructed inspection of DH geometry, joint axes, and singularities.
- **Additional Visual Overlays:** Toggleable DH coordinate frame triads (`RGB = XYZ`), joint angle/name floating labels, COTS motors/hardware visibility, interactive 3D IK target gizmo, and trajectory path tube (cyan for reachable, red for unreachable).

### 4.3 Web Worker 3D Reachable Workspace Cloud
- `src/workers/workspace.worker.ts` runs Sobol/quasi-random or seeded uniform Monte Carlo sampling across joint limits `[minDeg, maxDeg]`, evaluating FK + Yoshikawa manipulability in batches with progress reporting (`0–100%`).
- Transfers `Float32Array` buffers (`positions`, `zValues`, `radii`, `manipulabilities`) via zero-copy `Transferable` messages.
- Supports interactive colormap switching (`Z-Height`, `Radial Reach`, `Manipulability`), point opacity/size control, and real-time 3D bounding-box slicing (`X/Y/Z` min/max sliders) to inspect internal workspace cavities.

---

## 5. User Interface & Engineering Workbench Layout

- **Theme:** High-contrast dark engineering CAD aesthetic (`#0b0f17` canvas backdrop, `#111827` docked panels, `#1f2b40` hairlines, `#38bdf8` cyan primary accents, `#f59e0b` amber warnings, `#ef4444` singularity/limit alerts, `JetBrains Mono` for all numerical telemetry).
- **Top Header Bar:** App title & AR4-MK5 badge, **CAD / Procedural** render mode toggle, overlay toggles (DH Frames, Labels, COTS, Grid), camera view presets (`Isometric`, `Front`, `Side`, `Top`), and quick Pose Presets (`Home`, `CAD Zero`, `Candle`, `Ready`, `Wrist Singularity`).
- **Left Inspector Dock (Collapsible):**
  - **FK Control Tab:** 6 joint sliders with live degree inputs, limit progress bars, near-limit highlighting, stepper pulse counters (`steps/deg`), and quick zero/home buttons.
  - **DH & TCP Tab:** Editable Standard DH parameter table (`thetaOffset`, `alpha`, `a`, `d`, `min`, `max`), live TCP offset (`X/Y/Z` mm), and Reset to AR4-MK5 Defaults button.
- **Right Inspector Dock (Collapsible):**
  - **IK & Diagnostics Tab:** Target Pose (`X, Y, Z` mm + `Rz, Ry, Rx` deg) inputs, Solve IK / Sync from FK buttons, convergence badge & residual error telemetry, interactive 3D gizmo toggle, plus Jacobian Manipulability gauge, Condition Number, Singular Values, and Singularity Warning cards.
  - **Workspace Tab:** Sample count selector (`10k`, `25k`, `50k`, `100k`), Generate/Clear controls with live progress bar, Color Mode selector, 3D X/Y/Z Slice Box sliders, and Reach/Volume metrics summary.
  - **Trajectory Tab:** Waypoint list (Record Current Pose, Jump, Delete, Reorder, Duration), Interpolation mode toggle (`Joint` vs `Cartesian`), Play/Pause/Loop/Speed controls, Timeline scrubber, and JSON Program Export / Import.
- **Bottom Telemetry Strip:** Live flange/TCP XYZ (mm), ZYX Euler (deg), manipulability index, active singularity badge, and trajectory progress status.

---

## 6. Verification & Automated Test Criteria

All acceptance checks must pass via `npm test` (Vitest) and `npm run build` (`tsc --noEmit && vite build`):

1. **Vitest Forward Kinematics Reference Checks (Tolerance `< 0.01 mm`):**
   - **Home Pose** `q = [0, 0, 0, 0, 90, 0]` deg → Flange position `[286.83, 0.00, 433.77]` mm, ZYX Euler `(180°, 0°, 180°)`, tool axis `[0, 0, -1]`.
   - **CAD Zero Pose** `q = [0, 0, 0, 0, 0, 0]` deg → Flange position `[327.83, 0.00, 474.77]` mm, tool axis `[+1, 0, 0]`.
   - **Candle Pose** `q = [0, 0, -89, 0, 0, 0]` deg → Flange position `[68.80, 0.00, 738.36]` mm.
   - **TCP Offset Check:** Non-zero `tcpOffset = [0, 0, 50]` mm shifts Home Pose TCP to `[286.83, 0.00, 383.77]` mm and CAD Zero TCP to `[377.83, 0.00, 474.77]` mm.
2. **Jacobian & Singularity Verification:**
   - Analytical geometric Jacobian matches central finite-difference numerical Jacobian within `1e-4` across random configurations.
   - Wrist singularity flag triggers at `q = [0, 0, 0, 0, 0, 0]` (`q5 = 0°`) and clears at Home Pose `q = [0, 0, 0, 0, 90, 0]`.
3. **IK Round-Trip & Unreachability Tests:**
   - Solving IK for reachable FK targets across varied joint configurations recovers target pose within `< 0.5 mm` position error and `< 0.5°` orientation error while staying strictly within joint limits.
   - Out-of-envelope target (e.g. `[1500, 0, 500] mm`) cleanly returns `status: 'unreachable'` without NaN/Infinity.
4. **Trajectory Interpolation Tests:**
   - Joint-space and Cartesian-space paths accurately hit start and end waypoints, respect sample monotonicity, and flag unreachable Cartesian midpoints.
5. **CAD Mesh Alignment Verification (`scripts/extract_cad_manifest.py`):**
   - For every STL instance in `src/scene/ar4CadManifest.ts`, `T0_link(q=0) @ rawToLinkMatrix` reproduces the exact `ar4_assembly_kinematics.py` zero-pose world vertices (shifted `+18.00 mm` in Z) to **`< 0.05 mm`** maximum vertex error.
6. **Build Integrity:**
   - Zero TypeScript errors (`npx tsc --noEmit`), clean Vite production bundle (`npm run build`), zero browser console errors.
