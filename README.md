# AR4-MK5 Studio — 6-DOF Robotic Arm Kinematics & Pick-and-Place Simulator

A browser-based, 60 FPS engineering simulator and digital twin for the **Annin Robotics AR4-MK5** 6-DOF articulated robotic arm, built with **React 18, TypeScript, Three.js (`@react-three/fiber`), Tailwind CSS, and Zustand**.

All robotics mathematics lives in a pure, zero-dependency TypeScript engine (`src/kinematics/`) verified against CATIA V5 assembly metrology and the official Standard DH spreadsheet via 33 automated Vitest unit tests.

---

## Engineering Architecture

- **Standard Denavit-Hartenberg Forward Kinematics (`src/kinematics/dh.ts`):**
  - Exact AR4-MK5 Standard DH table ($A_i = R_z(\theta_i)\, T_z(d_i)\, T_x(a_i)\, R_x(\alpha_i)$) in right-handed **Z-up millimeters**:
    - `θ = [q1, q2 − 90°, q3 + 180°, q4, q5, q6]`
    - `α = [−90°, 0°, +90°, −90°, +90°, 0°]`
    - `a = [64.20, 305.00, 0, 0, 0, 0] mm`, `d = [169.77, 0, 0, 222.63, 0, 41.00] mm`
  - Live `⁰T₆` homogeneous transform, intrinsic ZYX Euler angles, unit quaternions, custom TCP offset, and AR4 stepper microstep counts.
- **6×6 Geometric Jacobian & Singularity Analysis (`src/kinematics/jacobian.ts`):**
  - Analytical base-frame Jacobian verified against central finite differences to `< 1e-7`.
  - Cyclic Jacobi SVD computing **Yoshikawa Manipulability** ($w = \sqrt{\det(JJ^T)}$), condition number $\kappa(J) = \sigma_1 / \sigma_6$, and real-time **Wrist**, **Elbow**, and **Shoulder** singularity detection with 3D joint highlighting.
- **Adaptive Damped Least Squares (DLS) Inverse Kinematics (`src/kinematics/ik.ts`):**
  - Scale-balanced Levenberg-Marquardt solver with SO(3) axis-angle orientation residuals, mechanical limit enforcement, deterministic multi-start seeds, and an integrated **Ground Plane (`Z ≥ 0`) barrier** favoring elbow-up poses.
- **Safety Guards & Workcell Physics (`src/kinematics/collision.ts`, `src/store/useRobotStore.ts`):**
  - Multi-point worktable clearance (`Floor Z ≥ 0`) with 28-iteration bisection clamping and capsule-based non-adjacent link **Self-Collision** monitoring.
  - **4 Swappable End-of-Arm Tools (EOAT)** with automatic dynamic TCP coupling: **AR4-SG1 Parallel Gripper** (`+80 mm Z`), **Vacuum Suction Cup** (`+58 mm Z`), **24V Electromagnet** (`+52 mm Z`, ferrous-only), and **Bare Flange** (`0 mm`).
  - Pick Tray (`P1–P3`) & Outfeed Pallet (`D1–D3`), rigid grasp attachment, `9.81 m/s²` gravity drop & stacking physics, and one-click **Single Pick & Place** and **3-Part Palletize** automated cycles.
- **Monte Carlo Reachable Workspace Web Worker (`src/workers/workspaceWorker.ts`):**
  - Samples up to `30,000` valid joint configurations off the main thread (~35 ms) using zero-copy Transferables, 30 mm 3D voxel volume estimation, color ramps (`Z-Height`, `Radial`, `Manipulability`), and live `XY / XZ / YZ` cross-section slicing.
- **Live Teleop / Teach Pendant Mode (`src/kinematics/teleop.ts`, `src/scene/TeleopController.tsx`):**
  - Toggleable via `T` with auto-detected **AZERTY (`ZQSD` / `A-E`)** and **QWERTY (`WASD` / `Q-E`)** physical key mapping (`event.code`), `1–6` + `←/→` joint jogging, `Shift` 25% precision mode, `G` / `X` Grip & Release, and `Alt/Option + Click` 3D raycast targeting.

---

## Compressed CAD Asset Pipeline

All 58 raw `.STL` files (52 AR4-MK5 structural/COTS parts + 6 `AR4-SG1` gripper parts) are baked at verified link-frame transforms, creased-normal shaded, welded, 14-bit quantized (`0.0059 mm` max deviation), and compressed via **Meshopt (`EXT_meshopt_compression`)** into 15 `.glb` bundles:

| Asset Format | Files | Total Size | Reduction |
| :--- | ---: | ---: | ---: |
| Raw `.STL` (`public/models/`) | 58 | `10.20 MB` | baseline |
| Compressed `.GLB` (`public/models-glb/`) | 15 | **`1.02 MB`** | **`-90.0%`** |

Production builds automatically strip `dist/models/` so only the `1.02 MB` `models-glb/` bundles ship. Re-run compression anytime with `npm run optimize:models`.

---

## Local Development & Verification

```bash
cd kinematics-sim
npm install
npm run dev       # Start Vite dev server
npx vitest run    # Run all 33 kinematics, safety, teleop & re-grasp tests
npm run build     # Type-check + build production dist/
npm run preview   # Preview production bundle locally
```

---

## Deployment

### Option A — Deploy to Vercel (Recommended, Zero Config)
```bash
cd kinematics-sim
npx vercel --prod
```
Or import the repository in the Vercel dashboard and set **Root Directory** to `kinematics-sim` (`vercel.json` is pre-configured with Vite build & immutable `.glb` caching headers).

### Option B — Deploy to GitHub Pages
1. Copy `.github/workflows/deploy.yml` to your repository root's `.github/workflows/deploy.yml` (if `kinematics-sim/` is a subfolder — the workflow auto-detects both root and subfolder layouts).
2. In your GitHub repository go to **Settings → Pages → Build and deployment → Source** and select **GitHub Actions**.
3. Push to `main`:
```bash
git add .
git commit -m "Deploy AR4-MK5 Kinematics Studio"
git push origin main
```
`vite.config.ts` uses relative `base: './'` (overridable via `VITE_BASE_PATH`) and `import.meta.env.BASE_URL` for all `.glb` and Web Worker URLs, so subpath hosting (`https://<user>.github.io/<repo>/`) works out of the box.
