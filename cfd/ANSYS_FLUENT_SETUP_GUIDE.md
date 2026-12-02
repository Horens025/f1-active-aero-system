# ANSYS Fluent Setup Guide — F1 Active Aerodynamics CFD

This guide mirrors the exact geometry, boundary conditions, and solver settings defined in the project specification for **ANSYS Fluent**.

## 1. Geometry Import & Fluid Domain Preparation
1. Open **SpaceClaim** or **DesignModeler** inside ANSYS Workbench.
2. Import the multi-position wing STEP files from `cad/output/`:
   - 2D verification first: `front_wing_2d_deg00.step`, `deg10`, `deg20`, `deg30` (or `rear_wing_2d_deg*.step`).
   - 3D assembly later: `front_wing_3d_deg*.step` and `rear_wing_3d_deg*.step` (half-span symmetry model).
3. Create (or import `cfd_domain_front_wing.step`) the fluid enclosure around the wing:
   - **Inlet:** `5c` upstream of mainplane leading edge (`-2.50 m` for front wing `c = 0.50 m`; `-2.25 m` for rear wing `c = 0.45 m`).
   - **Outlet:** `10c` downstream of trailing edge (`+5.50 m` from LE for front wing; `+4.95 m` from LE for rear wing).
   - **Ground plane:** `y = 0 m` (front wing placed at ride height `h = 0.085 m`; rear wing at `h = 0.72 m`).
   - **Top / Farfield:** `5c` above the wing (`y = 2.60 m` front wing, `y = 3.00 m` rear wing).
   - **3D Symmetry:** Cut on the car centerline (`z = 0`), outer spanwise boundary at `3 * b_half` (`z = 2.70 m` for front wing, `z = 1.60 m` for rear wing).
4. Subtract the solid wing geometry from the fluid box (Boolean Subtract) and create Named Selections:
   - `inlet`, `outlet`, `ground`, `top_farfield`, `symmetry_center`, `side_farfield`, `wing_main`, `wing_flap`, `endplate`.

## 2. Meshing & Boundary Layer Inflation (`y+ = 30–100`)
Target Reynolds number at `V = 80 m/s`, `c = 0.50 m`, `ν = 1.461e-5 m²/s`:
- `Re = 2.74 × 10⁶`
- Estimated skin friction: `Cf ≈ 0.026 · Re^(-1/7) ≈ 0.00313`
- Friction velocity: `u_τ = V · sqrt(Cf / 2) ≈ 3.16 m/s`
- For `y+ = 50` (center of `30–100` wall-function range):
  - First cell center distance: `y1 = (y+ · ν) / u_τ = 0.23 mm`
  - **First layer thickness:** `Δy1 = 2 · y1 ≈ 0.46 mm` (use `0.45 mm` at `80 m/s`; `0.68 mm` at `50 m/s`; `0.40 mm` at `90 m/s`)
  - **Number of inflation layers:** `12`–`15`
  - **Growth rate:** `1.20`
- Body of Influence (BOI) refinement around the wing (`1c` upstream to `3c` wake): element size `5–10 mm` (2D) or `8–15 mm` (3D).
- Surface sizing on wing airfoil curves/faces: `1.5–3.0 mm`, curvature normal angle `8°`.

## 3. Fluent Solver Setup
- **Solver:** Pressure-Based, **Steady-State**
- **Viscous Model:** **k-ω SST** (Shear Stress Transport, standard wall-function blending)
- **Fluid Material:** Air (`ρ = 1.225 kg/m³`, `μ = 1.7894e-5 kg/(m·s)`)
- **Boundary Conditions:**
  - `inlet`: Velocity Inlet, magnitude = `50 m/s`, `80 m/s`, `90 m/s`; Turbulent Intensity = `1%`, Turbulent Viscosity Ratio = `5`
  - `outlet`: Pressure Outlet, Gauge Pressure = `0 Pa`
  - `ground`: Wall, **Moving Wall**, Translational speed = `50 / 80 / 90 m/s` in `+X` direction (matching inlet speed)
  - `wing_main`, `wing_flap`, `endplate`: Stationary No-Slip Wall
  - `top_farfield`, `side_farfield`: Symmetry (or Slip Wall)
  - `symmetry_center` (3D): Symmetry
- **Reference Values:**
  - Compute from `inlet`; set Area `A`: `0.90 m²` (full 3D front wing, or `0.45 m²` for half-span symmetry; `0.50 m²` per unit span in 2D), Length `c = 0.50 m` (front) / `0.45 m` (rear).
- **Solution Methods:**
  - Pressure-Velocity Coupling: **Coupled**
  - Spatial Discretization: Gradient = Least Squares Cell Based; Pressure = Second Order; Momentum, k, ω = Second Order Upwind
- **Monitors & Convergence:**
  - Create Lift (`-Y` or `+Y` depending on coordinate axis—verify downforce sign!) and Drag (`+X`) coefficient report definitions.
  - Check surface `Wall Yplus` (`30 <= y+ <= 100` across >90% of wing surfaces).
  - Run `600–1000` iterations until residuals `< 1e-4` and `C_L`/`C_D` stabilize within `< 0.1%`.

## 4. Post-Processing Deliverables
Export for each angle (`0°`, `10°`, `20°`, `30°`) and speed (`50`, `80`, `90 m/s`):
1. Static Pressure Contour (`Pa` or `C_p`) on mid-span symmetry plane (`z = 0.25 m` or 2D plane).
2. Velocity Magnitude Contours & Pathlines/Streamlines around the slot gap and wake.
3. Force report table (`C_L`, `C_D`, `L/D`) -> save into `results/aero_table.csv` to feed `matlab/run_all_matlab.m`.
