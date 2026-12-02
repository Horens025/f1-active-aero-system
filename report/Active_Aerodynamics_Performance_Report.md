# Design and Simulation of an F1 Active Aerodynamics System
**Aerodynamic Performance Report & Conclusions**

---

## 1. Executive Summary & Core Question
**Why do F1 cars need active aerodynamics?**

A Formula 1 car faces a fundamental aerodynamic conflict between **high downforce** (required in corners and braking zones for lateral/longitudinal tire grip) and **low drag** (required on straights for acceleration and top speed). Because aerodynamic downforce and drag scale with speed squared ($F \propto V^2$), a fixed high-downforce wing setup hits a severe aerodynamic drag wall on long straights, whereas a fixed low-drag setup sacrifices cornering grip and braking stability.

An **active aerodynamics system** resolves this trade-off by dynamically adjusting front and rear wing flap angles between **Straight Mode (`0°` flap)** on high-speed straights and **Corner Mode (`30°` flap)** during braking and cornering. Across a 5.8 km benchmark Grand Prix circuit simulation:
- **Fixed High-Downforce (`30°`)**: `82.277 s` lap time (`296.54 km/h` top speed, `241.43 km/h` avg corner speed)
- **Fixed Low-Drag (`0°`)**: `83.985 s` lap time (`369.61 km/h` top speed, `214.42 km/h` avg corner speed)
- **Active Aero (`0° / 30°`)**: **`76.250 s` lap time** (**`6.027 s` faster** than Fixed High-DF, **`7.735 s` faster** than Fixed Low-Drag), reaching `368.71 km/h` on straights and `250.45 km/h` average cornering speed.

> **Simulation Scope Note:** Because ANSYS Fluent, OpenFOAM/WSL, and MATLAB are not currently installed on this workstation, the aerodynamic coefficients, pressure contours, and velocity streamlines reported below were computed using a physics-based **2D Ground-Effect Multi-Element Hess-Smith Panel Solver with Viscous Boundary-Layer & 3D Finite-Wing Corrections** (`aero_sim/preliminary_aero_panel_solver.py`). Full ready-to-run **SolidWorks 2026**, **OpenFOAM (`simpleFoam`, $k$-$\omega$ SST)**, **ANSYS Fluent**, and **MATLAB** packages are included so full 3D RANS CFD results can drop directly into `results/aero_table.csv`.

---

## 2. Theoretical Background & Governing Equations
Aerodynamic forces acting on an inverted wing at free-stream velocity $V$ and air density $\rho = 1.225\text{ kg/m}^3$ are governed by:

$$F_L = \frac{1}{2}\rho V^2 C_L A \qquad \text{(Downforce, acting in } -Y \text{)}$$

$$F_D = \frac{1}{2}\rho V^2 C_D A \qquad \text{(Drag, acting in } +X \text{)}$$

$$\text{Aerodynamic Efficiency: } \frac{L}{D} = \frac{C_L}{C_D}$$

Total drag decomposes into parasitic skin-friction/form drag, lift-induced vortex drag, and high-angle pressure/separation drag:

$$C_D = C_{D,0}(Re) + \frac{C_L^2}{\pi e AR_{\text{eff}}} + C_{D,\text{sep}}(\delta_f)$$

Because $C_{D,i} \propto C_L^2$, doubling downforce roughly quadruples induced drag—explaining why aerodynamic efficiency $L/D$ drops sharply as flap deflection increases from `0°` to `30°`.

---

## 3. CAD Geometry & Fluid Domain Preparation
Parametric 2D and 3D multi-element wing geometries were generated in Python (`cad/generate_wing_cad.py`) as `.step`, `.stl`, and `.dat` coordinate files in `cad/output/`, alongside a native **SolidWorks 2026 VBA macro** (`cad/solidworks_active_aero_macro.vb`).

| Component | Airfoil Profiles (Inverted) | Chord $c$ [m] | Span $b$ [m] | Ref. Area $A$ [m²] | Ride Height $h$ [m] | Flap Angles $\delta_f$ |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: |
| **Front Wing** | Main: NACA 4412 ($+4^\circ$) / Flap: NACA 2412 | `0.50` | `1.80` | `0.9000` | `0.085` (ground effect) | `0°, 10°, 20°, 30°` |
| **Rear Wing** | Main: NACA 6412 ($+8^\circ$) / Flap: NACA 4412 | `0.45` | `1.05` | `0.4725` | `0.720` (freestream) | `0°, 10°, 20°, 30°` |

![CAD Wing Configurations](../results/figures/cad_wing_configurations.png)

### CFD Fluid Domain & Boundary-Layer Meshing Specification
- **Fluid Box Dimensions:** Inlet placed **$5c$ upstream** of leading edge (`-2.50 m` front / `-2.25 m` rear); outlet placed **$10c$ downstream** of trailing edge (`+5.50 m` front / `+4.95 m` rear); top farfield at $5c + h$; 3D half-span centerline symmetry at $z = 0$ with outer side boundary at $3 b_{\text{half}}$.
- **Target $y^+$ (`30–100` with wall functions):** At $V = 80\text{ m/s}$, $c = 0.50\text{ m}$, $\nu = 1.461\times 10^{-5}\text{ m}^2/\text{s}$ ($Re = 2.74\times 10^6$), targeting $y^+ \approx 50$ requires a first cell center distance $y_1 \approx 0.23\text{ mm}$ (**first inflation layer height $\Delta y_1 = 0.45\text{ mm}$**), `10–15` prism layers at `1.2` growth rate.
- **CFD Solver Setup (`cfd/openfoam_template/` & `cfd/ANSYS_FLUENT_SETUP_GUIDE.md`):** Steady-state RANS (`simpleFoam`), **$k$-$\omega$ SST** turbulence model, **moving ground wall** matching inlet speed (`50, 80, 90 m/s`).

---

## 4. Aerodynamic Simulation Results

### 4.1 Coefficient Table ($C_L$, $C_D$, $L/D$) Across Flap Angles & Speeds
At $V = 80\text{ m/s}$ ($288\text{ km/h}$), switching between Straight Mode (`0°`) and Corner Mode (`30°`) yields:

| Wing | Flap Angle [deg] | Speed [m/s] | Reynolds No. | $C_L$ | $C_D$ | $L/D$ | Downforce [N] | Drag [N] |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Front Wing** | `0°` (Straight) | `50` | `1.71e6` | `2.078` | `0.364` | `5.72` | `2,864` | `501` |
| **Front Wing** | `0°` (Straight) | `80` | `2.74e6` | `2.078` | `0.363` | `5.73` | `7,331` | `1,280` |
| **Front Wing** | `0°` (Straight) | `90` | `3.08e6` | `2.078` | `0.363` | `5.73` | `9,278` | `1,619` |
| **Front Wing** | `10°` | `80` | `2.74e6` | `3.184` | `0.850` | `3.74` | `11,231` | `3,000` |
| **Front Wing** | `20°` | `80` | `2.74e6` | `3.682` | `1.178` | `3.13` | `12,991` | `4,155` |
| **Front Wing** | `30°` (Corner) | `50` | `1.71e6` | `3.824` | `1.352` | `2.83` | `5,271` | `1,863` |
| **Front Wing** | `30°` (Corner) | `80` | `2.74e6` | `3.824` | `1.351` | `2.83` | `13,493` | `4,766` |
| **Front Wing** | `30°` (Corner) | `90` | `3.08e6` | `3.824` | `1.351` | `2.83` | `17,077` | `6,031` |
| **Rear Wing** | `0°` (Straight) | `50` | `1.54e6` | `0.812` | `0.075` | `10.79` | `587` | `55` |
| **Rear Wing** | `0°` (Straight) | `80` | `2.46e6` | `0.812` | `0.074` | `10.92` | `1,504` | `138` |
| **Rear Wing** | `0°` (Straight) | `90` | `2.77e6` | `0.812` | `0.074` | `10.95` | `1,903` | `174` |
| **Rear Wing** | `10°` | `80` | `2.46e6` | `1.259` | `0.177` | `7.09` | `2,331` | `329` |
| **Rear Wing** | `20°` | `80` | `2.46e6` | `1.613` | `0.335` | `4.81` | `2,987` | `621` |
| **Rear Wing** | `30°` (Corner) | `50` | `1.54e6` | `1.869` | `0.532` | `3.51` | `1,352` | `385` |
| **Rear Wing** | `30°` (Corner) | `80` | `2.46e6` | `1.869` | `0.532` | `3.52` | `3,462` | `985` |
| **Rear Wing** | `30°` (Corner) | `90` | `2.77e6` | `1.869` | `0.531` | `3.52` | `4,382` | `1,246` |

*(Full 24-row dataset available in `results/aero_table.csv`.)*

### 4.2 Pressure Contours & Velocity Streamlines ($V_\infty = 80\text{ m/s}$)
At $0^\circ$ flap, air passes smoothly through the slot gap with minimal wake deflection, keeping drag low. At $30^\circ$ flap, strong circulation amplifies the suction peak ($C_p < -2.8$) beneath the mainplane (intensified on the front wing by Venturi ground effect), increasing total wing downforce at `80 m/s` from `8,835 N` to `16,955 N` (**+91.9%**) while increasing wing drag from `1,417 N` to `5,751 N` (**+305.7%**).

![Front Wing Flow Field](../results/figures/flowfield_front_wing_v80.png)

![Rear Wing Flow Field](../results/figures/flowfield_rear_wing_v80.png)

### 4.3 Aerodynamic Polars ($C_L$, $C_D$, $L/D$ vs. Flap Angle)
![Aerodynamic Polars](../results/figures/aero_polars_vs_angle.png)

Key observations:
1. **Diminishing downforce returns above `20°`:** Front wing $C_L$ rises steeply from `0° -> 10°` (`+53%`), then flattens toward `30°` as boundary-layer thickening and adverse pressure gradients cap suction.
2. **Quadratic drag penalty:** Drag increases nearly `3.7×` (front wing) and `7.1×` (rear wing) from `0°` to `30°`, driving aerodynamic efficiency $L/D$ down from `5.73 -> 2.83` (front) and `10.92 -> 3.52` (rear).
3. **Reynolds number sensitivity:** Increasing speed from `50 m/s` to `90 m/s` slightly lowers skin-friction drag $C_D$ (`~0.0011` reduction) due to boundary-layer thinning, slightly improving $L/D$.

---

## 5. Active Aerodynamics Control System Design
The rule-based controller (`matlab/active_aero_controller.m` and `python_postprocess/run_active_aero_study.py`) selects **Straight Mode (`0°`)** vs. **Corner Mode (`30°`)** using vehicle speed, steering-wheel angle (12:1 steering rack), braking status, and a `3 m/s` hysteresis band to prevent actuator oscillation:

- **Activate Straight Mode (`0°`):** $V \ge 55\text{ m/s}$ (`198 km/h`), $|\delta_{\text{steer}}| \le 5.0^\circ$, and `braking == false`
- **Return to Corner Mode (`30°`):** $V < 52\text{ m/s}$ (`187 km/h`), OR $|\delta_{\text{steer}}| > 5.0^\circ$, OR `braking == true`

![Active Aero Controller Operating Map](../results/figures/active_aero_controller_map.png)

---

## 6. Circuit Lap Simulation Comparison
Using a quasi-steady forward-backward point-mass F1 car model (`798 kg`, `735 kW`, $\mu_x = 1.65$, $\mu_y = 1.80$, underbody baseline $C_{L,0}A = 1.85\text{ m}^2$, chassis drag $C_{D,0}A = 0.68\text{ m}^2$) over a **5.8 km benchmark circuit** (14 straight/corner segments):

| Configuration | Lap Time [s] | Delta vs. High-DF [s] | Top Speed [km/h] | Avg Speed [km/h] | Avg Corner Speed [km/h] | Straight Mode [%] |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **Fixed High-Downforce (`30°`)** | `82.277` | `0.000` | `296.54` | `253.56` | `241.43` | `0.0%` |
| **Fixed Low-Drag (`0°`)** | `83.985` | `+1.708` | `369.61` | `248.40` | `214.42` | `100.0%` |
| **Active Aero (`0° / 30°`)** | **`76.250`** | **`-6.027`** | **`368.71`** | **`273.60`** | **`250.45`** | **`59.2%`** |

![Lap Time Comparison](../results/figures/lap_time_comparison.png)

---

## 7. Conclusions & Recommendations
1. **Active aerodynamics eliminates the straight-vs-corner compromise:** By running in `0°` Straight Mode for `59.2%` of the lap, the active system reduces combined wing drag at `80 m/s` by **75.4%** (`5,751 N -> 1,417 N`), unlocking `+72 km/h` higher straight-line speed than Fixed High-Downforce.
2. **Braking & cornering safety requires instant Corner Mode transition:** Closing the flaps to `30°` under braking and steering (`|\delta| > 5°`) restores `39.4 kN` peak car downforce, enabling late braking and `250.5 km/h` average corner speeds—cutting **`6.03 s`** per lap compared to Fixed High-Downforce and **`7.74 s`** compared to Fixed Low-Drag.
3. **Next Step for Full RANS Validation:** Execute `cfd/openfoam_template/run_sweep.sh` (in OpenFOAM/WSL) or import `cad/output/*.step` into ANSYS Fluent using `cfd/ANSYS_FLUENT_SETUP_GUIDE.md` to capture 3D endplate tip vortices, slot-jet boundary-layer re-energization, and viscous wake separation in full $k$-$\omega$ SST RANS, then replace `results/aero_table.csv` and re-run `matlab/run_all_matlab.m`.
