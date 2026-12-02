# Design and Simulation of an F1 Active Aerodynamics System

> **Core Question:** *Why do Formula 1 cars need active aerodynamics?*  
> An end-to-end engineering study combining parametric 2D/3D multi-element wing CAD, CFD setups (OpenFOAM $k$-$\omega$ SST & ANSYS Fluent), ground-effect aerodynamic simulation, active aero control logic, circuit lap-time modeling, and an animated 1080p CAD blueprint showcase.

---

## Project Blueprint Showcase Video

![F1 Active Aerodynamics Blueprint Preview](results/figures/blueprint_preview.gif)

- **Full 1080p Blueprint Video (Silent, 30s):** [results/F1_Active_Aero_Blueprint_Showcase.mp4](results/F1_Active_Aero_Blueprint_Showcase.mp4)
- **Full 1080p Blueprint Video (With Sound Design, 30s):** [results/F1_Active_Aero_Blueprint_Showcase_Audio.mp4](results/F1_Active_Aero_Blueprint_Showcase_Audio.mp4)

---

## Key Results at a Glance

Across a **5.8 km benchmark Grand Prix circuit**, switching dynamically between **Straight Mode (`0°` flap)** and **Corner/Braking Mode (`30°` flap)** resolves the fixed-wing compromise between straight-line drag and cornering grip:

| Configuration | Lap Time [s] | Delta vs. High-DF | Top Speed [km/h] | Avg Corner Speed [km/h] | Straight Mode [%] |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Fixed High-Downforce (`30°`)** | `82.277` | `0.000 s` | `296.54` | `241.43` | `0.0%` |
| **Fixed Low-Drag (`0°`)** | `83.985` | `+1.708 s` | `369.61` | `214.42` | `100.0%` |
| **Active Aero (`0° / 30°`)** | **`76.250`** | **`-6.027 s`** | **`368.71`** | **`250.45`** | **`59.2%`** |

- **-75.4% Combined Wing Drag** in `0°` Straight Mode (`5,751 N -> 1,417 N` at `80 m/s`)
- **+91.9% Combined Wing Downforce** in `30°` Corner Mode (`8,835 N -> 16,955 N` at `80 m/s`)
- **-6.03 s/lap faster** than Fixed High-Downforce and **-7.74 s/lap faster** than Fixed Low-Drag

---

## Governing Equations

$$F_L = \frac{1}{2}\rho V^2 C_L A \qquad F_D = \frac{1}{2}\rho V^2 C_D A \qquad \frac{L}{D} = \frac{C_L}{C_D}$$

Total drag combines skin-friction/form drag, lift-induced vortex drag ($C_{D,i} \propto C_L^2$), and high-deflection separation drag—causing aerodynamic efficiency $L/D$ to drop sharply as flap angle increases from `0°` to `30°`.

---

## 1. Parametric 2D & 3D Wing CAD (`cad/`)

Multi-element inverted wings were generated parametrically using [cad/generate_wing_cad.py](cad/generate_wing_cad.py) (48 `.step`, `.stl`, and `.dat` files in `cad/output/`) alongside a native **SolidWorks 2026 VBA Macro** ([cad/solidworks_active_aero_macro.vb](cad/solidworks_active_aero_macro.vb)):

| Wing Assembly | Inverted Airfoil Profiles | Chord $c$ | Span $b$ | Ref. Area $A$ | Ride Height $h$ | Flap Positions |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: |
| **Front Wing** | Main: NACA 4412 ($+4^\circ$) / Flap: NACA 2412 | `0.50 m` | `1.80 m` | `0.9000 m²` | `0.085 m` (ground effect) | `0°, 10°, 20°, 30°` |
| **Rear Wing** | Main: NACA 6412 ($+8^\circ$) / Flap: NACA 4412 | `0.45 m` | `1.05 m` | `0.4725 m²` | `0.720 m` (freestream) | `0°, 10°, 20°, 30°` |

![CAD Wing Configurations](results/figures/cad_wing_configurations.png)

---

## 2. CFD Domain & Turbulence Setup (`cfd/`)

- **Fluid Domain:** Inlet **$5c$ upstream**, outlet **$10c$ downstream**, top farfield at $5c + h$, centerline symmetry, and **moving ground wall** ($U_{\text{wall}} = U_\infty \in \{50, 80, 90\}\text{ m/s}$).
- **Boundary Layer Inflation:** Targeting **$y^+ \in [30, 100]$** with wall functions ($Re \approx 2.74 \times 10^6$ at $80\text{ m/s} \implies$ first cell height $\Delta y_1 = 0.45\text{ mm}$, `10–15` prism layers at `1.2` growth rate).
- **Ready-to-Run CFD Cases:**
  - **OpenFOAM (`simpleFoam`, `kOmegaSST`):** [`cfd/openfoam_template/`](cfd/openfoam_template/) + [`run_sweep.sh`](cfd/openfoam_template/run_sweep.sh)
  - **ANSYS Fluent Guide:** [`cfd/ANSYS_FLUENT_SETUP_GUIDE.md`](cfd/ANSYS_FLUENT_SETUP_GUIDE.md)

---

## 3. Flow Field & Aerodynamic Polars (`aero_sim/` & `results/`)

> **Note on Simulation Fidelity:** Preliminary flowfields and coefficient tables in [`results/aero_table.csv`](results/aero_table.csv) were computed using a 2D ground-effect multi-element Hess-Smith panel solver with Reynolds-dependent viscous boundary-layer, stall-saturation, and 3D finite-wing endplate corrections ([`aero_sim/preliminary_aero_panel_solver.py`](aero_sim/preliminary_aero_panel_solver.py)). OpenFOAM / ANSYS Fluent templates are included to replace `aero_table.csv` with full 3D RANS $k$-$\omega$ SST data.

### Pressure Contours ($C_p$) & Velocity Streamlines at $V_\infty = 80\text{ m/s}$

![Front Wing Flow Field](results/figures/flowfield_front_wing_v80.png)

![Rear Wing Flow Field](results/figures/flowfield_rear_wing_v80.png)

### Aerodynamic Polars ($C_L$, $C_D$, $L/D$ vs. Flap Angle & Speed)

![Aerodynamic Polars](results/figures/aero_polars_vs_angle.png)

---

## 4. Active Aero Controller & Circuit Lap Simulation (`matlab/` & `python_postprocess/`)

The rule-based active aerodynamics controller switches between **Straight Mode (`0°`)** and **Corner/Braking Mode (`30°`)** using vehicle speed, steering-wheel angle (`12:1` rack), braking state, and a `3 m/s` hysteresis band:

- **Straight Mode (`0°`):** $V \ge 55\text{ m/s}\ (198\text{ km/h})$, $|\delta_{\text{steer}}| \le 5.0^\circ$, and not braking
- **Corner Mode (`30°`):** $V < 52\text{ m/s}\ (187\text{ km/h})$, OR $|\delta_{\text{steer}}| > 5.0^\circ$, OR braking

![Active Aero Controller Operating Map](results/figures/active_aero_controller_map.png)

![Lap Time Comparison](results/figures/lap_time_comparison.png)

---

## Repository Structure

```text
f1-active-aero-project/
├── README.md
├── report/
│   └── Active_Aerodynamics_Performance_Report.md
├── cad/
│   ├── generate_wing_cad.py                 # Parametric CadQuery STEP/STL/DAT generator
│   ├── solidworks_active_aero_macro.vb      # SolidWorks 2026 VBA macro
│   └── output/                              # 48 STEP, STL, and coordinate files (0°–30°)
├── cfd/
│   ├── ANSYS_FLUENT_SETUP_GUIDE.md
│   └── openfoam_template/                   # simpleFoam k-ω SST case + run_sweep.sh
├── aero_sim/
│   └── preliminary_aero_panel_solver.py     # 2D ground-effect panel + viscous/3D solver
├── matlab/
│   ├── run_all_matlab.m
│   ├── postprocess_active_aero.m
│   ├── active_aero_controller.m
│   └── lap_time_comparison.m
├── python_postprocess/
│   └── run_active_aero_study.py             # Python lookup tables, controller & lap model
├── video/
│   ├── generate_blueprint_video.py          # 1080p silent CAD blueprint showcase renderer
│   └── generate_blueprint_audio.py          # Synced ambient tech-blueprint soundtrack muxer
└── results/
    ├── F1_Active_Aero_Blueprint_Showcase.mp4
    ├── F1_Active_Aero_Blueprint_Showcase_Audio.mp4
    ├── aero_table.csv
    ├── lap_comparison.csv
    ├── lap_telemetry_summary.json
    └── figures/
        ├── blueprint_preview.gif
        ├── cad_wing_configurations.png
        ├── flowfield_front_wing_v80.png
        ├── flowfield_rear_wing_v80.png
        ├── aero_polars_vs_angle.png
        ├── active_aero_controller_map.png
        └── lap_time_comparison.png
```

---

## Reproducing Locally

```bash
pip install numpy scipy matplotlib cadquery imageio imageio-ffmpeg

python cad/generate_wing_cad.py
python aero_sim/preliminary_aero_panel_solver.py
python python_postprocess/run_active_aero_study.py

# Render the 1080p blueprint showcase video (silent & with sound design)
python video/generate_blueprint_video.py
python video/generate_blueprint_audio.py
```

For MATLAB post-processing, open `matlab/` in MATLAB and run `run_all_matlab`. For full technical details, see [report/Active_Aerodynamics_Performance_Report.md](report/Active_Aerodynamics_Performance_Report.md).
