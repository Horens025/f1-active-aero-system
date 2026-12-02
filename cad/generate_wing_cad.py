"""
Parametric CAD Generator for F1 Active Aerodynamics System
Generates:
  1. Inverted multi-element 2D airfoil coordinates (.dat) for Front & Rear wings
  2. 2D CFD thin-slice solids (.step & .stl) at flap angles 0, 10, 20, 30 deg
  3. 3D half-span wings with endplates (.step & .stl) at flap angles 0, 10, 20, 30 deg
  4. CFD Fluid Domains (5c upstream inlet, 10c downstream outlet) (.step & .stl)
  5. Cross-section CAD geometry plot (cad_wing_configurations.png)

Coordinate System:
  +X : Streamwise flow direction (inlet -> outlet)
  +Y : Vertical (ground plane at Y = 0; downforce acts in -Y)
  +Z : Spanwise (Z = 0 centerline symmetry plane)
"""

from pathlib import Path
import numpy as np
import cadquery as cq
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


ROOT = Path(__file__).resolve().parent.parent
CAD_OUT = Path(__file__).resolve().parent / "output"
FIG_OUT = ROOT / "results" / "figures"
CAD_OUT.mkdir(parents=True, exist_ok=True)
FIG_OUT.mkdir(parents=True, exist_ok=True)


def naca4_inverted_coords(m: float, p: float, t: float, chord: float, n_pts: int = 60) -> np.ndarray:
    """Return closed-loop (2*n_pts - 1, 2) coordinates for an inverted NACA 4-digit airfoil.
    Order: Trailing Edge -> Suction Side (bottom, -Y) -> Leading Edge -> Pressure Side (top, +Y) -> Trailing Edge.
    """
    beta = np.linspace(0.0, np.pi, n_pts)
    x = 0.5 * (1.0 - np.cos(beta))

    # Closed trailing edge coefficient (-0.1036 -> -0.1015 for sharp/closed TE)
    yt = 5.0 * t * (
        0.2969 * np.sqrt(np.maximum(x, 0.0))
        - 0.1260 * x
        - 0.3516 * x**2
        + 0.2843 * x**3
        - 0.1036 * x**4
    )

    if m > 0.0 and 0.0 < p < 1.0:
        yc = np.where(
            x < p,
            (m / p**2) * (2.0 * p * x - x**2),
            (m / (1.0 - p) ** 2) * ((1.0 - 2.0 * p) + 2.0 * p * x - x**2),
        )
        dyc = np.where(
            x < p,
            (2.0 * m / p**2) * (p - x),
            (2.0 * m / (1.0 - p) ** 2) * (p - x),
        )
    else:
        yc = np.zeros_like(x)
        dyc = np.zeros_like(x)

    theta = np.arctan(dyc)

    # Normal NACA upper/lower, then invert Y -> downforce configuration
    xu = (x - yt * np.sin(theta)) * chord
    yu = -(yc + yt * np.cos(theta)) * chord  # suction side (-Y)

    xl = (x + yt * np.sin(theta)) * chord
    yl = -(yc - yt * np.cos(theta)) * chord  # pressure side (+Y)

    # Loop from TE along suction side to LE, then pressure side back to TE
    xs = np.concatenate([xu[::-1], xl[1:]])
    ys = np.concatenate([yu[::-1], yl[1:]])

    # Force exact TE closure
    xs[0] = chord
    xs[-1] = chord
    y_te = 0.5 * (ys[0] + ys[-1])
    ys[0] = y_te
    ys[-1] = y_te
    return np.column_stack([xs, ys])


def transform_coords(pts: np.ndarray, origin: tuple[float, float], pitch_deg: float, pivot_local: tuple[float, float] = (0.0, 0.0)) -> np.ndarray:
    """Rotate coordinates by +pitch_deg (TE up for downforce) around pivot_local, then translate to origin."""
    ang = np.deg2rad(pitch_deg)
    c, s = np.cos(ang), np.sin(ang)
    px, py = pivot_local
    dx = pts[:, 0] - px
    dy = pts[:, 1] - py
    rx = px + dx * c - dy * s + origin[0]
    ry = py + dx * s + dy * c + origin[1]
    return np.column_stack([rx, ry])


WING_SPECS = {
    "front_wing": {
        "c_total": 0.50,
        "c_main": 0.30,
        "c_flap": 0.21,
        "main_naca": (0.04, 0.4, 0.12),
        "flap_naca": (0.02, 0.4, 0.12),
        "ride_height": 0.085,
        "main_pitch_deg": 4.0,     # nose down, TE up (+4 deg)
        "flap_base_deg": 8.0,      # baseline flap angle at 0 deg active setting
        "slot_dx": -0.015,
        "slot_dy": 0.024,
        "half_span": 0.90,         # full span = 1.80 m
        "endplate_h": 0.28,
        "endplate_t": 0.008,
    },
    "rear_wing": {
        "c_total": 0.45,
        "c_main": 0.27,
        "c_flap": 0.19,
        "main_naca": (0.06, 0.4, 0.12),
        "flap_naca": (0.04, 0.4, 0.12),
        "ride_height": 0.720,
        "main_pitch_deg": 8.0,     # nose down, TE up (+8 deg)
        "flap_base_deg": 6.0,      # Straight/DRS-open mode baseline
        "slot_dx": -0.015,
        "slot_dy": 0.026,
        "half_span": 0.525,        # full span = 1.05 m
        "endplate_h": 0.45,
        "endplate_t": 0.008,
    },
}


def get_wing_elements(wing_name: str, flap_angle_deg: float) -> tuple[np.ndarray, np.ndarray]:
    """Return (main_pts, flap_pts) in global (X, Y) meters."""
    spec = WING_SPECS[wing_name]
    main_local = naca4_inverted_coords(*spec["main_naca"], spec["c_main"], n_pts=55)
    main_pts = transform_coords(main_local, (0.0, spec["ride_height"]), spec["main_pitch_deg"])

    # Locate mainplane TE
    te_idx = 0
    x_te, y_te = main_pts[te_idx]

    flap_local = naca4_inverted_coords(*spec["flap_naca"], spec["c_flap"], n_pts=45)
    flap_origin = (x_te + spec["slot_dx"], y_te + spec["slot_dy"])
    # Pivot near 5% flap chord to preserve slot clearance across 0..30 deg
    flap_pts = transform_coords(
        flap_local,
        flap_origin,
        spec["flap_base_deg"] + flap_angle_deg,
        pivot_local=(0.05 * spec["c_flap"], 0.0),
    )
    return main_pts, flap_pts


def write_dat(path: Path, main_pts: np.ndarray, flap_pts: np.ndarray, label: str) -> None:
    with open(path, "w", encoding="utf-8") as f:
        f.write(f"# {label}\n")
        f.write("# MAINPLANE (x_m, y_m)\n")
        for x, y in main_pts:
            f.write(f"{x:.6f} {y:.6f}\n")
        f.write("\n# FLAP (x_m, y_m)\n")
        for x, y in flap_pts:
            f.write(f"{x:.6f} {y:.6f}\n")


def extrude_profile(pts: np.ndarray, span: float, z0: float = 0.0) -> cq.Workplane:
    """Create a closed spline + sharp TE extruded solid from 2D points."""
    pt_list = [(float(x), float(y)) for x, y in pts[:-1]]
    wp = (
        cq.Workplane("XY")
        .workplane(offset=z0)
        .polyline(pt_list)
        .close()
        .extrude(span)
    )
    return wp


def build_wing_solid(wing_name: str, flap_angle_deg: float, is_2d: bool) -> cq.Compound:
    spec = WING_SPECS[wing_name]
    main_pts, flap_pts = get_wing_elements(wing_name, flap_angle_deg)
    span = 0.02 if is_2d else spec["half_span"]

    main_solid = extrude_profile(main_pts, span)
    flap_solid = extrude_profile(flap_pts, span)
    shapes = [main_solid.val(), flap_solid.val()]

    if not is_2d:
        all_pts = np.vstack([main_pts, flap_pts])
        x_min = float(np.min(all_pts[:, 0])) - 0.02
        x_max = float(np.max(all_pts[:, 0])) + 0.03
        y_min = float(np.min(all_pts[:, 1])) - 0.025
        y_max = y_min + spec["endplate_h"]
        ep_len = x_max - x_min
        endplate = (
            cq.Workplane("XY")
            .workplane(offset=span)
            .center(0.5 * (x_min + x_max), 0.5 * (y_min + y_max))
            .rect(ep_len, spec["endplate_h"])
            .extrude(spec["endplate_t"])
        )
        shapes.append(endplate.val())

    return cq.Compound.makeCompound(shapes)


def build_fluid_domain(wing_name: str, is_2d: bool) -> cq.Workplane:
    spec = WING_SPECS[wing_name]
    c = spec["c_total"]
    x_inlet = -5.0 * c
    x_outlet = c + 10.0 * c  # 10c downstream of trailing edge
    y_ground = 0.0
    y_top = spec["ride_height"] + 5.0 * c
    z_depth = 0.02 if is_2d else 3.0 * spec["half_span"]

    domain = (
        cq.Workplane("XY")
        .center(0.5 * (x_inlet + x_outlet), 0.5 * (y_ground + y_top))
        .rect(x_outlet - x_inlet, y_top - y_ground)
        .extrude(z_depth)
    )
    return domain


def plot_cad_configurations() -> None:
    angles = [0, 10, 20, 30]
    colors = ["#1f77b4", "#2ca02c", "#ff7f0e", "#d62728"]

    fig, axes = plt.subplots(1, 2, figsize=(13, 5.2), dpi=160)
    for ax, wing_name, title in zip(
        axes,
        ["front_wing", "rear_wing"],
        ["Front Wing (Ground Effect, h = 0.085 m)", "Rear Wing (Upper Element, h = 0.720 m)"],
    ):
        main_pts, _ = get_wing_elements(wing_name, 0.0)
        ax.fill(main_pts[:, 0], main_pts[:, 1], color="#333333", alpha=0.85, label="Mainplane (Fixed)")
        for ang, col in zip(angles, colors):
            _, flap_pts = get_wing_elements(wing_name, float(ang))
            mode = " (Straight)" if ang == 0 else (" (Corner)" if ang == 30 else "")
            ax.plot(flap_pts[:, 0], flap_pts[:, 1], color=col, lw=2.0, label=f"Flap {ang}°{mode}")
            if ang in (0, 30):
                ax.fill(flap_pts[:, 0], flap_pts[:, 1], color=col, alpha=0.20)

        if wing_name == "front_wing":
            ax.axhline(0.0, color="black", lw=2.0, ls="-", label="Moving Ground (y = 0)")
            ax.set_ylim(-0.02, 0.30)
        else:
            ax.set_ylim(0.65, 1.02)

        ax.set_xlim(-0.03, 0.55)
        ax.set_aspect("equal")
        ax.grid(True, ls="--", alpha=0.4)
        ax.set_xlabel("Streamwise X [m]")
        ax.set_ylabel("Vertical Y [m]")
        ax.set_title(title)
        ax.legend(fontsize=8, loc="upper left")

    fig.suptitle("F1 Active Aerodynamics — Multi-Element Wing CAD Cross-Sections (0°–30° Flap Sweep)", fontsize=12, fontweight="bold")
    fig.tight_layout()
    fig.savefig(FIG_OUT / "cad_wing_configurations.png", dpi=180)
    plt.close(fig)


def main() -> None:
    angles = [0, 10, 20, 30]
    for wing_name in ["front_wing", "rear_wing"]:
        # Generate fluid domains (2D and 3D)
        dom_2d = build_fluid_domain(wing_name, is_2d=True)
        dom_3d = build_fluid_domain(wing_name, is_2d=False)
        cq.exporters.export(dom_2d, str(CAD_OUT / f"cfd_domain_{wing_name}_2d.step"))
        cq.exporters.export(dom_3d, str(CAD_OUT / f"cfd_domain_{wing_name}_3d.step"))

        for ang in angles:
            main_pts, flap_pts = get_wing_elements(wing_name, float(ang))
            write_dat(
                CAD_OUT / f"{wing_name}_coords_deg{ang:02d}.dat",
                main_pts,
                flap_pts,
                f"{wing_name} flap={ang} deg",
            )

            wing_2d = build_wing_solid(wing_name, float(ang), is_2d=True)
            wing_3d = build_wing_solid(wing_name, float(ang), is_2d=False)

            cq.exporters.export(wing_2d, str(CAD_OUT / f"{wing_name}_2d_deg{ang:02d}.step"))
            cq.exporters.export(wing_2d, str(CAD_OUT / f"{wing_name}_2d_deg{ang:02d}.stl"), tolerance=0.0005, angularTolerance=0.05)
            cq.exporters.export(wing_3d, str(CAD_OUT / f"{wing_name}_3d_deg{ang:02d}.step"))
            cq.exporters.export(wing_3d, str(CAD_OUT / f"{wing_name}_3d_deg{ang:02d}.stl"), tolerance=0.001, angularTolerance=0.08)

            # Export Boolean-subtracted 2D CFD fluid volume for deg00 and deg30 as ready-to-mesh STEP
            if ang in (0, 30):
                fluid_2d = dom_2d.cut(wing_2d)
                cq.exporters.export(fluid_2d, str(CAD_OUT / f"cfd_fluid_{wing_name}_2d_deg{ang:02d}.step"))

    plot_cad_configurations()
    files = sorted(p.name for p in CAD_OUT.iterdir())
    print(f"Generated {len(files)} CAD files in {CAD_OUT}")


if __name__ == "__main__":
    main()
