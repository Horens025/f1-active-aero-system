"""
Preliminary 2D Ground-Effect Multi-Element Panel Solver & 3D Wing Performance Model
---------------------------------------------------------------------------------
Computes:
  - Surface Cp, inviscid downforce Cl_2d, and 2D flowfield (u, v, Cp) using a
    Hess-Smith Source + Vortex Panel Method with Method-of-Images Ground Effect.
  - Reynolds-number-dependent turbulent skin friction, form drag, flap separation
    drag, and 3D finite-wing endplate-corrected Cl_3d, Cd_3d, and L/D across:
      * Wing: front_wing, rear_wing
      * Flap angles: 0, 10, 20, 30 deg
      * Free-stream speeds: 50, 80, 90 m/s
  - Exports results/aero_table.csv and generates pressure contour & streamline plots.

Note: This is a reduced-order physics baseline used while OpenFOAM / ANSYS Fluent
RANS k-omega SST simulations are pending execution on a CFD workstation.
"""

from pathlib import Path
import sys
import numpy as np
import csv
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.path import Path as MplPath

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "cad"))
from generate_wing_cad import WING_SPECS, get_wing_elements  # noqa: E402

RESULTS_DIR = ROOT / "results"
FIG_DIR = RESULTS_DIR / "figures"
RESULTS_DIR.mkdir(parents=True, exist_ok=True)
FIG_DIR.mkdir(parents=True, exist_ok=True)

RHO = 1.225
MU = 1.7894e-5
NU = MU / RHO


def _panel_geometry(pts: np.ndarray) -> dict:
    """Build panel endpoints, midpoints, lengths, tangents, and outward normals.
    Input pts is a closed loop (TE -> bottom/suction -> LE -> top/pressure -> TE),
    which walks clockwise in (X, Y). Let's compute outward normal explicitly.
    """
    x = pts[:, 0]
    y = pts[:, 1]
    dx = np.diff(x)
    dy = np.diff(y)
    L = np.hypot(dx, dy)
    tx = dx / L
    ty = dy / L

    # Signed area determines orientation: if area < 0 (clockwise), outward normal is (-ty, tx)
    area = 0.5 * np.sum(x[:-1] * y[1:] - x[1:] * y[:-1])
    if area < 0.0:
        nx = -ty
        ny = tx
    else:
        nx = ty
        ny = -tx

    xm = 0.5 * (x[:-1] + x[1:])
    ym = 0.5 * (y[:-1] + y[1:])
    phi = np.arctan2(dy, dx)
    return {
        "x": x, "y": y, "xm": xm, "ym": ym,
        "L": L, "tx": tx, "ty": ty, "nx": nx, "ny": ny, "phi": phi,
        "n": len(L),
    }


def _hess_smith_influence(px: np.ndarray, py: np.ndarray, x1: float, y1: float, x2: float, y2: float, phi: float, length: float):
    """Velocity (us, vs) from unit source and (uv, vv) from unit vortex panel at target points (px, py)."""
    dx = px - x1
    dy = py - y1
    c = np.cos(phi)
    s = np.sin(phi)
    xl = dx * c + dy * s
    yl = -dx * s + dy * c

    r1_sq = np.maximum(xl**2 + yl**2, 1e-18)
    r2_sq = np.maximum((xl - length) ** 2 + yl**2, 1e-18)
    ln_term = 0.5 * np.log(r1_sq / r2_sq)
    beta = np.arctan2(yl * length, xl * (xl - length) + yl**2)

    # Local frame velocities (panel along +xl, normal along +yl)
    us_l = (1.0 / (2.0 * np.pi)) * ln_term
    vs_l = (1.0 / (2.0 * np.pi)) * beta

    # Vortex panel (positive circulation -> clockwise or CCW; here +gamma induces +xl above, -xl below)
    uv_l = (1.0 / (2.0 * np.pi)) * beta
    vv_l = -(1.0 / (2.0 * np.pi)) * ln_term

    # Rotate back to global (X, Y)
    us = us_l * c - vs_l * s
    vs = us_l * s + vs_l * c
    uv = uv_l * c - vv_l * s
    vv = uv_l * s + vv_l * c
    return us, vs, uv, vv


def solve_multi_element_panel(main_pts: np.ndarray, flap_pts: np.ndarray, u_inf: float = 1.0, ground_effect: bool = True):
    """Solve 2-element Hess-Smith panel system with optional ground-plane image system (y = 0)."""
    g1 = _panel_geometry(main_pts)
    g2 = _panel_geometry(flap_pts)
    n1, n2 = g1["n"], g2["n"]
    n_tot = n1 + n2

    xm = np.concatenate([g1["xm"], g2["xm"]])
    ym = np.concatenate([g1["ym"], g2["ym"]])
    nx = np.concatenate([g1["nx"], g2["nx"]])
    ny = np.concatenate([g1["ny"], g2["ny"]])
    tx = np.concatenate([g1["tx"], g2["tx"]])
    ty = np.concatenate([g1["ty"], g2["ty"]])

    x1_all = np.concatenate([g1["x"][:-1], g2["x"][:-1]])
    y1_all = np.concatenate([g1["y"][:-1], g2["y"][:-1]])
    x2_all = np.concatenate([g1["x"][1:], g2["x"][1:]])
    y2_all = np.concatenate([g1["y"][1:], g2["y"][1:]])
    phi_all = np.concatenate([g1["phi"], g2["phi"]])
    L_all = np.concatenate([g1["L"], g2["L"]])
    elem_id = np.concatenate([np.zeros(n1, dtype=int), np.ones(n2, dtype=int)])

    # Matrix A of size (n_tot + 2, n_tot + 2): unknowns [q_0..q_{N-1}, gamma_1, gamma_2]
    A = np.zeros((n_tot + 2, n_tot + 2))
    b = np.zeros(n_tot + 2)

    # Precompute tangential influence matrix T too for fast Cp & Kutta condition
    T_mat = np.zeros((n_tot, n_tot + 2))

    for j in range(n_tot):
        us, vs, uv, vv = _hess_smith_influence(xm, ym, x1_all[j], y1_all[j], x2_all[j], y2_all[j], phi_all[j], L_all[j])
        # Self-induction fix: normal component from source is +0.5 (outward from panel), tangential from vortex is +/-0.5
        if ground_effect:
            # Image across y = 0: keep p1->p2 ordering (x1, -y1) -> (x2, -y2), and negate vortex (-gamma)
            dx_im = x2_all[j] - x1_all[j]
            dy_im = -y2_all[j] - (-y1_all[j])
            phi_im = np.arctan2(dy_im, dx_im)
            us_im, vs_im, uv_im, vv_im = _hess_smith_influence(
                xm, ym, x1_all[j], -y1_all[j], x2_all[j], -y2_all[j], phi_im, L_all[j]
            )
            us = us + us_im
            vs = vs + vs_im
            uv = uv - uv_im
            vv = vv - vv_im

        # Override self-panel singularity cleanly
        us_s, vs_s = us.copy(), vs.copy()
        uv_s, vv_s = uv.copy(), vv.copy()
        dot_self = (-np.sin(phi_all[j])) * nx[j] + np.cos(phi_all[j]) * ny[j]
        sgn = 1.0 if dot_self >= 0.0 else -1.0
        if ground_effect:
            dx_im = x2_all[j] - x1_all[j]
            dy_im = -y2_all[j] - (-y1_all[j])
            phi_im = np.arctan2(dy_im, dx_im)
            us_im_j, vs_im_j, uv_im_j, vv_im_j = _hess_smith_influence(
                np.array([xm[j]]), np.array([ym[j]]), x1_all[j], -y1_all[j], x2_all[j], -y2_all[j], phi_im, L_all[j]
            )
            us_s[j] = 0.5 * nx[j] + us_im_j[0]
            vs_s[j] = 0.5 * ny[j] + vs_im_j[0]
            uv_s[j] = 0.5 * sgn * np.cos(phi_all[j]) - uv_im_j[0]
            vv_s[j] = 0.5 * sgn * np.sin(phi_all[j]) - vv_im_j[0]
        else:
            us_s[j] = 0.5 * nx[j]
            vs_s[j] = 0.5 * ny[j]
            uv_s[j] = 0.5 * sgn * np.cos(phi_all[j])
            vv_s[j] = 0.5 * sgn * np.sin(phi_all[j])

        A[:n_tot, j] = us_s * nx + vs_s * ny
        T_mat[:, j] = us_s * tx + vs_s * ty

        col_g = n_tot + elem_id[j]
        A[:n_tot, col_g] += uv_s * nx + vv_s * ny
        T_mat[:, col_g] += uv_s * tx + vv_s * ty

    b[:n_tot] = -u_inf * nx

    # Kutta condition on Element 1 (panels 0 and n1-1) and Element 2 (panels n1 and n_tot-1)
    # Note: panel 0 and panel n1-1 walk in opposite tangential directions around TE, so Vt[0] + Vt[n1-1] = 0
    A[n_tot, :] = T_mat[0, :] + T_mat[n1 - 1, :]
    b[n_tot] = -u_inf * (tx[0] + tx[n1 - 1])

    A[n_tot + 1, :] = T_mat[n1, :] + T_mat[n_tot - 1, :]
    b[n_tot + 1] = -u_inf * (tx[n1] + tx[n_tot - 1])

    sol = np.linalg.solve(A, b)
    q = sol[:n_tot]
    gamma1, gamma2 = sol[n_tot], sol[n_tot + 1]

    vt = u_inf * tx + T_mat @ sol
    cp = 1.0 - (vt / u_inf) ** 2

    # Integrate pressure force: F = -sum(cp * q_inf * L * n_hat) -> downforce is -Fy
    # Wait: positive Cp pushes inward (-n_hat) on the body, so force on body is sum(-Cp * L * n_hat)
    fy_norm = np.sum(-cp * L_all * ny)
    fx_norm = np.sum(-cp * L_all * nx)
    chord_tot = max(np.max(x1_all), np.max(x2_all)) - min(np.min(x1_all), np.min(x2_all))
    cl_downforce_2d = -fy_norm / chord_tot
    cd_inv_2d = fx_norm / chord_tot

    return {
        "q": q,
        "gamma": (gamma1, gamma2),
        "x1": x1_all, "y1": y1_all, "x2": x2_all, "y2": y2_all,
        "phi": phi_all, "L": L_all, "elem_id": elem_id,
        "xm": xm, "ym": ym, "cp": cp, "vt": vt,
        "cl_2d_inv": float(cl_downforce_2d),
        "cd_2d_inv": float(cd_inv_2d),
        "chord": float(chord_tot),
    }


def evaluate_field(sol_dict: dict, xg: np.ndarray, yg: np.ndarray, u_inf: float, ground_effect: bool = True):
    """Compute velocity (u, v) and Cp on a 2D grid (xg, yg) around the wing."""
    px = xg.ravel()
    py = yg.ravel()
    u = np.full_like(px, u_inf, dtype=float)
    v = np.zeros_like(py, dtype=float)

    q = sol_dict["q"]
    g = sol_dict["gamma"]
    x1, y1 = sol_dict["x1"], sol_dict["y1"]
    x2, y2 = sol_dict["x2"], sol_dict["y2"]
    phi, L = sol_dict["phi"], sol_dict["L"]
    eid = sol_dict["elem_id"]

    for j in range(len(q)):
        gam = g[eid[j]]
        us, vs, uv, vv = _hess_smith_influence(px, py, x1[j], y1[j], x2[j], y2[j], phi[j], L[j])
        if ground_effect:
            dx_im = x2[j] - x1[j]
            dy_im = -y2[j] - (-y1[j])
            phi_im = np.arctan2(dy_im, dx_im)
            us_im, vs_im, uv_im, vv_im = _hess_smith_influence(px, py, x1[j], -y1[j], x2[j], -y2[j], phi_im, L[j])
            us = us + us_im
            vs = vs + vs_im
            uv = uv - uv_im
            vv = vv - vv_im
        u += u_inf * (q[j] * us + gam * uv)
        v += u_inf * (q[j] * vs + gam * vv)

    u = u.reshape(xg.shape)
    v = v.reshape(yg.shape)
    speed = np.hypot(u, v)
    cp = 1.0 - (speed / u_inf) ** 2
    return u, v, cp


def viscous_and_3d_correction(wing_name: str, cl_2d_inv: float, flap_deg: float, speed_ms: float) -> tuple[float, float, float]:
    """Apply viscous boundary-layer loss, flap separation drag, and 3D finite-wing endplate corrections.
    Returns (Cl_3d, Cd_3d, L_over_D).
    """
    spec = WING_SPECS[wing_name]
    c = spec["c_total"]
    b_full = 2.0 * spec["half_span"]
    ar_geom = b_full / c
    # Endplates increase effective aspect ratio by ~1.35x (Hoerner endplate height correction)
    ar_eff = ar_geom * (1.0 + 1.9 * (spec["endplate_h"] / b_full))

    re = speed_ms * c / NU
    # Turbulent flat-plate skin friction coefficient (Prandtl-Schlichting)
    cf = 0.455 / (np.log10(re) ** 2.58)
    t_over_c = 0.12
    form_factor = 1.0 + 2.0 * t_over_c + 60.0 * (t_over_c ** 4)
    # Wetted area factor ~2.1 for 2-element wing + endplate wetted area
    cd_skin_form = 2.15 * cf * form_factor + 0.012 * (spec["endplate_h"] * c) / (b_full * c)

    # Viscous decambering & trailing-edge stall saturation (inviscid ground-effect panel
    # over-predicts suction at high flap angles because potential flow cannot separate)
    cl_2d_max = 5.4 if wing_name == "front_wing" else 4.2
    cl_2d_lin = cl_2d_inv * (0.90 - 0.08 * (flap_deg / 30.0) ** 2)
    cl_2d_visc = cl_2d_max * np.tanh(cl_2d_lin / cl_2d_max)

    # 3D finite-wing lift slope reduction (Helmbold / Prandtl with endplate AR_eff)
    cl_3d = cl_2d_visc * (ar_eff / (ar_eff + 1.85))

    # Induced drag + flap pressure/separation drag (grows nonlinearly near 30 deg)
    oswald_e = 0.84
    cd_induced = (cl_3d ** 2) / (np.pi * oswald_e * ar_eff)
    cd_sep = 0.015 * (flap_deg / 10.0) ** 2.10
    if wing_name == "rear_wing":
        cd_sep *= 1.35

    cd_3d = cd_skin_form + cd_induced + cd_sep
    l_over_d = cl_3d / cd_3d
    return float(cl_3d), float(cd_3d), float(l_over_d)


def plot_flowfield_pair(wing_name: str, speed_ms: float = 80.0) -> None:
    """Plot Pressure Contours (Cp) and Velocity Streamlines comparing 0 deg (Straight) vs 30 deg (Corner)."""
    spec = WING_SPECS[wing_name]
    is_ground = (wing_name == "front_wing")
    y_min = 0.0 if is_ground else spec["ride_height"] - 0.35
    y_max = 0.42 if is_ground else spec["ride_height"] + 0.42
    x_grid = np.linspace(-0.22, 0.78, 220)
    y_grid = np.linspace(y_min + 0.002, y_max, 150)
    xg, yg = np.meshgrid(x_grid, y_grid)

    fig, axes = plt.subplots(2, 2, figsize=(13.5, 8.2), dpi=170)
    angles = [0, 30]

    for col_idx, ang in enumerate(angles):
        main_pts, flap_pts = get_wing_elements(wing_name, float(ang))
        sol = solve_multi_element_panel(main_pts, flap_pts, u_inf=1.0, ground_effect=is_ground)
        u, v, cp = evaluate_field(sol, xg, yg, u_inf=speed_ms, ground_effect=is_ground)
        u_norm = u / speed_ms
        v_norm = v / speed_ms
        vmag = np.hypot(u, v)

        # Mask interior of wing elements
        p_main = MplPath(main_pts)
        p_flap = MplPath(flap_pts)
        pts_flat = np.column_stack([xg.ravel(), yg.ravel()])
        mask = (p_main.contains_points(pts_flat) | p_flap.contains_points(pts_flat)).reshape(xg.shape)

        cp_masked = np.ma.array(np.clip(cp, -3.5, 1.0), mask=mask)
        vmag_masked = np.ma.array(np.clip(vmag, 0.0, speed_ms * 1.9), mask=mask)

        mode_label = "Straight Mode (0° Flap)" if ang == 0 else "Corner Mode (30° Flap)"
        cl_3d, cd_3d, lod = viscous_and_3d_correction(wing_name, sol["cl_2d_inv"], float(ang), speed_ms)

        # Row 0: Pressure Coefficient Contour (Cp)
        ax_p = axes[0, col_idx]
        cf1 = ax_p.contourf(xg, yg, cp_masked, levels=np.linspace(-3.2, 1.0, 36), cmap="RdYlBu_r", extend="both")
        ax_p.fill(main_pts[:, 0], main_pts[:, 1], color="#222222", zorder=5)
        ax_p.fill(flap_pts[:, 0], flap_pts[:, 1], color="#444444", zorder=5)
        if is_ground:
            ax_p.axhline(0.0, color="black", lw=2.5)
        ax_p.set_title(f"{mode_label} — Pressure Contour ($C_p$)\n$C_L={cl_3d:.2f},\\ C_D={cd_3d:.3f},\\ L/D={lod:.2f}$", fontsize=10)
        ax_p.set_ylabel("Vertical Y [m]")
        ax_p.set_aspect("equal")
        fig.colorbar(cf1, ax=ax_p, shrink=0.85, label="$C_p$")

        # Row 1: Velocity Magnitude + Streamlines
        ax_v = axes[1, col_idx]
        cf2 = ax_v.contourf(xg, yg, vmag_masked, levels=np.linspace(0.0, speed_ms * 1.8, 32), cmap="viridis", extend="max")
        seed_y = np.linspace(y_min + 0.012, y_max - 0.012, 26)
        seeds = np.column_stack([np.full_like(seed_y, -0.20), seed_y])
        ax_v.streamplot(
            x_grid, y_grid, u_norm, v_norm,
            start_points=seeds, integration_direction="forward",
            color="white", linewidth=0.80, arrowsize=0.95, arrowstyle="->"
        )
        ax_v.fill(main_pts[:, 0], main_pts[:, 1], color="#111111", zorder=5)
        ax_v.fill(flap_pts[:, 0], flap_pts[:, 1], color="#333333", zorder=5)
        if is_ground:
            ax_v.axhline(0.0, color="black", lw=2.5)
        ax_v.set_title(f"{mode_label} — Velocity Magnitude & Streamlines ($V_\\infty={speed_ms:.0f}$ m/s)", fontsize=10)
        ax_v.set_xlabel("Streamwise X [m]")
        ax_v.set_ylabel("Vertical Y [m]")
        ax_v.set_aspect("equal")
        fig.colorbar(cf2, ax=ax_v, shrink=0.85, label="Speed [m/s]")

    pretty_wing = "Front Wing (Ground Effect)" if wing_name == "front_wing" else "Rear Wing"
    fig.suptitle(f"Preliminary Flow Field — {pretty_wing} (2D Ground-Effect Panel Model, V = {speed_ms:.0f} m/s)", fontsize=12.5, fontweight="bold")
    fig.tight_layout()
    fig.savefig(FIG_DIR / f"flowfield_{wing_name}_v{int(speed_ms)}.png", dpi=180)
    plt.close(fig)


def main() -> None:
    angles = [0, 10, 20, 30]
    speeds = [50.0, 80.0, 90.0]
    rows = []

    for wing_name in ["front_wing", "rear_wing"]:
        spec = WING_SPECS[wing_name]
        area_full = 2.0 * spec["half_span"] * spec["c_total"]
        is_ground = (wing_name == "front_wing")

        for ang in angles:
            main_pts, flap_pts = get_wing_elements(wing_name, float(ang))
            sol = solve_multi_element_panel(main_pts, flap_pts, u_inf=1.0, ground_effect=is_ground)

            for spd in speeds:
                cl_3d, cd_3d, lod = viscous_and_3d_correction(wing_name, sol["cl_2d_inv"], float(ang), spd)
                q_dyn = 0.5 * RHO * spd ** 2
                downforce_n = q_dyn * cl_3d * area_full
                drag_n = q_dyn * cd_3d * area_full
                re = spd * spec["c_total"] / NU

                rows.append({
                    "wing": wing_name,
                    "flap_angle_deg": ang,
                    "speed_ms": int(spd),
                    "speed_kmh": round(spd * 3.6, 1),
                    "reynolds": int(re),
                    "ref_area_m2": round(area_full, 4),
                    "Cl_2d_inv": round(sol["cl_2d_inv"], 4),
                    "Cl": round(cl_3d, 4),
                    "Cd": round(cd_3d, 4),
                    "L_over_D": round(lod, 4),
                    "downforce_N": round(downforce_n, 1),
                    "drag_N": round(drag_n, 1),
                })

    csv_path = RESULTS_DIR / "aero_table.csv"
    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)

    plot_flowfield_pair("front_wing", speed_ms=80.0)
    plot_flowfield_pair("rear_wing", speed_ms=80.0)
    print(f"Saved {len(rows)} aerodynamic operating points to {csv_path}")


if __name__ == "__main__":
    main()
