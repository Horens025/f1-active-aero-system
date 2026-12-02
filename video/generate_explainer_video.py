"""
Render 1080p (1920x1080 @ 30fps) Explainer Video for the F1 Active Aerodynamics Project
-----------------------------------------------------------------------------------------
Reads video/audio/scene_manifest.json + full_narration.wav, renders 6 animated scenes
using matplotlib -> raw RGB pipe -> imageio-ffmpeg (H.264 + AAC), and saves:
  results/F1_Active_Aero_Project_Explainer.mp4
"""

from pathlib import Path
import json
import subprocess
import sys
import numpy as np
from scipy.interpolate import RegularGridInterpolator
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, Polygon
import imageio_ffmpeg

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "cad"))
sys.path.insert(0, str(ROOT / "aero_sim"))
sys.path.insert(0, str(ROOT / "python_postprocess"))

from generate_wing_cad import WING_SPECS, get_wing_elements  # noqa: E402
from preliminary_aero_panel_solver import (  # noqa: E402
    solve_multi_element_panel,
    evaluate_field,
    viscous_and_3d_correction,
)
from run_active_aero_study import (  # noqa: E402
    load_aero_table,
    build_lookup_tables,
    run_lap_simulation,
)

VIDEO_DIR = Path(__file__).resolve().parent
AUDIO_DIR = VIDEO_DIR / "audio"
RESULTS_DIR = ROOT / "results"
OUT_SILENT = VIDEO_DIR / "explainer_silent.mp4"
OUT_FINAL = RESULTS_DIR / "F1_Active_Aero_Project_Explainer.mp4"
FFMPEG = imageio_ffmpeg.get_ffmpeg_exe()

# Dark F1 Engineering Theme
BG = "#0b101b"
PANEL_BG = "#131b2e"
BORDER = "#26334d"
TEXT = "#f0f4ff"
MUTED = "#98a6c4"
CYAN = "#00e5ff"
GREEN = "#22e58a"
RED = "#ff4d6d"
AMBER = "#ffb703"
BLUE = "#4da6ff"

W_PX, H_PX = 1920, 1080
DPI = 150
FIG_W, FIG_H = W_PX / DPI, H_PX / DPI
FPS = 30


def style_ax(ax, title=""):
    ax.set_facecolor(PANEL_BG)
    for sp in ax.spines.values():
        sp.set_color(BORDER)
        sp.set_linewidth(1.1)
    ax.tick_params(colors=MUTED, labelsize=9.5)
    ax.xaxis.label.set_color(TEXT)
    ax.yaxis.label.set_color(TEXT)
    if title:
        ax.set_title(title, color=TEXT, fontsize=11.5, fontweight="bold", pad=8)


def add_chrome(fig, scene_idx: int, n_scenes: int, header_title: str, subtitle: str):
    """Add consistent header bar, progress pills, and bottom narration caption."""
    fig.patch.set_facecolor(BG)
    # Top banner text
    fig.text(0.035, 0.955, "F1 ACTIVE AERODYNAMICS SYSTEM", color=CYAN, fontsize=11, fontweight="bold")
    fig.text(0.035, 0.923, header_title, color=TEXT, fontsize=18, fontweight="bold")
    fig.text(0.965, 0.945, f"SCENE {scene_idx + 1} / {n_scenes}", color=MUTED, fontsize=11, fontweight="bold", ha="right")

    # Progress bar along top
    ax_bar = fig.add_axes([0.035, 0.903, 0.93, 0.007])
    ax_bar.set_xlim(0, n_scenes)
    ax_bar.set_ylim(0, 1)
    ax_bar.axis("off")
    for k in range(n_scenes):
        col = CYAN if k <= scene_idx else "#1f2a44"
        ax_bar.add_patch(FancyBboxPatch((k + 0.04, 0), 0.92, 1, boxstyle="round,pad=0,rounding_size=0.1", facecolor=col, edgecolor="none"))

    # Bottom caption strip
    fig.text(0.50, 0.033, subtitle, color="#dbe6ff", fontsize=11.5, ha="center", va="center",
             bbox=dict(boxstyle="round,pad=0.45", facecolor="#111829", edgecolor=BORDER, lw=1.0))


def fig_to_rgb(fig) -> np.ndarray:
    fig.canvas.draw()
    buf = np.asarray(fig.canvas.buffer_rgba())
    return buf[:, :, :3].copy()


def smoothstep(t: float) -> float:
    t = np.clip(t, 0.0, 1.0)
    return float(t * t * (3.0 - 2.0 * t))


# ---------------------------------------------------------------------------
# SCENE 1: Title, F1 Problem & Governing Equations
# ---------------------------------------------------------------------------
def render_scene_01(pipe, n_frames: int, title: str):
    caption = "Conflict: High downforce wins corners, but low drag wins straight-line speed."
    for f in range(n_frames):
        p = f / max(n_frames - 1, 1)
        fig = plt.figure(figsize=(FIG_W, FIG_H), dpi=DPI)
        add_chrome(fig, 0, 6, title, caption)

        # Left Card: Straight vs Corner trade-off visual
        ax1 = fig.add_axes([0.045, 0.14, 0.44, 0.70])
        style_ax(ax1, "The Fundamental F1 Aerodynamic Conflict")
        ax1.set_xlim(0, 10)
        ax1.set_ylim(0, 10)
        ax1.axis("off")

        # Straight Mode box
        a_s = smoothstep(p / 0.35)
        ax1.add_patch(FancyBboxPatch((0.5, 5.4), 9.0, 3.8, boxstyle="round,pad=0.2", facecolor="#0d2622", edgecolor=GREEN, lw=2.0, alpha=a_s))
        ax1.text(0.9, 8.5, "ON STRAIGHTS -> NEED LOW DRAG", color=GREEN, fontsize=13, fontweight="bold", alpha=a_s)
        ax1.text(0.9, 7.6, "• Flap Angle: 0° (Straight / DRS-Open Mode)", color=TEXT, fontsize=11, alpha=a_s)
        ax1.text(0.9, 6.8, "• Drag drops by 75% (5,751 N -> 1,417 N @ 80 m/s)", color=TEXT, fontsize=11, alpha=a_s)
        ax1.text(0.9, 6.0, "• Top Speed jumps from 296.5 km/h to 368.7 km/h", color=CYAN, fontsize=11, fontweight="bold", alpha=a_s)

        # Corner Mode box
        a_c = smoothstep((p - 0.25) / 0.35)
        ax1.add_patch(FancyBboxPatch((0.5, 0.8), 9.0, 3.8, boxstyle="round,pad=0.2", facecolor="#2a1019", edgecolor=RED, lw=2.0, alpha=a_c))
        ax1.text(0.9, 3.9, "IN CORNERS -> NEED HIGH DOWNFORCE", color=RED, fontsize=13, fontweight="bold", alpha=a_c)
        ax1.text(0.9, 3.0, "• Flap Angle: 30° (Corner / Braking Mode)", color=TEXT, fontsize=11, alpha=a_c)
        ax1.text(0.9, 2.2, "• Wing Downforce jumps +92% (8,835 N -> 16,955 N)", color=TEXT, fontsize=11, alpha=a_c)
        ax1.text(0.9, 1.4, "• Tire normal load rises -> faster cornering & braking", color=AMBER, fontsize=11, fontweight="bold", alpha=a_c)

        # Right Card: Governing Equations & Workflow
        ax2 = fig.add_axes([0.515, 0.14, 0.44, 0.70])
        style_ax(ax2, "Governing Aerodynamic Equations & Workflow")
        ax2.set_xlim(0, 10)
        ax2.set_ylim(0, 10)
        ax2.axis("off")

        eq_alpha = smoothstep((p - 0.15) / 0.35)
        ax2.add_patch(FancyBboxPatch((0.5, 5.4), 9.0, 3.8, boxstyle="round,pad=0.2", facecolor="#16223b", edgecolor=CYAN, lw=1.6, alpha=eq_alpha))
        ax2.text(5.0, 8.3, r"$F_L = \frac{1}{2}\,\rho\,V^2\,C_L\,A$   (Downforce)", color=CYAN, fontsize=15, ha="center", alpha=eq_alpha)
        ax2.text(5.0, 7.1, r"$F_D = \frac{1}{2}\,\rho\,V^2\,C_D\,A$   (Aerodynamic Drag)", color=AMBER, fontsize=15, ha="center", alpha=eq_alpha)
        ax2.text(5.0, 5.9, r"$\mathrm{Efficiency:}\quad L/D = C_L / C_D$", color=GREEN, fontsize=14, ha="center", alpha=eq_alpha)

        wf_alpha = smoothstep((p - 0.45) / 0.35)
        ax2.add_patch(FancyBboxPatch((0.5, 0.8), 9.0, 3.8, boxstyle="round,pad=0.2", facecolor="#131c31", edgecolor=BORDER, lw=1.5, alpha=wf_alpha))
        ax2.text(0.9, 3.9, "PROJECT PIPELINE DELIVERABLES", color=TEXT, fontsize=12.5, fontweight="bold", alpha=wf_alpha)
        steps_txt = [
            "1. Parametric 2D & 3D Wing CAD (0°, 10°, 20°, 30° STEP/STL + SolidWorks)",
            "2. CFD Setup (5c Inlet, 10c Outlet, Moving Ground, y+ 30–100, k-ω SST)",
            "3. Aerodynamic Polars, Lookup Tables & Active Controller Logic",
            "4. 5.8 km Lap Simulation: Fixed High-DF vs Fixed Low-Drag vs Active",
        ]
        for idx, line in enumerate(steps_txt):
            ax2.text(0.9, 3.05 - idx * 0.62, line, color=MUTED if idx > 0 else TEXT, fontsize=10.3, alpha=wf_alpha)

        pipe.stdin.write(fig_to_rgb(fig).tobytes())
        plt.close(fig)


# ---------------------------------------------------------------------------
# SCENE 2: Parametric CAD & Flap Actuation (0 -> 10 -> 20 -> 30 deg)
# ---------------------------------------------------------------------------
def render_scene_02(pipe, n_frames: int, title: str, lookup: dict):
    caption = "Front Wing (NACA 4412/2412, h = 0.085 m) & Rear Wing (NACA 6412/4412, h = 0.72 m) actuated 0° -> 30°."
    for f in range(n_frames):
        p = f / max(n_frames - 1, 1)
        # Sweep smoothly 0 -> 30 deg over first 70%, hold/oscillate gently at end
        if p < 0.72:
            ang = 30.0 * smoothstep(p / 0.72)
        else:
            ang = 30.0 - 30.0 * smoothstep((p - 0.72) / 0.28)

        fig = plt.figure(figsize=(FIG_W, FIG_H), dpi=DPI)
        add_chrome(fig, 1, 6, title, caption)

        # Top-Left: Front Wing Animation
        ax_fw = fig.add_axes([0.055, 0.42, 0.41, 0.42])
        style_ax(ax_fw, f"Front Wing CAD Cross-Section (Flap = {ang:4.1f}°)")
        fw_main, fw_flap = get_wing_elements("front_wing", ang)
        ax_fw.fill(fw_main[:, 0], fw_main[:, 1], color="#64748b", edgecolor=TEXT, lw=1.2, label="Mainplane (Fixed)")
        ax_fw.fill(fw_flap[:, 0], fw_flap[:, 1], color=CYAN, alpha=0.85, edgecolor="#ffffff", lw=1.2, label="Active Flap")
        ax_fw.axhline(0.0, color=AMBER, lw=2.5, label="Moving Ground (y = 0)")
        ax_fw.set_xlim(-0.04, 0.55)
        ax_fw.set_ylim(-0.02, 0.29)
        ax_fw.set_aspect("equal")
        ax_fw.grid(True, ls="--", color=BORDER, alpha=0.5)
        ax_fw.set_ylabel("Vertical Y [m]")
        ax_fw.legend(loc="upper left", fontsize=8.5, facecolor=BG, labelcolor=TEXT)

        # Top-Right: Rear Wing Animation
        ax_rw = fig.add_axes([0.535, 0.42, 0.41, 0.42])
        style_ax(ax_rw, f"Rear Wing CAD Cross-Section (Flap = {ang:4.1f}°)")
        rw_main, rw_flap = get_wing_elements("rear_wing", ang)
        ax_rw.fill(rw_main[:, 0], rw_main[:, 1], color="#64748b", edgecolor=TEXT, lw=1.2, label="Mainplane (Fixed)")
        ax_rw.fill(rw_flap[:, 0], rw_flap[:, 1], color=RED if ang > 15 else GREEN, alpha=0.85, edgecolor="#ffffff", lw=1.2, label="Active Flap")
        ax_rw.set_xlim(-0.04, 0.52)
        ax_rw.set_ylim(0.66, 0.96)
        ax_rw.set_aspect("equal")
        ax_rw.grid(True, ls="--", color=BORDER, alpha=0.5)
        ax_rw.legend(loc="upper left", fontsize=8.5, facecolor=BG, labelcolor=TEXT)

        # Bottom-Left: Live Wing Coefficient Bars
        ax_bar = fig.add_axes([0.055, 0.13, 0.41, 0.22])
        style_ax(ax_bar, "Live Aerodynamic Coefficients @ 80 m/s (Interpolated)")
        cl_fw = float(lookup["front_wing"]["Cl"](ang))
        cd_fw = float(lookup["front_wing"]["Cd"](ang))
        cl_rw = float(lookup["rear_wing"]["Cl"](ang))
        cd_rw = float(lookup["rear_wing"]["Cd"](ang))
        labels = ["FW C_L", "FW C_D", "RW C_L", "RW C_D"]
        vals = [cl_fw, cd_fw, cl_rw, cd_rw]
        cols = [CYAN, AMBER, GREEN, RED]
        bars = ax_bar.barh(labels[::-1], vals[::-1], color=cols[::-1], height=0.55)
        ax_bar.set_xlim(0, 4.5)
        ax_bar.grid(True, axis="x", ls="--", color=BORDER, alpha=0.5)
        for b, v in zip(bars, vals[::-1]):
            ax_bar.text(v + 0.08, b.get_y() + b.get_height() / 2, f"{v:.3f}", color=TEXT, va="center", fontsize=10, fontweight="bold")

        # Bottom-Right: CFD Fluid Domain Schematic
        ax_dom = fig.add_axes([0.535, 0.13, 0.41, 0.22])
        style_ax(ax_dom, "CFD Fluid Domain & Boundary Conditions")
        ax_dom.set_xlim(-5.5, 11.5)
        ax_dom.set_ylim(-0.3, 5.8)
        ax_dom.add_patch(FancyBboxPatch((-5.0, 0.0), 16.0, 5.0, boxstyle="square,pad=0", facecolor="#182440", edgecolor=CYAN, lw=1.6))
        ax_dom.plot([-5.0, 11.0], [0.0, 0.0], color=AMBER, lw=3.0)
        ax_dom.add_patch(Polygon([[0.0, 0.65], [1.0, 0.80], [1.0, 0.95], [0.0, 0.78]], closed=True, facecolor=RED, edgecolor=TEXT))
        ax_dom.annotate("Inlet: 5c upstream\n(50, 80, 90 m/s)", xy=(-5.0, 2.5), xytext=(-4.5, 3.6),
                        color=CYAN, fontsize=8.8, fontweight="bold", arrowprops=dict(arrowstyle="->", color=CYAN))
        ax_dom.annotate("Outlet: 10c downstream\n(0 Pa Gauge)", xy=(11.0, 2.5), xytext=(4.6, 3.6),
                        color=GREEN, fontsize=8.8, fontweight="bold", arrowprops=dict(arrowstyle="->", color=GREEN))
        ax_dom.text(3.2, 2.05, "Moving Ground Wall (V = U_inlet)  |  y+ Target: 30–100 (k-ω SST)", color=AMBER, fontsize=8.6, ha="center", fontweight="bold")
        ax_dom.set_xlabel("Normalized X / c")
        ax_dom.set_yticks([])

        pipe.stdin.write(fig_to_rgb(fig).tobytes())
        plt.close(fig)


# ---------------------------------------------------------------------------
# SCENE 3: Animated Flow Field (Cp Contours + Moving Particles)
# ---------------------------------------------------------------------------
def precompute_flow_scenes():
    """Solve 0 deg and 30 deg front wing fields once for animated particle advection."""
    x_grid = np.linspace(-0.22, 0.78, 180)
    y_grid = np.linspace(0.004, 0.42, 120)
    xg, yg = np.meshgrid(x_grid, y_grid)
    out = {}
    for ang in (0.0, 30.0):
        m_pts, f_pts = get_wing_elements("front_wing", ang)
        sol = solve_multi_element_panel(m_pts, f_pts, u_inf=1.0, ground_effect=True)
        u, v, cp = evaluate_field(sol, xg, yg, u_inf=80.0, ground_effect=True)
        cl_3d, cd_3d, lod = viscous_and_3d_correction("front_wing", sol["cl_2d_inv"], ang, 80.0)
        out[ang] = {
            "x_grid": x_grid, "y_grid": y_grid,
            "xg": xg, "yg": yg,
            "u": u, "v": v, "cp": np.clip(cp, -3.2, 1.0),
            "main": m_pts, "flap": f_pts,
            "cl": cl_3d, "cd": cd_3d, "lod": lod,
            "interp_u": RegularGridInterpolator((y_grid, x_grid), u, bounds_error=False, fill_value=80.0),
            "interp_v": RegularGridInterpolator((y_grid, x_grid), v, bounds_error=False, fill_value=0.0),
        }
    return out


def render_scene_03(pipe, n_frames: int, title: str, flow_cache: dict):
    caption = "Front Wing @ 80 m/s: 30° Corner Mode deepens ground-effect Venturi suction (Cp < -2.8) for +92% wing downforce."
    rng = np.random.default_rng(42)

    # Create a reusable static background image for the two contourf plots to keep rendering super fast!
    fig_bg = plt.figure(figsize=(FIG_W, FIG_H), dpi=DPI)
    add_chrome(fig_bg, 2, 6, title, caption)

    axes = []
    for col, (ang, mode_lbl, accent) in enumerate([
        (0.0, "STRAIGHT MODE (0° Flap) — Low Drag", GREEN),
        (30.0, "CORNER MODE (30° Flap) — Max Downforce", RED),
    ]):
        d = flow_cache[ang]
        ax = fig_bg.add_axes([0.05 + col * 0.47, 0.16, 0.43, 0.67])
        style_ax(ax, f"{mode_lbl}\nC_L = {d['cl']:.2f}  |  C_D = {d['cd']:.3f}  |  L/D = {d['lod']:.2f}")
        ax.title.set_color(accent)
        cf = ax.contourf(d["xg"], d["yg"], d["cp"], levels=np.linspace(-3.0, 1.0, 32), cmap="RdYlBu_r", extend="both")
        ax.fill(d["main"][:, 0], d["main"][:, 1], color="#0d111a", edgecolor="#ffffff", lw=1.0, zorder=5)
        ax.fill(d["flap"][:, 0], d["flap"][:, 1], color="#1a2234", edgecolor=accent, lw=1.3, zorder=5)
        ax.axhline(0.0, color=AMBER, lw=3.0, zorder=6)
        ax.set_xlim(-0.22, 0.78)
        ax.set_ylim(-0.01, 0.42)
        ax.set_xlabel("Streamwise X [m]")
        if col == 0:
            ax.set_ylabel("Vertical Y [m]")
        ax.set_aspect("equal")
        cb = fig_bg.colorbar(cf, ax=ax, shrink=0.62, pad=0.03)
        cb.set_label("Pressure Coefficient Cp", color=TEXT, fontsize=9.5)
        cb.ax.tick_params(colors=MUTED)
        axes.append(ax)

    # Particle state per side (N = 160 particles with 5-step trails)
    n_part = 150
    trail_len = 6
    particles = {}
    for ang in (0.0, 30.0):
        px = rng.uniform(-0.22, 0.78, n_part)
        py = rng.uniform(0.015, 0.40, n_part)
        particles[ang] = {
            "x": px, "y": py,
            "hist_x": np.tile(px[:, None], (1, trail_len)),
            "hist_y": np.tile(py[:, None], (1, trail_len)),
        }

    # Draw base figure once and capture axis transforms + pixel background
    fig_bg.canvas.draw()
    bg_copy = fig_bg.canvas.copy_from_bbox(fig_bg.bbox)
    scatters = {}
    for ax, ang in zip(axes, (0.0, 30.0)):
        scat = ax.scatter([], [], s=14, color="#ffffff", alpha=0.92, zorder=7)
        trail = ax.scatter([], [], s=5, color=CYAN, alpha=0.45, zorder=6)
        scatters[ang] = (scat, trail)

    dt = 0.00032
    for _ in range(n_frames):
        fig_bg.canvas.restore_region(bg_copy)
        for ax, ang in zip(axes, (0.0, 30.0)):
            d = flow_cache[ang]
            pt = particles[ang]
            pts_yx = np.column_stack([pt["y"], pt["x"]])
            u_p = d["interp_u"](pts_yx)
            v_p = d["interp_v"](pts_yx)
            pt["x"] += u_p * dt
            pt["y"] += v_p * dt

            # Respawn particles exiting right or hitting ground/top
            respawn = (pt["x"] > 0.78) | (pt["y"] < 0.008) | (pt["y"] > 0.415)
            if np.any(respawn):
                k = int(np.sum(respawn))
                pt["x"][respawn] = rng.uniform(-0.22, -0.16, k)
                pt["y"][respawn] = rng.uniform(0.015, 0.40, k)
                pt["hist_x"][respawn, :] = pt["x"][respawn, None]
                pt["hist_y"][respawn, :] = pt["y"][respawn, None]

            pt["hist_x"] = np.roll(pt["hist_x"], 1, axis=1)
            pt["hist_y"] = np.roll(pt["hist_y"], 1, axis=1)
            pt["hist_x"][:, 0] = pt["x"]
            pt["hist_y"][:, 0] = pt["y"]

            scat, trail = scatters[ang]
            scat.set_offsets(np.column_stack([pt["x"], pt["y"]]))
            trail.set_offsets(np.column_stack([pt["hist_x"][:, 1:].ravel(), pt["hist_y"][:, 1:].ravel()]))
            ax.draw_artist(trail)
            ax.draw_artist(scat)

        fig_bg.canvas.blit(fig_bg.bbox)
        buf = np.asarray(fig_bg.canvas.buffer_rgba())[:, :, :3].copy()
        pipe.stdin.write(buf.tobytes())

    plt.close(fig_bg)


# ---------------------------------------------------------------------------
# SCENE 4: Animated Polars (Cl, Cd, L/D vs Angle)
# ---------------------------------------------------------------------------
def render_scene_04(pipe, n_frames: int, title: str, rows: list[dict]):
    caption = "Increasing flap angle boosts Cl with diminishing returns while drag rises quadratically—driving lookup tables."
    angles = np.array([0.0, 10.0, 20.0, 30.0])

    def get_arr(wing, spd, key):
        sub = sorted([r for r in rows if r["wing"] == wing and r["speed"] == spd], key=lambda x: x["angle"])
        return np.array([r[key] for r in sub])

    for f in range(n_frames):
        p = f / max(n_frames - 1, 1)
        prog = smoothstep(min(p / 0.80, 1.0))
        max_x = 30.0 * prog

        fig = plt.figure(figsize=(FIG_W, FIG_H), dpi=DPI)
        add_chrome(fig, 3, 6, title, caption)

        specs = [
            ("front_wing", "Front Wing", [
                ("Cl", "Downforce Coeff. (C_L)", (1.8, 4.1)),
                ("Cd", "Drag Coeff. (C_D)", (0.2, 1.5)),
                ("LoD", "Efficiency (L/D)", (2.4, 6.2)),
            ]),
            ("rear_wing", "Rear Wing", [
                ("Cl", "Downforce Coeff. (C_L)", (0.6, 2.1)),
                ("Cd", "Drag Coeff. (C_D)", (0.0, 0.62)),
                ("LoD", "Efficiency (L/D)", (3.0, 11.8)),
            ]),
        ]

        for r_i, (wing, w_lbl, cols) in enumerate(specs):
            for c_i, (key, y_lbl, ylim) in enumerate(cols):
                ax = fig.add_axes([0.06 + c_i * 0.315, 0.52 - r_i * 0.39, 0.275, 0.31])
                style_ax(ax, f"{w_lbl}: {y_lbl}")
                for spd, col, ls in [(50.0, BLUE, "--"), (80.0, GREEN, "-"), (90.0, RED, "-.")]:
                    y_arr = get_arr(wing, spd, key)
                    x_fine = np.linspace(0.0, max_x, 60)
                    y_fine = np.interp(x_fine, angles, y_arr)
                    ax.plot(x_fine, y_fine, color=col, ls=ls, lw=2.2, label=f"{int(spd)} m/s")
                    vis_idx = angles <= max_x + 1e-6
                    ax.scatter(angles[vis_idx], y_arr[vis_idx], color=col, s=36, zorder=5)
                ax.set_xlim(-1, 31.5)
                ax.set_ylim(*ylim)
                ax.set_xticks([0, 10, 20, 30])
                ax.grid(True, ls="--", color=BORDER, alpha=0.5)
                if r_i == 1:
                    ax.set_xlabel("Flap Angle [deg]")
                if c_i == 0:
                    ax.legend(fontsize=8.5, facecolor=BG, labelcolor=TEXT)

        pipe.stdin.write(fig_to_rgb(fig).tobytes())
        plt.close(fig)


# ---------------------------------------------------------------------------
# SCENE 5: Active Aero Controller & 5.8 km Lap Telemetry Animation
# ---------------------------------------------------------------------------
def render_scene_05(pipe, n_frames: int, title: str, sim_out: dict):
    caption = "Active Controller: Straight Mode (0°) when V >= 198 km/h & |steer| <= 5°; Corner Mode (30°) in turns & braking."
    x_km = sim_out["active"]["x_track"] / 1000.0
    n_pts = len(x_km)

    for f in range(n_frames):
        p = f / max(n_frames - 1, 1)
        idx = min(n_pts - 1, max(1, int(round(smoothstep(min(p / 0.92, 1.0)) * (n_pts - 1)))))

        fig = plt.figure(figsize=(FIG_W, FIG_H), dpi=DPI)
        add_chrome(fig, 4, 6, title, caption)

        # Top Plot: Speed Trace + moving cursor
        ax_v = fig.add_axes([0.085, 0.50, 0.61, 0.35])
        style_ax(ax_v, "5.8 km Benchmark Circuit — Speed Trace Comparison")
        ax_v.plot(x_km, sim_out["fixed_hd"]["v_kmh"], color=RED, ls="--", lw=1.6, alpha=0.75, label="Fixed High-DF (30°)")
        ax_v.plot(x_km, sim_out["fixed_ld"]["v_kmh"], color=BLUE, ls=":", lw=1.7, alpha=0.80, label="Fixed Low-Drag (0°)")
        ax_v.plot(x_km[:idx+1], sim_out["active"]["v_kmh"][:idx+1], color=GREEN, lw=2.5, label="Active Aero (0° / 30°)")
        ax_v.scatter([x_km[idx]], [sim_out["active"]["v_kmh"][idx]], color=CYAN, s=70, zorder=6)
        ax_v.axvline(x_km[idx], color=CYAN, ls=":", lw=1.0, alpha=0.6)
        ax_v.set_xlim(0, x_km[-1])
        ax_v.set_ylim(100, 390)
        ax_v.set_ylabel("Speed [km/h]")
        ax_v.grid(True, ls="--", color=BORDER, alpha=0.5)
        ax_v.legend(loc="lower right", fontsize=9, facecolor=BG, labelcolor=TEXT)

        # Bottom Plot: Flap Angle State
        ax_f = fig.add_axes([0.085, 0.14, 0.61, 0.28])
        style_ax(ax_f, "Active Aero Controller State (0° Straight Mode vs. 30° Corner / Braking Mode)")
        ax_f.step(x_km[:idx+1], sim_out["active"]["flap"][:idx+1], where="post", color=AMBER, lw=2.2)
        ax_f.fill_between(x_km[:idx+1], 0, sim_out["active"]["flap"][:idx+1], step="post", color=AMBER, alpha=0.22)
        ax_f.axvline(x_km[idx], color=CYAN, ls=":", lw=1.0, alpha=0.6)
        ax_f.set_xlim(0, x_km[-1])
        ax_f.set_ylim(-3, 35)
        ax_f.set_yticks([0, 30])
        ax_f.set_yticklabels(["0° Straight", "30° Corner"])
        ax_f.set_xlabel("Track Distance [km]")
        ax_f.grid(True, ls="--", color=BORDER, alpha=0.5)

        # Right Telemetry HUD
        ax_hud = fig.add_axes([0.72, 0.14, 0.245, 0.71])
        style_ax(ax_hud, "LIVE TELEMETRY HUD")
        ax_hud.set_xlim(0, 10)
        ax_hud.set_ylim(0, 10)
        ax_hud.axis("off")

        cur_v = sim_out["active"]["v_kmh"][idx]
        cur_flap = sim_out["active"]["flap"][idx]
        cur_df = sim_out["active"]["downforce_N"][idx] / 1000.0
        cur_dr = sim_out["active"]["drag_N"][idx] / 1000.0
        is_str = (cur_flap < 5.0)
        mode_str = "STRAIGHT MODE" if is_str else "CORNER / BRAKE"
        mode_col = GREEN if is_str else RED

        ax_hud.add_patch(FancyBboxPatch((0.5, 7.6), 9.0, 1.8, boxstyle="round,pad=0.2", facecolor="#0d2622" if is_str else "#2a1019", edgecolor=mode_col, lw=2.2))
        ax_hud.text(5.0, 8.75, mode_str, color=mode_col, fontsize=14, fontweight="bold", ha="center")
        ax_hud.text(5.0, 8.05, f"Flap Angle: {cur_flap:.0f}°", color=TEXT, fontsize=11.5, ha="center")

        metrics = [
            ("SPEED", f"{cur_v:5.1f} km/h", CYAN),
            ("TOTAL DOWNFORCE", f"{cur_df:5.2f} kN", GREEN),
            ("TOTAL DRAG", f"{cur_dr:5.2f} kN", AMBER),
            ("TRACK POSITION", f"{x_km[idx]:5.2f} / 5.80 km", TEXT),
        ]
        for m_i, (k_txt, v_txt, m_col) in enumerate(metrics):
            y0 = 5.9 - m_i * 1.45
            ax_hud.add_patch(FancyBboxPatch((0.5, y0), 9.0, 1.15, boxstyle="round,pad=0.15", facecolor="#16223b", edgecolor=BORDER))
            ax_hud.text(0.9, y0 + 0.72, k_txt, color=MUTED, fontsize=9, fontweight="bold")
            ax_hud.text(0.9, y0 + 0.22, v_txt, color=m_col, fontsize=13.5, fontweight="bold")

        pipe.stdin.write(fig_to_rgb(fig).tobytes())
        plt.close(fig)


# ---------------------------------------------------------------------------
# SCENE 6: Results Comparison & Conclusions
# ---------------------------------------------------------------------------
def render_scene_06(pipe, n_frames: int, title: str, sim_out: dict):
    caption = "Active Aero cuts 6.03 s vs. Fixed High-DF and 7.74 s vs. Fixed Low-Drag on the 5.8 km circuit."
    labels = ["Fixed High-DF\n(30° Flap)", "Fixed Low-Drag\n(0° Flap)", "Active Aero\n(0° / 30°)"]
    times = [
        sim_out["fixed_hd"]["lap_time_s"],
        sim_out["fixed_ld"]["lap_time_s"],
        sim_out["active"]["lap_time_s"],
    ]
    top_spds = [
        sim_out["fixed_hd"]["top_speed_kmh"],
        sim_out["fixed_ld"]["top_speed_kmh"],
        sim_out["active"]["top_speed_kmh"],
    ]
    cols = [RED, BLUE, GREEN]

    for f in range(n_frames):
        p = f / max(n_frames - 1, 1)
        grow = smoothstep(min(p / 0.50, 1.0))

        fig = plt.figure(figsize=(FIG_W, FIG_H), dpi=DPI)
        add_chrome(fig, 5, 6, title, caption)

        # Left: Lap Time Bar Chart
        ax1 = fig.add_axes([0.055, 0.17, 0.41, 0.66])
        style_ax(ax1, "Lap Time Comparison (Lower is Faster)")
        cur_t = [t * grow for t in times]
        bars = ax1.bar(labels, cur_t, color=cols, width=0.52, edgecolor="#ffffff", lw=1.0)
        ax1.set_ylim(0, 104)
        ax1.set_ylabel("Lap Time [seconds]")
        ax1.grid(True, axis="y", ls="--", color=BORDER, alpha=0.5)
        for b, t_val, c_t in zip(bars, times, cur_t):
            ax1.text(b.get_x() + b.get_width() / 2, c_t + 1.5, f"{t_val * grow:.2f} s", color=TEXT, ha="center", fontsize=12, fontweight="bold")
        if grow > 0.9:
            ax1.annotate("-6.03 s FASTER\nthan Fixed High-DF!", xy=(2, times[2] + 5.5), xytext=(2.0, 91.5),
                         color=GREEN, fontsize=11, fontweight="bold", ha="center",
                         arrowprops=dict(arrowstyle="->", color=GREEN, lw=2.0))

        # Right: Key Conclusions & Deliverables Card
        ax2 = fig.add_axes([0.505, 0.17, 0.45, 0.66])
        style_ax(ax2, "Project Conclusions & Generated Deliverables")
        ax2.set_xlim(0, 10)
        ax2.set_ylim(0, 10)
        ax2.axis("off")

        card_a = smoothstep((p - 0.15) / 0.40)
        ax2.add_patch(FancyBboxPatch((0.4, 5.2), 9.2, 4.2, boxstyle="round,pad=0.2", facecolor="#0d2622", edgecolor=GREEN, lw=1.8, alpha=card_a))
        ax2.text(0.8, 8.7, "KEY ENGINEERING CONCLUSIONS", color=GREEN, fontsize=12.5, fontweight="bold", alpha=card_a)
        concls = [
            f"• Active Aero achieves {times[2]:.2f} s lap ({top_spds[2]:.1f} km/h top speed)",
            "• -75.4% combined wing drag in Straight Mode (0° flap, 59.2% of lap)",
            "• +91.9% wing downforce in Corner Mode (30° flap, 39.4 kN car peak)",
            "• Eliminates the fixed-wing compromise between corners and straights",
        ]
        for i, txt in enumerate(concls):
            ax2.text(0.8, 7.85 - i * 0.68, txt, color=TEXT, fontsize=9.8, alpha=card_a)

        deliv_a = smoothstep((p - 0.35) / 0.40)
        ax2.add_patch(FancyBboxPatch((0.4, 0.6), 9.2, 4.0, boxstyle="round,pad=0.2", facecolor="#16223b", edgecolor=CYAN, lw=1.5, alpha=deliv_a))
        ax2.text(0.8, 3.9, "READY-TO-SUBMIT PROJECT FILES", color=CYAN, fontsize=12, fontweight="bold", alpha=deliv_a)
        files_txt = [
            "• CAD: 48 STEP/STL/DAT models + SolidWorks 2026 VBA Macro",
            "• CFD: OpenFOAM k-ω SST sweep + ANSYS Fluent setup guide",
            "• Post-Processing: MATLAB scripts + Python verification suite",
            "• Report: Active_Aerodynamics_Performance_Report.md + Figures",
        ]
        for i, txt in enumerate(files_txt):
            ax2.text(0.8, 3.05 - i * 0.65, txt, color=MUTED if i > 0 else TEXT, fontsize=10.3, alpha=deliv_a)

        pipe.stdin.write(fig_to_rgb(fig).tobytes())
        plt.close(fig)


def main():
    manifest_path = AUDIO_DIR / "scene_manifest.json"
    full_wav = AUDIO_DIR / "full_narration.wav"
    if not manifest_path.exists() or not full_wav.exists():
        raise FileNotFoundError("Run video/generate_narration.py first to build audio manifest and narration.")

    with open(manifest_path, "r", encoding="utf-8") as f:
        manifest = json.load(f)

    # Load verified simulation data
    rows = load_aero_table(RESULTS_DIR / "aero_table.csv")
    lookup = build_lookup_tables(rows, ref_speed=80.0)
    sim_out = run_lap_simulation(lookup)
    flow_cache = precompute_flow_scenes()

    # Open ffmpeg H.264 encoder pipe
    cmd = [
        FFMPEG, "-y",
        "-f", "rawvideo",
        "-vcodec", "rawvideo",
        "-pix_fmt", "rgb24",
        "-s", f"{W_PX}x{H_PX}",
        "-r", str(FPS),
        "-i", "-",
        "-c:v", "libx264",
        "-preset", "medium",
        "-crf", "18",
        "-pix_fmt", "yuv420p",
        str(OUT_SILENT),
    ]
    pipe = subprocess.Popen(cmd, stdin=subprocess.PIPE)

    renderers = [
        lambda n, t: render_scene_01(pipe, n, t),
        lambda n, t: render_scene_02(pipe, n, t, lookup),
        lambda n, t: render_scene_03(pipe, n, t, flow_cache),
        lambda n, t: render_scene_04(pipe, n, t, rows),
        lambda n, t: render_scene_05(pipe, n, t, sim_out),
        lambda n, t: render_scene_06(pipe, n, t, sim_out),
    ]

    for sc, fn in zip(manifest, renderers):
        print(f"Rendering {sc['id']} ({sc['n_frames']} frames / {sc['scene_duration_s']:.2f}s)...")
        fn(sc["n_frames"], sc["title"])

    pipe.stdin.close()
    ret = pipe.wait()
    if ret != 0:
        raise RuntimeError(f"FFmpeg video encoding exited with code {ret}")

    # Mux silent video + narration WAV -> Final MP4
    subprocess.run(
        [
            FFMPEG, "-y",
            "-i", str(OUT_SILENT),
            "-i", str(full_wav),
            "-c:v", "copy",
            "-c:a", "aac", "-b:a", "192k",
            "-shortest",
            "-movflags", "+faststart",
            str(OUT_FINAL),
        ],
        check=True,
        capture_output=True,
    )
    print(f"Video complete: {OUT_FINAL}")


if __name__ == "__main__":
    main()
