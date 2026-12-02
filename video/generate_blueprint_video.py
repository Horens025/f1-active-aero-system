"""
Blueprint Technical Showcase Video — F1 Active Aerodynamics System
------------------------------------------------------------------
Silent (no voiceover) 30-second, 1080p @ 30fps (900 frames) architectural/CAD
blueprint showcase inspired by clean automotive blueprint reels:
  - Off-white studio paper background (#f7f8fa)
  - Ghosted full F1 chassis CAD wireframe + crisp dark ink wing linework
  - Translucent teal-to-cobalt X-ray subsystem highlights
  - Numbered chapters 01..06 with callout leader lines, live equations & sparklines
  - Outputs: results/F1_Active_Aero_Blueprint_Showcase.mp4
"""

from pathlib import Path
import subprocess
import sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection, PolyCollection
from matplotlib.patches import FancyBboxPatch
import imageio_ffmpeg

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "cad"))
sys.path.insert(0, str(ROOT / "aero_sim"))
sys.path.insert(0, str(ROOT / "python_postprocess"))

from generate_wing_cad import WING_SPECS, get_wing_elements  # noqa: E402
from preliminary_aero_panel_solver import (  # noqa: E402
    solve_multi_element_panel,
    evaluate_field,
)
from run_active_aero_study import (  # noqa: E402
    load_aero_table,
    build_lookup_tables,
    run_lap_simulation,
)

RESULTS_DIR = ROOT / "results"
OUT_MP4 = RESULTS_DIR / "F1_Active_Aero_Blueprint_Showcase.mp4"
FFMPEG = imageio_ffmpeg.get_ffmpeg_exe()

# Blueprint Studio Palette
PAPER = "#f7f9fb"
INK = "#161b24"
GHOST = "#cfd7e3"
GHOST_DARK = "#9aa7ba"
MUTED = "#707d91"
TEAL = "#00a896"
MINT = "#2ec4b6"
COBALT = "#1d6fe8"
RULE = "#dde3ec"

W_PX, H_PX = 1920, 1080
DPI = 150
FIG_W, FIG_H = W_PX / DPI, H_PX / DPI
FPS = 30

plt.rcParams["font.family"] = "sans-serif"
plt.rcParams["font.sans-serif"] = ["Bahnschrift", "Segoe UI", "Arial"]
plt.rcParams["axes.unicode_minus"] = False


def smoothstep(t: float) -> float:
    t = float(np.clip(t, 0.0, 1.0))
    return t * t * (3.0 - 2.0 * t)


def lerp(a: float, b: float, t: float) -> float:
    return a + (b - a) * t


# ---------------------------------------------------------------------------
# Lightweight 3D Projection & CAD Wireframe Builder
# ---------------------------------------------------------------------------
def project_3d(pts: np.ndarray, yaw_deg: float, pitch_deg: float, target=(1.8, 0.35, 0.0), scale=1.0):
    """Orthographic-perspective 3D projection: returns (x2d, y2d, depth)."""
    p = pts - np.asarray(target)
    yaw = np.deg2rad(yaw_deg)
    pit = np.deg2rad(pitch_deg)

    # Rotate around Y (vertical up = +Y) by yaw, then around X by pitch
    cy, sy = np.cos(yaw), np.sin(yaw)
    cp, sp = np.cos(pit), np.sin(pit)

    x1 = p[:, 0] * cy + p[:, 2] * sy
    y1 = p[:, 1]
    z1 = -p[:, 0] * sy + p[:, 2] * cy

    x2 = x1
    y2 = y1 * cp - z1 * sp
    z2 = y1 * sp + z1 * cp

    # Subtle perspective foreshortening (d_cam = 14 m)
    d_cam = 14.0
    persp = d_cam / np.maximum(d_cam - z2, 2.0)
    return x2 * persp * scale, y2 * persp * scale, z2


def build_wing_3d_geometry(wing_name: str, flap_deg: float, x_offset: float):
    """Build 3D edge segments + translucent faces for full-span Front or Rear wing."""
    spec = WING_SPECS[wing_name]
    m_pts, f_pts = get_wing_elements(wing_name, flap_deg)
    # Subsample airfoils cleanly for crisp blueprint ribs without clutter
    m_sub = m_pts[::4]
    f_sub = f_pts[::4]
    hb = spec["half_span"]
    n_ribs = 7
    z_ribs = np.linspace(-hb, hb, n_ribs)

    edges = []
    faces = []

    for elem_pts in (m_sub, f_sub):
        # Spanwise leading edge, trailing edge, and mid-chord stringers
        key_idx = [0, len(elem_pts) // 4, len(elem_pts) // 2, 3 * len(elem_pts) // 4]
        for idx in key_idx:
            x0, y0 = elem_pts[idx]
            edges.append(([x0 + x_offset, y0, -hb], [x0 + x_offset, y0, hb]))

        # Airfoil rib profiles across span
        for z in z_ribs:
            for k in range(len(elem_pts) - 1):
                edges.append((
                    [elem_pts[k, 0] + x_offset, elem_pts[k, 1], z],
                    [elem_pts[k + 1, 0] + x_offset, elem_pts[k + 1, 1], z],
                ))

        # Top/bottom skin quad faces between adjacent ribs for translucent teal/blue X-ray fill
        x_le = float(np.min(elem_pts[:, 0])) + x_offset
        x_te = float(np.max(elem_pts[:, 0])) + x_offset
        y_le = float(elem_pts[np.argmin(elem_pts[:, 0]), 1])
        y_te = float(elem_pts[0, 1])
        faces.append(np.array([
            [x_le, y_le, -hb],
            [x_te, y_te, -hb],
            [x_te, y_te, hb],
            [x_le, y_le, hb],
        ]))

    # Left & Right Endplates
    all_pts = np.vstack([m_pts, f_pts])
    x_min = float(np.min(all_pts[:, 0])) - 0.02 + x_offset
    x_max = float(np.max(all_pts[:, 0])) + 0.03 + x_offset
    y_min = float(np.min(all_pts[:, 1])) - 0.025
    y_max = y_min + spec["endplate_h"]
    for z_ep in (-hb, hb):
        ep_quad = np.array([
            [x_min, y_min, z_ep],
            [x_max, y_min, z_ep],
            [x_max, y_max, z_ep],
            [x_min, y_max, z_ep],
        ])
        faces.append(ep_quad)
        for k in range(4):
            edges.append((ep_quad[k], ep_quad[(k + 1) % 4]))

    return np.array(edges), faces


def build_f1_chassis_ghost():
    """Return ghosted F1 car wireframe lines (nose, monocoque, floor, halo, 4 wheels) in meters.
    Front wing sits at x ~ 0.0..0.50 m, Rear wing sits at x ~ 4.10..4.55 m.
    """
    lines = []
    # Side profile outline (mirrored z = +/-0.28 m)
    prof = [
        (0.15, 0.14), (0.65, 0.24), (1.35, 0.44), (2.05, 0.50),
        (2.45, 0.88), (3.15, 0.85), (3.95, 0.56), (4.25, 0.42),
        (4.15, 0.10), (1.10, 0.06), (0.15, 0.14),
    ]
    for z_s in (-0.26, 0.26):
        for k in range(len(prof) - 1):
            lines.append(([prof[k][0], prof[k][1], z_s], [prof[k + 1][0], prof[k + 1][1], z_s]))
    for x, y in prof[:-1]:
        lines.append(([x, y, -0.26], [x, y, 0.26]))

    # Underfloor / Venturi floor plank
    floor_x0, floor_x1, floor_y, floor_z = 1.10, 3.90, 0.055, 0.78
    corners = [
        [floor_x0, floor_y, -floor_z], [floor_x1, floor_y, -floor_z],
        [floor_x1, floor_y, floor_z], [floor_x0, floor_y, floor_z],
    ]
    for k in range(4):
        lines.append((corners[k], corners[(k + 1) % 4]))
    for xm in np.linspace(1.3, 3.7, 5):
        lines.append(([xm, floor_y, -floor_z], [xm, floor_y, floor_z]))

    # Sidepods
    for z_sign in (-1.0, 1.0):
        sp_in, sp_out = z_sign * 0.28, z_sign * 0.74
        for x0, x1, y0, y1 in [(1.75, 3.45, 0.10, 0.52)]:
            box = [
                [x0, y0, sp_in], [x1, y0, sp_in], [x1, y1, sp_in], [x0, y1, sp_in],
                [x0, y0, sp_out], [x1, y0, sp_out], [x1, y1, sp_out], [x0, y1, sp_out],
            ]
            for a, b in [(0,1),(1,2),(2,3),(3,0),(4,5),(5,6),(6,7),(7,4),(0,4),(1,5),(2,6),(3,7)]:
                lines.append((box[a], box[b]))

    # Halo arch
    t_h = np.linspace(0, np.pi, 14)
    hx = 1.95 + 0.45 * (1 - np.cos(t_h)) * 0.5
    hy = 0.52 + 0.26 * np.sin(t_h)
    for k in range(len(t_h) - 1):
        lines.append(([hx[k], hy[k], 0.0], [hx[k + 1], hy[k + 1], 0.0]))

    # 4 Wheels (radius = 0.36 m, width = 0.34 m)
    theta = np.linspace(0, 2 * np.pi, 22)
    r_w = 0.36
    wheel_centers = [(0.95, 0.36, -0.82), (0.95, 0.36, 0.82), (3.75, 0.36, -0.82), (3.75, 0.36, 0.82)]
    for cx, cy, cz in wheel_centers:
        for dz in (-0.17, 0.17):
            for k in range(len(theta) - 1):
                lines.append((
                    [cx + r_w * np.cos(theta[k]), cy + r_w * np.sin(theta[k]), cz + dz],
                    [cx + r_w * np.cos(theta[k + 1]), cy + r_w * np.sin(theta[k + 1]), cz + dz],
                ))
        for k in range(0, len(theta) - 1, 3):
            lines.append((
                [cx + r_w * np.cos(theta[k]), cy + r_w * np.sin(theta[k]), cz - 0.17],
                [cx + r_w * np.cos(theta[k]), cy + r_w * np.sin(theta[k]), cz + 0.17],
            ))
        # Suspension wishbone arms
        lines.append(([cx, cy, cz * 0.4], [cx, cy, cz]))
        lines.append(([cx + 0.25, cy - 0.1, cz * 0.4], [cx, cy, cz]))

    return np.array(lines)


def draw_3d_scene(ax, edges, color, lw=1.0, alpha=1.0, yaw=35, pitch=18, target=(2.1, 0.35, 0.0), scale=1.0, faces=None, face_colors=None, face_alpha=0.22):
    """Project and draw 3D faces + edges onto a 2D matplotlib axis."""
    if faces is not None:
        polys = []
        depths = []
        for f in faces:
            px, py, pz = project_3d(f, yaw, pitch, target, scale)
            polys.append(np.column_stack([px, py]))
            depths.append(float(np.mean(pz)))
        order = np.argsort(depths)
        sorted_polys = [polys[i] for i in order]
        cols = [face_colors[i % len(face_colors)] for i in order] if face_colors else [TEAL] * len(sorted_polys)
        pc = PolyCollection(sorted_polys, facecolors=cols, edgecolors="none", alpha=face_alpha, zorder=2)
        ax.add_collection(pc)

    if len(edges) > 0:
        p0 = edges[:, 0, :]
        p1 = edges[:, 1, :]
        x0, y0, _ = project_3d(p0, yaw, pitch, target, scale)
        x1, y1, _ = project_3d(p1, yaw, pitch, target, scale)
        segs = np.stack([np.column_stack([x0, y0]), np.column_stack([x1, y1])], axis=1)
        lc = LineCollection(segs, colors=color, linewidths=lw, alpha=alpha, zorder=3)
        ax.add_collection(lc)


def draw_callout(ax, xy_target, xy_text, label: str, sublabel: str = "", accent=TEAL):
    """Clean CAD leader line with endpoint dot and crisp uppercase pill/label."""
    ax.scatter([xy_target[0]], [xy_target[1]], color=INK, s=16, zorder=10)
    ax.plot([xy_target[0], xy_text[0]], [xy_target[1], xy_text[1]], color=GHOST_DARK, lw=0.9, zorder=8)
    ha = "left" if xy_text[0] >= xy_target[0] else "right"
    ax.text(
        xy_text[0], xy_text[1], label,
        color=INK, fontsize=8.5, fontweight="bold", ha=ha, va="center",
        bbox=dict(boxstyle="round,pad=0.22", facecolor="#ffffff", edgecolor=GHOST, lw=0.8, alpha=0.92),
        zorder=11,
    )
    if sublabel:
        ax.text(xy_text[0], xy_text[1] - 0.12, sublabel, color=accent, fontsize=7.5, ha=ha, va="center", zorder=11)


# ---------------------------------------------------------------------------
# Persistent Blueprint Chrome (Header, Chapter Index, Footer)
# ---------------------------------------------------------------------------
def add_blueprint_chrome(fig, active_ch: int | None, ch_num: str, ch_title: str, subtitle: str = ""):
    fig.patch.set_facecolor(PAPER)

    if active_ch is None:
        # Intro Title Block
        fig.text(0.052, 0.905, "F1 ACTIVE AERO", color=INK, fontsize=22, fontweight="bold")
        fig.text(0.052, 0.870, subtitle, color=MUTED, fontsize=10.5, fontweight="bold")
    else:
        # Numbered Chapter Heading (e.g., "01  GEOMETRY")
        fig.text(0.052, 0.895, ch_num, color=INK, fontsize=20, fontweight="bold")
        fig.text(0.088, 0.895, ch_title, color=INK, fontsize=20, fontweight="normal")
        # Short teal underline beneath chapter number
        ax_u = fig.add_axes([0.052, 0.884, 0.025, 0.0035])
        ax_u.set_facecolor(TEAL)
        ax_u.set_xticks([]); ax_u.set_yticks([])
        for sp in ax_u.spines.values():
            sp.set_visible(False)

        # Top-right chapter tracker: 01  02  03  04  05  06
        for k in range(1, 7):
            x_pos = 0.785 + (k - 1) * 0.030
            is_cur = (k == active_ch)
            fig.text(x_pos, 0.918, f"{k:02d}", color=INK if is_cur else "#c4ccd9", fontsize=10.5, fontweight="bold" if is_cur else "normal")
            if is_cur:
                ax_tu = fig.add_axes([x_pos, 0.910, 0.014, 0.0025])
                ax_tu.set_facecolor(TEAL)
                ax_tu.set_xticks([]); ax_tu.set_yticks([])
                for sp in ax_tu.spines.values():
                    sp.set_visible(False)

    # Bottom-left wordmark & Bottom-right blueprint tag
    fig.text(0.052, 0.045, "ACTIVE AERO", color=INK, fontsize=11.5, fontweight="bold")
    fig.text(0.948, 0.045, "F1 ACTIVE AERO  ·  BLUEPRINT", color=INK, fontsize=10.5, ha="right", fontweight="bold")


def draw_spec_rows(fig, items: list[tuple[str, str, str]], y_top=0.815, row_h=0.036):
    """Draw minimalist left-column specification table."""
    for i, (k_lbl, v_lbl, col) in enumerate(items):
        y = y_top - i * row_h
        fig.text(0.052, y, k_lbl, color=MUTED, fontsize=8.8, fontweight="bold")
        fig.text(0.155, y, v_lbl, color=col, fontsize=11.0, fontweight="bold" if col != INK else "normal")


def build_circuit_loop(sim_out: dict):
    """Create a closed 2D benchmark F1 circuit spline matching the 14-segment track length."""
    # Parametric closed Grand Prix loop (monza/silverstone-inspired silhouette)
    n = len(sim_out["active"]["x_track"])
    t = np.linspace(0, 2 * np.pi, n, endpoint=False)
    cx = 2.2 * np.cos(t) + 0.65 * np.cos(2 * t) - 0.28 * np.sin(3 * t)
    cy = 1.25 * np.sin(t) + 0.45 * np.sin(2 * t) + 0.20 * np.cos(4 * t)
    return cx, cy


def main():
    # Preload verified simulation data
    rows = load_aero_table(RESULTS_DIR / "aero_table.csv")
    lookup = build_lookup_tables(rows, ref_speed=80.0)
    sim_out = run_lap_simulation(lookup)
    chassis_edges = build_f1_chassis_ghost()
    cx_loop, cy_loop = build_circuit_loop(sim_out)

    # Precompute 2D Flow X-Ray grids for Chapter 03 (0 deg and 30 deg Front Wing)
    xg_1d = np.linspace(-0.20, 0.72, 160)
    yg_1d = np.linspace(0.004, 0.36, 100)
    xg, yg = np.meshgrid(xg_1d, yg_1d)
    flow_fields = {}
    for ang in (0.0, 30.0):
        m_pts, f_pts = get_wing_elements("front_wing", ang)
        sol = solve_multi_element_panel(m_pts, f_pts, u_inf=1.0, ground_effect=True)
        u, v, cp = evaluate_field(sol, xg, yg, u_inf=80.0, ground_effect=True)
        flow_fields[ang] = {"u": u, "v": v, "cp": np.clip(cp, -3.0, 1.0), "main": m_pts, "flap": f_pts}

    # Open FFmpeg H.264 pipe (silent, pure visual showcase)
    cmd = [
        FFMPEG, "-y",
        "-f", "rawvideo", "-vcodec", "rawvideo", "-pix_fmt", "rgb24",
        "-s", f"{W_PX}x{H_PX}", "-r", str(FPS), "-i", "-",
        "-c:v", "libx264", "-preset", "medium", "-crf", "17",
        "-pix_fmt", "yuv420p", "-movflags", "+faststart",
        str(OUT_MP4),
    ]
    pipe = subprocess.Popen(cmd, stdin=subprocess.PIPE)

    # Chapter schedule (30.0 s = 900 frames @ 30 fps)
    chapters = [
        ("intro", 105),
        ("ch01_geometry", 135),
        ("ch02_domain", 120),
        ("ch03_flow", 150),
        ("ch04_polars", 135),
        ("ch05_lap", 135),
        ("ch06_results", 120),
    ]

    for ch_name, n_frames in chapters:
        print(f"Rendering {ch_name} ({n_frames} frames)...")
        for f in range(n_frames):
            p = f / max(n_frames - 1, 1)
            fig = plt.figure(figsize=(FIG_W, FIG_H), dpi=DPI)

            # ---------------------------------------------------------------
            # INTRO: 3D F1 Car + Active Wings Orbit (0.0 - 3.5 s)
            # ---------------------------------------------------------------
            if ch_name == "intro":
                add_blueprint_chrome(fig, None, "", "", "ACTIVE AERODYNAMICS ANALYSIS")
                ax = fig.add_axes([0.04, 0.08, 0.92, 0.80])
                ax.set_facecolor(PAPER)
                ax.axis("off")

                yaw = lerp(-38.0, 26.0, smoothstep(p))
                pitch = lerp(22.0, 15.0, smoothstep(p))
                flap_ang = 30.0 * np.sin(np.pi * p) ** 2

                fw_e, fw_f = build_wing_3d_geometry("front_wing", flap_ang, 0.0)
                rw_e, rw_f = build_wing_3d_geometry("rear_wing", flap_ang, 4.10)

                draw_3d_scene(ax, chassis_edges, GHOST_DARK, lw=0.65, alpha=0.55, yaw=yaw, pitch=pitch)
                draw_3d_scene(ax, fw_e, INK, lw=1.1, alpha=0.95, yaw=yaw, pitch=pitch, faces=fw_f, face_colors=[TEAL, MINT, COBALT], face_alpha=0.25)
                draw_3d_scene(ax, rw_e, INK, lw=1.1, alpha=0.95, yaw=yaw, pitch=pitch, faces=rw_f, face_colors=[COBALT, TEAL, MINT], face_alpha=0.25)

                # Dynamic 3D tracked callouts
                fw_pt = project_3d(np.array([[0.25, 0.14, 0.45]]), yaw, pitch)
                rw_pt = project_3d(np.array([[4.30, 0.85, 0.25]]), yaw, pitch)
                fl_pt = project_3d(np.array([[2.30, 0.10, -0.78]]), yaw, pitch)
                draw_callout(ax, (fw_pt[0][0], fw_pt[1][0]), (fw_pt[0][0] - 0.35, fw_pt[1][0] + 0.42), "FRONT WING", f"FLAP {flap_ang:4.1f}°")
                draw_callout(ax, (rw_pt[0][0], rw_pt[1][0]), (rw_pt[0][0] - 0.25, rw_pt[1][0] + 0.40), "REAR WING", "ACTIVE ELEMENT")
                draw_callout(ax, (fl_pt[0][0], fl_pt[1][0]), (fl_pt[0][0] - 0.35, fl_pt[1][0] - 0.35), "VENTURI FLOOR", "GROUND EFFECT")

                ax.set_xlim(-3.25, 3.25)
                ax.set_ylim(-1.45, 1.55)

            # ---------------------------------------------------------------
            # CHAPTER 01: GEOMETRY & FLAP ACTUATION (3.5 - 8.0 s)
            # ---------------------------------------------------------------
            elif ch_name == "ch01_geometry":
                add_blueprint_chrome(fig, 1, "01", "GEOMETRY")
                ang = 30.0 * smoothstep(p / 0.70) if p < 0.70 else 30.0 * (1.0 - smoothstep((p - 0.70) / 0.30))
                mode_tag = "STRAIGHT MODE" if ang < 15.0 else "CORNER MODE"
                mode_col = TEAL if ang < 15.0 else COBALT

                draw_spec_rows(fig, [
                    ("MAINPLANE", "inverted NACA 4412 / 6412", INK),
                    ("FLAP ANGLE", f"{ang:4.1f}°  ({mode_tag})", mode_col),
                    ("CHORD", "500 mm front  /  450 mm rear", INK),
                    ("SPAN", "1,800 mm front  /  1,050 mm rear", INK),
                ])

                ax = fig.add_axes([0.12, 0.08, 0.86, 0.80])
                ax.set_facecolor(PAPER)
                ax.axis("off")

                # Zoom cleanly toward the Front Wing + Chassis Nose in 3D
                yaw = lerp(34.0, 58.0, smoothstep(p))
                pitch = lerp(18.0, 12.0, smoothstep(p))
                target = (1.15, 0.25, 0.0)
                scale = 1.65

                fw_e, fw_f = build_wing_3d_geometry("front_wing", ang, 0.0)
                rw_e, rw_f = build_wing_3d_geometry("rear_wing", ang, 4.10)
                draw_3d_scene(ax, chassis_edges, GHOST, lw=0.55, alpha=0.45, yaw=yaw, pitch=pitch, target=target, scale=scale)
                draw_3d_scene(ax, fw_e, INK, lw=1.25, alpha=0.98, yaw=yaw, pitch=pitch, target=target, scale=scale, faces=fw_f, face_colors=[TEAL, COBALT, MINT], face_alpha=0.28)
                draw_3d_scene(ax, rw_e, GHOST_DARK, lw=0.75, alpha=0.65, yaw=yaw, pitch=pitch, target=target, scale=scale)

                p_main = project_3d(np.array([[0.12, 0.08, 0.55]]), yaw, pitch, target, scale)
                p_flap = project_3d(np.array([[0.42, 0.18 + 0.06 * (ang / 30.0), 0.35]]), yaw, pitch, target, scale)
                p_ep = project_3d(np.array([[0.30, 0.22, -0.90]]), yaw, pitch, target, scale)
                draw_callout(ax, (p_main[0][0], p_main[1][0]), (p_main[0][0] - 0.55, p_main[1][0] - 0.40), "MAINPLANE", "h = 85 mm")
                draw_callout(ax, (p_flap[0][0], p_flap[1][0]), (p_flap[0][0] + 0.45, p_flap[1][0] + 0.42), "ACTIVE FLAP", f"δ = {ang:4.1f}°", accent=mode_col)
                draw_callout(ax, (p_ep[0][0], p_ep[1][0]), (p_ep[0][0] - 0.50, p_ep[1][0] + 0.45), "ENDPLATE", "TIP VORTEX CONTROL")

                ax.set_xlim(-3.2, 2.8)
                ax.set_ylim(-1.4, 1.6)

            # ---------------------------------------------------------------
            # CHAPTER 02: CFD FLUID DOMAIN & MESH (8.0 - 12.0 s)
            # ---------------------------------------------------------------
            elif ch_name == "ch02_domain":
                add_blueprint_chrome(fig, 2, "02", "CFD DOMAIN")
                draw_spec_rows(fig, [
                    ("SOLVER", "steady RANS  ·  k-ω SST", INK),
                    ("UPSTREAM INLET", "5c  (50 / 80 / 90 m/s)", TEAL),
                    ("DOWNSTREAM OUT", "10c  (0 Pa pressure outlet)", INK),
                    ("GROUND & WALL y+", "moving ground  ·  y+ 30–100", COBALT),
                ])

                ax = fig.add_axes([0.16, 0.09, 0.80, 0.78])
                ax.set_facecolor(PAPER)
                ax.axis("off")

                yaw = lerp(52.0, 22.0, smoothstep(p))
                pitch = lerp(18.0, 11.0, smoothstep(p))
                target = (1.5, 0.85, 0.0)
                scale = 0.36

                # 3D Fluid Domain Box (-2.5..5.5, 0..2.6, -2.7..2.7)
                bx = [(-2.5, 0.0, -2.7), (5.5, 0.0, -2.7), (5.5, 2.6, -2.7), (-2.5, 2.6, -2.7),
                      (-2.5, 0.0,  2.7), (5.5, 0.0,  2.7), (5.5, 2.6,  2.7), (-2.5, 2.6,  2.7)]
                box_edges = np.array([[bx[a], bx[b]] for a, b in [(0,1),(1,2),(2,3),(3,0),(4,5),(5,6),(6,7),(7,4),(0,4),(1,5),(2,6),(3,7)]])
                # Moving ground grid lines
                g_lines = []
                for gx in np.linspace(-2.5, 5.5, 9):
                    g_lines.append([[gx, 0.0, -2.7], [gx, 0.0, 2.7]])
                for gz in np.linspace(-2.7, 2.7, 7):
                    g_lines.append([[-2.5, 0.0, gz], [5.5, 0.0, gz]])

                fw_e, fw_f = build_wing_3d_geometry("front_wing", 30.0, 0.0)
                draw_3d_scene(ax, np.array(g_lines), GHOST, lw=0.65, alpha=0.85, yaw=yaw, pitch=pitch, target=target, scale=scale)
                draw_3d_scene(ax, box_edges, COBALT, lw=1.15, alpha=0.65, yaw=yaw, pitch=pitch, target=target, scale=scale)
                draw_3d_scene(ax, fw_e, INK, lw=1.25, alpha=0.98, yaw=yaw, pitch=pitch, target=target, scale=scale, faces=fw_f, face_colors=[TEAL, MINT], face_alpha=0.32)

                p_in = project_3d(np.array([[-2.5, 1.3, 0.0]]), yaw, pitch, target, scale)
                p_out = project_3d(np.array([[5.5, 1.3, 0.0]]), yaw, pitch, target, scale)
                p_gnd = project_3d(np.array([[1.5, 0.0, 2.7]]), yaw, pitch, target, scale)
                draw_callout(ax, (p_in[0][0], p_in[1][0]), (p_in[0][0] - 0.15, p_in[1][0] + 0.45), "INLET (5c)", "50 / 80 / 90 m/s", accent=TEAL)
                draw_callout(ax, (p_out[0][0], p_out[1][0]), (p_out[0][0] + 0.15, p_out[1][0] + 0.45), "OUTLET (10c)", "WAKE RECOVERY", accent=COBALT)
                draw_callout(ax, (p_gnd[0][0], p_gnd[1][0]), (p_gnd[0][0], p_gnd[1][0] - 0.35), "MOVING GROUND", "U_wall = U_inlet")

                ax.set_xlim(-2.4, 2.4)
                ax.set_ylim(-1.25, 1.35)

            # ---------------------------------------------------------------
            # CHAPTER 03: FLOW PHYSICS X-RAY (12.0 - 17.0 s)
            # ---------------------------------------------------------------
            elif ch_name == "ch03_flow":
                add_blueprint_chrome(fig, 3, "03", "FLOW PHYSICS")
                blend = smoothstep((p - 0.15) / 0.55)
                ang = 30.0 * blend
                cl_now = lerp(2.08, 3.82, blend)
                cd_now = lerp(0.363, 1.351, blend)
                df_tot = lerp(8.84, 16.96, blend)

                fig.text(0.052, 0.785, r"$F_L = \frac{1}{2}\ \rho\ V^2\ C_L\ A$", color=INK, fontsize=17.5)
                fig.text(0.052, 0.715, f"= {df_tot:5.2f} kN  wing downforce", color=INK, fontsize=15.5)
                fig.text(0.052, 0.675, f"@ 80 m/s  ·  flap = {ang:4.1f}°  (FW+RW)", color=TEAL, fontsize=10.0, fontweight="bold")
                draw_spec_rows(fig, [
                    ("FRONT C_L / C_D", f"{cl_now:.2f}  /  {cd_now:.3f}", COBALT if blend > 0.5 else TEAL),
                    ("DRAG REDUCTION", "-75.4% at 0° Straight", TEAL),
                    ("DOWNFORCE GAIN", "+91.9% at 30° Corner", COBALT),
                ], y_top=0.610, row_h=0.038)

                ax = fig.add_axes([0.33, 0.14, 0.63, 0.70])
                ax.set_facecolor(PAPER)
                for sp in ("top", "right"):
                    ax.spines[sp].set_visible(False)
                ax.spines["left"].set_color(GHOST)
                ax.spines["bottom"].set_color(INK)
                ax.spines["bottom"].set_linewidth(2.0)

                # Interpolated Cp X-ray field between 0 deg and 30 deg
                cp_blend = (1.0 - blend) * flow_fields[0.0]["cp"] + blend * flow_fields[30.0]["cp"]
                u_blend = (1.0 - blend) * flow_fields[0.0]["u"] + blend * flow_fields[30.0]["u"]
                v_blend = (1.0 - blend) * flow_fields[0.0]["v"] + blend * flow_fields[30.0]["v"]

                # Translucent teal-cobalt suction highlight (only show suction Cp < -0.3 cleanly!)
                suction_alpha = np.clip((-cp_blend - 0.25) / 2.6, 0.0, 0.62)
                rgba = np.zeros((*cp_blend.shape, 4))
                rgba[..., 0] = lerp(0.0, 0.11, blend)
                rgba[..., 1] = lerp(0.75, 0.44, blend)
                rgba[..., 2] = lerp(0.65, 0.91, blend)
                rgba[..., 3] = suction_alpha
                ax.imshow(rgba, origin="lower", extent=[-0.20, 0.72, 0.004, 0.36], aspect="equal", zorder=2)

                # Crisp animated streamlines seeded at inlet
                seeds_y = np.linspace(0.02, 0.33, 18)
                seeds = np.column_stack([np.full_like(seeds_y, -0.19), seeds_y])
                ax.streamplot(xg_1d, yg_1d, u_blend, v_blend, start_points=seeds, integration_direction="forward",
                              color=GHOST_DARK, linewidth=0.95, arrowsize=0.85, zorder=3)

                m_pts, f_pts = get_wing_elements("front_wing", ang)
                ax.fill(m_pts[:, 0], m_pts[:, 1], facecolor="#ffffff", edgecolor=INK, lw=1.6, zorder=5)
                ax.fill(f_pts[:, 0], f_pts[:, 1], facecolor=TEAL if blend < 0.5 else COBALT, alpha=0.85, edgecolor=INK, lw=1.5, zorder=5)

                draw_callout(ax, (0.14, 0.03), (0.14, 0.24), "VENTURI SUCTION ZONE", f"Cp peak < -2.8 @ 30°", accent=COBALT)
                draw_callout(ax, (0.40, 0.15), (0.56, 0.27), "SLOT GAP JET", "ENERGIZES BOUNDARY LAYER", accent=TEAL)

                ax.set_xlim(-0.20, 0.72)
                ax.set_ylim(-0.01, 0.36)
                ax.set_xlabel("Streamwise X [m]", color=MUTED, fontsize=9)
                ax.set_ylabel("Ride Height Y [m]", color=MUTED, fontsize=9)
                ax.tick_params(colors=MUTED, labelsize=8.5)

            # ---------------------------------------------------------------
            # CHAPTER 04: POLARS & ACTIVE CONTROLLER LOGIC (17.0 - 21.5 s)
            # ---------------------------------------------------------------
            elif ch_name == "ch04_polars":
                add_blueprint_chrome(fig, 4, "04", "POLARS & LOGIC")
                ang_cur = 30.0 * smoothstep(p)
                lod_fw = float(lookup["front_wing"]["LoD"](ang_cur))
                lod_rw = float(lookup["rear_wing"]["LoD"](ang_cur))

                fig.text(0.052, 0.785, r"$L / D = \frac{C_L}{C_D}$", color=INK, fontsize=18.5)
                fig.text(0.052, 0.695, f"{lod_rw:4.2f}", color=TEAL, fontsize=30, fontweight="bold")
                fig.text(0.128, 0.703, "REAR L/D", color=INK, fontsize=11.5)
                fig.text(0.052, 0.652, f"FLAP {ang_cur:4.1f}°  ·  FRONT L/D = {lod_fw:4.2f}", color=MUTED, fontsize=9.5, fontweight="bold")

                # Mini sparkline polar in left column (mirroring ref_017 & ref_021!)
                ax_p = fig.add_axes([0.055, 0.30, 0.24, 0.26])
                ax_p.set_facecolor(PAPER)
                for sp in ("top", "right"):
                    ax_p.spines[sp].set_visible(False)
                ax_p.spines["left"].set_color(INK)
                ax_p.spines["bottom"].set_color(INK)
                angs_fine = np.linspace(0, 30, 60)
                cl_curve = lookup["front_wing"]["Cl"](angs_fine)
                cd_curve = lookup["front_wing"]["Cd"](angs_fine)
                ax_p.plot(angs_fine, cl_curve, color=COBALT, lw=2.0, label="Front C_L")
                ax_p.plot(angs_fine, cd_curve, color=TEAL, lw=2.0, ls="--", label="Front C_D")
                ax_p.scatter([ang_cur], [float(lookup["front_wing"]["Cl"](ang_cur))], color=COBALT, s=42, zorder=6)
                ax_p.scatter([ang_cur], [float(lookup["front_wing"]["Cd"](ang_cur))], color=TEAL, s=42, zorder=6)
                ax_p.set_xlim(0, 31)
                ax_p.set_ylim(0, 4.3)
                ax_p.set_xlabel("flap angle [deg]", fontsize=8.5, color=MUTED)
                ax_p.tick_params(colors=MUTED, labelsize=8)
                ax_p.legend(loc="upper left", fontsize=8, frameon=False)

                # Right: Rear-quarter 3D Wing snapping between 0 deg & 30 deg + Controller Rule Card
                ax_r = fig.add_axes([0.34, 0.12, 0.62, 0.74])
                ax_r.set_facecolor(PAPER)
                ax_r.axis("off")
                snap_ang = 0.0 if (p < 0.45 or p > 0.85) else 30.0
                yaw = lerp(-150.0, -125.0, p)
                pitch = 16.0
                target = (4.10, 0.75, 0.0)
                scale = 2.0
                rw_e, rw_f = build_wing_3d_geometry("rear_wing", snap_ang, 4.10)
                draw_3d_scene(ax_r, chassis_edges, GHOST, lw=0.55, alpha=0.40, yaw=yaw, pitch=pitch, target=target, scale=scale)
                draw_3d_scene(ax_r, rw_e, INK, lw=1.25, alpha=0.98, yaw=yaw, pitch=pitch, target=target, scale=scale,
                              faces=rw_f, face_colors=[TEAL if snap_ang == 0 else COBALT], face_alpha=0.30)

                # Controller Rule Blueprint Box
                ax_r.add_patch(FancyBboxPatch((-2.2, -1.25), 4.4, 0.56, boxstyle="round,pad=0.06", facecolor="#ffffff", edgecolor=GHOST, lw=1.2))
                rule_col = TEAL if snap_ang == 0 else COBALT
                rule_txt = "ACTIVE STATE: STRAIGHT MODE (0°)  —  V >= 198 km/h & |steer| <= 5°" if snap_ang == 0 else "ACTIVE STATE: CORNER / BRAKE (30°)  —  HIGH DOWNFORCE"
                ax_r.text(0.0, -0.97, rule_txt, color=rule_col, fontsize=10.5, fontweight="bold", ha="center", va="center")
                ax_r.set_xlim(-2.6, 2.6)
                ax_r.set_ylim(-1.45, 1.45)

            # ---------------------------------------------------------------
            # CHAPTER 05: 5.8 KM CIRCUIT LAP TELEMETRY (21.5 - 26.0 s)
            # ---------------------------------------------------------------
            elif ch_name == "ch05_lap":
                add_blueprint_chrome(fig, 5, "05", "LAP TELEMETRY")
                n_trk = len(cx_loop)
                idx = min(n_trk - 1, int(round(smoothstep(p) * (n_trk - 1))))
                v_now = sim_out["active"]["v_kmh"][idx]
                fl_now = sim_out["active"]["flap"][idx]
                df_now = sim_out["active"]["downforce_N"][idx] / 1000.0
                is_str = (fl_now < 5.0)
                m_col = TEAL if is_str else COBALT

                fig.text(0.052, 0.775, f"{v_now:3.0f}", color=m_col, fontsize=36, fontweight="bold")
                fig.text(0.130, 0.782, "km/h", color=INK, fontsize=13)
                fig.text(0.052, 0.725, "MODE", color=MUTED, fontsize=8.8, fontweight="bold")
                fig.text(0.125, 0.725, f"{'STRAIGHT 0°' if is_str else 'CORNER 30°'}", color=m_col, fontsize=11.5, fontweight="bold")
                fig.text(0.052, 0.685, "DOWNFORCE", color=MUTED, fontsize=8.8, fontweight="bold")
                fig.text(0.125, 0.685, f"{df_now:4.1f} kN", color=INK, fontsize=11.0)

                # Mini speed trace in left column (mirroring ref_021!)
                ax_s = fig.add_axes([0.055, 0.28, 0.25, 0.28])
                ax_s.set_facecolor(PAPER)
                for sp in ("top", "right"):
                    ax_s.spines[sp].set_visible(False)
                ax_s.spines["left"].set_color(INK)
                ax_s.spines["bottom"].set_color(INK)
                x_km = sim_out["active"]["x_track"] / 1000.0
                ax_s.plot(x_km, sim_out["fixed_hd"]["v_kmh"], color=GHOST_DARK, lw=1.0, ls="--", label="Fixed 30°")
                ax_s.plot(x_km[:idx+1], sim_out["active"]["v_kmh"][:idx+1], color=m_col, lw=2.0, label="Active")
                ax_s.scatter([x_km[idx]], [v_now], color=INK, s=26, zorder=6)
                ax_s.set_xlim(0, 5.8)
                ax_s.set_ylim(100, 390)
                ax_s.set_xlabel("lap distance [km]", fontsize=8.5, color=MUTED)
                ax_s.tick_params(colors=MUTED, labelsize=8)
                ax_s.legend(loc="lower right", fontsize=8, frameon=False)

                # Right: Blueprint 5.8 km Circuit Loop with moving telemetry dot
                ax_t = fig.add_axes([0.35, 0.14, 0.60, 0.72])
                ax_t.set_facecolor(PAPER)
                ax_t.axis("off")
                # Color-code track segments by Active Aero Mode (Teal = 0 deg, Cobalt = 30 deg)
                pts_2d = np.column_stack([cx_loop, cy_loop])
                segs = np.stack([pts_2d[:-1], pts_2d[1:]], axis=1)
                seg_cols = [TEAL if fl < 5.0 else COBALT for fl in sim_out["active"]["flap"][:-1]]
                ax_t.add_collection(LineCollection(segs, colors=GHOST, linewidths=6.5, alpha=0.45, zorder=1))
                ax_t.add_collection(LineCollection(segs[:max(1, idx)], colors=seg_cols[:max(1, idx)], linewidths=3.2, alpha=0.95, zorder=3))
                ax_t.scatter([cx_loop[idx]], [cy_loop[idx]], color=INK, s=110, zorder=6)
                ax_t.scatter([cx_loop[idx]], [cy_loop[idx]], color=m_col, s=55, zorder=7)
                ax_t.text(0.0, -1.75, "5.8 KM CIRCUIT SIMULATION  ·  TEAL = 0° STRAIGHT MODE (59.2%)  ·  BLUE = 30° CORNER MODE (40.8%)",
                          color=MUTED, fontsize=8.8, fontweight="bold", ha="center")
                ax_t.set_xlim(-3.2, 3.2)
                ax_t.set_ylim(-1.95, 1.95)
                ax_t.set_aspect("equal")

            # ---------------------------------------------------------------
            # CHAPTER 06: FRONT ELEVATION & LAP TIME GAIN (26.0 - 30.0 s)
            # ---------------------------------------------------------------
            elif ch_name == "ch06_results":
                add_blueprint_chrome(fig, 6, "06", "LAP GAIN")
                grow = smoothstep(min(p / 0.60, 1.0))

                draw_spec_rows(fig, [
                    ("FIXED HIGH-DF (30°)", "82.28 s  ·  296.5 km/h max", MUTED),
                    ("FIXED LOW-DRAG (0°)", "83.99 s  ·  369.6 km/h max", MUTED),
                    ("ACTIVE AERO (0°/30°)", "76.25 s  ·  368.7 km/h max", TEAL),
                ], y_top=0.790, row_h=0.042)

                fig.text(0.052, 0.605, f"-{6.03 * grow:4.2f} s", color=TEAL, fontsize=34, fontweight="bold")
                fig.text(0.052, 0.562, "PER 5.8 KM LAP vs. FIXED HIGH-DF", color=INK, fontsize=9.8, fontweight="bold")

                # Mini comparison horizontal bars in left column
                ax_b = fig.add_axes([0.055, 0.25, 0.25, 0.25])
                ax_b.set_facecolor(PAPER)
                for sp in ("top", "right"):
                    ax_b.spines[sp].set_visible(False)
                ax_b.spines["left"].set_color(INK)
                ax_b.spines["bottom"].set_color(INK)
                b_labels = ["Active", "High-DF", "Low-Drag"]
                b_vals = [76.25 * grow, 82.28 * grow, 83.99 * grow]
                b_cols = [TEAL, GHOST_DARK, GHOST]
                bars = ax_b.barh(b_labels, b_vals, color=b_cols, height=0.52, edgecolor=INK, lw=0.8)
                ax_b.set_xlim(0, 96)
                ax_b.set_xlabel("lap time [s]", fontsize=8.5, color=MUTED)
                ax_b.tick_params(colors=INK, labelsize=8.5)
                for b, tv in zip(bars, [76.25, 82.28, 83.99]):
                    ax_b.text(b.get_width() + 1.5, b.get_y() + b.get_height() / 2, f"{tv * grow:.2f}s", color=INK, va="center", fontsize=8.5, fontweight="bold")

                # Right: Clean Orthographic FRONT ELEVATION CAD closing shot (echoing ref_030.jpg!)
                ax_fe = fig.add_axes([0.34, 0.12, 0.62, 0.76])
                ax_fe.set_facecolor(PAPER)
                ax_fe.axis("off")

                # Exact front-on orthographic view (yaw = 90 deg -> looking down +X)
                yaw_fe = lerp(75.0, 90.0, smoothstep(p))
                pitch_fe = lerp(8.0, 0.0, smoothstep(p))
                target_fe = (2.0, 0.42, 0.0)
                scale_fe = 1.45

                fw_e, fw_f = build_wing_3d_geometry("front_wing", 30.0 * (1.0 - smoothstep(p)), 0.0)
                rw_e, rw_f = build_wing_3d_geometry("rear_wing", 30.0 * (1.0 - smoothstep(p)), 4.10)
                draw_3d_scene(ax_fe, chassis_edges, GHOST_DARK, lw=0.65, alpha=0.55, yaw=yaw_fe, pitch=pitch_fe, target=target_fe, scale=scale_fe)
                draw_3d_scene(ax_fe, fw_e, INK, lw=1.1, alpha=0.95, yaw=yaw_fe, pitch=pitch_fe, target=target_fe, scale=scale_fe, faces=fw_f, face_colors=[TEAL, MINT], face_alpha=0.22)
                draw_3d_scene(ax_fe, rw_e, INK, lw=1.1, alpha=0.95, yaw=yaw_fe, pitch=pitch_fe, target=target_fe, scale=scale_fe, faces=rw_f, face_colors=[COBALT, TEAL], face_alpha=0.22)
                ax_fe.text(0.0, -0.82, "FRONT ELEVATION  ·  FULL-SPAN ACTIVE FRONT & REAR WINGS", color=MUTED, fontsize=8.8, fontweight="bold", ha="center")
                ax_fe.set_xlim(-1.9, 1.9)
                ax_fe.set_ylim(-1.05, 1.15)

            fig.canvas.draw()
            buf = np.asarray(fig.canvas.buffer_rgba())[:, :, :3].copy()
            pipe.stdin.write(buf.tobytes())
            plt.close(fig)

    pipe.stdin.close()
    ret = pipe.wait()
    if ret != 0:
        raise RuntimeError(f"FFmpeg exited with code {ret}")
    print(f"Blueprint showcase video complete: {OUT_MP4}")


if __name__ == "__main__":
    main()
