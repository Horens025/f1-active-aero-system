"""
Python Active Aerodynamics Post-Processing, Controller & Lap Simulation
-----------------------------------------------------------------------
Mirrors matlab/postprocess_active_aero.m, active_aero_controller.m, and
lap_time_comparison.m using results/aero_table.csv.
Generates:
  - results/figures/aero_polars_vs_angle.png
  - results/figures/active_aero_controller_map.png
  - results/figures/lap_time_comparison.png
  - results/lap_comparison.csv
  - results/lap_telemetry_summary.json
"""

from pathlib import Path
import csv
import json
import numpy as np
from scipy.interpolate import PchipInterpolator
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Patch

ROOT = Path(__file__).resolve().parent.parent
RESULTS_DIR = ROOT / "results"
FIG_DIR = RESULTS_DIR / "figures"
FIG_DIR.mkdir(parents=True, exist_ok=True)


def load_aero_table(csv_path: Path) -> list[dict]:
    rows = []
    with open(csv_path, "r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for r in reader:
            rows.append({
                "wing": r["wing"],
                "angle": float(r["flap_angle_deg"]),
                "speed": float(r["speed_ms"]),
                "Cl": float(r["Cl"]),
                "Cd": float(r["Cd"]),
                "LoD": float(r["L_over_D"]),
                "downforce_N": float(r["downforce_N"]),
                "drag_N": float(r["drag_N"]),
            })
    return rows


def build_lookup_tables(rows: list[dict], ref_speed: float = 80.0) -> dict:
    lookup = {}
    for wing in ("front_wing", "rear_wing"):
        sub = sorted([r for r in rows if r["wing"] == wing and r["speed"] == ref_speed], key=lambda x: x["angle"])
        angles = np.array([r["angle"] for r in sub])
        cl = np.array([r["Cl"] for r in sub])
        cd = np.array([r["Cd"] for r in sub])
        lod = np.array([r["LoD"] for r in sub])
        lookup[wing] = {
            "angles": angles,
            "Cl": PchipInterpolator(angles, cl),
            "Cd": PchipInterpolator(angles, cd),
            "LoD": PchipInterpolator(angles, lod),
        }
    return lookup


def plot_aero_polars(rows: list[dict]) -> None:
    speeds = sorted({r["speed"] for r in rows})
    fig, axes = plt.subplots(2, 3, figsize=(14, 8), dpi=170)

    wing_titles = [
        ("front_wing", "Front Wing (Ground Effect, A = 0.90 m²)"),
        ("rear_wing", "Rear Wing (A = 0.4725 m²)"),
    ]
    speed_styles = {50.0: ("#1f77b4", "o", "--"), 80.0: ("#2ca02c", "s", "-"), 90.0: ("#d62728", "^", "-.")}

    for row_idx, (wing, title) in enumerate(wing_titles):
        for spd in speeds:
            sub = sorted([r for r in rows if r["wing"] == wing and r["speed"] == spd], key=lambda x: x["angle"])
            ang = [r["angle"] for r in sub]
            cl = [r["Cl"] for r in sub]
            cd = [r["Cd"] for r in sub]
            lod = [r["LoD"] for r in sub]
            col, mk, ls = speed_styles[spd]
            lbl = f"{int(spd)} m/s ({int(round(spd*3.6))} km/h)"

            axes[row_idx, 0].plot(ang, cl, color=col, marker=mk, ls=ls, lw=1.8, label=lbl)
            axes[row_idx, 1].plot(ang, cd, color=col, marker=mk, ls=ls, lw=1.8, label=lbl)
            axes[row_idx, 2].plot(ang, lod, color=col, marker=mk, ls=ls, lw=1.8, label=lbl)

        axes[row_idx, 0].set_title(f"{title}\nDownforce Coefficient ($C_L$)", fontsize=10)
        axes[row_idx, 1].set_title(f"{title}\nDrag Coefficient ($C_D$)", fontsize=10)
        axes[row_idx, 2].set_title(f"{title}\nAerodynamic Efficiency ($L/D$)", fontsize=10)

        axes[row_idx, 0].set_ylabel("$C_L$ (Downforce)")
        axes[row_idx, 1].set_ylabel("$C_D$ (Drag)")
        axes[row_idx, 2].set_ylabel("$L/D = C_L / C_D$")

        for c_idx in range(3):
            ax = axes[row_idx, c_idx]
            ax.set_xticks([0, 10, 20, 30])
            ax.grid(True, ls="--", alpha=0.45)
            ax.legend(fontsize=8)
            if row_idx == 1:
                ax.set_xlabel("Flap Angle [deg]")

    fig.suptitle("Wing Aerodynamic Performance vs. Flap Angle & Speed", fontsize=13, fontweight="bold")
    fig.tight_layout()
    fig.savefig(FIG_DIR / "aero_polars_vs_angle.png", dpi=180)
    plt.close(fig)


def active_aero_controller(speed_ms: float, steer_deg: float, is_braking: bool = False, prev_flap_deg: float = 30.0) -> tuple[float, str]:
    """Rule-based Active Aero Controller:
    Speed >= 55 m/s (198 km/h) AND |steering| <= 5.0 deg AND not braking -> Straight Mode (0 deg)
    Otherwise -> Corner Mode (30 deg). Includes 3 m/s hysteresis band.
    """
    v_straight = 55.0
    v_corner_drop = 52.0
    steer_thresh = 5.0

    if is_braking or abs(steer_deg) > steer_thresh:
        return 30.0, "Corner Mode"
    if prev_flap_deg == 0.0:
        return (0.0, "Straight Mode") if speed_ms >= v_corner_drop else (30.0, "Corner Mode")
    return (0.0, "Straight Mode") if speed_ms >= v_straight else (30.0, "Corner Mode")


def plot_controller_map() -> None:
    speeds = np.linspace(20.0, 100.0, 240)
    steers = np.linspace(-15.0, 15.0, 240)
    sg, stg = np.meshgrid(speeds, steers)
    mode_grid = np.zeros_like(sg)
    for i in range(sg.shape[0]):
        for j in range(sg.shape[1]):
            ang, _ = active_aero_controller(float(sg[i, j]), float(stg[i, j]), False, 30.0)
            mode_grid[i, j] = 1.0 if ang == 0.0 else 0.0

    fig, ax = plt.subplots(figsize=(8.8, 4.8), dpi=170)
    ax.contourf(sg * 3.6, stg, mode_grid, levels=[-0.5, 0.5, 1.5], colors=["#f4cccc", "#d9ead3"])
    ax.axvline(55.0 * 3.6, color="#2e7d32", lw=2.0, ls="-", label="Activation Threshold (V = 55 m/s = 198 km/h)")
    ax.axvline(52.0 * 3.6, color="#2e7d32", lw=1.4, ls="--", label="Hysteresis Deactivation (V = 52 m/s = 187 km/h)")
    ax.axhline(5.0, color="#c62828", lw=1.8, ls="-.", label="Steering Limit (|δ| = 5.0°)")
    ax.axhline(-5.0, color="#c62828", lw=1.8, ls="-.")

    ax.text(280, 0.0, "STRAIGHT MODE\nFlap = 0° (Low Drag)", ha="center", va="center", fontsize=11, fontweight="bold", color="#1b5e20")
    ax.text(125, 0.0, "CORNER MODE\nFlap = 30°\n(High Downforce)", ha="center", va="center", fontsize=10.5, fontweight="bold", color="#b71c1c")
    ax.text(280, 10.5, "CORNER MODE (High Steering Input)", ha="center", va="center", fontsize=9.5, fontweight="bold", color="#b71c1c")
    ax.text(280, -10.5, "CORNER MODE (High Steering Input)", ha="center", va="center", fontsize=9.5, fontweight="bold", color="#b71c1c")

    ax.set_xlabel("Vehicle Speed [km/h]")
    ax.set_ylabel("Steering Angle [deg]")
    ax.set_title("Active Aerodynamics Controller Operating Map (Not Braking)", fontsize=11.5, fontweight="bold")
    legend_handles = [
        Patch(facecolor="#d9ead3", edgecolor="#2e7d32", label="Straight Mode (0° Flap)"),
        Patch(facecolor="#f4cccc", edgecolor="#c62828", label="Corner / Braking Mode (30° Flap)"),
    ]
    ax.legend(handles=legend_handles + ax.get_legend_handles_labels()[0][:3], loc="lower left", fontsize=8)
    ax.grid(True, ls=":", alpha=0.5)
    fig.tight_layout()
    fig.savefig(FIG_DIR / "active_aero_controller_map.png", dpi=180)
    plt.close(fig)


def run_lap_simulation(lookup: dict) -> dict:
    # Vehicle & Track Parameters (matches matlab/lap_time_comparison.m)
    m = 798.0
    g = 9.81
    rho = 1.225
    p_max = 735000.0
    mu_x = 1.65
    mu_y = 1.80
    a_fw = 0.90
    a_rw = 0.4725
    cla_floor = 1.85
    cda_body = 0.68
    wheelbase = 3.6
    steer_ratio = 12.0  # F1 steering wheel to front-wheel angle ratio (~12:1)

    segments = [
        (950.0, np.inf),
        (180.0, 45.0),
        (420.0, np.inf),
        (260.0, 110.0),
        (220.0, 95.0),
        (780.0, np.inf),
        (310.0, 160.0),
        (190.0, 55.0),
        (640.0, np.inf),
        (240.0, 75.0),
        (210.0, 65.0),
        (880.0, np.inf),
        (260.0, 85.0),
        (260.0, 130.0),
    ]
    ds = 5.0
    r_list = []
    for length, radius in segments:
        n_step = int(round(length / ds))
        r_list.extend([radius] * n_step)
    r_track = np.array(r_list)
    n = len(r_track)
    x_track = np.arange(n) * ds

    configs = [
        ("Fixed High-Downforce (30°)", "fixed_hd"),
        ("Fixed Low-Drag (0°)", "fixed_ld"),
        ("Active Aero (0° / 30°)", "active"),
    ]

    sim_out = {}
    for label, key in configs:
        v_lim = np.zeros(n)
        flap_corner = np.zeros(n)
        for i in range(n):
            if np.isinf(r_track[i]):
                v_lim[i] = 115.0
                flap_t = 0.0 if key != "fixed_hd" else 30.0
            else:
                # Steering wheel angle = steer_ratio * Ackermann front-wheel angle
                steer_deg = steer_ratio * np.rad2deg(np.arctan(wheelbase / r_track[i]))
                if key == "fixed_hd":
                    flap_t = 30.0
                elif key == "fixed_ld":
                    flap_t = 0.0
                else:
                    flap_t, _ = active_aero_controller(70.0, float(steer_deg), False, 30.0)
                cla = cla_floor + a_fw * float(lookup["front_wing"]["Cl"](flap_t)) + a_rw * float(lookup["rear_wing"]["Cl"](flap_t))
                denom = (m / r_track[i]) - 0.5 * rho * mu_y * cla
                v_lim[i] = 115.0 if denom <= 0.1 else min(115.0, np.sqrt((mu_y * m * g) / denom))
            flap_corner[i] = flap_t

        # Periodic 2-lap pass so start/finish speed is converged
        v_prof = v_lim.copy()
        flap_trace = flap_corner.copy()
        for _ in range(3):
            # Forward acceleration pass
            v_fwd = np.zeros(n)
            v_fwd[0] = v_prof[-1]
            prev_flap = 30.0
            for i in range(n - 1):
                v = max(v_fwd[i], 10.0)
                steer_deg = 0.0 if np.isinf(r_track[i]) else steer_ratio * np.rad2deg(np.arctan(wheelbase / r_track[i]))
                if key == "fixed_hd":
                    flap = 30.0
                elif key == "fixed_ld":
                    flap = 0.0
                else:
                    flap, _ = active_aero_controller(float(v), float(steer_deg), False, prev_flap)
                prev_flap = flap
                flap_trace[i] = flap

                cla = cla_floor + a_fw * float(lookup["front_wing"]["Cl"](flap)) + a_rw * float(lookup["rear_wing"]["Cl"](flap))
                cda = cda_body + a_fw * float(lookup["front_wing"]["Cd"](flap)) + a_rw * float(lookup["rear_wing"]["Cd"](flap))
                f_df = 0.5 * rho * v**2 * cla
                f_dr = 0.5 * rho * v**2 * cda
                f_drive = min(p_max / v, mu_x * (m * g + f_df))
                a_net = (f_drive - f_dr) / m
                v_next = np.sqrt(max(0.0, v**2 + 2.0 * a_net * ds))
                v_fwd[i + 1] = min(v_next, v_lim[i + 1])

            # Backward braking pass (with wrap-around from final corner to Turn 1)
            v_prof = v_fwd.copy()
            for i in range(n - 1, 0, -1):
                v = v_prof[i]
                flap_b = 0.0 if key == "fixed_ld" else 30.0
                cla = cla_floor + a_fw * float(lookup["front_wing"]["Cl"](flap_b)) + a_rw * float(lookup["rear_wing"]["Cl"](flap_b))
                cda = cda_body + a_fw * float(lookup["front_wing"]["Cd"](flap_b)) + a_rw * float(lookup["rear_wing"]["Cd"](flap_b))
                f_df = 0.5 * rho * v**2 * cla
                f_dr = 0.5 * rho * v**2 * cda
                a_brake = (mu_x * (m * g + f_df) + f_dr) / m
                v_prev_max = np.sqrt(v**2 + 2.0 * a_brake * ds)
                if v_prev_max < v_prof[i - 1]:
                    v_prof[i - 1] = v_prev_max
                    if key == "active":
                        flap_trace[i - 1] = 30.0

        # Compute time, downforce, drag traces
        v_avg = 0.5 * (v_prof[:-1] + v_prof[1:])
        lap_time_s = float(np.sum(ds / v_avg))
        df_trace = np.zeros(n)
        dr_trace = np.zeros(n)
        for i in range(n):
            fl = flap_trace[i]
            cla = cla_floor + a_fw * float(lookup["front_wing"]["Cl"](fl)) + a_rw * float(lookup["rear_wing"]["Cl"](fl))
            cda = cda_body + a_fw * float(lookup["front_wing"]["Cd"](fl)) + a_rw * float(lookup["rear_wing"]["Cd"](fl))
            df_trace[i] = 0.5 * rho * v_prof[i]**2 * cla
            dr_trace[i] = 0.5 * rho * v_prof[i]**2 * cda

        straight_mask = np.isinf(r_track)
        corner_mask = ~straight_mask
        sim_out[key] = {
            "label": label,
            "x_track": x_track,
            "v_kmh": v_prof * 3.6,
            "flap": flap_trace,
            "downforce_N": df_trace,
            "drag_N": dr_trace,
            "lap_time_s": round(lap_time_s, 3),
            "top_speed_kmh": round(float(np.max(v_prof) * 3.6), 2),
            "avg_speed_kmh": round(float((x_track[-1] / lap_time_s) * 3.6), 2),
            "avg_corner_speed_kmh": round(float(np.mean(v_prof[corner_mask]) * 3.6), 2),
            "peak_downforce_N": round(float(np.max(df_trace)), 1),
            "peak_drag_N": round(float(np.max(dr_trace)), 1),
            "straight_mode_pct": round(float(100.0 * np.mean(flap_trace == 0.0)), 1),
        }

    # Export CSV summary
    csv_path = RESULTS_DIR / "lap_comparison.csv"
    summary_rows = []
    t_hd = sim_out["fixed_hd"]["lap_time_s"]
    for key in ("fixed_hd", "fixed_ld", "active"):
        d = sim_out[key]
        summary_rows.append({
            "configuration": d["label"],
            "lap_time_s": d["lap_time_s"],
            "delta_vs_fixed_hd_s": round(d["lap_time_s"] - t_hd, 3),
            "top_speed_kmh": d["top_speed_kmh"],
            "avg_speed_kmh": d["avg_speed_kmh"],
            "avg_corner_speed_kmh": d["avg_corner_speed_kmh"],
            "peak_downforce_N": d["peak_downforce_N"],
            "peak_drag_N": d["peak_drag_N"],
            "straight_mode_pct": d["straight_mode_pct"],
        })

    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(summary_rows[0].keys()))
        writer.writeheader()
        writer.writerows(summary_rows)

    with open(RESULTS_DIR / "lap_telemetry_summary.json", "w", encoding="utf-8") as f:
        json.dump(summary_rows, f, indent=2)

    # Plot lap telemetry comparison
    fig, axes = plt.subplots(3, 1, figsize=(13, 9.5), dpi=170, sharex=True)
    styles = {
        "fixed_hd": ("#d62728", "--", 1.7),
        "fixed_ld": ("#1f77b4", ":", 1.8),
        "active": ("#2ca02c", "-", 2.2),
    }

    for key in ("fixed_hd", "fixed_ld", "active"):
        d = sim_out[key]
        col, ls, lw = styles[key]
        lbl = f"{d['label']}  |  {d['lap_time_s']:.2f} s (Vmax {d['top_speed_kmh']:.1f} km/h)"
        axes[0].plot(d["x_track"], d["v_kmh"], color=col, ls=ls, lw=lw, label=lbl)
        axes[1].plot(d["x_track"], d["downforce_N"] / 1000.0, color=col, ls=ls, lw=lw, label=d["label"])

    axes[0].set_ylabel("Speed [km/h]")
    axes[0].set_title("5.8 km Circuit Lap Simulation — Speed Trace Comparison", fontsize=11, fontweight="bold")
    axes[0].grid(True, ls="--", alpha=0.45)
    axes[0].legend(loc="lower right", fontsize=8.5)

    axes[1].set_ylabel("Total Downforce [kN]")
    axes[1].set_title("Total Car Downforce Along Lap (Chassis + Active Front/Rear Wings)", fontsize=11, fontweight="bold")
    axes[1].grid(True, ls="--", alpha=0.45)
    axes[1].legend(loc="upper right", fontsize=8.5)

    ax_f = axes[2]
    d_act = sim_out["active"]
    ax_f.step(d_act["x_track"], d_act["flap"], where="post", color="#111111", lw=1.8, label="Active Flap Angle [deg]")
    ax_f.fill_between(d_act["x_track"], 0, d_act["flap"], step="post", color="#ff9800", alpha=0.25)
    ax_f.set_ylabel("Flap Angle [deg]")
    ax_f.set_xlabel("Track Distance [m]")
    ax_f.set_ylim(-3, 35)
    ax_f.set_yticks([0, 10, 20, 30])
    ax_f.set_title("Active Aero Controller State (0° = Straight Mode, 30° = Corner & Braking Mode)", fontsize=11, fontweight="bold")
    ax_f.grid(True, ls="--", alpha=0.45)

    fig.tight_layout()
    fig.savefig(FIG_DIR / "lap_time_comparison.png", dpi=180)
    plt.close(fig)
    return sim_out


def main() -> None:
    rows = load_aero_table(RESULTS_DIR / "aero_table.csv")
    lookup = build_lookup_tables(rows, ref_speed=80.0)
    plot_aero_polars(rows)
    plot_controller_map()
    sim_out = run_lap_simulation(lookup)

    print("=== Lap Time Comparison Summary (5.8 km Circuit) ===")
    for key in ("fixed_hd", "fixed_ld", "active"):
        d = sim_out[key]
        print(
            f"{d['label']:28s} | Lap: {d['lap_time_s']:6.3f} s | "
            f"Top Speed: {d['top_speed_kmh']:6.2f} km/h | "
            f"Avg Corner: {d['avg_corner_speed_kmh']:6.2f} km/h"
        )


if __name__ == "__main__":
    main()
