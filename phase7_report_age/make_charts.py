"""Generate all Phase 7 main charts (Charts 1-4) and extra-check figures (A-D).

All figures are saved under results/phase7/ at 120-130 DPI (well under 5 MB).
"""

from __future__ import annotations

import json
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from phase7_report_age.data_loaders import I24_GRID_CACHE, load_i24_grid_cache

RES_DIR = REPO_ROOT / "results" / "phase7"

COLORS = {
    "as_is": "#d62728",
    "shifted": "#1f77b4",
    "usual": "#2ca02c",
    "own_speed": "#ff7f0e",
    "shifted_oracle": "#555555",
}
LABELS = {
    "as_is": "As is (report at spot)",
    "shifted": "Shifted 20 km/h (causal)",
    "usual": "Usual speed (past 15 min)",
    "own_speed": "Own current speed",
    "shifted_oracle": "Shifted oracle (upper limit)",
}


def make_chart1_main(i24_json: dict, out_path: Path) -> None:
    rows = i24_json["distances"]["500m"]
    ages = [r["age_s"] for r in rows]

    fig, ax = plt.subplots(figsize=(8.6, 5.2), dpi=130)
    for m in ("as_is", "shifted", "usual", "own_speed"):
        y = [r["stats"]["methods"][m]["mae_kmh"] for r in rows]
        lo = [r["stats"]["methods"][m]["ci95_low"] for r in rows]
        hi = [r["stats"]["methods"][m]["ci95_high"] for r in rows]
        ax.plot(ages, y, marker="o", lw=2.2, color=COLORS[m], label=LABELS[m])
        ax.fill_between(ages, lo, hi, color=COLORS[m], alpha=0.14)

    # Separate oracle upper-limit line (dashed gray)
    yo = [r["oracle_upper_limit"]["methods"]["shifted_oracle"]["mae_kmh"] for r in rows]
    ax.plot(ages, yo, marker="^", lw=1.6, ls="--", color=COLORS["shifted_oracle"], label=LABELS["shifted_oracle"])

    ax.set_xlabel("Report age (seconds)")
    ax.set_ylabel("Mean absolute error predicting speed 500 m ahead (km/h)")
    ax.set_title("Chart 1: I-24 Nov 29 — Speed Prediction Error vs Report Age (500 m ahead, 95% block CI)")
    ax.set_xticks(ages)
    ax.grid(True, alpha=0.25)
    ax.legend(frameon=False, fontsize=9, loc="best")
    fig.tight_layout()
    fig.savefig(out_path, bbox_inches="tight")
    plt.close(fig)


def make_chart2_three_cities(i24_json: dict, us_json: dict, i80_json: dict, out_path: Path) -> None:
    panels = [
        ("Nashville I-24 (500 m, dev)", i24_json["distances"]["500m"]),
        ("LA US-101 (200 m, check)", us_json["distances"]["200m"]),
        ("Bay Area I-80 (200 m, BLIND)", i80_json["distances"]["200m"]),
    ]
    fig, axes = plt.subplots(1, 3, figsize=(14.2, 4.6), dpi=130, sharey=True)
    for ax, (title, rows) in zip(axes, panels):
        valid_rows = [r for r in rows if r["stats"]["n_queries"] > 0]
        if not valid_rows:
            ax.set_title(title)
            continue
        ages = [r["age_s"] for r in valid_rows]
        for m in ("as_is", "shifted", "usual", "own_speed"):
            y = [r["stats"]["methods"][m]["mae_kmh"] for r in valid_rows]
            lo = [r["stats"]["methods"][m]["ci95_low"] for r in valid_rows]
            hi = [r["stats"]["methods"][m]["ci95_high"] for r in valid_rows]
            ax.plot(ages, y, marker="o", lw=2.0, color=COLORS[m], label=LABELS[m])
            ax.fill_between(ages, lo, hi, color=COLORS[m], alpha=0.14)
        ax.set_title(title, fontsize=10.5)
        ax.set_xlabel("Testable report age (s)")
        ax.grid(True, alpha=0.25)
    axes[0].set_ylabel("Mean absolute error (km/h)")
    axes[0].legend(frameon=False, fontsize=8, loc="upper left")
    fig.suptitle("Chart 2: Nashville, Los Angeles, and Bay Area (Shared Testable Ages; Short Roads Drop Old Reports)", fontsize=11.5, fontweight="bold")
    fig.tight_layout()
    fig.savefig(out_path, bbox_inches="tight")
    plt.close(fig)


def make_chart3_altamont(alt_json: dict, out_path: Path) -> None:
    w1 = alt_json["primary_week"]
    fig, axes = plt.subplots(2, 1, figsize=(11.8, 6.0), dpi=130, sharex=False)
    for ax, dr, title in zip(axes, ("W", "E"), ("Westbound (Morning commute to Bay Area)", "Eastbound (Evening return to Mountain House/Tracy)")):
        sts = [s for s in w1["stations"] if s["dir"] == dr]
        sts.sort(key=lambda s: (s["fwy"], s["abs_pm"]))
        x = np.arange(len(sts))
        obs = [s["mean_pct_observed"] for s in sts]
        colors = ["#1b9e77" if v >= 80 else ("#f0ad4e" if v >= 50 else "#d62728") for v in obs]
        ax.bar(x, obs, color=colors, width=0.85, edgecolor="none")
        ax.axhline(50, color="#444444", ls="--", lw=1.0, label="50% threshold")
        ax.axhline(80, color="#1b9e77", ls=":", lw=1.0, label="80% live-station rule")
        # Mark boundary between I-205 and I-580
        f205_n = sum(1 for s in sts if s["fwy"] == 205)
        if 0 < f205_n < len(sts):
            ax.axvline(f205_n - 0.5, color="#111111", lw=1.4, ls="-")
            ax.text(f205_n / 2.0, 104, "I-205 (D10)", ha="center", fontsize=8.5, fontweight="bold")
            ax.text((f205_n + len(sts)) / 2.0, 104, "I-580 (D10 + D4 Altamont)", ha="center", fontsize=8.5, fontweight="bold")
        ax.set_ylim(0, 114)
        ax.set_ylabel("% observed")
        ax.set_title(f"{title} — mean {w1['by_direction'][dr]['mean_pct_observed_all']:.1f}% observed", fontsize=10.5)
        ax.grid(axis="y", alpha=0.25)
    axes[-1].set_xlabel("Mainline PeMS stations sorted by postmile (I-205 then I-580)")
    axes[0].legend(frameon=False, fontsize=8, loc="lower right")
    fig.suptitle("Chart 3: Altamont Pass Commute — Which Stations Are Actually Measured (Mon Dec 7 – Fri Dec 11, 2026)", fontsize=11.5, fontweight="bold")
    fig.tight_layout()
    fig.savefig(out_path, bbox_inches="tight")
    plt.close(fig)


def make_chart4_real_vs_3min(out_path: Path) -> None:
    cache = load_i24_grid_cache(I24_GRID_CACHE)
    g = cache["grids"]["5s_20m"][2]  # Lane 3 (classic wave lane)
    arr = g.speed_mps * 3.6
    # Show congested window 06:30 to 09:00 CST = [1800, 10800] s (t_s=0 is 06:00 CST)
    i0 = int(round((1800.0 - g.t_min_s) / g.dt_s))
    i1 = int(round((10800.0 - g.t_min_s) / g.dt_s))
    # Row k covers [k*dt_s, (k+1)*dt_s): shift by finished bin at or before t - 180 s
    shift_rows = int(np.floor(180.0 / g.dt_s + 1e-9)) + 1
    real_win = arr[i0:i1]
    old_win = arr[max(0, i0 - shift_rows) : max(0, i1 - shift_rows)]
    # Time axis in hours past midnight (CST)
    t_hr0 = 6.5
    t_hr1 = 9.0
    extent = [t_hr0, t_hr1, g.x_min_m / 1000.0, g.x_max_m / 1000.0]

    cmap = plt.get_cmap("turbo_r").copy()
    cmap.set_bad("#cccccc")

    fig, axes = plt.subplots(1, 2, figsize=(13.2, 4.9), dpi=120, sharey=True)
    fig.subplots_adjust(left=0.06, right=0.90, top=0.83, bottom=0.14, wspace=0.07)
    im = None
    for ax, data, title in [
        (axes[0], real_win, "Real I-24 Lane 3 speed (truth)"),
        (axes[1], old_win, "Same moment using a 3-minute-old report (as is)"),
    ]:
        im = ax.imshow(data.T, origin="lower", aspect="auto", extent=extent, vmin=0, vmax=110, cmap=cmap, interpolation="nearest")
        ax.set_title(title, fontsize=10.5)
        ax.set_xlabel("Nashville time, Nov 29, 2022 (hour, CST)")
    axes[0].set_ylabel("Westbound travel distance (km)")
    cax = fig.add_axes([0.915, 0.14, 0.016, 0.69])
    cbar = fig.colorbar(im, cax=cax)
    cbar.set_label("Speed (km/h); gray = missing / Pole 25 gap")
    fig.suptitle("Chart 4: Real Road vs What a 3-Minute-Old Report Shows (I-24 WB Lane 3)", fontsize=11.8, fontweight="bold", y=0.96)
    fig.savefig(out_path, bbox_inches="tight")
    plt.close(fig)


def make_extra_figures(extra: dict, sparse: dict | None, alt: dict) -> None:
    # Figure A: Sanity checks (A1-A4)
    sa = extra["section_a"]
    labels = ["A1 Moving\nwave", "A2 No moving\njam", "A3 Wrong\ndirection", "A4 Shuffled\ntimes"]
    keys = ["A1_moving_wave", "A2_stationary", "A3_wrong_direction", "A4_shuffled_times"]
    asis = [sa[k]["as_is_mae"] for k in keys]
    shft = [sa[k]["shifted_mae"] for k in keys]
    x = np.arange(len(labels))
    fig, ax = plt.subplots(figsize=(7.6, 4.4), dpi=120)
    ax.bar(x - 0.18, asis, 0.35, color=COLORS["as_is"], label="As is")
    ax.bar(x + 0.18, shft, 0.35, color=COLORS["shifted"], label="Shifted (20 km/h)")
    ax.set_xticks(x)
    ax.set_xticklabels(labels)
    ax.set_ylabel("MAE (km/h)")
    ax.set_title("Extra Check A: Sanity Tests — Does the Code Behave as Math Predicts?")
    ax.grid(axis="y", alpha=0.25)
    ax.legend(frameon=False)
    fig.tight_layout()
    fig.savefig(RES_DIR / "extra_a_sanity.png", bbox_inches="tight")
    plt.close(fig)

    # Figure B: Jam speed sweep (B6) + by situation (B8)
    b6 = extra["section_b"]["B6_jam_speed_sweep"]
    cs = [12, 14, 16, 18, 20, 22, 24, 28]
    y_sh = [b6[f"{c}_kmh"]["shifted_mae"] for c in cs]
    y_as = [b6[f"{c}_kmh"]["as_is_mae"] for c in cs]
    y_us = [b6[f"{c}_kmh"]["usual_mae"] for c in cs]
    fig, axes = plt.subplots(1, 2, figsize=(11.8, 4.5), dpi=120)
    axes[0].plot(cs, y_sh, marker="o", lw=2.0, color=COLORS["shifted"], label="Shifted (causal)")
    axes[0].plot(cs, y_as, ls="--", lw=1.6, color=COLORS["as_is"], label="As is")
    axes[0].plot(cs, y_us, ls=":", lw=1.6, color=COLORS["usual"], label="Usual 15-min")
    axes[0].set_xlabel("Assumed backward jam speed (km/h)")
    axes[0].set_ylabel("MAE at 500 m, age 180 s (km/h)")
    axes[0].set_title("B6: Sensitivity to Jam Speed")
    axes[0].grid(True, alpha=0.25)
    axes[0].legend(frameon=False, fontsize=8.5)

    sit = extra["section_b"]["B8_by_situation"]
    skeys = ["free_flow", "entering_jam", "inside_jam", "leaving_jam"]
    slabs = ["Free\nflow", "Entering\njam", "Inside\njam", "Leaving\njam"]
    xs = np.arange(4)
    axes[1].bar(xs - 0.2, [sit[k]["as_is_mae"] for k in skeys], 0.2, color=COLORS["as_is"], label="As is")
    axes[1].bar(xs, [sit[k]["shifted_mae"] for k in skeys], 0.2, color=COLORS["shifted"], label="Shifted")
    axes[1].bar(xs + 0.2, [sit[k]["usual_mae"] for k in skeys], 0.2, color=COLORS["usual"], label="Usual")
    axes[1].set_xticks(xs)
    axes[1].set_xticklabels(slabs)
    axes[1].set_ylabel("MAE (km/h)")
    axes[1].set_title("B8: Error by Driving Situation (age 180 s)")
    axes[1].grid(axis="y", alpha=0.25)
    axes[1].legend(frameon=False, fontsize=8.5)
    fig.suptitle("Extra Check B: Robustness on I-24 Nov 29 (500 m, age 180 s)", fontweight="bold")
    fig.tight_layout()
    fig.savefig(RES_DIR / "extra_b_robustness.png", bbox_inches="tight")
    plt.close(fig)

    # Figure C: Realism (C12/C13 + C15 sparse heatmap if available)
    n_p = 3 if sparse else 2
    fig, axes = plt.subplots(1, n_p, figsize=(4.6 * n_p + 1.0, 4.3), dpi=120)
    c12 = extra["section_c"]["C12_update_interval"]
    dts = [10, 30, 60, 120]
    axes[0].plot(dts, [c12[f"dt_{d}s"]["as_is_mae"] for d in dts], marker="o", color=COLORS["as_is"], label="As is")
    axes[0].plot(dts, [c12[f"dt_{d}s"]["shifted_mae"] for d in dts], marker="o", color=COLORS["shifted"], label="Shifted")
    axes[0].set_xlabel("Update interval (s)")
    axes[0].set_ylabel("MAE at 500 m, age 180 s (km/h)")
    axes[0].set_title("C12: Report Update Cadence")
    axes[0].grid(True, alpha=0.25)
    axes[0].legend(frameon=False, fontsize=8.5)

    c13 = extra["section_c"]["C13_spatial_averaging"]
    dxs = [100, 200, 400, 800]
    axes[1].plot(dxs, [c13[f"dx_{d}m"]["as_is_mae"] for d in dxs], marker="o", color=COLORS["as_is"], label="As is")
    axes[1].plot(dxs, [c13[f"dx_{d}m"]["shifted_mae"] for d in dxs], marker="o", color=COLORS["shifted"], label="Shifted")
    axes[1].set_xlabel("Spatial averaging chunk (m)")
    axes[1].set_title("C13: Spatial Averaging")
    axes[1].grid(True, alpha=0.25)
    if sparse:
        sp = sparse["summary"]
        fracs = [f"{int(round(f*100))}pct" for f in sparse["fracs"]]
        ages = [f"{a}s" for a in sparse["ages_s"]]
        mat = np.array([[sp[fk][ak]["shifted_mean"] - sp[fk][ak]["as_is_mean"] for ak in ages] for fk in fracs], dtype=float)
        im = axes[2].imshow(mat, aspect="auto", cmap="RdBu", vmin=-4, vmax=4)
        axes[2].set_xticks(range(len(ages)))
        axes[2].set_xticklabels(ages, fontsize=8)
        axes[2].set_yticks(range(len(fracs)))
        axes[2].set_yticklabels([f.replace("pct", "%") for f in fracs])
        axes[2].set_xlabel("Report age")
        axes[2].set_ylabel("Share of tracks")
        axes[2].set_title("C15: Shifted − As-is MAE (km/h)")
        fig.colorbar(im, ax=axes[2], fraction=0.045, pad=0.03)
    fig.suptitle("Extra Check C: Real-Life Report Constraints (I-24 Nov 29, 500 m)", fontweight="bold")
    fig.tight_layout()
    fig.savefig(RES_DIR / "extra_c_realism.png", bbox_inches="tight")
    plt.close(fig)

    # Figure D: Altamont thresholds + multi-week comparison
    periods = ["primary_week", "second_week_extra_d19", "weekend_extra_d19"]
    plabs = ["Week 1\n(Dec 7–11)", "Week 2\n(Dec 14–18)", "Weekend\n(Dec 5–6)"]
    xp = np.arange(3)
    fig, axes = plt.subplots(1, 2, figsize=(10.5, 4.2), dpi=120)
    for ax, dr, dlab in zip(axes, ("W", "E"), ("Westbound", "Eastbound")):
        for off, thr, col in [(-0.22, "50", "#1b9e77"), (0.0, "75", "#1f77b4"), (0.22, "100", "#7570b3")]:
            vals = [alt[p]["by_direction"][dr]["by_threshold"][thr]["live_station_share_pct"] for p in periods]
            ax.bar(xp + off, vals, 0.21, color=col, label=f"≥{thr}% obs")
        ax.set_xticks(xp)
        ax.set_xticklabels(plabs)
        ax.set_ylim(0, 100)
        ax.set_ylabel("Live station share (%)")
        ax.set_title(f"D18/D19: Altamont {dlab}")
        ax.grid(axis="y", alpha=0.25)
    axes[0].legend(frameon=False, fontsize=8.5)
    fig.suptitle("Extra Check D: Altamont Stability Across Thresholds, Weeks & Weekend", fontweight="bold")
    fig.tight_layout()
    fig.savefig(RES_DIR / "extra_d_altamont.png", bbox_inches="tight")
    plt.close(fig)


def main() -> None:
    i24 = json.loads((RES_DIR / "report_age_i24_nov29.json").read_text())
    us = json.loads((RES_DIR / "report_age_us101.json").read_text())
    i80 = json.loads((RES_DIR / "report_age_i80_blind.json").read_text())
    alt = json.loads((RES_DIR / "altamont_pems_audit.json").read_text())

    make_chart1_main(i24, RES_DIR / "chart1_error_vs_age_500m.png")
    make_chart2_three_cities(i24, us, i80, RES_DIR / "chart2_three_cities.png")
    make_chart3_altamont(alt, RES_DIR / "chart3_altamont_coverage.png")
    make_chart4_real_vs_3min(RES_DIR / "chart4_real_vs_3min.png")

    extra_p = RES_DIR / "extra_checks_abc.json"
    if extra_p.exists():
        extra = json.loads(extra_p.read_text())
        sp_p = RES_DIR / "i24_sparse_heatmap.json"
        sparse = json.loads(sp_p.read_text()) if sp_p.exists() else None
        make_extra_figures(extra, sparse, alt)
    print("Charts generated cleanly:")
    for p in sorted(RES_DIR.glob("*.png")):
        print(f"  {p.name}: {p.stat().st_size/1024:.1f} KB")


if __name__ == "__main__":
    main()
