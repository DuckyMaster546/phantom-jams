"""
Ring-road phantom jam demo  --  "Phantom Jams on the 405"
===========================================================

A weekend demo: 30 cars drive around a circular road (a "ring road").

  Scenario A  Human drivers only (Intelligent Driver Model, IDM).
              One car briefly slows down by 0.8 m/s. Because human drivers
              only look at the car in front, that tiny nudge grows into a
              stop-and-go "phantom jam" that travels BACKWARD around the ring.

  Scenario B  Same run, but at t = 240 s (jam fully formed) every car switches
              to Horn-style BILATERAL control: it looks at the gap ahead AND
              the gap behind and tries to sit in the middle. The jam melts away.

  Scenario C  Bilateral control from t = 0 with the same tiny nudge.
              The disturbance never grows.

  Comparison  Scenarios B and C are repeated with pure Horn bilateral control,
              i.e. the equilibrium-speed pull switched off (k_eq = 0), to show
              how much of the near-zero speed spread comes from that extra term.

All 30 cars are identical and there is no driver noise: every car uses the same
IDM parameters and the same bilateral gains, and the only disturbance is the
0.8 m/s nudge on car 0.

Outputs (written next to this file, in demo/outputs/):
  time_space_comparison.png   trajectories coloured by speed, A vs B
  speed_metrics.png           min/mean/max speed and speed spread over time
  metrics.txt                 the summary table that is also printed

Run from anywhere:
  python demo/ring_road_demo.py

Only numpy and matplotlib are needed.
"""

from pathlib import Path

import numpy as np
import matplotlib

matplotlib.use("Agg")  # draw to files, no window needed
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection

# ----------------------------------------------------------------------------
# 1. Parameters
# ----------------------------------------------------------------------------
N_CARS = 30            # number of cars on the ring
CAR_LENGTH = 5.0       # m, bumper to bumper length of one car
RING_LENGTH = 400.0    # m, circumference of the ring

DT = 0.05              # s, simulation time step
T_END = 600.0          # s, total simulated time
T_SWITCH = 240.0       # s, when Scenario B turns bilateral control on
RECORD_EVERY = 0.25    # s, how often we save positions/speeds for plots

PERTURB_CAR = 0        # which car gets the tiny nudge
PERTURB_DV = 0.8       # m/s, how much slower that car starts (about 2.9 km/h)

# Human drivers: Intelligent Driver Model (Treiber, Hennecke, Helbing 2000).
IDM_V0 = 120 / 3.6     # m/s, desired speed on an empty road (120 km/h)
IDM_T = 0.8            # s, desired time headway to the car in front
IDM_S0 = 1.0            # m, minimum gap when standing still
IDM_A = 0.6            # m/s^2, comfortable maximum acceleration
IDM_B = 1.5            # m/s^2, comfortable braking deceleration
IDM_DELTA = 4          # how sharply drivers ease off near the desired speed

# Horn-style bilateral control.
K_GAP = 0.3            # 1/s^2, push from (gap ahead - gap behind)
K_SPEED = 0.8          # 1/s,   damping from (v_ahead - 2 v + v_behind)
K_EQ = 0.2             # 1/s,   gentle pull toward the equilibrium speed
A_MIN, A_MAX = -4.0, 2.5   # m/s^2, physical braking / acceleration limits

HARD_BRAKE = -2.0      # m/s^2, threshold for counting a "hard braking" event
JAM_WINDOW = (350.0, T_END)   # s, steady stop-and-go window of the human run

MPS_TO_KMH = 3.6
OUT_DIR = Path(__file__).resolve().parent / "outputs"


# ----------------------------------------------------------------------------
# 2. Geometry on a ring
# ----------------------------------------------------------------------------
# Cars are numbered 0..N-1 in driving order. Car i's LEADER (the car ahead)
# is car i+1, and its FOLLOWER (the car behind) is car i-1. The numbering
# wraps around, so car N-1's leader is car 0.
LEAD = (np.arange(N_CARS) + 1) % N_CARS
FOLLOW = (np.arange(N_CARS) - 1) % N_CARS


def gaps_ahead(x):
    """Bumper-to-bumper gap (m) from each car to the car in front of it.

    (x_leader - x) mod RING_LENGTH is the centre-to-centre distance going
    forward around the ring; subtracting one car length gives the free gap.
    """
    return (x[LEAD] - x) % RING_LENGTH - CAR_LENGTH


def gaps_behind(x):
    """Bumper-to-bumper gap (m) from each car to the car behind it."""
    return (x - x[FOLLOW]) % RING_LENGTH - CAR_LENGTH


# ----------------------------------------------------------------------------
# 3. The two driving models (each returns an acceleration for every car)
# ----------------------------------------------------------------------------
def idm_acceleration(v, gap, v_lead):
    """Intelligent Driver Model: a typical human driver.

    a = a_max * [ 1 - (v / v0)^delta - (s_star / gap)^2 ]

    s_star = s0 + v*T + v*(v - v_lead) / (2*sqrt(a_max*b))
    is the gap the driver *wants*: a standstill gap s0, plus the distance
    covered in T seconds, plus an extra term when closing in on a slower car.

    The driver speeds up when the road ahead is open (gap >> s_star) and
    brakes when the gap is smaller than s_star. It only uses the car in front.
    """
    closing_speed = v - v_lead
    s_star = IDM_S0 + np.maximum(
        0.0, v * IDM_T + v * closing_speed / (2 * np.sqrt(IDM_A * IDM_B))
    )
    return IDM_A * (1 - (v / IDM_V0) ** IDM_DELTA - (s_star / gap) ** 2)


def bilateral_acceleration(v, gap_ahead, gap_behind, v_eq, k_eq=K_EQ):
    """Horn-style bilateral control: look ahead AND behind.

    a = k_gap   * (gap_ahead - gap_behind)        centre yourself
      + k_speed * (v_ahead - 2 v + v_behind)      match your neighbours
      + k_eq    * (v_eq - v)                      gentle speed anchor

    The middle term is a discrete second derivative, the same math as the
    heat equation: it spreads speed differences out instead of amplifying
    them. The last small term stops the whole ring from drifting to a
    different uniform speed (bilateral control alone keeps cars evenly
    spaced but does not care which common speed they share). It uses the
    known equilibrium speed v_eq, which pure Horn bilateral control does not
    use; pass k_eq = 0 to run pure Horn bilateral control.
    """
    a = (
        K_GAP * (gap_ahead - gap_behind)
        + K_SPEED * (v[LEAD] - 2 * v + v[FOLLOW])
        + k_eq * (v_eq - v)
    )
    return np.clip(a, A_MIN, A_MAX)


def equilibrium_speed():
    """Speed at which evenly spaced IDM drivers neither speed up nor brake.

    With equal gaps and equal speeds the IDM "wants" gap = s0 + v*T, and the
    balance gives   gap = (s0 + v*T) / sqrt(1 - (v/v0)^delta).
    We just scan speeds and pick the one that matches our even gap best.
    """
    even_gap = RING_LENGTH / N_CARS - CAR_LENGTH
    speeds = np.linspace(0.01, IDM_V0 - 0.01, 200_000)
    wanted_gap = (IDM_S0 + speeds * IDM_T) / np.sqrt(
        1 - (speeds / IDM_V0) ** IDM_DELTA
    )
    return speeds[np.argmin(np.abs(wanted_gap - even_gap))]


# ----------------------------------------------------------------------------
# 4. The simulation loop
# ----------------------------------------------------------------------------
def simulate(mode, v_eq, k_eq=K_EQ):
    """Run one scenario.

    mode = "human"     IDM the whole time
           "switch"    IDM until T_SWITCH, bilateral afterwards
           "bilateral" bilateral from the start

    k_eq is the gain of the pull toward the equilibrium speed. The default
    K_EQ = 0.2 is the modified controller used in the demo; k_eq = 0 is pure
    Horn bilateral control.
    """
    spacing = RING_LENGTH / N_CARS
    x = np.arange(N_CARS) * spacing          # evenly spaced start positions
    v = np.full(N_CARS, v_eq)                # everyone at equilibrium speed
    v[PERTURB_CAR] -= PERTURB_DV             # ...except one car, slightly slower

    n_steps = int(round(T_END / DT))
    record_stride = int(round(RECORD_EVERY / DT))
    hist = {"t": [], "x": [], "v": [], "a": []}

    min_gap = np.inf
    min_speed = np.inf
    order_ok = True

    for step in range(n_steps + 1):
        t = step * DT
        gap_ahead = gaps_ahead(x)
        gap_behind = gaps_behind(x)

        bilateral_on = mode == "bilateral" or (mode == "switch" and t >= T_SWITCH)
        if bilateral_on:
            a = bilateral_acceleration(v, gap_ahead, gap_behind, v_eq, k_eq)
        else:
            a = idm_acceleration(v, gap_ahead, v[LEAD])

        # Safety checks over the whole run.
        min_gap = min(min_gap, gap_ahead.min())
        min_speed = min(min_speed, v.min())
        # Cars keep their order if every forward gap (incl. car length) is
        # positive and sums to the ring length.
        if np.any(gap_ahead <= 0):
            order_ok = False

        if step % record_stride == 0:
            hist["t"].append(t)
            hist["x"].append(x.copy())
            hist["v"].append(v.copy())
            hist["a"].append(a.copy())

        # Semi-implicit Euler: update speed first, then move with the new speed.
        v = v + a * DT
        v = np.maximum(v, 0.0)                # cars never drive backwards
        x = (x + v * DT) % RING_LENGTH        # wrap around the ring

    result = {k: np.array(val) for k, val in hist.items()}
    result.update(min_gap=min_gap, min_speed=min_speed, order_ok=order_ok)

    assert min_gap > 0, f"collision in scenario {mode}"
    assert min_speed >= 0, f"negative speed in scenario {mode}"
    assert order_ok, f"cars overlapped in scenario {mode}"
    return result


# ----------------------------------------------------------------------------
# 5. Measurements
# ----------------------------------------------------------------------------
def window_mask(t, start, end):
    return (t >= start - 1e-9) & (t <= end + 1e-9)


def speed_stats(run, start, end):
    """min / max / mean / std of speed (km/h) over all cars and times in a window."""
    m = window_mask(run["t"], start, end)
    v = run["v"][m] * MPS_TO_KMH
    return dict(min=v.min(), max=v.max(), mean=v.mean(), std=v.std())


def hard_braking_events(run, start, end):
    """Count hard-braking events: a car's acceleration crossing below -2 m/s^2.

    One long brake counts once, not once per time step.
    """
    m = window_mask(run["t"], start, end)
    hard = run["a"][m] < HARD_BRAKE
    starts = hard[0].sum() + (hard[1:] & ~hard[:-1]).sum()
    return int(starts)


def jam_position(x_row, v_row):
    """Where the slowest traffic is, as one position on the ring (m).

    Each car gets a weight = how much slower it is than the fastest car.
    Positions on a circle are averaged as angles, so the wrap at 0/400 m
    does not cause problems.
    """
    w = v_row.max() - v_row
    angles = 2 * np.pi * x_row / RING_LENGTH
    mean_angle = np.arctan2(np.sum(w * np.sin(angles)), np.sum(w * np.cos(angles)))
    return (mean_angle % (2 * np.pi)) * RING_LENGTH / (2 * np.pi)


def wave_speed(run, start, end):
    """Fit a straight line to the jam's position vs time.

    Returns the slope in km/h. Negative = the jam moves backward (upstream).
    """
    m = window_mask(run["t"], start, end)
    t = run["t"][m]
    pos = np.array([jam_position(x, v) for x, v in zip(run["x"][m], run["v"][m])])
    # Undo the wrap-around so the jam position is a continuous line.
    unwrapped = np.unwrap(pos / RING_LENGTH * 2 * np.pi) * RING_LENGTH / (2 * np.pi)
    slope, _ = np.polyfit(t, unwrapped, 1)   # m/s
    return slope * MPS_TO_KMH


def settle_time(run, threshold_kmh=1.0):
    """Seconds after T_SWITCH until the speed spread stays below threshold."""
    t = run["t"]
    std = run["v"].std(axis=1) * MPS_TO_KMH
    after = np.where(t >= T_SWITCH)[0]
    for k in after:
        if np.all(std[k:] < threshold_kmh):
            return t[k] - T_SWITCH
    return None


# ----------------------------------------------------------------------------
# 6. Plots
# ----------------------------------------------------------------------------
def draw_time_space(ax, run, title, switch=None):
    """Time-space diagram: time on x, position on ring on y, colour = speed."""
    t = run["t"]
    speed = run["v"] * MPS_TO_KMH
    norm = plt.Normalize(0, 50)
    for car in range(N_CARS):
        x = run["x"][:, car].copy()
        # When a car crosses the end of the ring (400 -> 0), break the line
        # so matplotlib does not draw a streak across the whole plot.
        crossed = np.where(np.diff(x) < -RING_LENGTH / 2)[0]
        x[crossed] = np.nan
        pts = np.column_stack([t, x]).reshape(-1, 1, 2)
        segments = np.concatenate([pts[:-1], pts[1:]], axis=1)
        lc = LineCollection(segments, cmap="RdYlGn", norm=norm, linewidth=1.6)
        lc.set_array(speed[:-1, car])
        ax.add_collection(lc)
    if switch is not None:
        ax.axvline(switch, color="black", linestyle="--", linewidth=1.2)
        ax.text(switch + 8, RING_LENGTH * 0.96, f"bilateral control ON\n(t = {switch:.0f} s)",
                va="top", ha="left", fontsize=9,
                bbox=dict(facecolor="white", edgecolor="none", alpha=0.8))
    ax.set_xlim(0, T_END)
    ax.set_ylim(0, RING_LENGTH)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Position along ring (m)")
    ax.set_title(title, fontsize=11)
    return lc


def plot_time_space(human, switch):
    fig, axes = plt.subplots(1, 2, figsize=(14, 6), sharey=True)
    draw_time_space(axes[0], human,
                    "A. Human drivers (IDM): a tiny nudge grows into\nbackward-moving stop-and-go waves")
    lc = draw_time_space(axes[1], switch,
                         "B. Humans until the jam forms, then bilateral control:\nthe jam melts back into smooth flow",
                         switch=T_SWITCH)
    axes[1].set_ylabel("")
    cbar = fig.colorbar(lc, ax=axes, pad=0.02, fraction=0.04)
    cbar.set_label("Speed (km/h)   red = stopped, green = flowing")
    fig.suptitle(f"Ring road: {N_CARS} cars on a {RING_LENGTH:.0f} m loop. "
                 "Cars move upward; jam waves slope downward (upstream).", fontsize=12)
    path = OUT_DIR / "time_space_comparison.png"
    fig.savefig(path, dpi=200, bbox_inches="tight")
    plt.close(fig)
    return path


def plot_speed_metrics(human, switch):
    fig, (top, bot) = plt.subplots(2, 1, figsize=(11, 8), sharex=True)
    runs = [(human, "Human drivers", "tab:red"),
            (switch, "Switch to bilateral", "tab:blue")]
    for run, label, colour in runs:
        t = run["t"]
        v = run["v"] * MPS_TO_KMH
        top.plot(t, v.mean(axis=1), color=colour, label=f"{label}: mean")
        top.plot(t, v.min(axis=1), color=colour, linestyle=":", label=f"{label}: min")
        top.plot(t, v.max(axis=1), color=colour, linestyle="--", label=f"{label}: max")
        bot.plot(t, v.std(axis=1), color=colour, linewidth=2, label=label)
    for ax in (top, bot):
        ax.axvline(T_SWITCH, color="black", linestyle="--", linewidth=1)
        ax.grid(alpha=0.3)
    top.text(T_SWITCH + 6, 6.0, f"bilateral ON at {T_SWITCH:.0f} s", fontsize=9,
             bbox=dict(facecolor="white", edgecolor="none", alpha=0.85))
    top.set_ylabel("Speed (km/h)")
    top.set_title("Min / mean / max speed across the 30 cars")
    top.legend(ncol=2, fontsize=8, loc="center right")
    bot.axhline(1.0, color="gray", linestyle=":", linewidth=1)
    bot.text(5, 1.3, "1 km/h", color="gray", fontsize=8)
    bot.set_ylabel("Speed std. dev. across cars (km/h)")
    bot.set_xlabel("Time (s)")
    bot.set_title("Speed spread: grows into a jam for humans, collapses after bilateral control turns on")
    bot.legend(fontsize=9)
    fig.tight_layout()
    path = OUT_DIR / "speed_metrics.png"
    fig.savefig(path, dpi=200)
    plt.close(fig)
    return path


# ----------------------------------------------------------------------------
# 7. Main
# ----------------------------------------------------------------------------
def main():
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    v_eq = equilibrium_speed()
    human = simulate("human", v_eq)
    switch = simulate("switch", v_eq)
    bilat = simulate("bilateral", v_eq)
    # Pure Horn bilateral control: no pull toward the known equilibrium speed.
    switch_pure = simulate("switch", v_eq, k_eq=0.0)
    bilat_pure = simulate("bilateral", v_eq, k_eq=0.0)

    h = speed_stats(human, *JAM_WINDOW)
    settled_from = T_SWITCH + (settle_time(switch) or 0) + 30
    b = speed_stats(switch, settled_from, T_END)
    c = speed_stats(bilat, 0, T_END)
    ws = wave_speed(human, *JAM_WINDOW)
    st = settle_time(switch)

    # Same settled-window rule for the pure Horn switch run.
    st_pure = settle_time(switch_pure)
    settled_from_pure = T_SWITCH + (st_pure or 0) + 30
    bp = speed_stats(switch_pure, settled_from_pure, T_END)
    cp = speed_stats(bilat_pure, 0, T_END)

    lines = []
    add = lines.append
    add("Ring-road phantom jam demo: summary")
    add("=" * 60)
    add(f"Ring circumference            : {RING_LENGTH:.1f} m")
    add(f"Number of cars                : {N_CARS} (length {CAR_LENGTH:.1f} m each)")
    add(f"Equilibrium centre spacing    : {RING_LENGTH / N_CARS:.2f} m")
    add(f"Equilibrium bumper gap        : {RING_LENGTH / N_CARS - CAR_LENGTH:.2f} m")
    add(f"Equilibrium speed             : {v_eq * MPS_TO_KMH:.2f} km/h")
    add(f"Initial disturbance           : car {PERTURB_CAR} starts {PERTURB_DV:.1f} m/s slower")
    add("Cars                          : identical, deterministic (no driver noise)")
    add(f"Minimum gap, human run        : {human['min_gap']:.2f} m")
    add(f"Minimum gap, switch run       : {switch['min_gap']:.2f} m")
    add(f"Minimum gap, bilateral from 0 : {bilat['min_gap']:.2f} m")
    add(f"Minimum speed, any run        : {min(human['min_speed'], switch['min_speed'], bilat['min_speed']) * MPS_TO_KMH:.2f} km/h")
    add("")
    add(f"Human run, steady jam window t = {JAM_WINDOW[0]:.0f}-{JAM_WINDOW[1]:.0f} s")
    add(f"  min / max / mean speed      : {h['min']:.2f} / {h['max']:.2f} / {h['mean']:.2f} km/h")
    add(f"  speed std. dev.             : {h['std']:.2f} km/h")
    add(f"  jam wave speed              : {ws:.2f} km/h  (negative = upstream)")
    add(f"  hard-braking events (a < {HARD_BRAKE}) : {hard_braking_events(human, *JAM_WINDOW)}")
    add("")
    add(f"Switch run (modified bilateral, k_eq = {K_EQ}, ON at t = {T_SWITCH:.0f} s), settled window t = {settled_from:.0f}-{T_END:.0f} s")
    add(f"  min / max / mean speed      : {b['min']:.2f} / {b['max']:.2f} / {b['mean']:.2f} km/h")
    add(f"  speed std. dev.             : {b['std']:.2f} km/h")
    add(f"  time to damp std below 1 km/h: {st:.2f} s after switch" if st is not None else "  std never stayed below 1 km/h")
    add(f"  hard-braking events after switch: {hard_braking_events(switch, T_SWITCH, T_END)}")
    add("")
    add(f"Bilateral from t = 0 (modified, k_eq = {K_EQ}), whole run")
    add(f"  min / max / mean speed      : {c['min']:.2f} / {c['max']:.2f} / {c['mean']:.2f} km/h")
    add(f"  largest speed std. dev.     : {(bilat['v'].std(axis=1) * MPS_TO_KMH).max():.2f} km/h")
    add("")
    add("Pure Horn bilateral comparison (k_eq = 0, no equilibrium-speed pull)")
    add(f"  switch at t = {T_SWITCH:.0f} s, settled window t = {settled_from_pure:.0f}-{T_END:.0f} s")
    add(f"    min / max / mean speed    : {bp['min']:.2f} / {bp['max']:.2f} / {bp['mean']:.2f} km/h")
    add(f"    speed std. dev.           : {bp['std']:.2f} km/h")
    add(f"    time to damp std below 1 km/h: {st_pure:.2f} s after switch" if st_pure is not None else "    std never stayed below 1 km/h")
    add(f"    hard-braking events after switch: {hard_braking_events(switch_pure, T_SWITCH, T_END)}")
    add(f"    minimum gap               : {switch_pure['min_gap']:.2f} m")
    add("  bilateral from t = 0, whole run")
    add(f"    min / max / mean speed    : {cp['min']:.2f} / {cp['max']:.2f} / {cp['mean']:.2f} km/h")
    add(f"    largest speed std. dev.   : {(bilat_pure['v'].std(axis=1) * MPS_TO_KMH).max():.2f} km/h")
    add(f"    minimum gap               : {bilat_pure['min_gap']:.2f} m")

    table = "\n".join(lines)
    print(table)
    (OUT_DIR / "metrics.txt").write_text(table + "\n")

    p1 = plot_time_space(human, switch)
    p2 = plot_speed_metrics(human, switch)
    print(f"\nSaved {p1}\nSaved {p2}\nSaved {OUT_DIR / 'metrics.txt'}")


if __name__ == "__main__":
    main()
