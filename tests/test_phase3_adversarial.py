"""Unit and integration tests for the Phase 3 adversarial fake-alert stress test."""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pandas as pd
import pytest

from phase2_sim.highway_env import CorridorConfig
from phase3_adversarial.corridor import (
    AttackConfig,
    DefenseConfig,
    aggregate_reports,
    attacker_braking,
    attacker_spoofing,
    choose_attackers,
    downstream_advisories,
    run_adversarial_corridor,
)
from phase3_adversarial.run_adversarial import SEEDS, build_jobs
from phase3_resilient.controllers import make_controller
from phase3_resilient.corridor import run_corridor

ROOT = Path(__file__).resolve().parent.parent
RESULTS = ROOT / "phase3_adversarial" / "results"

# Short runs keep the suite fast: AVs switch on at 80 s, measurement starts at 140 s.
SHORT = dict(duration_s=260.0, av_activate_s=80.0, warmup_s=140.0)
DEFENSE = DefenseConfig()  # k = 3, tolerance 3.0 m/s


def _adv(controller: str, seed: int = 42, pen: float = 0.05, attack=None, aggregation="mean",
         cutins: bool = False, defense=None, short: bool = True):
    cfg = CorridorConfig(cutins_enabled=cutins, seed=seed, **(SHORT if short else {}))
    if attack is not None and short:
        attack = AttackConfig(**{**attack.__dict__, "start_s": SHORT["av_activate_s"]})
    return run_adversarial_corridor(
        cfg, controller, pen, 2.0, attack=attack, aggregation=aggregation, defense=defense,
        av_controller=make_controller(controller),
    )


# ---------------------------------------------------------------- parity


@pytest.mark.parametrize("controller", ["cloud_lookahead", "resilient_cloud"])
@pytest.mark.parametrize("cutins", [False, True])
def test_no_attack_mean_matches_phase3_exactly(controller, cutins):
    cfg = CorridorConfig(cutins_enabled=cutins, seed=43)
    base = run_corridor(cfg, controller, 0.05, 2.0, av_controller=make_controller(controller))
    adv = run_adversarial_corridor(
        cfg, controller, 0.05, 2.0, attack=AttackConfig(n_attackers=0), aggregation="mean",
        av_controller=make_controller(controller),
    )
    for key, value in base.metrics.items():
        assert adv.metrics[key] == value, key


def test_zero_attackers_means_attack_flags_do_nothing():
    plain = _adv("cloud_lookahead")
    flagged = _adv("cloud_lookahead", attack=AttackConfig(n_attackers=0, brake_check=True, mode="glitch"))
    assert plain.metrics == flagged.metrics


# ---------------------------------------------------------------- attacker placement and timing


def test_attackers_are_spaced_out_and_never_self_driving():
    n = 100
    is_av = np.zeros(n, dtype=bool)
    is_av[np.linspace(0, n, 10, endpoint=False).astype(int)] = True
    for k in range(1, 6):
        mask = choose_attackers(n, is_av, k)
        assert mask.sum() == k
        assert not np.any(mask & is_av)
    assert choose_attackers(n, is_av, 0).sum() == 0
    five = np.where(choose_attackers(n, is_av, 5))[0]
    gaps = np.diff(np.concatenate([five, [five[0] + n]]))
    assert gaps.min() >= 15  # spread around the loop, not bunched together


def test_spoof_timing_constant_and_glitch():
    const = AttackConfig(n_attackers=2, mode="constant", start_s=120.0)
    assert not attacker_spoofing(const, 119.9)
    assert attacker_spoofing(const, 120.0)
    assert attacker_spoofing(const, 400.0)

    glitch = AttackConfig(n_attackers=2, mode="glitch", glitch_on_s=10.0, glitch_off_s=20.0, start_s=120.0)
    assert not attacker_spoofing(glitch, 100.0)
    assert attacker_spoofing(glitch, 125.0)       # first 10 s burst
    assert not attacker_spoofing(glitch, 135.0)   # 20 s quiet
    assert attacker_spoofing(glitch, 151.0)       # next burst
    with pytest.raises(ValueError):
        attacker_spoofing(AttackConfig(n_attackers=1, mode="bogus"), 200.0)


def test_brake_checks_are_periodic_and_staggered():
    att = AttackConfig(n_attackers=3, brake_check=True, brake_duration_s=3.0, brake_period_s=30.0, start_s=120.0)
    assert not attacker_braking(att, 119.0, 0, 3)
    assert attacker_braking(att, 121.0, 0, 3)
    assert not attacker_braking(att, 124.0, 0, 3)
    assert attacker_braking(att, 151.0, 0, 3)
    # attacker 1 starts 10 s later, attacker 2 starts 20 s later
    assert not attacker_braking(att, 121.0, 1, 3)
    assert attacker_braking(att, 131.0, 1, 3)
    assert attacker_braking(att, 141.0, 2, 3)
    assert not attacker_braking(AttackConfig(n_attackers=3, brake_check=False), 121.0, 0, 3)


# ---------------------------------------------------------------- spoofed alert injection


def test_spoofed_alert_pulls_undefended_advisory_down():
    # One report of 0 m/s among nine honest reports of 10 m/s.
    reports = np.array([10.0] * 9 + [0.0])
    mean_val, rej = aggregate_reports(reports, "mean", DEFENSE)
    assert mean_val == pytest.approx(9.0)
    assert rej == 0

    # In the corridor, fake alerts lower the advisory the AVs receive and lower throughput.
    clean = _adv("cloud_lookahead", attack=AttackConfig(n_attackers=0))
    spoofed = _adv("cloud_lookahead", attack=AttackConfig(n_attackers=3))
    assert spoofed.metrics["n_attackers"] == 3
    assert spoofed.metrics["mean_advisory_kmh"] < clean.metrics["mean_advisory_kmh"] - 1.0
    assert spoofed.metrics["throughput_vph"] < clean.metrics["throughput_vph"]


def test_downstream_window_uses_delayed_spoofed_reports():
    n = 100
    x = np.linspace(0.0, 2000.0, n, endpoint=False)
    v = np.full(n, 10.0)
    v_reported = v.copy()
    v_reported[20] = 0.0  # car 20 lies: it is 400 m ahead of car 0
    av_idx = np.array([0])
    fallback = np.array([10.0])
    mean_adv, nw, nr = downstream_advisories(x, x, v_reported, av_idx, 2000.0, 250.0, 550.0,
                                             fallback, "mean", DEFENSE)
    assert nw == 1 and nr == 0
    dist = (x - x[0]) % 2000.0
    window = v_reported[(dist >= 250.0) & (dist <= 550.0)]
    assert 0.0 in window and len(window) == 15
    assert mean_adv[0] == pytest.approx(window.mean())
    assert mean_adv[0] < 10.0
    cons_adv, _, nr_c = downstream_advisories(x, x, v_reported, av_idx, 2000.0, 250.0, 550.0,
                                              fallback, "consensus", DEFENSE)
    assert cons_adv[0] == pytest.approx(10.0)
    assert nr_c == 1


# ---------------------------------------------------------------- brake-check attack


def test_brake_check_causes_real_braking_and_hard_brakes():
    spoof_only = _adv("cloud_lookahead", attack=AttackConfig(n_attackers=2))
    brake = _adv("cloud_lookahead", attack=AttackConfig(n_attackers=2, brake_check=True))
    assert brake.metrics["brake_check_steps"] > 0
    assert spoof_only.metrics["brake_check_steps"] == 0
    assert brake.metrics["hard_brake_events"] > spoof_only.metrics["hard_brake_events"]
    assert brake.metrics["throughput_vph"] < spoof_only.metrics["throughput_vph"]
    assert brake.metrics["collisions"] == 0


# ---------------------------------------------------------------- defense consensus filter


def test_consensus_rejects_single_spoofed_alert():
    reports = np.array([10.0, 10.5, 9.8, 10.2, 0.0, 10.1, 9.9])
    val, rej = aggregate_reports(reports, "consensus", DEFENSE)
    assert rej == 1
    assert val == pytest.approx(np.mean(reports[reports > 0]))
    med, _ = aggregate_reports(reports, "median", DEFENSE)
    assert med == pytest.approx(float(np.median(reports)))


def test_consensus_rejects_minority_below_k_but_accepts_k_votes():
    honest = [10.0, 10.2, 9.9, 10.1, 10.3, 9.8, 10.0]
    two_liars = np.array(honest + [0.0, 0.0])
    val, rej = aggregate_reports(two_liars, "consensus", DEFENSE)
    assert rej == 2
    assert val == pytest.approx(np.mean(honest))

    three_liars = np.array(honest + [0.0, 0.0, 0.0])
    val3, rej3 = aggregate_reports(three_liars, "consensus", DEFENSE)
    assert rej3 == 0  # k = 3 slow reports count as a real slowdown
    assert val3 == pytest.approx(three_liars.mean())

    # With k = 2, two liars are enough to be believed.
    val_k2, rej_k2 = aggregate_reports(two_liars, "consensus", DefenseConfig(consensus_k=2))
    assert rej_k2 == 0
    assert val_k2 == pytest.approx(two_liars.mean())


def test_consensus_keeps_reports_when_nothing_is_suspicious():
    reports = np.array([10.0, 9.0, 11.0, 8.5, 10.5])
    val, rej = aggregate_reports(reports, "consensus", DEFENSE)
    assert rej == 0
    assert val == pytest.approx(reports.mean())
    # If every report is slow there is no honest majority to compare against.
    slow = np.array([1.0, 1.2, 0.9])
    val_all, rej_all = aggregate_reports(slow, "consensus", DEFENSE)
    assert rej_all == 0
    assert val_all == pytest.approx(slow.mean())


def test_consensus_defense_restores_advisory_under_spoofing():
    clean = _adv("cloud_lookahead", attack=AttackConfig(n_attackers=0))
    defended = _adv("cloud_lookahead", attack=AttackConfig(n_attackers=3), aggregation="consensus")
    undefended = _adv("cloud_lookahead", attack=AttackConfig(n_attackers=3), aggregation="mean")
    assert defended.metrics["rejection_window_share"] > 0
    assert undefended.metrics["rejection_window_share"] == 0
    assert defended.metrics["mean_advisory_kmh"] > undefended.metrics["mean_advisory_kmh"]
    assert abs(defended.metrics["mean_advisory_kmh"] - clean.metrics["mean_advisory_kmh"]) < 1.5
    assert defended.metrics["throughput_vph"] > undefended.metrics["throughput_vph"]


def test_invalid_aggregation_or_attack_is_rejected():
    with pytest.raises(ValueError):
        aggregate_reports(np.array([1.0, 2.0]), "bogus", DEFENSE)
    with pytest.raises(ValueError):
        _adv("cloud_lookahead", aggregation="bogus")
    with pytest.raises(ValueError):
        _adv("cloud_lookahead", attack=AttackConfig(n_attackers=-1))


# ---------------------------------------------------------------- safety and determinism


@pytest.mark.parametrize("controller", ["cloud_lookahead", "resilient_cloud"])
@pytest.mark.parametrize("aggregation", ["mean", "median", "consensus"])
@pytest.mark.parametrize("brake_check", [False, True])
def test_zero_collisions_under_attack(controller, aggregation, brake_check):
    res = _adv(controller, pen=0.10, aggregation=aggregation,
               attack=AttackConfig(n_attackers=5, brake_check=brake_check))
    assert res.metrics["collisions"] == 0
    assert res.metrics["min_gap_m"] > 0.0


def test_zero_collisions_with_cutins_and_attack():
    res = _adv("resilient_cloud", cutins=True, aggregation="consensus",
               attack=AttackConfig(n_attackers=4))
    assert res.metrics["collisions"] == 0
    assert res.metrics["cutin_events"] >= 0


@pytest.mark.parametrize("aggregation", ["mean", "consensus"])
def test_same_seed_is_reproducible_and_different_seeds_differ(aggregation):
    attack = AttackConfig(n_attackers=3, brake_check=True)
    a = _adv("cloud_lookahead", seed=44, attack=attack, aggregation=aggregation)
    b = _adv("cloud_lookahead", seed=44, attack=attack, aggregation=aggregation)
    c = _adv("cloud_lookahead", seed=45, attack=attack, aggregation=aggregation)
    assert a.metrics == b.metrics
    assert a.metrics["throughput_vph"] != c.metrics["throughput_vph"]


# ---------------------------------------------------------------- benchmark design and saved results


def test_benchmark_jobs_cover_all_experiments_and_30_paired_seeds():
    jobs = build_jobs(SEEDS)
    assert SEEDS == tuple(range(42, 72))
    assert len(jobs) == 7020
    exps = {}
    for job in jobs:
        exps[job[0]] = exps.get(job[0], 0) + 1
    assert exps == {"spoof": 2160, "brake_check": 2160, "glitch": 1080, "cutins": 1080, "k_sweep": 540}
    assert {job[6] for job in jobs} == {0, 1, 2, 3, 4, 5}
    assert len(set(jobs)) == len(jobs)


def test_saved_results_have_zero_collisions_and_match_summary():
    csv = RESULTS / "adversarial_benchmarks.csv"
    js = RESULTS / "adversarial_summary.json"
    if not csv.exists() or not js.exists():
        pytest.skip("benchmark results not present")
    df = pd.read_csv(csv)
    summary = json.loads(js.read_text())
    assert len(df) == summary["n_runs"] == 7020
    assert df["collisions"].sum() == summary["total_collisions"] == 0
    assert (df["min_gap_m"] > 0).all()
    assert sorted(df["seed"].unique()) == list(range(42, 72))
    for exp in ("spoof", "brake_check", "glitch", "cutins", "k_sweep"):
        for rec in summary[exp]:
            sub = df[(df["experiment"] == exp) & (df["controller"] == rec["controller"])
                     & (df["penetration_pct"] == rec["penetration_pct"])
                     & (df["aggregation"] == rec["aggregation"])
                     & (df["consensus_k"] == rec["consensus_k"])
                     & (df["n_attackers"] == rec["n_attackers"])]
            assert len(sub) == rec["n_seeds"] == 30
            assert sub["throughput_vph"].mean() == pytest.approx(rec["throughput_vph_mean"], abs=1e-3)
