# Phase 3 adversarial: fake-alert stress test

Status: built and verified (7,020 runs over 30 paired seeds, 0 collisions).

This folder asks whether a few bad cars can create a slowdown on purpose by lying to the cloud, and whether a simple check on the cloud's reports stops them.

## What was tested

The simulator is the Phase 3 single-lane loop: 100 cars on a 2.0 km ring, cloud data delayed by 2 s, self-driving cars (AVs) switching on at 120 s. With no attackers and the plain average, it reproduces the Phase 3 corridor exactly (checked in `tests/test_phase3_adversarial.py`).

**Attacks.** 1 to 5 connected cars send the cloud a fake speed of 0 m/s ("I am stopped") instead of their real speed. They are spaced evenly around the loop, and self-driving cars are never attackers.

* **spoof:** the fake report is sent the whole time.
* **glitch:** the fake report comes in bursts (10 s on, 20 s off), like a faulty sensor. 5% AV only.
* **brake_check:** the lying cars also brake for real, at −3.0 m/s² for 3 s every 30 s, staggered between attackers.
* **cutins:** the spoof attack with the Phase 3 cut-in model switched on. 5% AV only.

**Ways of combining the reports** in each AV's 250–550 m look-ahead window:

* **mean:** the plain average used by Phase 2/3 Cloud Look-Ahead. This is the undefended case.
* **median:** the middle value of the reports.
* **consensus (the defense):** a report more than 3.0 m/s below the window's median counts as a slowdown vote. The slowdown is accepted only if at least k = 3 reports vote for it. Otherwise the flagged reports are dropped and the rest are averaged. One or two lying cars cannot pull the advisory down by themselves.

Both Cloud Look-Ahead and Resilient Cloud are tested, at 5% and 10% AV. Every setup uses the same 30 seeds (42–71), so comparisons are paired by seed. A sweep also tries consensus k = 2 and k = 4.

## Reproduce

```bash
.venv/bin/python phase3_adversarial/run_adversarial.py   # writes results/
.venv/bin/python phase3_adversarial/plots.py             # writes figures/
```

## Results (30 paired seeds, mean ± 95% CI)

Throughput on this closed loop is 50 cars/km times the average speed, so it moves exactly with average speed.

### Fake slowdown alerts only, Cloud Look-Ahead, 5% AV

| Fake-alert cars | Undefended (mean) throughput (veh/hr) | Median throughput | Consensus defense throughput |
| --- | --- | --- | --- |
| 0 | 1,866.2 ± 31.6 | 1,889.1 ± 28.2 | 1,856.3 ± 34.6 |
| 1 | 1,817.2 ± 23.0 | 1,892.2 ± 27.8 | 1,866.6 ± 32.0 |
| 2 | 1,801.9 ± 25.1 | 1,892.1 ± 27.8 | 1,867.2 ± 31.8 |
| 3 | 1,646.4 ± 13.6 | 1,876.5 ± 28.8 | 1,866.6 ± 31.2 |
| 4 | 1,675.4 ± 21.2 | 1,888.9 ± 27.8 | 1,868.9 ± 31.4 |
| 5 | 1,502.7 ± 10.1 | 1,898.4 ± 23.7 | 1,876.9 ± 28.3 |

Hard brakes were 0.0 per run in every row of this table. For comparison, all-human traffic on the same loop moves 1,362.8 veh/hr, so even 5 fake-alert cars left undefended Cloud Look-Ahead above all-human traffic.

Paired differences (same seed):

* Undefended, 1 fake-alert car vs none: −48.9 veh/hr, 95% CI [−61.0, −36.8].
* Undefended, 5 fake-alert cars vs none: −363.5 veh/hr, 95% CI [−387.6, −339.3].
* Consensus defense with 1 fake-alert car vs undefended with no attack: +0.5 veh/hr, 95% CI [−2.1, +3.1] (not distinguishable from zero).
* Consensus defense with 5 fake-alert cars vs undefended with no attack: +10.8 veh/hr, 95% CI [+6.3, +15.3].

At 10% AV the pattern is the same: undefended throughput falls from 1,868.9 ± 48.9 (no attack) to 1,837.5 ± 25.5 (1 attacker) and 1,542.1 ± 7.9 (5 attackers). With the consensus defense it stays between 1,852.0 and 1,885.8.

With cut-ins off, Resilient Cloud gives exactly the same numbers as Cloud Look-Ahead in every spoof, glitch, and brake-check row, because it only changes behavior after a cut-in.

### Fake alerts plus real brake-checks, Cloud Look-Ahead, 5% AV

| Attacking cars | Undefended throughput (veh/hr) | Undefended hard brakes / run | Consensus throughput (veh/hr) | Consensus hard brakes / run |
| --- | --- | --- | --- | --- |
| 0 | 1,866.2 ± 31.6 | 0.0 ± 0.0 | 1,856.3 ± 34.6 | 0.0 ± 0.0 |
| 1 | 1,162.9 ± 73.6 | 106.2 ± 16.2 | 1,144.5 ± 60.5 | 117.8 ± 15.0 |
| 3 | 1,128.0 ± 32.4 | 267.8 ± 19.6 | 1,105.7 ± 25.6 | 280.6 ± 17.0 |
| 5 | 1,012.6 ± 22.7 | 142.5 ± 16.4 | 1,004.6 ± 15.7 | 164.3 ± 17.7 |

The defense does **not** help against brake-checks. With 1 attacker, consensus minus undefended throughput is −18.4 veh/hr, 95% CI [−39.3, +2.5] (not distinguishable), and hard brakes are +11.6 per run, 95% CI [+3.4, +19.8] (worse). A brake-check is a real slowdown, so filtering the fake report does not remove it, and the jam it causes is real.

### Other checks

* **Glitch (bursts), 5% AV:** weaker than constant fake alerts. Undefended throughput goes from 1,866.2 to 1,792.5 ± 19.7 with 5 attackers. Median and consensus stay between 1,856 and 1,895.
* **Cut-ins on, 5% AV:** fake alerts did not make things worse. Undefended Cloud Look-Ahead went from 1,243.8 ± 110.6 (no attack) to 1,333.9 ± 124.1 with 1 attacker. Why fake alerts coincided with higher throughput here was not investigated. With cut-ins on, Resilient Cloud stayed between 1,383 and 1,413 veh/hr for every attack level and aggregation.
* **Consensus threshold:** k = 2, 3, and 4 all kept throughput between 1,844 and 1,882 veh/hr with 0–5 fake-alert cars.

## Figures

![Throughput and hard brakes vs number of fake-alert cars](figures/adversarial_attack_defense.png)

![Spacetime for seed 42: no attack, 3 fake-alert cars undefended, 3 fake-alert cars with the consensus defense](figures/adversarial_spacetime.png)

## Limitations

* Single-lane closed loop with 100 cars. No real multi-lane behavior, ramps, or open road.
* Attackers are spaced evenly around the loop, so usually only one or two fake reports land in the same look-ahead window. A group of attackers bunched together could outvote the k = 3 check; that case was not tested.
* Attackers only lie about speed (always 0 m/s) or brake-check on a fixed schedule. Other attacks, such as fake positions or coordinated timing, were not tested.
* The defense only filters cloud speed reports. It does nothing about a car that physically brakes.
* Cloud reports are otherwise exact, with no sensor noise or packet loss.
* The 95% CIs describe run-to-run variation inside this simulator only.

Files: [results/adversarial_benchmarks.csv](results/adversarial_benchmarks.csv) (one row per run) and [results/adversarial_summary.json](results/adversarial_summary.json) (30-seed means, 95% CIs, and paired differences).
