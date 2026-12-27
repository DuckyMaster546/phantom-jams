# Phase 4: multi-lane simulator core

This folder is the core of a 2- or 3-lane freeway simulator. It is meant to be
read as a next step after the single-lane Phase 2 and Phase 3 loops.

## What it does

- Cars drive on a ring road with 2 or 3 lanes.
- Each human driver uses the Intelligent Driver Model (IDM), with slightly
  different desired speeds and gaps.
- Human drivers change lanes with MOBIL (Minimizing Overall Braking Induced by
  Lane changes). A driver changes lanes only when the move is safe for the car
  that will be behind them, and when the move is worth it after counting other
  drivers. Impatient drivers have low politeness, so a large gap in the next
  lane is attractive. That includes the extra space an autonomous car may leave.
- A lane change only switches the lane. The car keeps its position along the
  road. Cars are not teleported into a gap.
- An optional on-ramp sits beside the right lane. Ramp cars exist from the
  start, so the number of cars stays the same. They merge into the right lane
  with MOBIL, or with a safe mandatory merge near the end of the ramp.

## Controllers

`run_controlled_multilane` accepts:

| Name | Behavior |
| --- | --- |
| `human` | All cars use IDM. |
| `cloud_lookahead` | Autonomous cars use the Phase 2 cloud look-ahead controller. Downstream speed is read on the car's own lane, after a delay. |
| `resilient_cloud` | Autonomous cars use the Phase 3 cut-in-resilient controller. A sudden front-gap drop, such as a MOBIL merge into that gap, can raise the fleet alert. |

Autonomous cars stay in their lane. After every controller chooses an
acceleration, the Phase 2 safety shield limits it so a car does not run into
the car ahead.

## Run a short check

```bash
.venv/bin/python -c "from phase4_multilane import MultiLaneConfig, run_controlled_multilane; r = run_controlled_multilane(MultiLaneConfig(duration_s=30, onramp_enabled=True), 'resilient_cloud', 0.1); print(r.collisions, r.lane_changes, r.ramp_merges)"
```

```bash
.venv/bin/pytest -q tests/test_phase4_multilane.py
```

## Limits

This is the simulator core, not a benchmark. It does not yet compare
controllers over many seeds, and it does not draw plots. The on-ramp is a
short side lane, not a full interchange. Cloud look-ahead still uses a delayed
view of downstream speeds, the same idea as Phase 2.
