"""MOBIL lane-change rules (Kesting, Treiber & Helbing, 2007).

MOBIL = Minimizing Overall Braking Induced by Lane changes.

A driver looks at a neighboring lane and asks two questions:

1. Safety: if I move over, will the car that would end up behind me have to
   brake harder than a safe limit (b_safe)?
2. Incentive: does the move help me enough, after politely counting the
   braking it causes for the new follower and the old follower?

If both answers are yes, the driver changes lanes. An impatient driver has a
low politeness factor, so a large gap in the next lane (for example the extra
space an autonomous car leaves) is attractive even when the new follower has
to slow down a little.
"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class MobilParams:
    """MOBIL settings for one driver."""

    politeness: float = 0.3
    b_safe: float = 4.0
    threshold: float = 0.1


def mobil_incentive(
    a_self_now: float,
    a_self_new: float,
    a_new_follower_now: float,
    a_new_follower_after: float,
    a_old_follower_now: float,
    a_old_follower_after: float,
    politeness: float,
) -> float:
    """Own acceleration gain plus politeness times the other drivers' gains."""
    own_gain = a_self_new - a_self_now
    new_follower_gain = a_new_follower_after - a_new_follower_now
    old_follower_gain = a_old_follower_after - a_old_follower_now
    return own_gain + politeness * (new_follower_gain + old_follower_gain)


def mobil_is_safe(a_new_follower_after: float, b_safe: float) -> bool:
    """The new follower must not be forced to brake harder than b_safe."""
    return a_new_follower_after >= -abs(b_safe)


def mobil_wants_change(
    a_self_now: float,
    a_self_new: float,
    a_new_follower_now: float,
    a_new_follower_after: float,
    a_old_follower_now: float,
    a_old_follower_after: float,
    params: MobilParams,
) -> bool:
    """True when both the safety and incentive criteria pass."""
    if not mobil_is_safe(a_new_follower_after, params.b_safe):
        return False
    incentive = mobil_incentive(
        a_self_now,
        a_self_new,
        a_new_follower_now,
        a_new_follower_after,
        a_old_follower_now,
        a_old_follower_after,
        params.politeness,
    )
    return incentive > params.threshold
