"""Multi-lane periodic highway with heterogeneous IDM and MOBIL lane changes.

This is the Phase 4 core. Cars drive on a 2- or 3-lane ring road. Each human
driver follows the Intelligent Driver Model (IDM) in its own lane, and may
change lanes using MOBIL. A lane change keeps the car's position along the
road and switches its lane index. Nothing is teleported into a gap.

An optional on-ramp is a short extra lane beside the rightmost main lane.
Ramp cars are present from the start, so the vehicle count never changes.
They merge into the right lane with MOBIL, and brake before the ramp ends if
no safe gap has opened.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Tuple

import numpy as np

from phase2_sim.highway_env import DRIVER_PARAM_MODES, apply_safety_shield, load_calibrated_driver_bank

from .mobil import MobilParams, mobil_incentive, mobil_is_safe, mobil_wants_change

AccelHook = Callable[["MultiLaneSim", np.ndarray], np.ndarray]


@dataclass(frozen=True)
class MultiLaneConfig:
    """Settings for one multi-lane run."""

    n_lanes: int = 3
    n_cars: int = 90
    road_length_m: float = 2000.0
    car_length_m: float = 5.0
    dt: float = 0.1
    duration_s: float = 60.0
    seed: int = 42

    idm_v0_mean: float = 30.0
    idm_v0_std: float = 2.0
    idm_T_mean: float = 1.00
    idm_T_std: float = 0.12
    idm_s0: float = 2.0
    idm_a_mean: float = 0.65
    idm_a_std: float = 0.08
    idm_b_mean: float = 1.60
    idm_b_std: float = 0.15
    idm_delta: float = 4.0

    perturb_drop_mps: float = 3.0
    human_noise_std: float = 0.05

    politeness_mean: float = 0.30
    politeness_std: float = 0.10
    impatient_fraction: float = 0.35
    impatient_politeness: float = 0.0
    mobil_b_safe: float = 4.0
    mobil_threshold: float = 0.10
    lane_change_cooldown_s: float = 4.0
    min_lane_change_gap_m: float = 2.5

    onramp_enabled: bool = False
    n_ramp_cars: int = 4
    ramp_start_m: float = 80.0
    ramp_end_m: float = 900.0
    ramp_mandatory_m: float = 120.0

    a_emergency_min: float = -6.0
    a_max_phys: float = 2.5
    av_activate_s: float = 0.0
    driver_params: str = "default"
    calibrated_params_path: Optional[str] = None


@dataclass
class MultiLaneResult:
    """Outputs of one multi-lane run."""

    controller: str
    seed: int
    n_cars: int
    collisions: int
    lane_changes: int
    ramp_merges: int
    min_gap_m: float
    final_lane_counts: List[int]
    ids: np.ndarray
    x: np.ndarray
    v: np.ndarray
    lane: np.ndarray
    lane_change_log: List[Tuple[float, int, int, int]] = field(default_factory=list)
    metrics: Dict[str, float] = field(default_factory=dict)


def _idm_one(
    v: float,
    gap: float,
    v_lead: float,
    v0: float,
    T: float,
    s0: float,
    a_max: float,
    b: float,
    delta: float,
) -> float:
    """IDM acceleration for a single car."""
    safe_gap = max(gap, 0.25)
    closing = v - v_lead
    s_star = s0 + max(0.0, v * T + v * closing / (2.0 * np.sqrt(a_max * b)))
    return float(a_max * (1.0 - (v / v0) ** delta - (s_star / safe_gap) ** 2))


class MultiLaneSim:
    """State of the multi-lane corridor."""

    def __init__(
        self,
        cfg: MultiLaneConfig,
        controller: str = "human",
        accel_hook: Optional[AccelHook] = None,
    ) -> None:
        if cfg.n_lanes not in (2, 3):
            raise ValueError("n_lanes must be 2 or 3, got %s" % cfg.n_lanes)
        if cfg.n_cars < cfg.n_lanes:
            raise ValueError("n_cars must be at least n_lanes")
        if cfg.onramp_enabled and not (0.0 <= cfg.ramp_start_m < cfg.ramp_end_m <= cfg.road_length_m):
            raise ValueError("on-ramp must lie inside the road")
        if cfg.onramp_enabled and cfg.n_ramp_cars >= cfg.n_cars:
            raise ValueError("n_ramp_cars must be smaller than n_cars")

        self.cfg = cfg
        self.controller = controller
        self.accel_hook = accel_hook
        self.rng = np.random.default_rng(cfg.seed)
        self.ramp_lane = cfg.n_lanes

        n = cfg.n_cars
        self.ids = np.arange(n, dtype=int)
        self.x = np.zeros(n, dtype=float)
        self.v = np.zeros(n, dtype=float)
        self.lane = np.zeros(n, dtype=int)
        self.is_av = np.zeros(n, dtype=bool)
        self.on_ramp = np.zeros(n, dtype=bool)

        if cfg.driver_params == "default":
            self.v0 = np.clip(self.rng.normal(cfg.idm_v0_mean, cfg.idm_v0_std, n), 24.0, 36.0)
            self.T = np.clip(self.rng.normal(cfg.idm_T_mean, cfg.idm_T_std, n), 0.72, 1.40)
            self.s0 = np.full(n, cfg.idm_s0, dtype=float)
            self.a_max = np.clip(self.rng.normal(cfg.idm_a_mean, cfg.idm_a_std, n), 0.48, 0.95)
            self.b = np.clip(self.rng.normal(cfg.idm_b_mean, cfg.idm_b_std, n), 1.20, 2.20)
        elif cfg.driver_params == "calibrated":
            bank = load_calibrated_driver_bank(cfg.calibrated_params_path)
            idx = self.rng.integers(0, len(bank), size=n)
            drawn = bank[idx]
            self.v0 = drawn[:, 0].copy()
            self.T = drawn[:, 1].copy()
            self.s0 = drawn[:, 2].copy()
            self.a_max = drawn[:, 3].copy()
            self.b = drawn[:, 4].copy()
        else:
            raise ValueError(f"Unknown driver_params {cfg.driver_params!r}; expected one of {DRIVER_PARAM_MODES}")

        self.politeness = np.clip(
            self.rng.normal(cfg.politeness_mean, cfg.politeness_std, n), 0.0, 1.0
        )
        n_impatient = int(round(cfg.impatient_fraction * n))
        if n_impatient > 0:
            impatient_ids = self.rng.choice(n, size=n_impatient, replace=False)
            self.politeness[impatient_ids] = cfg.impatient_politeness

        self.cooldown = np.zeros(n, dtype=float)
        self.t = 0.0
        self.collisions = 0
        self.lane_changes = 0
        self.ramp_merges = 0
        self.min_gap_m = float("inf")
        self.lane_change_log: List[Tuple[float, int, int, int]] = []
        self.speed_sum = 0.0
        self.speed_samples = 0
        self._neighbor_cache: Dict[int, Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]] = {}
        self._neighbor_stamp = None
        self._place_vehicles()

    def _place_vehicles(self) -> None:
        """Spread main-lane cars evenly, and put ramp cars on the ramp."""
        cfg = self.cfg
        n = cfg.n_cars
        n_ramp = cfg.n_ramp_cars if cfg.onramp_enabled else 0
        n_main = n - n_ramp

        for k, i in enumerate(range(n_main)):
            self.lane[i] = k % cfg.n_lanes
        for lane in range(cfg.n_lanes):
            members = np.where(self.lane[:n_main] == lane)[0]
            if len(members) == 0:
                continue
            spacing = cfg.road_length_m / len(members)
            offset = float(self.rng.uniform(0.0, spacing))
            self.x[members] = (offset + np.arange(len(members)) * spacing) % cfg.road_length_m

        self.v[:] = 0.85 * cfg.idm_v0_mean
        slow = np.arange(min(3, n_main))
        self.v[slow] = np.maximum(self.v[slow] - cfg.perturb_drop_mps, 1.0)

        if n_ramp > 0:
            ramp_ids = np.arange(n_main, n)
            self.lane[ramp_ids] = self.ramp_lane
            self.on_ramp[ramp_ids] = True
            usable = (cfg.ramp_end_m - cfg.ramp_start_m) - cfg.car_length_m
            slots = np.linspace(0.0, max(usable - 8.0, 1.0), n_ramp, endpoint=False)
            self.x[ramp_ids] = cfg.ramp_start_m + 4.0 + slots
            self.v[ramp_ids] = 20.0

    def _lane_members(self, lane: int) -> np.ndarray:
        return np.where(self.lane == lane)[0]

    def _lane_neighbor_table(self, lane: int) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        """Leader, follower, front gap, and rear gap on a main lane, for every car.

        Same answer as the direct scan in _leader_follower_scan, including ties:
        when two cars are the same distance away, the lower car index wins,
        because the scan keeps the first strict minimum in index order.
        """
        # Rebuild if positions or lanes changed since the table was built,
        # including direct edits of self.x or self.lane from outside step().
        stamp = self._neighbor_stamp
        if (
            stamp is None
            or not np.array_equal(stamp[0], self.x)
            or not np.array_equal(stamp[1], self.lane)
        ):
            self._neighbor_cache.clear()
            self._neighbor_stamp = (self.x.copy(), self.lane.copy())
        cached = self._neighbor_cache.get(lane)
        if cached is not None:
            return cached
        cfg = self.cfg
        n = cfg.n_cars
        free_gap = cfg.road_length_m - cfg.car_length_m
        members = np.flatnonzero(self.lane == lane)  # ascending index
        lead = np.full(n, -1, dtype=int)
        foll = np.full(n, -1, dtype=int)
        gf = np.full(n, free_gap, dtype=float)
        gr = np.full(n, free_gap, dtype=float)
        if len(members) > 0:
            idx = np.arange(n)
            forward = (self.x[members][None, :] - self.x[:, None]) % cfg.road_length_m
            backward = (self.x[:, None] - self.x[members][None, :]) % cfg.road_length_m
            is_self = members[None, :] == idx[:, None]
            forward[is_self] = np.inf
            backward[is_self] = np.inf
            kf = np.argmin(forward, axis=1)
            kb = np.argmin(backward, axis=1)
            df = forward[idx, kf]
            db = backward[idx, kb]
            has = np.isfinite(df)
            lead[has] = members[kf[has]]
            foll[has] = members[kb[has]]
            gf[has] = df[has] - cfg.car_length_m
            gr[has] = db[has] - cfg.car_length_m
            alone = np.flatnonzero(~has & (self.lane == lane))
            lead[alone] = alone
            foll[alone] = alone
        table = (lead, foll, gf, gr)
        self._neighbor_cache[lane] = table
        return table

    def leader_follower(self, i: int, lane: int) -> Tuple[Optional[int], Optional[int], float, float]:
        """Leader and follower of car i if it were on lane.

        Returns (leader, follower, gap_front, gap_rear). A missing neighbor is
        None. The ramp is not a ring: its end acts as a stopped leader.
        """
        if lane == self.ramp_lane:
            return self._leader_follower_scan(i, lane)
        lead, foll, gf, gr = self._lane_neighbor_table(lane)
        li = int(lead[i])
        fi = int(foll[i])
        return (None if li < 0 else li), (None if fi < 0 else fi), float(gf[i]), float(gr[i])

    def _leader_follower_scan(self, i: int, lane: int) -> Tuple[Optional[int], Optional[int], float, float]:
        """Leader and follower of car i if it were on lane.

        Returns (leader, follower, gap_front, gap_rear). A missing neighbor is
        None. The ramp is not a ring: its end acts as a stopped leader.
        """
        cfg = self.cfg
        members = [int(j) for j in self._lane_members(lane) if int(j) != i]
        free_gap = cfg.road_length_m - cfg.car_length_m

        if lane == self.ramp_lane:
            return self._ramp_neighbors(i, members)

        if not members:
            if int(self.lane[i]) == lane:
                return i, i, free_gap, free_gap
            return None, None, free_gap, free_gap

        best_front = None
        best_front_d = float("inf")
        best_rear = None
        best_rear_d = float("inf")
        for j in members:
            forward = (self.x[j] - self.x[i]) % cfg.road_length_m
            backward = (self.x[i] - self.x[j]) % cfg.road_length_m
            if forward < best_front_d:
                best_front_d = float(forward)
                best_front = j
            if backward < best_rear_d:
                best_rear_d = float(backward)
                best_rear = j
        gap_front = best_front_d - cfg.car_length_m
        gap_rear = best_rear_d - cfg.car_length_m
        return best_front, best_rear, float(gap_front), float(gap_rear)

    def _ramp_neighbors(
        self, i: int, members: List[int]
    ) -> Tuple[Optional[int], Optional[int], float, float]:
        """Neighbors on the ramp. The ramp end is a virtual stopped car."""
        cfg = self.cfg
        leader = None
        follower = None
        gap_front = cfg.ramp_end_m - self.x[i] - cfg.car_length_m
        gap_rear = self.x[i] - cfg.ramp_start_m
        for j in members:
            if self.x[j] > self.x[i]:
                d = self.x[j] - self.x[i] - cfg.car_length_m
                if d < gap_front:
                    gap_front = d
                    leader = j
            elif self.x[j] < self.x[i]:
                d = self.x[i] - self.x[j] - cfg.car_length_m
                if d < gap_rear:
                    gap_rear = d
                    follower = j
        return leader, follower, float(gap_front), float(gap_rear)

    def _accel_against(
        self,
        i: int,
        leader: Optional[int],
        gap: float,
        stopped_leader: bool = False,
    ) -> float:
        """IDM acceleration of car i toward a leader, a stopped point, or free road."""
        if stopped_leader:
            v_lead = 0.0
        elif leader is None:
            v_lead = float(self.v0[i])
            gap = max(gap, self.cfg.road_length_m - self.cfg.car_length_m)
        else:
            v_lead = float(self.v[leader])
        return _idm_one(
            float(self.v[i]),
            float(gap),
            float(v_lead),
            float(self.v0[i]),
            float(self.T[i]),
            float(self.s0[i]),
            float(self.a_max[i]),
            float(self.b[i]),
            self.cfg.idm_delta,
        )

    def current_gaps(self) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Front gap, leader speed, and leader index for every car."""
        n = self.cfg.n_cars
        gap = np.zeros(n)
        v_lead = np.zeros(n)
        lead = np.full(n, -1, dtype=int)
        if not self.cfg.onramp_enabled:
            idx = np.arange(n)
            tables = [self._lane_neighbor_table(l) for l in range(self.cfg.n_lanes)]
            lane_of = np.clip(self.lane, 0, self.cfg.n_lanes - 1)
            gl = np.stack([t[0] for t in tables])
            gg = np.stack([t[2] for t in tables])
            lead_arr = gl[lane_of, idx]
            gap = gg[lane_of, idx].astype(float)
            has = lead_arr >= 0
            v_lead = np.where(has, self.v[np.where(has, lead_arr, 0)], self.v0)
            lead = np.where(has, lead_arr, -1).astype(int)
            return gap, v_lead, lead
        for i in range(n):
            leader, _fol, g, _gr = self.leader_follower(i, int(self.lane[i]))
            gap[i] = g
            lead[i] = -1 if leader is None else int(leader)
            if int(self.lane[i]) == self.ramp_lane and leader is None:
                v_lead[i] = 0.0
            elif leader is None:
                v_lead[i] = self.v0[i]
            else:
                v_lead[i] = self.v[leader]
        return gap, v_lead, lead

    def human_accelerations(self) -> np.ndarray:
        gap, v_lead, _lead = self.current_gaps()
        a = np.zeros(self.cfg.n_cars)
        for i in range(self.cfg.n_cars):
            a[i] = _idm_one(
                float(self.v[i]),
                float(gap[i]),
                float(v_lead[i]),
                float(self.v0[i]),
                float(self.T[i]),
                float(self.s0[i]),
                float(self.a_max[i]),
                float(self.b[i]),
                self.cfg.idm_delta,
            )
        if self.cfg.human_noise_std > 0.0:
            a = a + self.rng.normal(0.0, self.cfg.human_noise_std, self.cfg.n_cars)
        return a

    def _shield(self, a: np.ndarray) -> np.ndarray:
        gap, v_lead, _lead = self.current_gaps()
        return apply_safety_shield(
            a,
            self.v,
            gap,
            v_lead,
            self.cfg.dt,
            self.cfg.a_emergency_min,
            self.cfg.a_max_phys,
        )

    def _integrate(self, a: np.ndarray) -> None:
        cfg = self.cfg
        self.v = np.maximum(self.v + a * cfg.dt, 0.0)
        self.x = self.x + self.v * cfg.dt
        on_main = self.lane != self.ramp_lane
        self.x[on_main] = np.mod(self.x[on_main], cfg.road_length_m)
        if cfg.onramp_enabled:
            ramp = self.lane == self.ramp_lane
            limit = cfg.ramp_end_m - cfg.car_length_m
            hit_end = ramp & (self.x > limit)
            self.x[hit_end] = limit
            self.v[hit_end] = 0.0

    def _count_collisions(self) -> None:
        gap, _vl, _ld = self.current_gaps()
        step_min = float(np.min(gap))
        if step_min < self.min_gap_m:
            self.min_gap_m = step_min
        if step_min <= 0.0:
            self.collisions += int(np.sum(gap <= 0.0))

    def _mobil_params(self, i: int) -> MobilParams:
        return MobilParams(
            politeness=float(self.politeness[i]),
            b_safe=self.cfg.mobil_b_safe,
            threshold=self.cfg.mobil_threshold,
        )

    def evaluate_move(self, i: int, target: int) -> Tuple[bool, float, bool]:
        """Check a MOBIL move of car i into target.

        Returns (accepted, incentive, new_follower_safe).
        """
        cfg = self.cfg
        current = int(self.lane[i])
        if target == current:
            return False, 0.0, False

        new_leader, new_follower, gap_front_new, gap_rear_new = self.leader_follower(i, target)
        if gap_front_new < cfg.min_lane_change_gap_m or gap_rear_new < cfg.min_lane_change_gap_m:
            return False, -1e9, False

        old_leader, old_follower, gap_front_old, _gap_rear_old = self.leader_follower(i, current)

        a_self_now = self._accel_against(
            i,
            old_leader,
            gap_front_old,
            stopped_leader=(current == self.ramp_lane and old_leader is None),
        )
        a_self_new = self._accel_against(i, new_leader, gap_front_new)

        if new_follower is None:
            a_nf_now = 0.0
            a_nf_after = 0.0
        else:
            _a, _b, gap_nf_now, _c = self.leader_follower(new_follower, target)
            nf_leader = new_leader
            if nf_leader == new_follower:
                nf_leader = None
            a_nf_now = self._accel_against(new_follower, nf_leader, gap_nf_now)
            if target == self.ramp_lane:
                gap_nf_after = self.x[i] - self.x[new_follower] - cfg.car_length_m
            else:
                gap_nf_after = (self.x[i] - self.x[new_follower]) % cfg.road_length_m - cfg.car_length_m
            a_nf_after = self._accel_against(new_follower, i, float(gap_nf_after))

        if old_follower is None or old_follower == i:
            a_of_now = 0.0
            a_of_after = 0.0
        else:
            if current == self.ramp_lane:
                gap_of_now = self.x[i] - self.x[old_follower] - cfg.car_length_m
            else:
                gap_of_now = (self.x[i] - self.x[old_follower]) % cfg.road_length_m - cfg.car_length_m
            a_of_now = self._accel_against(old_follower, i, float(gap_of_now))
            if old_leader is None or old_leader == i:
                if current == self.ramp_lane:
                    gap_after = cfg.ramp_end_m - self.x[old_follower] - cfg.car_length_m
                    a_of_after = self._accel_against(old_follower, None, float(gap_after), stopped_leader=True)
                else:
                    a_of_after = self._accel_against(
                        old_follower, None, cfg.road_length_m - cfg.car_length_m
                    )
            else:
                if current == self.ramp_lane:
                    gap_of_after = self.x[old_leader] - self.x[old_follower] - cfg.car_length_m
                else:
                    gap_of_after = (
                        (self.x[old_leader] - self.x[old_follower]) % cfg.road_length_m - cfg.car_length_m
                    )
                a_of_after = self._accel_against(old_follower, old_leader, float(gap_of_after))

        params = self._mobil_params(i)
        incentive = mobil_incentive(
            a_self_now, a_self_new, a_nf_now, a_nf_after, a_of_now, a_of_after, params.politeness
        )
        safe = mobil_is_safe(a_nf_after, params.b_safe)
        accepted = mobil_wants_change(
            a_self_now, a_self_new, a_nf_now, a_nf_after, a_of_now, a_of_after, params
        )
        return bool(accepted), float(incentive), bool(safe)

    def _candidate_targets(self, i: int) -> List[int]:
        lane = int(self.lane[i])
        if lane == self.ramp_lane:
            return [0]
        targets = []
        if lane - 1 >= 0:
            targets.append(lane - 1)
        if lane + 1 < self.cfg.n_lanes:
            targets.append(lane + 1)
        return targets

    def apply_lane_changes(self) -> None:
        """Let human drivers change lanes with MOBIL, one car at a time.

        Cars are considered in ID order so the same seed always matches.
        Autonomous cars stay in their lane.
        """
        cfg = self.cfg
        self.cooldown = np.maximum(self.cooldown - cfg.dt, 0.0)
        for i in range(cfg.n_cars):
            if self.is_av[i]:
                continue
            if self.cooldown[i] > 0.0:
                continue

            mandatory = False
            if int(self.lane[i]) == self.ramp_lane:
                dist_end = cfg.ramp_end_m - self.x[i]
                mandatory = dist_end <= cfg.ramp_mandatory_m

            best_target = None
            best_incentive = -float("inf")
            for target in self._candidate_targets(i):
                accepted, incentive, safe = self.evaluate_move(i, target)
                if mandatory and safe:
                    _nl, _nf, gf, gr = self.leader_follower(i, target)
                    if gf >= cfg.min_lane_change_gap_m and gr >= cfg.min_lane_change_gap_m:
                        accepted = True
                if accepted and incentive > best_incentive:
                    best_incentive = incentive
                    best_target = target

            if best_target is None:
                continue

            old_lane = int(self.lane[i])
            self.lane[i] = best_target
            self.cooldown[i] = cfg.lane_change_cooldown_s
            self.lane_changes += 1
            self.lane_change_log.append((float(self.t), int(self.ids[i]), old_lane, int(best_target)))
            if old_lane == self.ramp_lane:
                self.on_ramp[i] = False
                self.ramp_merges += 1

    def step(self) -> None:
        a = self.human_accelerations()
        if self.accel_hook is not None and self.t >= self.cfg.av_activate_s:
            a = self.accel_hook(self, a)
        a = self._shield(a)
        self._integrate(a)
        self.apply_lane_changes()
        self._count_collisions()
        self.speed_sum += float(np.mean(self.v))
        self.speed_samples += 1
        self.t += self.cfg.dt

    def run(self) -> MultiLaneResult:
        n_steps = int(round(self.cfg.duration_s / self.cfg.dt))
        for _ in range(n_steps):
            self.step()
        counts = [int(np.sum(self.lane == lane)) for lane in range(self.cfg.n_lanes)]
        if self.cfg.onramp_enabled:
            counts.append(int(np.sum(self.lane == self.ramp_lane)))
        mean_speed = self.speed_sum / max(self.speed_samples, 1)
        return MultiLaneResult(
            controller=self.controller,
            seed=self.cfg.seed,
            n_cars=int(len(self.ids)),
            collisions=int(self.collisions),
            lane_changes=int(self.lane_changes),
            ramp_merges=int(self.ramp_merges),
            min_gap_m=float(self.min_gap_m),
            final_lane_counts=counts,
            ids=self.ids.copy(),
            x=self.x.copy(),
            v=self.v.copy(),
            lane=self.lane.copy(),
            lane_change_log=list(self.lane_change_log),
            metrics={
                "mean_speed_mps": float(mean_speed),
                "mean_speed_kmh": float(mean_speed * 3.6),
                "collisions": float(self.collisions),
                "lane_changes": float(self.lane_changes),
                "ramp_merges": float(self.ramp_merges),
                "min_gap_m": float(self.min_gap_m),
            },
        )


def run_multilane(
    cfg: Optional[MultiLaneConfig] = None,
    controller: str = "human",
    accel_hook: Optional[AccelHook] = None,
) -> MultiLaneResult:
    """Run one multi-lane simulation and return its result."""
    cfg = cfg or MultiLaneConfig()
    sim = MultiLaneSim(cfg, controller=controller, accel_hook=accel_hook)
    return sim.run()
