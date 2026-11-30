"""Independent measurements for the two-vehicle Blocks PC fixture (all positions in fleet ENU)."""
from itertools import combinations
import math


SPAWNS_NED = ((0., -4., 0.), (0., 4., 0.))
BOX_WIDTH = 1.24
OBSTACLE_WIDTH = .60
MAX_SAMPLE_GAP = 0.5


def check_settings(settings):
    """Validate both the run input and the live RPC response before using any AS2 command."""
    if settings.get("SimMode") != "Multirotor" or settings.get("ClockType") != "SteppableClock":
        raise ValueError("Blocks pair requires the lockstep Multirotor simulator")
    vehicles = settings["Vehicles"]
    if set(vehicles) != {"Drone0", "Drone1"}:
        raise ValueError("unexpected simulator vehicles")
    for i, spawn in enumerate(SPAWNS_NED):
        v = vehicles[f"Drone{i}"]
        if (tuple(v[k] for k in ("X", "Y", "Z")) != spawn or v["Yaw"] != 0 or
                v["VehicleType"] != "PX4Multirotor" or v["UseSerial"] or
                not all(v[k] is True for k in ("UseTcp", "LockStep", "EnableCollisions"))):
            raise ValueError(f"Drone{i} differs from the Blocks simulation fixture")


def interval_margin(start, end, combined_half_width=BOX_WIDTH):
    """Exact minimum AABB clearance for linear interpolation between two paired observations."""
    rate = [b-a for a, b in zip(start, end)]
    lines = [(sign*x, sign*v) for x, v in zip(start, rate) for sign in (1, -1)]
    cuts = [0., 1.]
    for (a, m), (b, n) in combinations(lines, 2):
        if m != n and 0. < (b-a)/(m-n) < 1.:
            cuts.append((b-a)/(m-n))
    return min(max(abs(x+u*v) for x, v in zip(start, rate)) for u in cuts) - combined_half_width


class PairScore:
    def __init__(self, goals, radius, hold):
        self.goals, self.radius, self.hold = goals, radius, hold
        self.since = self.previous = self.previous_delta = None
        self.held = self.max_gap = 0.
        self.min_margin = None
        self.rows = 0

    def observe(self, row):
        now, pair = row["t"], row["states"]
        if not math.isfinite(now):
            raise ValueError("non-finite simulator time")
        positions = [s["p"] for s in pair]
        if len(positions) != 2 or not all(len(p) == 3 and all(map(math.isfinite, p)) for p in positions):
            raise ValueError("invalid simulator ground truth")
        delta = [x-y for x, y in zip(*positions)]
        margin = interval_margin(self.previous_delta or delta, delta)
        self.min_margin = margin if self.min_margin is None else min(margin, self.min_margin)
        if margin <= 0:
            raise ValueError(f"Blocks vehicle envelopes overlap, margin {margin:.3f} m")
        if self.previous is not None:
            gap = now-self.previous
            self.max_gap = max(self.max_gap, gap)
            if gap < 0 or gap > MAX_SAMPLE_GAP:
                raise ValueError(f"invalid simulator observation interval {gap:.3f} s")
        self.rows += 1
        self.previous, self.previous_delta = now, delta
        if all(math.dist(p, g) <= self.radius for p, g in zip(positions, self.goals)):
            if self.since is None:
                self.since = now
            self.held = now - self.since
        else:
            self.since, self.held = None, 0.

    def summary(self):
        return {"paired_samples": self.rows, "held_s": self.held,
                "min_interpolated_box_clearance_m": self.min_margin, "max_sim_gap_s": self.max_gap,
                "complete": self.held >= self.hold}


def obstacle_clearances(previous, positions, cube):
    """Check vehicle motion at the previous cube pose, then the cube's measured sweep."""
    old_positions, old_cube = previous or (positions, cube)
    half_width = (BOX_WIDTH + OBSTACLE_WIDTH) / 2
    def relative(position, center):
        return [p - c for p, c in zip(position, center)]
    margins = []
    for old, new in zip(old_positions, positions):
        corner = relative(new, old_cube)
        margins.append(min(interval_margin(relative(old, old_cube), corner, half_width),
                           interval_margin(corner, relative(new, cube), half_width)))
    return margins
