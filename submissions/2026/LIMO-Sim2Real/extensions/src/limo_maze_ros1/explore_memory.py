"""Per-mission, bounded observation history for the ROS 1 frontier ranker."""
from __future__ import division

import math
from collections import deque


def _known(grid, point):
    # Use the same categories as the frontier detector. Out-of-bounds grid
    # samples are unknown, so map expansion can reveal them.
    occupancy = grid.value(*grid.cell(point))
    return occupancy == 0 or occupancy >= 65


def _unseen(grid, ax, ay):
    """Sample near the frontier, on a lattice fixed in the map frame.

    The grid array can grow and its origin can move. Keep world coordinates,
    never array indices. At most 27 x 27 probes, even on high-resolution maps.
    """
    radius, step = 0.65, max(0.05, grid.resolution)
    reach = int(math.ceil(radius / step))
    u, v = int(math.floor(ax / step)), int(math.floor(ay / step))
    points = set()
    for i in range(u-reach, u+reach+1):
        for j in range(v-reach, v+reach+1):
            point = ((i+0.5)*step, (j+0.5)*step)
            if math.hypot(point[0]-ax, point[1]-ay) <= radius and not _known(grid, point):
                points.add(point)
    return points, step


class ExplorationMemory(object):
    """Record each completed attempt once, then inspect its first fresh map.

    A successful goal must reveal at least 0.01 square metres locally (four
    samples at 5 cm) to count as productive. The estimate includes newly
    observed obstacles. Previously credited samples cannot count again for
    eight attempts, even if the occupancy map flickers back to unknown.
    Stalling is a cue to diversify; exhaustion is a blockage, never closure.
    """
    def __init__(self):
        self._pending = None
        self._recent = deque(maxlen=8)
        self._streak = 0

    @property
    def stalled(self):
        return self._streak >= 3

    @property
    def exhausted(self):
        return self._streak >= 6

    def record(self, grid, goal, succeeded):
        """Use the pre-navigation grid, after obtaining the action result."""
        if self._pending is not None:
            raise ValueError("previous attempt still awaits a fresh map")
        x, y, _, ax, ay = goal
        unseen, step = _unseen(grid, ax, ay)
        self._pending = (x, y, ax, ay), bool(succeeded), unseen, step

    def observe(self, grid):
        """Consume a pending trial once. The caller verifies map freshness."""
        report = {"updated": self._pending is not None}
        if self._pending is not None:
            pose, success, unseen, step = self._pending
            gained = set(p for p in unseen if _known(grid, p))
            for _, _, credited in self._recent:
                gained.difference_update(credited)
            area = len(gained)*step*step
            productive = success and area >= 0.01 - 1e-9
            self._streak = 0 if productive else self._streak+1
            weight = 0.0 if productive else (6.0 if success else 10.0)
            self._recent.append((pose, weight, gained))
            self._pending = None
            report.update(succeeded=success, productive=productive,
                          new_samples=len(gained), new_area_m2=area)
        report.update(low_yield_streak=self._streak, stalled=self.stalled,
                      exhausted=self.exhausted)
        return report

    def penalty(self, x, y, ax, ay):
        """Soft cost in ranker units, never a restriction on transit cells.

        Nearby parking poses (35 cm) or frontier anchors (45 cm) resemble
        a repeat. Discount older trials by 30% per completed navigation.
        """
        total = 0.0
        for age, (pose, weight, _) in enumerate(reversed(self._recent)):
            if weight:
                px, py, fx, fy = pose
                distance = min(math.hypot(px-x, py-y)/0.35,
                               math.hypot(fx-ax, fy-ay)/0.45)
                total += weight*(0.7**age)*max(0.0, 1.0-distance)
        return min(total, 16.0)
