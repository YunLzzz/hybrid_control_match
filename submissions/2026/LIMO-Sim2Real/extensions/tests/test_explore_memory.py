from __future__ import division

import json
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
from limo_maze_ros1.explore_memory import ExplorationMemory
from limo_maze_ros1.frontier import Grid


GOAL = (-0.275, 0.025, 0.0, 0.025, 0.025)


def room(origin=(-1.0, -1.0, 0.0)):
    grid = Grid(60, 60, 0.05, origin, [0]*3600)
    for j in range(grid.height):
        for i in range(grid.width):
            if grid.world((i, j))[0] > 0.05:
                grid.data[j*grid.width+i] = -1
    return grid


def reveal(grid, n, value=0, y=0.025):
    for k in range(n):
        i, j = grid.cell((0.075+0.05*k, y))
        grid.data[j*grid.width+i] = value


class MemoryTests(unittest.TestCase):
    def setUp(self):
        self.memory = ExplorationMemory()
        self.grid = room()

    def attempt(self, success=True, after=None):
        self.memory.record(self.grid, GOAL, success)
        return self.memory.observe(self.grid if after is None else after)

    def cost(self):
        return self.memory.penalty(GOAL[0], GOAL[1], GOAL[3], GOAL[4])

    def test_consume_once_without_losing_pending_result(self):
        self.assertFalse(self.memory.observe(self.grid)['updated'])
        self.memory.record(self.grid, GOAL, True)
        with self.assertRaises(ValueError):
            self.memory.record(self.grid, GOAL, False)
        report = self.memory.observe(self.grid)
        self.assertTrue(report['updated'])
        self.assertTrue(report['succeeded'])
        self.assertEqual(report['low_yield_streak'], 1)
        self.assertEqual(self.cost(), 6)
        self.assertFalse(self.memory.observe(self.grid)['updated'])
        self.assertEqual(self.memory.observe(self.grid)['low_yield_streak'], 1)
        json.dumps(report, allow_nan=False)

    def test_shifted_and_rotated_grid_is_compared_in_world_frame(self):
        moved = room((1.5, -1.5, math.pi/2))
        self.assertEqual(self.attempt(after=moved)['new_samples'], 0)
        reveal(moved, 4, 100)
        report = self.attempt(after=moved)
        self.assertEqual(report['new_samples'], 4)
        self.assertAlmostEqual(report['new_area_m2'], 0.01)
        self.assertTrue(report['productive'])
        self.assertEqual(report['low_yield_streak'], 0)
        self.assertLess(self.cost(), 6)

    def test_far_updates_ambiguity_and_flicker_do_not_mask_stall(self):
        changed = room()
        reveal(changed, 6, y=0.925)
        reveal(changed, 5, 42)
        self.assertEqual(self.attempt(after=changed)['new_samples'], 0)
        reveal(changed, 3)
        self.assertFalse(self.attempt(after=changed)['productive'])
        reveal(changed, 5)
        report = self.attempt(after=changed)
        self.assertEqual(report['new_samples'], 2)
        self.assertTrue(report['stalled'])
        self.assertFalse(report['exhausted'])

    def test_failed_navigation_and_recovery(self):
        for count in range(1, 7):
            report = self.attempt(False)
            self.assertEqual(self.memory.stalled, count >= 3)
            self.assertEqual(self.memory.exhausted, count >= 6)
            self.assertEqual(report['low_yield_streak'], count)
        self.assertEqual(self.cost(), 16)
        changed = room()
        reveal(changed, 4)
        self.assertTrue(self.attempt(after=changed)['productive'])
        self.assertFalse(self.memory.stalled)
        self.assertFalse(self.memory.exhausted)

    def test_soft_penalty_for_repeating_either_endpoint_expires(self):
        self.attempt(False)
        self.assertEqual(self.cost(), 10)
        self.assertTrue(0 < self.memory.penalty(-0.30, 0, 2, 1) < 10)
        self.assertTrue(0 < self.memory.penalty(1, 1, 0.22, 0) < 10)
        self.assertEqual(self.memory.penalty(1, 1, 2, 1), 0)
        for i in range(8):
            self.memory.record(self.grid, (1, 1, 0, 1.5, 1), True)
            self.memory.observe(self.grid)
        self.assertEqual(self.cost(), 0)

    def test_small_resolution_does_not_trigger_full_map_scan(self):
        class Sparse(object):
            reads = 0

            def __len__(self):
                return 4000**2

            def __getitem__(self, index):
                self.reads += 1
                return -1
        data = Sparse()
        grid = Grid(4000, 4000, 0.01, (-20, -20, 0), data)
        self.memory.record(grid, GOAL, True)
        self.memory.observe(grid)
        self.assertLessEqual(data.reads, 2*27*27)


if __name__ == '__main__':
    unittest.main()
