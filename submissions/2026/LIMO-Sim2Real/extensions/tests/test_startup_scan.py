"""Offline startup checks using synthetic odometry, maps and a virtual clock."""
from __future__ import division

import math
import unittest

from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))
import startup_scan
from limo_maze_ros1.frontier import Grid
from startup_scan import Turn, check_scan, require_free_start, Blocked


class Scan(object):
    def __init__(self, count=360):
        self.angle_min = -math.pi
        self.angle_increment = 2 * math.pi / count
        self.range_min = 0.05
        self.range_max = 8.0
        self.ranges = [1.0] * count


class TestTurn(unittest.TestCase):
    def test_forward_across_wrap_stops_after_one_lap(self):
        for initial in (3.1, -3.1, 0.0):
            turn = Turn(2.0, -1.0, initial, 100.0)
            for i in range(1, 65):
                angle = initial + (2 * math.pi - 0.01) * i / 64
                yaw = math.atan2(math.sin(angle), math.cos(angle))
                done = turn.advance(2.0, -1.0, yaw, 100.0 + 0.4 * i)
                self.assertIs(done, i == 64)

    def test_reverse_across_wrap(self):
        turn = Turn(0, 0, -3.1, 0)
        self.assertRaises(Blocked, turn.advance, 0, 0, 2.9, 0.5)

    def test_timeout_while_making_progress(self):
        turn = Turn(0, 0, 0, 10)
        for i in range(1, 40):
            self.assertFalse(turn.advance(0, 0, i * 0.075, 10 + i))
        self.assertRaises(Blocked, turn.advance, 0, 0, 3.0, 50.1)

    def test_stationary(self):
        turn = Turn(0, 0, 0, 0)
        self.assertRaises(Blocked, turn.advance, 0, 0, 0, 4.2)

    def test_accumulated_diagonal_drift(self):
        turn = Turn(0, 0, 0, 0)
        self.assertFalse(turn.advance(0.02, 0.02, 0.1, 0.4))
        self.assertRaises(Blocked, turn.advance, 0.033, 0.033, 0.2, 0.8)

    def test_yaw_jump(self):
        turn = Turn(0, 0, 0, 0)
        self.assertRaises(Blocked, turn.advance, 0, 0, 0.51, 0.2)


class TestScan(unittest.TestCase):
    def test_only_finite_in_range_returns_count(self):
        scan = Scan(85)
        scan.ranges[80:] = [float('inf'), float('-inf'), float('nan'), 0.01, 9.0]
        check_scan(scan, 0, 0, 0)
        scan.ranges[79] = float('nan')
        self.assertRaises(Blocked, check_scan, scan, 0, 0, 0)

    def test_no_returns(self):
        scan = Scan()
        scan.ranges = [float('inf')] * 360
        self.assertRaises(Blocked, check_scan, scan, 0, 0, 0)

    def test_radius_boundary(self):
        scan = Scan()
        scan.ranges[180] = 0.265
        check_scan(scan, 0, 0, 0)
        scan.ranges[180] = 0.264
        self.assertRaises(Blocked, check_scan, scan, 0, 0, 0)

    def test_translation_in_base_frame(self):
        scan = Scan()
        scan.ranges[180] = 0.2
        check_scan(scan, 0.1, 0, 0)
        scan.ranges[0] = 0.32
        self.assertRaises(Blocked, check_scan, scan, 0.1, 0, 0)

    def test_rotation_before_lateral_translation(self):
        scan = Scan()
        scan.ranges[180] = 0.32
        check_scan(scan, 0, 0.1, math.pi / 2)
        self.assertRaises(Blocked, check_scan, scan, 0, 0.1, -math.pi / 2)


class TestFreeStart(unittest.TestCase):
    def setUp(self):
        self.grid = Grid(13, 13, 0.05, (-1.7, 2.1, 0.38), [0] * 169)
        self.pose = self.grid.world((6, 6))

    def test_clear_first_four_rings_only(self):
        self.grid.data[6 * 13 + 11] = 100
        for radius in (0.21, 0.224):
            require_free_start(self.grid, self.pose, radius)

    def test_center_unknown_or_occupied(self):
        for value in (-1, 100):
            self.grid.data[6 * 13 + 6] = value
            for radius in (0.21, 0.224):
                self.assertRaises(Blocked, require_free_start, self.grid, self.pose, radius)

    def test_axis_and_corner_of_fourth_ring(self):
        for x, y in ((2, 6), (10, 10), (6, 10), (2, 2)):
            for value in (-1, 100):
                self.grid.data[y * 13 + x] = value
                for radius in (0.21, 0.224):
                    self.assertRaises(Blocked, require_free_start, self.grid, self.pose, radius)
                self.grid.data[y * 13 + x] = 0

    def test_outside_map_is_unknown(self):
        self.assertRaises(Blocked, require_free_start, self.grid, self.grid.world((3, 6)), 0.21)


class FakeClock(object):
    def __init__(self):
        self.elapsed = 0.

    def __call__(self):
        return self.elapsed

    def sleep(self, seconds):
        self.elapsed += seconds
        if self.elapsed > 70:
            raise AssertionError('virtual deadline exceeded')


class FakeIO(object):
    def __init__(self, clock):
        self.clock = clock
        self.ready = self.disconnect = self.freeze_stamp = False
        self.angle = 0.
        self.stopped_at = None
        self.rest_delay = .2
        self.maps = []  # (seconds after braking, occupancy on the fourth ring)
        self.requests = []

    def wait_ready(self):
        self.ready = True

    def now(self):
        return 1000. + self.clock()

    def sample(self):
        if not self.ready:
            raise AssertionError('sample before readiness')
        if self.disconnect and self.angle > 1.:
            raise Blocked('scan stale')
        stamp = self.now()
        still = self.angle == 0
        if self.stopped_at is not None:
            still = stamp - self.stopped_at >= self.rest_delay
            if self.freeze_stamp:
                stamp = self.stopped_at
        heading = math.atan2(math.sin(self.angle), math.cos(self.angle))
        return 0., 0., heading, int(stamp * 1e9), still

    def spin(self):
        if self.stopped_at is not None:
            raise AssertionError('motion after braking')
        self.angle += .24 * .05

    def stop(self):
        self.stopped_at = self.now()

    def new_map(self, after):
        self.requests.append(after)
        for delay, value in self.maps:
            stamp = self.stopped_at + delay
            if after < stamp <= self.now():
                grid = Grid(13, 13, .05, (-1., 1., 0.), [0] * 169)
                grid.data[10 * 13 + 10] = value
                return grid, grid.world((6, 6)), stamp
        return None


class TestStartupFlow(unittest.TestCase):
    def setUp(self):
        self.addCleanup(setattr, startup_scan, 'clock', startup_scan.clock)
        self.addCleanup(setattr, startup_scan, 'time', startup_scan.time)
        startup_scan.clock = startup_scan.time = FakeClock()
        self.io = FakeIO(startup_scan.clock)

    def check_blocked(self, reason):
        with self.assertRaises(Blocked) as caught:
            startup_scan.run(self.io, .21)
        self.assertIn(reason, str(caught.exception))
        self.assertIsNotNone(self.io.stopped_at)

    def test_complete_turn_then_measured_rest_then_new_clear_map(self):
        self.io.maps = [(.1, 0), (.8, -1), (1.2, 0)]
        startup_scan.run(self.io, .21)
        self.assertAlmostEqual(self.io.angle, 2 * math.pi, delta=.02)
        brake = self.io.stopped_at
        self.assertGreaterEqual(self.io.requests[0], brake + self.io.rest_delay + .35 - 1e-8)
        self.assertIn(brake + .8, self.io.requests)
        self.assertGreaterEqual(self.io.now(), brake + 1.2)

    def test_unknown_fourth_ring_blocks_handoff(self):
        self.io.maps = [(.8, -1)]
        self.check_blocked('base_footprint_not_clear')

    def test_only_map_during_braking_is_too_old(self):
        self.io.maps = [(.1, 0)]
        self.check_blocked('no fresh post-stop map')

    def test_stale_odometry_cannot_confirm_rest(self):
        self.io.freeze_stamp = True
        self.io.maps = [(.8, 0)]
        self.check_blocked('stop unconfirmed')
        self.assertFalse(self.io.requests)

    def test_still_moving_blocks_map_check(self):
        self.io.rest_delay = 6.
        self.check_blocked('stop unconfirmed')
        self.assertFalse(self.io.requests)

    def test_stream_loss_during_turn_brakes_immediately(self):
        self.io.disconnect = True
        self.check_blocked('scan stale')
        self.assertLess(self.io.angle, 1.02)
        self.assertFalse(self.io.requests)


class TestFootprintPatch(unittest.TestCase):
    def setUp(self):
        from startup_scan import footprint_patch, planning_grid
        self.patch_for = footprint_patch
        self.plan = planning_grid
        self.start = (0., 0., 0.)
        self.grid = Grid(20, 20, .05, (-.5, -.5, 0.), [0] * 400)
        self.cells = [(x, y) for x in range(9, 12) for y in range(8, 11)]
        for x, y in self.cells:
            self.grid.data[20 * y + x] = -1

    def test_offcenter_three_cells_after_scan_with_clear_center(self):
        self.grid.data[:] = [0]*400
        for x in (8, 9, 10):
            self.grid.data[11*20+x] = -1
        cells = self.patch_for(self.grid, (0., -.0015625, 0.))
        self.assertEqual(len(cells), 3)
        require_free_start(self.plan(self.grid, cells), (-.042, .145), .21)
        self.grid.data[11*20+7] = 100
        self.assertFalse(self.patch_for(self.grid, (0., -.0015625, 0.)))

    def test_patch_contains_exactly_nine_world_centers(self):
        patch = self.patch_for(self.grid, self.start)
        self.assertIsInstance(patch, list)
        self.assertEqual(len(patch), 9)
        self.assertEqual(set(patch), set(self.grid.world(p) for p in self.cells))
        self.assertEqual(self.grid.data.count(-1), 9)

    def test_corners_must_fit_rotated_body_even_if_centers_fit(self):
        # At 45 degrees the extreme lateral distances are 0.106 m for
        # the cell center and 0.141 m for its outer corner.
        self.assertEqual(self.patch_for(self.grid, (0., 0., math.pi / 4)), [])

    def test_two_millimeter_inset(self):
        self.assertEqual(len(self.patch_for(self.grid, (0., .007, 0.))), 9)
        self.assertEqual(self.patch_for(self.grid, (0., .009, 0.)), [])
        self.grid.data[9 * 20 + 12] = -1  # forward edge at +0.15 m
        self.assertEqual(len(self.patch_for(self.grid, (-.008, 0., 0.))), 10)
        self.assertEqual(self.patch_for(self.grid, (-.010, 0., 0.)), [])

    def test_diagonal_contact_with_obstacle_or_outside_unknown(self):
        for value in (100, -1):
            self.grid.data[7 * 20 + 8] = value
            self.assertEqual(self.patch_for(self.grid, self.start), [])

    def test_do_not_trim_component_extending_beyond_body(self):
        self.grid.data[7 * 20 + 10] = -1
        self.assertEqual(self.patch_for(self.grid, self.start), [])

    def test_planning_copy_only_fills_remaining_patch_unknowns(self):
        patch = self.patch_for(self.grid, self.start)
        self.grid.data[9 * 20 + 10] = 0
        self.grid.data[0] = -1
        self.grid.data[1] = 100
        original = list(self.grid.data)
        planned = self.plan(self.grid, patch)
        self.assertIsInstance(planned, Grid)
        self.assertEqual(list(planned.data), [-1, 100] + [0] * 398)
        self.assertEqual(self.grid.data, original)

    def test_new_obstacle_or_unknown_neighbor_disables_entire_patch(self):
        patch = self.patch_for(self.grid, self.start)
        original = list(self.grid.data)
        for x, y, value in ((10, 9, 100), (8, 7, -1), (12, 11, 100)):
            self.grid.data[:] = original
            self.grid.data[20 * y + x] = value
            before = list(self.grid.data)
            self.assertEqual(list(self.plan(self.grid, patch).data), before)
            self.assertEqual(self.grid.data, before)

    def test_world_patch_survives_integral_grid_origin_shift(self):
        patch = self.patch_for(self.grid, self.start)
        shifted = Grid(20, 20, .05, (-.55, -.4, 0.), [0] * 400)
        for x, y in self.cells:
            shifted.data[20 * (y - 2) + x + 1] = -1
        planned = self.plan(shifted, patch)
        self.assertEqual(list(planned.data), [0] * 400)
        self.assertEqual(shifted.data.count(-1), 9)


if __name__ == '__main__':
    unittest.main()
