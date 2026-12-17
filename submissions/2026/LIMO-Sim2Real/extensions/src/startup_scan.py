#!/usr/bin/env python
"""Offline sweep state machine and geometry checks. No ROS adapter."""
from __future__ import division, print_function

import math
import os
import time
from limo_maze_ros1.frontier import Grid, finite

clock = getattr(time, 'monotonic', lambda: os.times()[4])


class Blocked(Exception):
    pass


def need(ok, reason):
    if not ok:
        raise Blocked(reason)


class Turn(object):
    """Integrate signed odometry increments across the -pi/pi discontinuity."""
    def __init__(self, x, y, heading, now):
        self.x, self.y, self.heading = x, y, heading
        self.start = self.progress_at = now
        self.angle = self.progress = 0.0

    def advance(self, x, y, heading, now):
        need(now - self.start <= 40., 'rotation timeout')
        need(math.hypot(x-self.x, y-self.y) <= .045, 'rotation drift')
        step = heading - self.heading
        step = math.atan2(math.sin(step), math.cos(step))
        need(abs(step) <= .5, 'odometry jump')
        self.angle += step
        self.heading = heading
        need(self.angle >= self.progress - .10, 'wrong rotation direction')
        need(now - self.progress_at <= 4., 'rotation stalled')
        if self.angle >= self.progress + .06:
            self.progress, self.progress_at = self.angle, now
        return self.angle >= 2*math.pi - .02


def check_scan(scan, offset_x, offset_y, angle):
    need(all(finite(v) for v in (offset_x, offset_y, angle, scan.angle_min,
         scan.angle_increment, scan.range_min, scan.range_max))
         and scan.angle_increment != 0 and 0 <= scan.range_min < scan.range_max,
         'invalid laser geometry')
    count, nearest = 0, float('inf')
    for i, distance in enumerate(scan.ranges):
        if not (0 < distance and scan.range_min <= distance <= scan.range_max):
            continue
        bearing = angle + scan.angle_min + i*scan.angle_increment
        count += 1
        nearest = min(nearest, math.hypot(offset_x+distance*math.cos(bearing),
                                          offset_y+distance*math.sin(bearing)))
    need(count >= 80, 'insufficient laser returns')
    # Existing scan-turn.py envelope applies only to the stationary sweep.
    need(nearest >= .265, 'rotation clearance %.3f m' % nearest)
    return nearest


def footprint_patch(grid, start_pose):
    """Certify just the isolated unknown island under the initial LIMO body.

    Use the actual pre-turn TF, never the post-turn heading or a guessed origin.
    Require every cell corner inside 322 x 220 mm, with 2 mm inset. A connected
    area extending outside that footprint or abutting a wall is not a blind spot.
    """
    x, y, angle = start_pose
    c, s = math.cos(angle), math.sin(angle)
    # A completed scan can clear the center but leave off-center blind cells.
    # Seed every unknown whose center lies under the body. The flood fill
    # below still requires full corner containment and an all-free boundary.
    u0, v0 = grid.cell((x, y))
    reach = int(math.ceil(.196/grid.resolution))
    pending, seen = [], set()
    for i in range(u0-reach,u0+reach+1):
        for j in range(v0-reach,v0+reach+1):
            if grid.value(i,j) != -1:
                continue
            u, v = grid.world((i,j))
            if abs((u-x)*c+(v-y)*s) < .159 and abs((v-y)*c-(u-x)*s) < .108:
                pending.append((i,j))
    while pending:
        i, j = pending.pop()
        if (i, j) in seen:
            continue
        if not (0 <= i < grid.width and 0 <= j < grid.height):
            return []
        seen.add((i, j))
        for a in (-.5, .5):
            for b in (-.5, .5):
                u, v = grid.world((i+a, j+b))
                if (abs((u-x)*c+(v-y)*s) >= .159 - 1e-9 or
                        abs((v-y)*c-(u-x)*s) > .108):
                    return []
        for a in (-1, 0, 1):
            for b in (-1, 0, 1):
                value = grid.value(i+a, j+b)
                if value == -1:
                    pending.append((i+a, j+b))
                elif value != 0:
                    return []
    return [grid.world(cell) for cell in sorted(seen)]


def planning_grid(grid, patch):
    """Apply only the original cells. Preserve every occupancy measurement."""
    if not patch:
        return grid
    cells = set()
    for point in patch:
        i, j = grid.cell(point)
        x, y = grid.world((i, j))
        if (not (0 <= i < grid.width and 0 <= j < grid.height)
                or math.hypot(x-point[0], y-point[1]) > .0001
                or grid.value(i, j) not in (-1, 0)):
            return grid
        cells.add((i,j))
    for i,j in cells:
        for a in (-1, 0, 1):
            for b in (-1, 0, 1):
                if (i+a,j+b) not in cells and grid.value(i+a,j+b) != 0:
                    return grid
    data = list(grid.data)
    for i, j in cells:
        data[i+j*grid.width] = 0
    return Grid(grid.width, grid.height, grid.resolution,
                (grid.x, grid.y, math.atan2(grid.s,grid.c)), data)


def require_free_start(grid, point, radius):
    # Same square erosion and rounding as the deployed frontier.choose_frontier.
    x, y = grid.cell(point)
    n = int(math.floor(radius/grid.resolution + .5 + 1e-9))
    need(grid.value(x, y) == 0, 'base_not_in_free_space')
    for i in range(x-n, x+n+1):
        for j in range(y-n, y+n+1):
            need(grid.value(i, j) == 0, 'base_footprint_not_clear')


def run(io, radius):
    """No navigation handoff until a post-stop map and measured rest agree."""
    try:
        io.wait_ready()
        x, y, a, stamp, still = io.sample()
        need(still, 'not stationary at start')
        turn = Turn(x, y, a, clock())
        print('SWEEP start, rotation only')
        report = 1
        while True:
            x, y, a, stamp, still = io.sample()
            if turn.advance(x, y, a, clock()):
                break
            if turn.angle >= report * math.pi/2:
                print('SWEEP passed', report * 90, 'degrees')
                report += 1
            io.spin()
            time.sleep(.05)
    finally:
        io.stop()
    print('SWEEP brake at %.1f degrees' % math.degrees(turn.angle))
    deadline = clock()+5.
    count, since, last = 0, None, stamp
    while True:
        need(clock() < deadline, 'stop unconfirmed')
        x, y, a, stamp, still = io.sample()
        need(math.hypot(x-turn.x, y-turn.y) <= .045, 'drift at stop')
        if not still:
            count, since = 0, None
        elif stamp > last:
            since = clock() if since is None else since
            count += 1
            if count >= 4 and clock()-since >= .35:
                break
        last = stamp
        time.sleep(.05)
    need(abs(math.atan2(math.sin(a-turn.heading), math.cos(a-turn.heading))) < .20,
         'rotation overrun')
    print('SWEEP stationary, waiting for a fresh map')
    after = io.now()
    deadline = clock()+20.
    reason = 'no fresh post-stop map'
    while clock() < deadline:
        x, y, a, stamp, still = io.sample()
        need(still and math.hypot(x-turn.x, y-turn.y) <= .045, 'moved after stopping')
        result = io.new_map(after)
        if result is not None:
            grid, pose, after = result
            try:
                require_free_start(grid, pose, radius)
            except Blocked as error:
                reason = str(error)
                print('SWEEP map not ready:', reason)
            else:
                print('SWEEP READY map_stamp=%.6f radius=%.3f' % (after, radius))
                return grid, pose
        time.sleep(.10)
    raise Blocked(reason)
