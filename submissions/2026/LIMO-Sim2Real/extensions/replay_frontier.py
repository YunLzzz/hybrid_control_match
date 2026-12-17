#!/usr/bin/env python3
r"""Offline paired decisions from saved LIMO /map bundles; never imports ROS.

From this directory:
  python3 replay_frontier.py --out rerun

Each snapshot starts with empty history. Visibility is a 360-degree geometric
proxy on that snapshot, not measured gain, camera coverage or mission success.
Grid paths are shortest legal 4-neighbor routes, not move_base trajectories.
pose_dt_s = nearest pose timestamp minus map time, capped at ±1 s.
visible_065 and visible_150 count visible connected frontier cells within
0.65 and 1.50 m respectively. Null metrics mean that no goal was selected.
"""
import argparse
import csv
import hashlib
import json
import math
import statistics
import sys
import time
from collections import deque
from pathlib import Path

ROOT = Path(__file__).resolve().parent
SRC = ROOT / "src"
MODULE = SRC / "limo_maze_ros1/frontier.py"
sys.path.insert(0, str(SRC))
import baseline
from limo_maze_ros1 import frontier  # noqa: E402

RADIUS = 0.21
STANDOFF = 0.65
PIXELS = {0: 100, 205: -1, 254: 0}


def read_grid(folder, meta):
    # LIMO's P5 exporter writes three header lines followed by top-down pixels.
    with (folder / "map.pgm").open("rb") as handle:
        magic = handle.readline().strip()
        width, height = map(int, handle.readline().split())
        depth = handle.readline().strip()
        raw = handle.read()
    if (magic != b"P5" or depth != b"255" or len(raw) != width * height
            or not set(raw).issubset(PIXELS)):
        raise ValueError("Expected a trinary LIMO map in " + str(folder))
    cells = tuple(PIXELS[v] for j in reversed(range(height))
                  for v in raw[j*width:(j+1)*width])
    return width, height, meta["resolution_m"], meta["origin"], cells


def bfs(grid, start, allowed):
    if not allowed(start):
        return {}
    distance, queue = {start: 0}, deque([start])
    while queue:
        p = queue.popleft()
        for q in grid.adjacent(p):
            if q not in distance and allowed(q):
                distance[q] = distance[p] + 1
                queue.append(q)
    return distance


def geometry(grid, pose):
    # Independent erosion and BFS. Both policies are checked against the same
    # original clearance model, including 4 cm arrival tolerance plus one ring.
    start = grid.cell(pose)
    free = set(bfs(grid, start, lambda p: grid.value(*p) == 0))
    edges = {p for p in free if any(grid.value(*q) < 0 for q in grid.adjacent(p))}
    layers = int(math.floor(RADIUS / grid.resolution + 0.5 + 1e-9))
    extra = int(math.ceil(0.04 / grid.resolution))
    area = free
    for i in range(layers + extra + 1):
        if i == layers:
            travel = bfs(grid, start, area.__contains__)
        if i == layers + extra:
            parking = area
        area = {(x, y) for x, y in area if all((x+a, y+b) in area
                for a in (-1, 0, 1) for b in (-1, 0, 1))}
    return edges, travel, parking, area


def measure(grid, pose, geometry_data, decision, goal):
    edges, travel, parking, preferred = geometry_data
    result = dict.fromkeys(("x_m", "y_m", "yaw_rad", "frontier_x_m", "frontier_y_m",
                            "travel_steps", "travel_m", "visible_065", "visible_150",
                            "safe_goal", "preferred"))
    if (decision == "goal") != (goal is not None) or (decision == "closed" and edges):
        raise ValueError("Decision inconsistent with map or goal")
    if goal is None:
        return result
    x, y, yaw, ax, ay = goal
    p, anchor = grid.cell((x, y)), grid.cell((ax, ay))
    if not (p in travel and p in parking and anchor in edges and math.isfinite(yaw)
            and math.hypot(x-pose[0], y-pose[1]) >= 0.20 and p != grid.cell(pose)
            and math.hypot(x-ax, y-ay) <= STANDOFF + 1e-8 and grid.line_free(p, anchor)):
        raise ValueError("Goal failed the independent grid checks: " + str(goal))
    visible = [math.hypot(q[0]-p[0], q[1]-p[1]) * grid.resolution for q in edges
               if grid.line_free(p, q)]
    result.update(x_m=x, y_m=y, yaw_rad=yaw, frontier_x_m=ax, frontier_y_m=ay,
                  travel_steps=travel[p], travel_m=travel[p] * grid.resolution,
                  visible_065=sum(d <= 0.65 + 1e-7 for d in visible),
                  visible_150=sum(d <= 1.50 + 1e-7 for d in visible),
                  safe_goal=True, preferred=p in preferred)
    return result


def replay(maps, trajectory, old, repeats):
    with trajectory.open(newline="") as handle:
        poses = [(float(r["unix_s"]), tuple(float(r[k]) for k in ("x_m", "y_m", "yaw_rad")))
                 for r in csv.DictReader(handle)]
    snapshots = [(d, json.loads((d/"targets.json").read_text()))
                 for d in maps.glob("map_*") if d.is_dir()]
    if not poses or not snapshots:
        raise ValueError("Need both trajectory rows and map_* bundles")
    if len({m["map_session"] for _, m in snapshots}) != 1:
        raise ValueError("Supply one map session per trajectory")
    for folder, meta in sorted(snapshots, key=lambda pair: pair[1]["map_stamp_ns"]):
        stamp = meta["map_stamp_ns"] / 1e9
        ts, pose = min(poses, key=lambda sample: abs(sample[0]-stamp))
        if abs(ts-stamp) > 1 or not all(math.isfinite(v) for v in (ts,)+pose):
            raise ValueError("No valid pose within 1 s of " + folder.name)
        params = read_grid(folder, meta)
        grid = old.Grid(*params)
        geom = geometry(grid, pose)
        for name, module, kwargs in (("baseline", old, {}), ("gain", frontier, {"policy": "gain"})):
            timing = []
            candidate_grid = module.Grid(*params)
            for _ in range(repeats):
                begin = time.perf_counter()
                decision, stats, goal = module.choose_frontier(
                    candidate_grid, pose, [], radius=RADIUS, standoff=STANDOFF,
                    heading=pose[2], **kwargs)
                timing.append((time.perf_counter()-begin)*1000)
                if len(timing) > 1 and last_choice != (decision, goal):
                    raise ValueError("Nondeterministic choice in " + folder.name)
                last_choice = (decision, goal)
            row = dict(snapshot=folder.name, map_stamp_ns=meta["map_stamp_ns"],
                       pose_stamp_s=ts, pose_dt_s=ts-stamp, pose_x_m=pose[0],
                       pose_y_m=pose[1], pose_yaw_rad=pose[2], policy=name,
                       decision=decision, stats=stats, elapsed_ms=statistics.median(timing))
            row.update(measure(grid, pose, geom, decision, goal))
            yield row


def equivalent(actual, expected):
    if isinstance(expected, dict):
        return actual.keys() == expected.keys() and all(
            equivalent(actual[k], v) for k, v in expected.items())
    if isinstance(expected, list):
        return len(actual) == len(expected) and all(
            equivalent(a, b) for a, b in zip(actual, expected))
    if isinstance(expected, float):
        return math.isclose(actual, expected, rel_tol=0., abs_tol=1e-8)
    return actual == expected


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--maps", type=Path, default=ROOT / "data/maps")
    parser.add_argument("--trajectory", type=Path, default=ROOT / "data/trajectory.csv")
    parser.add_argument("--out", type=Path, help="Optionally write a fresh CSV and JSON here")
    parser.add_argument("--repeats", type=int, default=3, help="timed calls per snapshot and policy (median)")
    args = parser.parse_args()
    if args.repeats < 1:
        parser.error("--repeats must be positive")
    digest = hashlib.sha256((SRC / "baseline.py").read_bytes()).hexdigest()
    rows = list(replay(args.maps, args.trajectory, baseline, args.repeats))
    result = dict(baseline="a1cfb94", baseline_sha256=digest, radius_m=RADIUS, standoff_m=STANDOFF,
                  gain_sha256=hashlib.sha256(MODULE.read_bytes()).hexdigest(),
                  history="independent, empty", repeats=args.repeats, rows=rows)
    if args.out is None:
        expected = json.loads((ROOT / "results/comparison.json").read_text())
        for key in ("baseline_sha256", "gain_sha256", "radius_m", "standoff_m", "history"):
            if result[key] != expected[key]:
                raise SystemExit("Reference mismatch: " + key)
        if len(rows) != len(expected["rows"]):
            raise SystemExit("Different number of decisions")
        for row, saved in zip(rows, expected["rows"]):
            for key, value in saved.items():
                if key == "elapsed_ms":
                    continue
                if not equivalent(row[key], value):
                    raise SystemExit("{} {} changed: {}".format(row["snapshot"], row["policy"], key))
        print("Verified {} paired snapshots (timing excluded)".format(len(rows)//2))
        return
    if args.out.resolve() == (ROOT / "results").resolve():
        parser.error("Choose a new output directory to protect the reference files")
    args.out.mkdir(parents=True, exist_ok=True)
    (args.out/"comparison.json").write_text(json.dumps(result, indent=2, allow_nan=False)+"\n")
    with (args.out/"comparison.csv").open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
        writer.writeheader()
        for row in rows:
            writer.writerow(dict(row, stats=json.dumps(row["stats"], sort_keys=True)))
    print("Compared {} snapshots in {}".format(len(rows)//2, args.out))


if __name__ == "__main__":
    main()
