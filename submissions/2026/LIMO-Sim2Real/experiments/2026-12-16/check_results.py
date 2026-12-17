"""Offline consistency checks for the saved run. Requires Pillow, no ROS or weights."""
import csv
from datetime import datetime
import hashlib
import json
from pathlib import Path

from PIL import Image

BASE = Path(__file__).resolve().parent


def read(name):
    return json.loads((BASE / name).read_text(encoding="utf-8"))


def table(name):
    with (BASE / name).open(encoding="utf-8", newline="") as stream:
        return list(csv.DictReader(stream))


def check_map(review):
    assert len(review["raw_sha256"]) == 4
    for name, digest in review["raw_sha256"].items():
        assert hashlib.sha256((BASE / "raw" / name).read_bytes()).hexdigest() == digest, name
    with Image.open(BASE / "raw/map.pgm") as pgm, Image.open(BASE / "map.png") as png:
        assert pgm.mode == png.mode == "L"
        assert pgm.size == png.size and pgm.tobytes() == png.tobytes()
    original = (BASE / "raw/map.yaml").read_text()
    assert original.replace("image: map.pgm", "image: map.png") == (BASE / "map.yaml").read_text()
    print("OK  4 SHA-256 checks, PGM and PNG pixels, map geometry")


def check_targets(review):
    raw = read("raw/targets.json")
    final = read("targets.json")
    for key in ("origin", "frame_id", "resolution_m", "map_session", "map_stamp_ns", "observations"):
        assert raw[key] == final[key], key
    assert review["map_session"] == final["map_session"]
    assert raw["confirmed_target_count"] == len(raw["targets"]) == 3
    assert raw["observations"]["valid_transformed_observations"] == 104
    keep = review["accepted_uids"]
    assert keep == [2, 3]
    assert [t for t in raw["targets"] if t["uid"] in keep] == final["targets"]
    assert [t for t in raw["targets"] if t["uid"] not in keep] == review["removed_targets"]
    assert len(keep) == final["confirmed_target_count"] == int((BASE / "targets.txt").read_text())
    rows = table("coordinates.csv")
    assert len(rows) == len(keep)
    for target, row in zip(final["targets"], rows):
        assert int(row["uid"]) == target["uid"] and int(row["observations"]) == target["hits"]
        for axis in "xyz":
            assert abs(float(row[axis + "_m"]) - target[axis]) <= 0.00000051
    print("OK  104 observations, 3 candidates, 2 reviewed targets and CSV coordinates")


def check_navigation(review):
    start = read("startup.json")
    mission = read("mission.json")
    log = read("navigation-goals.json")
    assert log["map_session"] == review["map_session"]
    goals, rows = log["goals"], table("goals.csv")
    assert start["reason"] == "base_not_in_free_space" and not start["goals"]
    assert mission["reason"] == "frontiers_without_new_safe_goal"
    assert mission["stop_confirmed"] and not mission["navigation_complete"]
    assert not mission["bundle_saved"] and mission["last_geometry"]["frontier_cells"] == 41
    assert len(goals) == len(rows) == 17 and len(mission["goals"]) == 16
    assert goals[0]["source"] == "waypoint"
    for i, (goal, row) in enumerate(zip(goals, rows)):
        assert goal["seq"] == i + 1 == int(row["id"])
        assert goal["status"] == 3 == int(row["action_status"])
        assert row["source"] == ("frontier" if i else "waypoint")
        for axis, col in [("x", "x_m"), ("y", "y_m"), ("yaw", "yaw_rad")]:
            assert abs(goal[axis] - float(row[col])) <= 0.00000051
            if i:
                automatic = mission["goals"][i - 1]
                assert automatic["action_status"] == 3
                assert abs(goal[axis] - automatic[axis]) < 1e-6
        for key, col in [("stamp", "sent"), ("finished", "finished")]:
            assert abs(goal[key] - datetime.fromisoformat(row[col]).timestamp()) < 0.0011
        assert abs(goal["finished"] - goal["stamp"] - float(row["duration_s"])) < 0.00051
    track = [json.loads(line) for line in (BASE / "trajectory.jsonl").read_text().splitlines()]
    gaps = [b[0] - a[0] for a, b in zip(track, track[1:])]
    assert len(track) == 1332 and min(gaps) > 0
    print("OK  1 waypoint + 16 frontier goals, 17 arrivals, 1332 poses, max gap %.1f s" % max(gaps))


def check_evidence():
    # Project in the original RGB image. The public JPEG omits the top 208 rows.
    records = {r["stamp_ns"]: r for r in read("observations.json")}
    camera = read("calibration.json")
    k = camera["K"]
    assert camera["wh"] == [640, 480] and not any(camera["D"])
    for uid, stamp in [(2, 1797428911274828693), (3, 1797429142572803820)]:
        sample = records[stamp]
        frame, x, y, z = sample["optical_point"]
        assert frame == camera["frame"] and z > 0
        u, v = k[0] * x / z + k[2], k[4] * y / z + k[5]
        left, top, right, bottom = sample["boxes"][0]["bbox_xyxy"]
        assert left <= u <= right and top <= v <= bottom
        with Image.open(BASE / ("evidence/%02d.jpg" % uid)) as photo:
            assert photo.size == (640, 272) and 208 <= v < 480
            photo.verify()
        print("OK  %02d optical point projects inside RGB box at (%.1f, %.1f)" % (uid, u, v))


if __name__ == "__main__":
    if not __debug__:
        raise SystemExit("Run without -O so validation assertions are enabled.")
    metadata = read("review.json")
    check_map(metadata)
    check_targets(metadata)
    check_navigation(metadata)
    check_evidence()
