"""Print a reference profile or compare a local ROS 1 parameter dump, offline."""
from __future__ import print_function

import argparse
import json
import sys


# Selected settings from the field launches and preflight checks. This is a
# reference for comparison, not a launch file or a complete parameter server.
REFERENCE = {
    '/slam_gmapping/delta': 0.05,
    '/slam_gmapping/map_update_interval': 5.0,
    '/move_base/base_global_planner': 'navfn/NavfnROS',
    '/move_base/base_local_planner': 'base_local_planner/TrajectoryPlannerROS',
    '/move_base/global_costmap/static_layer/map_topic': '/map',
    '/move_base/NavfnROS/allow_unknown': False,
    '/move_base/global_costmap/footprint_padding': 0.01,
    '/move_base/local_costmap/footprint_padding': 0.01,
    '/move_base/TrajectoryPlannerROS/max_vel_x': 0.12,
    '/move_base/TrajectoryPlannerROS/min_vel_x': 0.055,
    '/move_base/TrajectoryPlannerROS/xy_goal_tolerance': 0.04,
    '/move_base/TrajectoryPlannerROS/yaw_goal_tolerance': 0.60,
    '/limo_maze_explorer/robot_radius_m': 0.21,
    '/limo_maze_explorer/goal_timeout_s': 150.0,
    '/limo_maze_explorer/mission_timeout_s': 1500.0,
    '/limo_maze_explorer/require_perception': True,
}


def lookup(params, key):
    # Accept either an absolute-name dictionary or a root-level rosparam dump.
    if key in params:
        return params[key]
    for part in key.strip('/').split('/'):
        if not isinstance(params, dict) or part not in params:
            return None
        params = params[part]
    return params


def mismatches(params):
    for key in sorted(REFERENCE):
        expected, value = REFERENCE[key], lookup(params, key)
        if isinstance(expected, float):
            matches = (type(value) in (int, float) and abs(value - expected) <= 1e-6)
        elif isinstance(expected, bool):
            matches = value is expected
        else:
            matches = value == expected
        if not matches:
            yield key


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', metavar='LOCAL_YAML', help='compare a previously saved root dump')
    args = parser.parse_args()
    if not args.check:
        print(json.dumps(REFERENCE, indent=2, sort_keys=True))
        return 0
    try:
        import yaml
    except ImportError:
        parser.error('--check requires PyYAML')
    try:
        with open(args.check, 'rb') as source:
            params = yaml.safe_load(source)
    except (IOError, yaml.YAMLError):
        parser.error('cannot read the local parameter dump as YAML')
    if not isinstance(params, dict):
        parser.error('expected a parameter dictionary')
    differences = list(mismatches(params))
    for key in differences:
        print('Missing or different: %s (reference %s)' % (key, REFERENCE[key]))
    print('%d of %d reference settings matched.' % (len(REFERENCE) - len(differences), len(REFERENCE)))
    return int(bool(differences))


if __name__ == '__main__':
    sys.exit(main())
