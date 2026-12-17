"""Recheck saved results offline. This program does not communicate with ROS."""
from pathlib import Path
import json
import statistics
import cv2
import numpy as np

data = Path(__file__).resolve().parents[1] / 'data'
samples = json.loads((data / 'bench/results.json').read_text())
scores = [max(d['score'] for d in frame if d['class'] == 'coke_can')
          for frame in samples if any(d['class'] == 'coke_can' for d in frame)]
print('Detected frames / frames, median score:', len(scores), len(samples), statistics.median(scores))
metadata = json.loads((data / 'map/targets.json').read_text())
print('Transformed observations:', metadata['observations']['valid_transformed_observations'])
for target in metadata['targets']:
    print('Target ID, hits, x, y:', target['uid'], target['hits'], target['x'], target['y'])
grid = cv2.imread(str(data / 'map/map.pgm'), cv2.IMREAD_GRAYSCALE)[::-1].copy()
resolution = metadata['resolution_m']
x, y, theta = metadata['origin']
assert theta == 0
start = (int(-x/resolution), int(-y/resolution))
free = (grid == 254).astype('uint8')
assert free[start[1], start[0]] == 1
cv2.floodFill(free, None, start, 2, flags=4)
cross = cv2.getStructuringElement(cv2.MORPH_CROSS, (3, 3))
near_unknown = cv2.dilate((grid == 205).astype('uint8'), cross)
print('Free area (m²), frontier cells:', (free == 2).sum()*resolution**2,
      np.count_nonzero((free == 2) & (near_unknown != 0)))
# Intentionally include unknown cells here to test whether they are reachable.
distance = cv2.distanceTransform((grid != 0).astype('uint8'), cv2.DIST_L2, cv2.DIST_MASK_PRECISE)
clear = (distance * resolution >= .21).astype('uint8')
assert clear[start[1], start[0]] == 1
cv2.floodFill(clear, None, start, 2, flags=8)
print('Connected cells with 21 cm clearance, unknown subset:',
      np.count_nonzero(clear == 2), np.count_nonzero((clear == 2) & (grid == 205)))
