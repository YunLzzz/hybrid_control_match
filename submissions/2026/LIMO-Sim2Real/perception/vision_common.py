"""Geometry and annotations shared by portable and ROS entry points."""

from __future__ import division

import cv2
import numpy as np


def draw_boxes(image, detections):
    for detection in detections:
        x1, y1, x2, y2 = (int(round(v)) for v in detection["bbox_xyxy"])
        text = "{} {:.2f}".format(detection["class"], detection["score"])
        camera = detection.get("point_camera")
        if camera is not None:
            text += " Z={:.2f}m".format(camera["xyz_m"][2])
        cv2.rectangle(image, (x1, y1), (x2, y2), (0, 210, 40), 2)
        cv2.putText(image, text, (x1, max(18, y1 - 5)), cv2.FONT_HERSHEY_SIMPLEX,
                    .55, (0, 210, 40), 2)


def camera_point(image, depth, box, projection, scale):
    """Estimate a point on the can's visible surface from aligned, rectified data."""
    x1, y1, x2, y2 = box
    dx, dy = (x2 - x1) * .15, (y2 - y1) * .15
    xs = slice(max(0, int(np.ceil(x1 + dx))), min(image.shape[1], int(np.floor(x2 - dx))))
    ys = slice(max(0, int(np.ceil(y1 + dy))), min(image.shape[0], int(np.floor(y2 - dy))))
    region = image[ys, xs]
    if region.size == 0:
        return None
    hsv = cv2.cvtColor(region, cv2.COLOR_BGR2HSV)
    hue, saturation = hsv[:, :, 0], hsv[:, :, 1]
    red = ((hue <= 12) | (hue >= 168)) & (saturation >= 75) & (hsv[:, :, 2] >= 35)
    meters = depth[ys, xs].astype(np.float64) * scale
    usable = red & np.isfinite(meters) & (meters >= .15) & (meters <= 6)
    min_pixels = max(8, int(np.ceil(np.count_nonzero(red) * .35)),
                     int(np.ceil(meters.size * .12)))
    if np.count_nonzero(usable) < min_pixels:
        return None
    samples = meters[usable]
    z = np.median(samples)
    if np.percentile(samples, 75) - np.percentile(samples, 25) > max(.04, .05 * z):
        return None
    rows, cols = np.nonzero(usable & (abs(meters - z) <= max(.025, .025 * z)))
    if len(rows) < min_pixels:
        return None
    u, v = xs.start + np.median(cols), ys.start + np.median(rows)
    fx, fy, cx, cy = projection[0], projection[5], projection[2], projection[6]
    return [float((u - cx) * z / fx), float((v - cy) * z / fy), float(z)]


def transform_point(xyz, transform):
    """Apply a ROS Transform from the point's input frame into the target frame."""
    quaternion = transform.rotation
    axis = np.array([quaternion.x, quaternion.y, quaternion.z], dtype=float)
    length = np.sqrt(np.dot(axis, axis) + quaternion.w ** 2)
    if not np.isfinite(length) or length < 1e-9:
        raise ValueError("invalid TF quaternion")
    axis /= length
    w = quaternion.w / length
    offset = transform.translation
    twice_cross = 2 * np.cross(axis, xyz)
    return (xyz + w * twice_cross + np.cross(axis, twice_cross)
            + np.array([offset.x, offset.y, offset.z])).tolist()
