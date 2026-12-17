"""Rerun the 60 RGB frames and compare with saved detections, without ROS."""
import json
from pathlib import Path
from statistics import median

import cv2

from detector import Detector

BENCH = Path(__file__).resolve().parents[1] / "reports/2026-12-09/data/bench"


def main():
    reference = json.loads((BENCH / "results.json").read_text(encoding="utf-8"))
    if len(reference) != 60 or any(len(frame) != 1 for frame in reference):
        raise ValueError("Expected one reference box in each of 60 archived frames")
    detector = Detector()
    scores = []
    max_px = max_score = 0.0
    for index, (expected,) in enumerate(reference):
        path = BENCH / f"{index:03}.jpg"
        image = cv2.imread(str(path))
        if image is None:
            raise FileNotFoundError(f"Cannot decode {path}")
        boxes = detector.predict(image)
        if len(boxes) != 1 or boxes[0]["class"] != expected["class"]:
            raise ValueError(f"{path.name}: detection count or class changed")
        actual = boxes[0]
        scores.append(actual["score"])
        error = max(abs(a - b) for a, b in zip(actual["bbox_xyxy"], expected["bbox_xyxy"]))
        max_px = max(max_px, error)
        max_score = max(max_score, abs(actual["score"] - expected["score"]))

    print(f"{len(scores)} frames, 1 box each, median score {median(scores):.6f}")
    print(f"Max difference from saved outputs: {max_px:.6g} px, {max_score:.6g} score")
    # Allow small numerical differences between CPU runtimes. No ground truth is used.
    if max_px > 1.0 or max_score > 0.001:
        raise SystemExit("Difference exceeds replay tolerance (1 px or 0.001 score)")


if __name__ == "__main__":
    main()
