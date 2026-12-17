"""Run the model on an image, video or local webcam without ROS."""

import argparse
import json
from pathlib import Path

import cv2
import numpy as np

from detector import Detector, MODEL
from vision_common import draw_boxes


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    inputs = parser.add_mutually_exclusive_group(required=True)
    inputs.add_argument("--image", type=Path)
    inputs.add_argument("--video", type=Path)
    inputs.add_argument("--camera", type=int)
    parser.add_argument("--output", type=Path, help="output image or annotated MP4")
    parser.add_argument("--show", action="store_true")
    parser.add_argument("--model", type=Path, default=MODEL)
    parser.add_argument("--conf", type=float, default=.5)
    parser.add_argument("--threads", type=int, default=2)
    parser.add_argument("--max-frames", type=int, default=0)
    args = parser.parse_args()
    if args.max_frames < 0 or (args.camera is not None and not args.max_frames and not args.show):
        parser.error("a camera run needs --show or a positive --max-frames")
    model = Detector(args.model, args.conf, args.threads)
    if args.image:
        image = cv2.imdecode(np.fromfile(str(args.image), dtype=np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            raise RuntimeError("image could not be decoded")
        detections = model.predict(image)
        print(json.dumps(detections))
        if args.output or args.show:
            draw_boxes(image, detections)
        if args.output:
            ok, encoded = cv2.imencode(args.output.suffix, image)
            if not ok:
                raise RuntimeError("output image encoding failed")
            encoded.tofile(str(args.output))
        if args.show:
            cv2.imshow("Can detector", image)
            cv2.waitKey(0)
        return

    source = str(args.video) if args.video else args.camera
    if args.video and args.output and args.video.resolve() == args.output.resolve():
        parser.error("input and output videos must be different")
    capture = cv2.VideoCapture(source)
    if not capture.isOpened():
        raise RuntimeError("cannot open camera or video")
    writer = None
    frames = boxes = 0
    try:
        while not args.max_frames or frames < args.max_frames:
            ok, image = capture.read()
            if not ok:
                break
            detections = model.predict(image)
            frames += 1
            boxes += len(detections)
            if args.output or args.show:
                draw_boxes(image, detections)
            if args.output and writer is None:
                fps = capture.get(cv2.CAP_PROP_FPS)
                fps = fps if np.isfinite(fps) and fps > 0 else 30
                writer = cv2.VideoWriter(str(args.output), cv2.VideoWriter_fourcc(*"mp4v"),
                                         fps, (image.shape[1], image.shape[0]))
                if not writer.isOpened():
                    raise RuntimeError("cannot open output video")
            if writer is not None:
                writer.write(image)
            if args.show:
                cv2.imshow("Can detector", image)
                if cv2.waitKey(1) & 255 in (ord("q"), 27):
                    break
    finally:
        capture.release()
        if writer is not None:
            writer.release()
        if args.show:
            cv2.destroyAllWindows()
    if not frames:
        raise RuntimeError("no frames decoded")
    print(json.dumps({"frames": frames, "boxes": boxes}))


if __name__ == "__main__":
    main()
