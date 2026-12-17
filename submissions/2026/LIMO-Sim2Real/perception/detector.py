"""Inference for a separately supplied single-class, dynamic-shape YOLO11n ONNX."""

from pathlib import Path

import cv2
import numpy as np
import onnxruntime as ort

MODEL = Path(__file__).resolve().parent / "models" / "coke_yolo11n.onnx"
LABEL = "coke_can"


class Detector:
    def __init__(self, model=MODEL, confidence=0.5, threads=2):
        if not Path(model).is_file():
            raise FileNotFoundError("ONNX weights are not distributed. See perception/README.md.")
        if not 0 < confidence <= 1 or threads < 1:
            raise ValueError("invalid score threshold or thread count")
        cv2.setNumThreads(1)
        options = ort.SessionOptions()
        options.intra_op_num_threads = threads
        options.inter_op_num_threads = 1
        self.session = ort.InferenceSession(str(model), options, providers=["CPUExecutionProvider"])
        self.input_name = self.session.get_inputs()[0].name
        self.confidence = confidence

    def predict(self, image):
        height, width = image.shape[:2]
        ratio = 640 / max(height, width)
        size = round(width * ratio), round(height * ratio)
        horizontal, vertical = ((640 - s) % 32 / 2 for s in size)
        left, top = round(horizontal - .1), round(vertical - .1)
        if size != (width, height):
            image = cv2.resize(image, size, interpolation=cv2.INTER_LINEAR)
        padded = cv2.copyMakeBorder(image, top, round(vertical + .1), left,
                                    round(horizontal + .1), cv2.BORDER_CONSTANT, value=(114, 114, 114))
        rgb_chw = np.ascontiguousarray(padded[:, :, ::-1].transpose(2, 0, 1)[None], dtype=np.float32)
        raw = self.session.run(None, {self.input_name: rgb_chw / np.float32(255)})[0]
        if raw.ndim != 3 or raw.shape[:2] != (1, 5):
            raise ValueError("expected raw YOLO single-class output [1, 5, N]")
        candidates = raw[0].T
        candidates = candidates[candidates[:, 4] > self.confidence]
        if not len(candidates):
            return []
        xywh = candidates[:, :4].copy()
        xywh[:, :2] -= xywh[:, 2:] / 2
        scores = candidates[:, 4].tolist()
        kept = cv2.dnn.NMSBoxes(xywh.tolist(), scores, self.confidence, .7)
        result = []
        for index in np.asarray(kept).reshape(-1)[:100]:
            x, y, w, h = xywh[int(index)]
            box = (np.array([x, y, x + w, y + h]) - [left, top, left, top]) / ratio
            box = np.clip(box, 0, [width, height, width, height])
            if box[2] > box[0] and box[3] > box[1]:
                result.append({"class": LABEL, "score": scores[int(index)], "bbox_xyxy": box.tolist()})
        return result
