"""Export dynamic ONNX from a separately supplied Ultralytics checkpoint."""

import os
from pathlib import Path

import onnx

os.environ.setdefault("YOLO_AUTOINSTALL", "False")
from ultralytics import YOLO

if __name__ == "__main__":
    model = Path(__file__).resolve().parent / "models" / "coke_yolo11n.pt"
    if not model.is_file():
        raise FileNotFoundError("PT weights are not distributed. See perception/README.md.")
    path = YOLO(str(model)).export(format="onnx", imgsz=640, batch=1, dynamic=True,
                                  simplify=False, nms=False, opset=13, device="cpu")
    export = onnx.load(path)
    metadata = {item.key: item.value for item in export.metadata_props}
    # Keep inference and attribution fields without training-machine paths.
    onnx.helper.set_model_props(export, {key: metadata[key] for key in
                               ("author", "license", "stride", "task", "imgsz", "names", "batch")
                               if key in metadata})
    onnx.checker.check_model(export)
    onnx.save(export, path)
