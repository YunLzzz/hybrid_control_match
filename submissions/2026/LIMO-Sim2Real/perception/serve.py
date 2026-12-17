"""Serve single-frame ONNX inference to a local ROS adapter."""

import argparse
from http.server import BaseHTTPRequestHandler, HTTPServer
import json
from pathlib import Path
from time import perf_counter

import cv2
import numpy as np

from detector import Detector, MODEL

MAX_BYTES = 8 * 1024 * 1024


class RequestHandler(BaseHTTPRequestHandler):
    def setup(self):
        super().setup()
        self.connection.settimeout(5)

    def respond(self, status, value):
        payload = json.dumps(value, allow_nan=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(payload)))
        self.end_headers()
        self.wfile.write(payload)

    def do_GET(self):
        if self.path == "/health":
            self.respond(200, {"ready": True, "schema": 1, "class": "coke_can"})
        else:
            self.respond(404, {"error": "unknown route"})

    def do_POST(self):
        if self.path != "/detect":
            self.respond(404, {"error": "unknown route"})
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
        except ValueError:
            length = 0
        if not 0 < length <= MAX_BYTES:
            self.respond(400, {"error": "invalid image length"})
            return
        try:
            image = cv2.imdecode(np.frombuffer(self.rfile.read(length), np.uint8), cv2.IMREAD_COLOR)
            if image is None:
                self.respond(400, {"error": "cannot decode image"})
                return
            started = perf_counter()
            detections = self.server.detector.predict(image)
            result = {"schema": 1, "width": image.shape[1], "height": image.shape[0],
                      "inference_ms": (perf_counter() - started) * 1000, "detections": detections}
            self.respond(200, result)
        except (TimeoutError, BrokenPipeError, ConnectionResetError):
            return

    def log_request(self, code="-", size="-"):
        if str(code) != "200":
            super().log_request(code, size)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--model", type=Path, default=MODEL)
    parser.add_argument("--conf", type=float, default=.5)
    parser.add_argument("--threads", type=int, default=2)
    args = parser.parse_args()
    detector = Detector(args.model, args.conf, args.threads)
    with HTTPServer(("127.0.0.1", args.port), RequestHandler) as server:
        server.detector = detector
        print("Ready at http://127.0.0.1:{}".format(args.port), flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
