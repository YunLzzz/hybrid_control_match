"""ROS image adapter. ROS 1 with Python 2.7 or 3, ROS 2 with Python 3."""

from __future__ import division

import argparse
from collections import deque
from contextlib import closing
import io
import json
import os
import sys
import threading
import time
try:
    from urllib.request import Request, urlopen
except ImportError:
    from urllib2 import Request, urlopen

import cv2
import numpy as np

from vision_common import camera_point, draw_boxes, transform_point

clock = getattr(time, "monotonic", time.time)


def stamp_ns(header):
    stamp = header.stamp
    if hasattr(stamp, "sec"):
        return stamp.sec * 1000000000 + stamp.nanosec
    return stamp.secs * 1000000000 + stamp.nsecs


def load_config(path):
    default = os.path.join(os.path.dirname(os.path.realpath(__file__)), "ros_config.example.json")
    with io.open(default, encoding="utf-8") as file:
        config = json.load(file)
    with io.open(path, encoding="utf-8") as file:
        updates = json.load(file)
    if set(updates) - set(config):
        raise ValueError("unknown configuration keys: " + str(set(updates) - set(config)))
    config.update(updates)
    if "REPLACE" in config["rgb_topic"] or not config["rgb_topic"].startswith("/"):
        raise ValueError("set rgb_topic to the actual absolute ROS camera topic")
    if config["rgb_transport"] not in ("raw", "compressed"):
        raise ValueError("rgb_transport must be raw or compressed")
    if not 0 < config["max_rate_hz"] <= 30 or not 1 <= config["inference_port"] <= 65535:
        raise ValueError("invalid rate or port")
    if config["depth_topic"]:
        if not (config["camera_info_topic"] and config["confirm_rectified_rgb_and_aligned_depth"]):
            raise ValueError("3D requires verified rectification/registration and CameraInfo")
        if config["depth_encoding"] not in ("16UC1", "32FC1") or not 0 < config["depth_scale_to_m"] <= 1:
            raise ValueError("check actual depth encoding and scale")
        if not 0 < config["max_rgb_depth_skew_s"] <= .1:
            raise ValueError("invalid RGB/depth tolerance")
    elif config["target_frame"]:
        raise ValueError("target_frame requires configured depth")
    if not config["output_namespace"].startswith("/") or config["output_namespace"] == "/":
        raise ValueError("choose a separate absolute output namespace")
    return config


class Bridge:
    def __init__(self, config, ros_generation):
        from cv_bridge import CvBridge
        from geometry_msgs.msg import PointStamped
        from sensor_msgs.msg import CameraInfo, CompressedImage, Image
        from std_msgs.msg import String
        import tf2_ros

        self.cfg = config
        self.ros2 = ros_generation == 2
        self.cv = CvBridge()
        self.PointStamped = PointStamped
        self.CompressedImage = CompressedImage
        self.String = String
        self.tf2 = tf2_ros
        self.lock = threading.Lock()
        self.depths = deque(maxlen=6)
        self.info = None
        self.latest_image = None
        self.stop = threading.Event()
        self.last_warning = 0
        self.last_tf_warning = 0
        self.subscribers = []
        self.tf = self.listener = None
        if self.ros2:
            import rclpy
            from rclpy.qos import qos_profile_sensor_data
            self.node = rclpy.create_node("coke_can_bridge")
            self.log = self.node.get_logger()
            advertise = lambda topic, typ: self.node.create_publisher(typ, topic, 10)
            subscribe = lambda topic, typ, cb: self.node.create_subscription(typ, topic, cb, qos_profile_sensor_data)
            if config["target_frame"]:
                self.tf = tf2_ros.Buffer()
                self.listener = tf2_ros.TransformListener(self.tf, self.node)
        else:
            import rospy
            rospy.init_node("coke_can_bridge")
            self.node = rospy
            self.log = None
            advertise = lambda topic, typ: rospy.Publisher(topic, typ, queue_size=10)
            subscribe = lambda topic, typ, cb: rospy.Subscriber(topic, typ, cb, queue_size=1, buff_size=16 * 1024 * 1024)
            if config["target_frame"]:
                self.tf = tf2_ros.Buffer()
                self.listener = tf2_ros.TransformListener(self.tf)
        namespace = config["output_namespace"].rstrip("/")
        self.json_pub = advertise(namespace + "/detections", String)
        self.preview_pub = advertise(namespace + "/preview/compressed", CompressedImage) if config["publish_preview"] else None
        self.camera_pub = advertise(namespace + "/point_camera", PointStamped) if config["depth_topic"] else None
        self.target_pub = advertise(namespace + "/point_target", PointStamped) if self.tf else None
        image_type = Image if config["rgb_transport"] == "raw" else CompressedImage
        self.subscribers.append(subscribe(config["rgb_topic"], image_type, self.on_rgb))
        if config["depth_topic"]:
            self.subscribers.append(subscribe(config["depth_topic"], Image, self.on_depth))
            self.subscribers.append(subscribe(config["camera_info_topic"], CameraInfo, self.on_info))

    def warn(self, text, tf=False):
        name = "last_tf_warning" if tf else "last_warning"
        now = clock()
        if now - getattr(self, name) >= 4:
            setattr(self, name, now)
            self.log.warning(text) if self.ros2 else self.node.logwarn(text)

    def on_rgb(self, message):
        with self.lock:
            self.latest_image = message

    def on_depth(self, message):
        with self.lock:
            self.depths.append(message)

    def on_info(self, message):
        with self.lock:
            self.info = message

    def pair_depth(self, header, shape, depths, info):
        timestamp = stamp_ns(header)
        frame_id = header.frame_id
        if not timestamp or not frame_id or info is None or frame_id != info.header.frame_id:
            return None, None, "missing_stamp_or_matching_camera_info"
        if (info.height, info.width) != shape:
            return None, None, "camera_info_dimensions"
        p = info.p if self.ros2 else info.P
        if (not np.all(np.isfinite(p)) or p[0] <= 0 or p[5] <= 0
                or abs(p[3]) > 1e-9 or abs(p[7]) > 1e-9
                or info.binning_x > 1 or info.binning_y > 1
                or info.roi.x_offset or info.roi.y_offset
                or info.roi.width not in (0, info.width) or info.roi.height not in (0, info.height)):
            return None, None, "unsupported_projection_roi_or_binning"
        matches = [d for d in depths if stamp_ns(d.header) and d.header.frame_id == frame_id]
        if not matches:
            return None, None, "missing_depth_in_rgb_optical_frame"
        msg = min(matches, key=lambda d: abs(stamp_ns(d.header) - timestamp))
        if abs(stamp_ns(msg.header) - timestamp) > self.cfg["max_rgb_depth_skew_s"] * 1e9:
            return None, None, "depth_outside_time_tolerance"
        if (msg.height, msg.width) != shape or msg.encoding != self.cfg["depth_encoding"]:
            return None, None, "depth_dimensions_or_encoding"
        return self.cv.imgmsg_to_cv2(msg, desired_encoding="passthrough"), p, "ok"

    def publish_point(self, publisher, header, frame, xyz):
        point = self.PointStamped()
        point.header.stamp = header.stamp
        point.header.frame_id = frame
        point.point.x, point.point.y, point.point.z = xyz
        publisher.publish(point)

    def lookup(self, header):
        frame = self.cfg["target_frame"]
        try:
            stamp = header.stamp
            if self.ros2:
                from rclpy.time import Time
                stamp = Time.from_msg(stamp)
            return self.tf.lookup_transform(frame, header.frame_id, stamp).transform
        except self.tf2.TransformException as error:
            self.warn("TF at image time unavailable: {}".format(error), tf=True)
            return None

    def process(self, message, depths, info):
        if self.cfg["rgb_transport"] == "compressed":
            data = bytes(message.data)
            image = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
            if image is None:
                raise ValueError("invalid compressed RGB image")
        else:
            image = self.cv.imgmsg_to_cv2(message, desired_encoding="bgr8")
            ok, encoded = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 95])
            if not ok:
                raise ValueError("RGB encoding failed")
            data = encoded.tobytes()
        url = "http://127.0.0.1:{}/detect".format(self.cfg["inference_port"])
        request = Request(url, data=data, headers={"Content-Type": "application/octet-stream"})
        with closing(urlopen(request, timeout=4)) as reply:
            result = json.loads(reply.read().decode("utf-8"))
        if result["schema"] != 1 or image.shape[:2] != (result["height"], result["width"]):
            raise ValueError("inference service returned incompatible image dimensions")
        header = message.header
        result["stamp_ns"] = stamp_ns(header)
        result["frame_id"] = header.frame_id
        result["depth_status"] = "no_detections" if self.camera_pub else "disabled"
        if result["detections"] and self.camera_pub:
            depth, projection, status = self.pair_depth(header, image.shape[:2], depths, info)
            result["depth_status"] = status
            if depth is not None:
                tf = self.lookup(header) if self.tf else None
                for detection in result["detections"]:
                    xyz = camera_point(image, depth, detection["bbox_xyxy"], projection,
                                       self.cfg["depth_scale_to_m"])
                    detection["point_camera"] = None
                    detection["point_target"] = None
                    if xyz is None:
                        continue
                    detection["point_camera"] = {"frame_id": header.frame_id, "xyz_m": xyz}
                    self.publish_point(self.camera_pub, header, header.frame_id, xyz)
                    if tf is not None:
                        frame = self.cfg["target_frame"]
                        target_xyz = transform_point(xyz, tf)
                        detection["point_target"] = {"frame_id": frame, "xyz_m": target_xyz}
                        self.publish_point(self.target_pub, header, frame, target_xyz)
        payload = self.String()
        payload.data = json.dumps(result, allow_nan=False)
        self.json_pub.publish(payload)
        if self.preview_pub is not None:
            draw_boxes(image, result["detections"])
            ok, encoded = cv2.imencode(".jpg", image)
            if ok:
                preview = self.CompressedImage()
                preview.header, preview.format, preview.data = header, "jpeg", encoded.tobytes()
                self.preview_pub.publish(preview)

    def run_worker(self):
        period = 1 / self.cfg["max_rate_hz"]
        while not self.stop.is_set():
            start = clock()
            with self.lock:
                image, self.latest_image = self.latest_image, None
                depths, info = list(self.depths), self.info
            if image is not None:
                try:
                    self.process(image, depths, info)
                except Exception as error:
                    self.warn("Could not process camera frame: {}".format(error))
            self.stop.wait(max(.01, period - (clock() - start)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ros", choices=(1, 2), type=int, required=True)
    parser.add_argument("--config", required=True)
    args = parser.parse_args()
    config = load_config(args.config)
    cv2.setNumThreads(1)
    if args.ros == 2:
        import rclpy
        rclpy.init(args=[sys.argv[0]])
    bridge = Bridge(config, args.ros)
    worker = threading.Thread(target=bridge.run_worker)
    worker.daemon = True
    worker.start()
    try:
        if args.ros == 2:
            rclpy.spin(bridge.node)
        else:
            bridge.node.spin()
    except KeyboardInterrupt:
        pass
    finally:
        bridge.stop.set()
        worker.join(5)
        if args.ros == 2:
            bridge.node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == "__main__":
    main()
