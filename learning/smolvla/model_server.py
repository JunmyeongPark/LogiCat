#!/usr/bin/env python3
"""Model server: loads the pick policy (SmolVLA) once and serves its VLM and its action head to the mission nodes.

One copy of the weights on the GPU (~1.6 GB). The policy's VLM is bit-identical to smolvla_base's (center_v1 was
trained with train_expert_only: 345/345 VLM tensors), so object classification runs on the same weights.

  /model/classify       logicat_interfaces/srv/ClassifyCrops  object crops -> class probabilities (VLM only)
  /model/predict_chunk  logicat_interfaces/srv/PredictChunk   wrist image + joints + task -> one action chunk

Callers: logicat_perception detect_server (classifier:=vlm) and learning/smolvla/pick_server.py (/execute_pick).
Calls are served one at a time (one GPU); a classify and a chunk do not run together in the mission anyway.

    ~/.venvs/smolvla/bin/python learning/smolvla/model_server.py --ros-args \
        -p model:=$HOME/vla_dataset/runs/center_v1_1209_1642/checkpoints/015000/pretrained_model
"""
import os
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent), str(HERE.parents[1] / "tools")]
from logicat_interfaces.srv import ClassifyCrops, PredictChunk  # noqa: E402

DEFAULT_MODEL = str(Path.home() / "vla_dataset/runs/center_v1_1209_1642/checkpoints/015000/pretrained_model")


def decode(msg):
    """sensor_msgs/CompressedImage (JPEG/PNG) -> BGR uint8."""
    return cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_COLOR)


class ModelServer(Node):
    def __init__(self):
        super().__init__("model_server")
        path = self.declare_parameter("model", DEFAULT_MODEL).value
        from floor_classify import CLASSES, FloorClassifier
        from vla_policy import VLAPolicy

        t = time.perf_counter()
        self.pol = VLAPolicy(path)
        self.fc = FloorClassifier(self.pol.policy, self.pol.image_key)   # shares the policy's VLM layers
        self.default_classes = list(CLASSES)
        self.lock = threading.Lock()                                      # one GPU call at a time
        group = MutuallyExclusiveCallbackGroup()
        self.create_service(ClassifyCrops, "/model/classify", self.on_classify, callback_group=group)
        self.create_service(PredictChunk, "/model/predict_chunk", self.on_chunk, callback_group=group)
        self.get_logger().info(f"model_server: {path} loaded in {time.perf_counter() - t:.1f} s; "
                               f"/model/classify, /model/predict_chunk")

    def on_classify(self, req, res):
        classes = list(req.classes) or self.default_classes
        res.classes = classes
        if classes != self.fc.classes:
            res.error = f"classes {classes} differ from the loaded ones {self.fc.classes}"
            return res
        if not req.crops:
            return res
        try:
            crops = [decode(m)[:, :, ::-1].copy() for m in req.crops]   # BGR -> RGB, as floor_classify crops
            t = time.perf_counter()
            with self.lock:
                p = self.fc.classify_crops(crops)
            res.latency_ms = (time.perf_counter() - t) * 1000
            res.probs = p.astype(np.float32).ravel().tolist()
        except Exception as e:   # report, do not kill the server
            res.error = f"classify: {e}"
        return res

    def on_chunk(self, req, res):
        try:
            rgb = decode(req.image)[:, :, ::-1].copy()
            with self.lock:
                a = np.asarray(self.pol.chunk(rgb, np.asarray(req.state, np.float32), req.task), np.float32)
            res.horizon, res.dim = int(a.shape[0]), int(a.shape[1])
            res.actions = a.ravel().tolist()
            res.latency_ms = float(self.pol.last_ms)
        except Exception as e:
            res.error = f"predict_chunk: {e}"
        return res


def main():
    os.environ.setdefault("HF_HUB_OFFLINE", "1")
    rclpy.init()
    node = ModelServer()
    ex = MultiThreadedExecutor(num_threads=2)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    node.fc.br.remove()


if __name__ == "__main__":
    main()
