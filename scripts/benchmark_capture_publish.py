#!/usr/bin/env python3
"""
Benchmark: capture() vs. publish() cost per frame, isolated from the
rest of the ROS graph.

Reproduces the numbers in ../BENCHMARKS.md. Run this yourself rather
than trusting the numbers on faith — it exercises the real
USBCamera -> StereoCamera -> ImagePublisher path against your actual
connected hardware, no mocks.

Usage:
    source /opt/ros/humble/setup.bash
    source /root/mp01_ws/install/setup.bash
    python3 scripts/benchmark_capture_publish.py [--frames 30] [--device-index 0]
"""

import argparse
import time

import rclpy
from rclpy.node import Node

from mp01_camera.drivers.usb_camera import USBCamera
from mp01_camera.stereo_camera import StereoCamera, StereoCameraConfig
from mp01_camera.camera_types import SplitMode
from mp01_camera.image_publisher import ImagePublisher


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--frames", type=int, default=30)
    parser.add_argument("--device-index", type=int, default=0)
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=480)
    args = parser.parse_args()

    rclpy.init()
    node = Node("benchmark_capture_publish")

    driver = USBCamera(
        device_index=args.device_index, width=args.width, height=args.height, fps=60,
    )
    config = StereoCameraConfig(name="bench", split_mode=SplitMode.HORIZONTAL)
    camera = StereoCamera(config=config, driver=driver)

    if not camera.initialize():
        print("Failed to open the camera — check device index / connections.")
        return 1

    publisher = ImagePublisher(
        node=node, camera_name="bench", topic_namespace="/benchmark/front",
        frame_id_left="l", frame_id_right="r",
    )

    t_capture_total = 0.0
    t_publish_total = 0.0
    t0 = time.perf_counter()

    for _ in range(args.frames):
        a = time.perf_counter()
        frame = camera.capture()
        b = time.perf_counter()
        if frame is not None:
            publisher.publish(frame, None)
        c = time.perf_counter()
        t_capture_total += (b - a)
        t_publish_total += (c - b)

    total = time.perf_counter() - t0
    n = args.frames

    print(f"n={n} frames, total={total:.3f}s -> {n / total:.1f} fps")
    print(f"avg capture:  {1000 * t_capture_total / n:6.2f} ms/frame")
    print(f"avg publish:  {1000 * t_publish_total / n:6.2f} ms/frame")

    camera.release()
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
