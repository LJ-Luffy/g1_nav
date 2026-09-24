#!/usr/bin/env python3
"""Send the onboard D455 RGB stream over ROS 2 as JPEG, then restore it for RViz.

The D455 driver uses /g1_onboard_camera locally.  Only the compressed image and
small CameraInfo messages have subscribers on the navigation computer.
"""

import argparse
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, Image


SOURCE = '/g1_onboard_camera/d455/color'
WIRE = '/g1_camera_link/color'
OUTPUT = '/head_camera/d455/color'


def image_to_bgr(message):
    """Convert a tightly or padded ROS image to OpenCV BGR without changing stamp."""
    encodings = {'rgb8': (3, cv2.COLOR_RGB2BGR),
                 'bgr8': (3, None),
                 'rgba8': (4, cv2.COLOR_RGBA2BGR),
                 'bgra8': (4, cv2.COLOR_BGRA2BGR),
                 'mono8': (1, cv2.COLOR_GRAY2BGR)}
    if message.encoding not in encodings:
        raise ValueError(f'unsupported D455 encoding: {message.encoding}')
    channels, conversion = encodings[message.encoding]
    row_size = message.width * channels
    if message.height == 0 or message.width == 0 or message.step < row_size:
        raise ValueError('invalid image dimensions or row step')
    if len(message.data) < message.step * message.height:
        raise ValueError('image data is shorter than height * step')
    rows = np.frombuffer(message.data, dtype=np.uint8,
                         count=message.step * message.height).reshape(message.height, message.step)
    pixels = rows[:, :row_size].reshape(message.height, message.width, channels)
    if channels == 1:
        pixels = pixels[:, :, 0]
    return cv2.cvtColor(pixels, conversion) if conversion is not None else pixels


def compress_image(message, quality):
    result, encoded = cv2.imencode('.jpg', image_to_bgr(message),
                                   [cv2.IMWRITE_JPEG_QUALITY, quality])
    if not result:
        raise ValueError('JPEG encoding failed')
    compressed = CompressedImage()
    compressed.header = message.header
    compressed.format = 'bgr8; jpeg compressed bgr8'
    compressed.data = encoded.tobytes()
    return compressed


def decompress_image(message):
    if 'jpeg' not in message.format.lower():
        raise ValueError(f'unsupported compressed format: {message.format}')
    bgr = cv2.imdecode(np.frombuffer(message.data, dtype=np.uint8), cv2.IMREAD_COLOR)
    if bgr is None:
        raise ValueError('JPEG decoding failed')
    rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
    image = Image()
    image.header = message.header
    image.height, image.width = rgb.shape[:2]
    image.encoding = 'rgb8'
    image.is_bigendian = False
    image.step = image.width * 3
    image.data = rgb.tobytes()
    return image


class Sender(Node):
    def __init__(self, quality, max_fps):
        super().__init__('g1_head_camera_sender')
        self.quality = quality
        self.min_period = 1.0 / max_fps
        self.last_sent = 0.0
        self.frames = 0
        self.bytes_sent = 0
        self.report_at = time.monotonic()
        self.image_publisher = self.create_publisher(
            CompressedImage, WIRE + '/image_jpeg', qos_profile_sensor_data)
        self.info_publisher = self.create_publisher(
            CameraInfo, WIRE + '/camera_info', QoSProfile(depth=5,
                reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(Image, SOURCE + '/image_raw', self.on_image,
                                 qos_profile_sensor_data)
        self.create_subscription(CameraInfo, SOURCE + '/camera_info',
                                 self.info_publisher.publish, qos_profile_sensor_data)
        self.get_logger().info(f'机载 D455: {SOURCE} -> {WIRE} (JPEG {quality}, <= {max_fps:g} FPS)')

    def on_image(self, message):
        now = time.monotonic()
        if now - self.last_sent < self.min_period:
            return
        try:
            compressed = compress_image(message, self.quality)
        except (ValueError, cv2.error) as exc:
            self.get_logger().error(str(exc))
            return
        self.image_publisher.publish(compressed)
        self.last_sent = now
        self.frames += 1
        self.bytes_sent += len(compressed.data)
        if self.frames == 1:
            self.get_logger().info('已发送首帧 D455 图像；保留原始传感器时间戳')
        if now - self.report_at >= 10.0:
            elapsed = now - self.report_at
            self.get_logger().info(
                f'发送 {self.frames / elapsed:.1f} FPS, {8 * self.bytes_sent / elapsed / 1e6:.2f} Mbit/s')
            self.frames = 0
            self.bytes_sent = 0
            self.report_at = now


class Receiver(Node):
    def __init__(self):
        super().__init__('g1_head_camera_receiver')
        self.frames = 0
        self.last_frame = time.monotonic()
        self.warned_missing = False
        self.image_publisher = self.create_publisher(
            Image, OUTPUT + '/image_raw', qos_profile_sensor_data)
        self.info_publisher = self.create_publisher(
            CameraInfo, OUTPUT + '/camera_info', QoSProfile(depth=5,
                reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(CompressedImage, WIRE + '/image_jpeg', self.on_image,
                                 qos_profile_sensor_data)
        self.create_subscription(CameraInfo, WIRE + '/camera_info',
                                 self.info_publisher.publish, qos_profile_sensor_data)
        self.create_timer(5.0, self.check_stream)
        self.get_logger().info(f'接收机载 D455: {WIRE} -> {OUTPUT}；等待视频帧')

    def on_image(self, message):
        try:
            image = decompress_image(message)
        except (ValueError, cv2.error) as exc:
            self.get_logger().error(str(exc))
            return
        self.image_publisher.publish(image)
        self.frames += 1
        self.last_frame = time.monotonic()
        self.warned_missing = False
        if self.frames == 1:
            self.get_logger().info(
                f'已收到首帧 D455 图像：{image.width}x{image.height}，frame_id={image.header.frame_id}')

    def check_stream(self):
        if time.monotonic() - self.last_frame > 5.0 and not self.warned_missing:
            self.get_logger().warn('5 秒内没有机载 D455 图像；检查机器人端相机、ROS_DOMAIN_ID 和有线网络')
            self.warned_missing = True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('send', 'receive'))
    parser.add_argument('--quality', type=int, default=70, help='JPEG quality 1..100 (sender)')
    parser.add_argument('--max-fps', type=float, default=10.0, help='Maximum network frame rate (sender)')
    args = parser.parse_args()
    if not 1 <= args.quality <= 100 or not 0 < args.max_fps <= 60:
        parser.error('quality must be 1..100 and max-fps must be >0..60')
    rclpy.init()
    node = Sender(args.quality, args.max_fps) if args.mode == 'send' else Receiver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
