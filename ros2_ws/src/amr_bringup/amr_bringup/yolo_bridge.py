import socket
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String


class YoloBridgeNode(Node):
    """Bridge host TensorRT YOLO MJPEG (:5801) and NDJSON (:5802) streams into ROS 2."""

    def __init__(self) -> None:
        super().__init__('yolo_bridge')
        self.declare_parameter('host', '127.0.0.1')
        self.declare_parameter('mjpeg_port', 5801)
        self.declare_parameter('json_port', 5802)
        self.declare_parameter('frame_id', 'camera_optical_frame')

        self._host = str(self.get_parameter('host').value)
        self._mjpeg_port = int(self.get_parameter('mjpeg_port').value)
        self._json_port = int(self.get_parameter('json_port').value)
        self._frame_id = str(self.get_parameter('frame_id').value)

        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, depth=5)
        self._img_pub = self.create_publisher(CompressedImage, '/yolo/image/compressed', qos)
        self._det_pub = self.create_publisher(String, '/yolo/detections', qos)

        self._stop_event = threading.Event()
        self._mjpeg_thread = threading.Thread(target=self._mjpeg_loop, daemon=True)
        self._json_thread = threading.Thread(target=self._json_loop, daemon=True)
        self._mjpeg_thread.start()
        self._json_thread.start()
        self.get_logger().info(
            f'Bridging YOLO streams {self._host}:{self._mjpeg_port}/{self._json_port} -> /yolo/image/compressed & /yolo/detections'
        )

    def _mjpeg_loop(self) -> None:
        buf = bytearray()
        while not self._stop_event.is_set() and rclpy.ok():
            sock = None
            try:
                sock = socket.create_connection((self._host, self._mjpeg_port), timeout=5.0)
                sock.settimeout(3.0)
                buf.clear()
                while not self._stop_event.is_set() and rclpy.ok():
                    chunk = sock.recv(65536)
                    if not chunk:
                        raise ConnectionResetError('YOLO MJPEG stream closed')
                    buf.extend(chunk)
                    while True:
                        soi = buf.find(b'\xff\xd8')
                        if soi < 0:
                            if len(buf) > 262144:
                                del buf[:-2]
                            break
                        eoi = buf.find(b'\xff\xd9', soi + 2)
                        if eoi < 0:
                            if soi > 0:
                                del buf[:soi]
                            break
                        jpeg = bytes(buf[soi : eoi + 2])
                        del buf[: eoi + 2]

                        msg = CompressedImage()
                        msg.header.stamp = self.get_clock().now().to_msg()
                        msg.header.frame_id = self._frame_id
                        msg.format = 'jpeg'
                        msg.data = jpeg
                        self._img_pub.publish(msg)
            except Exception as exc:
                if not self._stop_event.is_set():
                    self.get_logger().warn(f'YOLO MJPEG stream reconnecting ({exc})')
                    time.sleep(1.0)
            finally:
                if sock is not None:
                    try:
                        sock.close()
                    except OSError:
                        pass

    def _json_loop(self) -> None:
        buf = bytearray()
        while not self._stop_event.is_set() and rclpy.ok():
            sock = None
            try:
                sock = socket.create_connection((self._host, self._json_port), timeout=5.0)
                sock.settimeout(3.0)
                buf.clear()
                while not self._stop_event.is_set() and rclpy.ok():
                    chunk = sock.recv(16384)
                    if not chunk:
                        raise ConnectionResetError('YOLO JSON stream closed')
                    buf.extend(chunk)
                    while True:
                        nl = buf.find(b'\n')
                        if nl < 0:
                            break
                        line = bytes(buf[:nl]).decode('utf-8', errors='replace').strip()
                        del buf[: nl + 1]
                        if line:
                            msg = String()
                            msg.data = line
                            self._det_pub.publish(msg)
            except Exception as exc:
                if not self._stop_event.is_set():
                    self.get_logger().warn(f'YOLO JSON stream reconnecting ({exc})')
                    time.sleep(1.0)
            finally:
                if sock is not None:
                    try:
                        sock.close()
                    except OSError:
                        pass

    def destroy_node(self) -> bool:
        self._stop_event.set()
        for thr in (self._mjpeg_thread, self._json_thread):
            if thr.is_alive():
                thr.join(timeout=2.0)
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = YoloBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
