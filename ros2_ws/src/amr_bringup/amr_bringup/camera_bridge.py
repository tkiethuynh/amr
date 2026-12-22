import socket
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, CompressedImage


class CameraBridgeNode(Node):
    """Stream MJPEG frames from a local TCP multipart server into ROS 2 CompressedImage."""

    def __init__(self) -> None:
        super().__init__('camera_bridge')
        self.declare_parameter('host', '127.0.0.1')
        self.declare_parameter('port', 5800)
        self.declare_parameter('frame_id', 'camera_optical_frame')
        self.declare_parameter('width', 640)
        self.declare_parameter('height', 480)
        self.declare_parameter('max_fps', 15.0)

        self._host = str(self.get_parameter('host').value)
        self._port = int(self.get_parameter('port').value)
        self._frame_id = str(self.get_parameter('frame_id').value)
        self._width = int(self.get_parameter('width').value)
        self._height = int(self.get_parameter('height').value)
        self._max_fps = max(1.0, float(self.get_parameter('max_fps').value))

        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, depth=5)
        self._img_pub = self.create_publisher(CompressedImage, '/camera/image_raw/compressed', qos)
        self._info_pub = self.create_publisher(CameraInfo, '/camera/camera_info', qos)

        self._stop_event = threading.Event()
        self._thread = threading.Thread(target=self._reader_loop, daemon=True)
        self._thread.start()
        self.get_logger().info(f'Bridging MJPEG from {self._host}:{self._port} -> /camera/image_raw/compressed')

    def _build_camera_info(self, stamp) -> CameraInfo:
        info = CameraInfo()
        info.header.stamp = stamp
        info.header.frame_id = self._frame_id
        info.width = self._width
        info.height = self._height
        info.distortion_model = 'plumb_bob'
        info.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        fx = 530.0 * (self._width / 640.0)
        fy = 530.0 * (self._height / 480.0)
        cx = self._width / 2.0
        cy = self._height / 2.0
        info.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        return info

    def _reader_loop(self) -> None:
        buf = bytearray()
        min_period = 1.0 / self._max_fps
        last_pub = 0.0
        while not self._stop_event.is_set() and rclpy.ok():
            sock = None
            try:
                sock = socket.create_connection((self._host, self._port), timeout=5.0)
                sock.settimeout(2.0)
                buf.clear()
                while not self._stop_event.is_set() and rclpy.ok():
                    chunk = sock.recv(65536)
                    if not chunk:
                        raise ConnectionResetError('stream closed by server')
                    buf.extend(chunk)
                    newest_jpeg = None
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
                        newest_jpeg = bytes(buf[soi : eoi + 2])
                        del buf[: eoi + 2]

                    if newest_jpeg is not None:
                        t_now = time.monotonic()
                        if t_now - last_pub >= min_period:
                            last_pub = t_now
                            now = self.get_clock().now().to_msg()
                            msg = CompressedImage()
                            msg.header.stamp = now
                            msg.header.frame_id = self._frame_id
                            msg.format = 'jpeg'
                            msg.data = newest_jpeg
                            self._img_pub.publish(msg)
                            self._info_pub.publish(self._build_camera_info(now))
            except Exception as exc:
                if not self._stop_event.is_set():
                    self.get_logger().warn(f'Camera TCP stream reconnecting ({exc})')
                    time.sleep(1.0)
            finally:
                if sock is not None:
                    try:
                        sock.close()
                    except OSError:
                        pass

    def destroy_node(self) -> bool:
        self._stop_event.set()
        if self._thread.is_alive():
            self._thread.join(timeout=2.0)
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CameraBridgeNode()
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
