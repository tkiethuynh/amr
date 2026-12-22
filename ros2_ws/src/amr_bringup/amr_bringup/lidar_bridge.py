import fcntl
import math
import os
import select
import struct
import termios
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan

TIOCM_DTR = 0x002
TIOCMBIS = 0x5416
TIOCMBIC = 0x5417


class LidarBridgeNode(Node):
    """Lightweight RPLIDAR A1 driver using standard 0xA5 0x20 scan packets."""

    def __init__(self) -> None:
        super().__init__('lidar_bridge')
        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('frame_id', 'laser_frame')
        self.declare_parameter('num_bins', 360)
        self.declare_parameter('range_min', 0.15)
        self.declare_parameter('range_max', 12.0)

        self._port = str(self.get_parameter('port').value)
        self._frame_id = str(self.get_parameter('frame_id').value)
        self._num_bins = int(self.get_parameter('num_bins').value)
        self._range_min = float(self.get_parameter('range_min').value)
        self._range_max = float(self.get_parameter('range_max').value)

        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, depth=5)
        self._pub = self.create_publisher(LaserScan, '/scan', qos)
        self._logged_first = False

        self._stop_event = threading.Event()
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()
        self.get_logger().info(f'Starting RPLIDAR A1 bridge on {self._port} -> /scan ({self._frame_id})')

    def _open_serial(self) -> int:
        fd = os.open(self._port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        attrs = termios.tcgetattr(fd)
        attrs[0] = attrs[1] = attrs[3] = 0
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[4] = attrs[5] = termios.B115200
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        fcntl.ioctl(fd, TIOCMBIC, struct.pack('I', TIOCM_DTR))  # motor ON
        os.write(fd, b'\xa5\x25')  # STOP any active scan
        time.sleep(0.1)
        os.write(fd, b'\xa5\x40')  # RESET
        time.sleep(0.8)
        t_drain = time.monotonic()
        while time.monotonic() - t_drain < 1.0:
            r, _, _ = select.select([fd], [], [], 0.05)
            if not r:
                break
            try:
                if not os.read(fd, 1024):
                    break
            except BlockingIOError:
                break
        os.write(fd, b'\xa5\x20')  # SCAN
        self.get_logger().info('RPLIDAR serial opened and SCAN started')
        return fd

    def _publish_scan(self, ranges, intensities, start_ns: int, end_ns: int) -> None:
        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._frame_id
        msg.angle_min = 0.0
        msg.angle_increment = (2.0 * math.pi) / self._num_bins
        msg.angle_max = 2.0 * math.pi - msg.angle_increment
        dt = max((end_ns - start_ns) * 1e-9, 0.05)
        msg.scan_time = dt
        msg.time_increment = dt / self._num_bins
        msg.range_min = self._range_min
        msg.range_max = self._range_max
        msg.ranges = ranges
        msg.intensities = intensities
        self._pub.publish(msg)
        if not self._logged_first:
            valid_cnt = sum(1 for r in ranges if math.isfinite(r))
            self.get_logger().info(f'First /scan published ({valid_cnt}/{self._num_bins} valid bins)')
            self._logged_first = True

    def _loop(self) -> None:
        while not self._stop_event.is_set() and rclpy.ok():
            fd = None
            try:
                fd = self._open_serial()
                buf = bytearray()
                ranges = [float('inf')] * self._num_bins
                intensities = [0.0] * self._num_bins
                scan_start_ns = time.monotonic_ns()
                has_points = False
                last_rx = time.monotonic()

                while not self._stop_event.is_set() and rclpy.ok():
                    r, _, _ = select.select([fd], [], [], 0.5)
                    if fd not in r:
                        if time.monotonic() - last_rx > 2.5:
                            raise TimeoutError('no scan bytes for 2.5s')
                        continue
                    try:
                        chunk = os.read(fd, 2048)
                    except BlockingIOError:
                        continue
                    if not chunk:
                        raise ConnectionResetError('serial EOF')
                    last_rx = time.monotonic()
                    buf.extend(chunk)

                    # Skip 7-byte descriptor if present at stream start
                    if len(buf) >= 7 and buf[0] == 0xA5 and buf[1] == 0x5A:
                        del buf[:7]

                    idx = 0
                    n = len(buf)
                    while idx + 5 <= n:
                        b0 = buf[idx]
                        b1 = buf[idx + 1]
                        s_flag = b0 & 0x01
                        s_inv = (b0 >> 1) & 0x01
                        c_flag = b1 & 0x01
                        if (s_flag ^ s_inv) != 1 or c_flag != 1:
                            idx += 1
                            continue
                        b2, b3, b4 = buf[idx + 2], buf[idx + 3], buf[idx + 4]
                        idx += 5

                        if s_flag == 1 and has_points:
                            now_ns = time.monotonic_ns()
                            self._publish_scan(ranges, intensities, scan_start_ns, now_ns)
                            ranges = [float('inf')] * self._num_bins
                            intensities = [0.0] * self._num_bins
                            scan_start_ns = now_ns
                            has_points = False

                        angle_deg = ((b1 >> 1) | (b2 << 7)) / 64.0
                        dist_m = (b3 | (b4 << 8)) / 4000.0
                        quality = float(b0 >> 2)
                        # Mirror CW raw angle -> CCW ROS REP-103
                        ccw_deg = (360.0 - angle_deg) % 360.0
                        bin_idx = int(ccw_deg * self._num_bins / 360.0) % self._num_bins
                        if self._range_min <= dist_m <= self._range_max:
                            ranges[bin_idx] = dist_m
                            intensities[bin_idx] = quality
                        has_points = True

                    if idx > 0:
                        del buf[:idx]
            except Exception as exc:
                if not self._stop_event.is_set():
                    self.get_logger().warn(f'RPLIDAR reconnecting ({exc})')
                    time.sleep(1.5)
            finally:
                if fd is not None:
                    try:
                        os.write(fd, b'\xa5\x25')
                        fcntl.ioctl(fd, TIOCMBIS, struct.pack('I', TIOCM_DTR))
                    except OSError:
                        pass
                    try:
                        os.close(fd)
                    except OSError:
                        pass

    def destroy_node(self) -> bool:
        self._stop_event.set()
        if self._thread.is_alive():
            self._thread.join(timeout=2.0)
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LidarBridgeNode()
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
