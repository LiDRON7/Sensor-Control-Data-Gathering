"""Share the Pixhawk's USB MAVLink with QGC on the Pi's Wi-Fi and with the command bridge on this Pi.

Only one program can open the USB port, so this one does and relays bytes both ways. QGC listens on UDP 14550: until a
QGC answers, the Pixhawk's heartbeat goes out once a second as a broadcast on the hotspot, QGC connects by itself, and
from then on everything goes straight to each QGC heard from in the last 10 s. The QGC laptop's address is published on
/gcs/address so the camera can stream its video there.
"""

import os
import select
import socket
import time

os.environ["MAVLINK20"] = "1"

from pymavlink import mavutil

GCS_TIMEOUT_S = 10.0
RETRY_S = 1.0


class Router:
    def __init__(self, serial, baud, gcs_broadcast, gcs_port=14550, bridge=("127.0.0.1", 14540), on_gcs=None, log=print,
                 ignore_loopback=True):
        self.serial, self.baud, self.log = serial, baud, log
        self.ignore_loopback = ignore_loopback
        self.px4 = None
        self.retry_at = 0.0
        self._open_px4()
        self.gcs = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.gcs.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        self.gcs.bind(("0.0.0.0", gcs_port))
        self.broadcast = (gcs_broadcast, gcs_port)
        self.bridge = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.bridge.bind(("127.0.0.1", 0))
        self.bridge_addr = bridge
        self.peers = {}
        self.on_gcs = on_gcs or (lambda address: None)
        self.video = ""

    def _open_px4(self):
        # The Pixhawk's USB goes away when it reboots or the cable is bumped: keep QGC and the bridge up, retry each second.
        self.retry_at = time.monotonic() + RETRY_S
        try:
            self.px4 = mavutil.mavlink_connection(self.serial, baud=self.baud)
            self.px4.mav.robust_parsing = True
            self.log(f"Pixhawk open on {self.serial}")
        except OSError as error:
            self.px4 = None
            self.log(f"Pixhawk not available on {self.serial}: {error}")

    def _lost_px4(self, error):
        self.log(f"Pixhawk link lost: {error}")
        try:
            self.px4.close()
        except OSError:
            pass
        self.px4 = None

    def _to_px4(self, data):
        if self.px4 is not None:
            try:
                self.px4.write(data)
            except OSError as error:
                self._lost_px4(error)

    def _send(self, sock, data, address):
        try:
            sock.sendto(data, address)
        except OSError:
            pass  # No hotspot (lab Wi-Fi) or nobody listening yet: drop it, MAVLink streams resend.

    def step(self, timeout=1.0):
        if self.px4 is None and time.monotonic() >= self.retry_at:
            self._open_px4()
        sources = [self.gcs, self.bridge] + ([self.px4.fd] if self.px4 is not None else [])
        ready, _, _ = select.select(sources, [], [], timeout if self.px4 is not None else min(timeout, RETRY_S))
        now = time.monotonic()
        data = None
        if self.px4 is not None and self.px4.fd in ready:
            try:
                data = self.px4.port.read(self.px4.port.in_waiting or 1)
            except OSError as error:
                self._lost_px4(error)
        if data:
            self._send(self.bridge, data, self.bridge_addr)
            for peer in self.peers:
                self._send(self.gcs, data, peer)
            if not self.peers:
                # Nobody connected: broadcast only the Pixhawk's heartbeat, the whole stream would flood the Wi-Fi.
                for msg in self.px4.mav.parse_buffer(data) or []:
                    if msg.get_type() == "HEARTBEAT" and msg.get_srcComponent() == 1:
                        self._send(self.gcs, msg.get_msgbuf(), self.broadcast)
        if self.gcs in ready:
            data, peer = self.gcs.recvfrom(65535)
            self.peers[peer] = now
            self._to_px4(data)
            self._send(self.bridge, data, self.bridge_addr)
            self._update_video()
        if self.bridge in ready:
            data = self.bridge.recv(65535)
            self._to_px4(data)
            for peer in self.peers:
                self._send(self.gcs, data, peer)
        gone = [peer for peer, seen in self.peers.items() if now - seen > GCS_TIMEOUT_S]
        for peer in gone:
            del self.peers[peer]
        if gone:
            self._update_video()

    def _update_video(self):
        # Tools on the Pi itself (widow_flip_spin.py, pxset.py over udpout:127.0.0.1:14550) get MAVLink but never the
        # video: QGC doesn't run on the Pi.
        target = next((ip for ip, _ in self.peers if not (self.ignore_loopback and ip.startswith("127."))), "")
        if target != self.video:
            self.video = target
            self.on_gcs(target)


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import String

    rclpy.init(args=args)
    node = Node("mavlink_router")
    serial = node.declare_parameter("serial", "/dev/pixhawk").value
    baud = node.declare_parameter("baud", 115200).value
    gcs_broadcast = node.declare_parameter("gcs_broadcast", "10.42.0.255").value
    # Latched: the camera may start after QGC connected.
    publisher = node.create_publisher(String, "/gcs/address", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def on_gcs(address):
        node.get_logger().info(f"QGC at {address}" if address else "QGC gone")
        publisher.publish(String(data=address))

    router = Router(serial, baud, gcs_broadcast, on_gcs=on_gcs, log=node.get_logger().info)
    node.get_logger().info(f"Relaying {serial} to QGC (UDP 14550, broadcast {gcs_broadcast}) and the bridge (UDP 14540)")
    try:
        while rclpy.ok():
            router.step()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
