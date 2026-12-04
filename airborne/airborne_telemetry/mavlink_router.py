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


class Router:
    def __init__(self, serial, baud, gcs_broadcast, gcs_port=14550, bridge=("127.0.0.1", 14540), on_gcs=None):
        self.px4 = mavutil.mavlink_connection(serial, baud=baud)
        self.px4.mav.robust_parsing = True
        self.gcs = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.gcs.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        self.gcs.bind(("0.0.0.0", gcs_port))
        self.broadcast = (gcs_broadcast, gcs_port)
        self.bridge = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.bridge.bind(("127.0.0.1", 0))
        self.bridge_addr = bridge
        self.peers = {}
        self.on_gcs = on_gcs or (lambda address: None)

    def _send(self, sock, data, address):
        try:
            sock.sendto(data, address)
        except OSError:
            pass  # No hotspot (lab Wi-Fi) or nobody listening yet: drop it, MAVLink streams resend.

    def step(self, timeout=1.0):
        ready, _, _ = select.select([self.px4.fd, self.gcs, self.bridge], [], [], timeout)
        now = time.monotonic()
        if self.px4.fd in ready:
            data = self.px4.port.read(self.px4.port.in_waiting or 1)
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
            if peer not in self.peers:
                self.on_gcs(peer[0])
            self.peers[peer] = now
            self.px4.write(data)
            self._send(self.bridge, data, self.bridge_addr)
        if self.bridge in ready:
            data = self.bridge.recv(65535)
            self.px4.write(data)
            for peer in self.peers:
                self._send(self.gcs, data, peer)
        gone = [peer for peer, seen in self.peers.items() if now - seen > GCS_TIMEOUT_S]
        for peer in gone:
            del self.peers[peer]
        if gone:
            self.on_gcs(next(iter(self.peers))[0] if self.peers else "")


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

    router = Router(serial, baud, gcs_broadcast, on_gcs=on_gcs)
    node.get_logger().info(f"Relaying {serial} to QGC (UDP 14550, broadcast {gcs_broadcast}) and the bridge (UDP 14540)")
    try:
        while rclpy.ok():
            router.step()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
