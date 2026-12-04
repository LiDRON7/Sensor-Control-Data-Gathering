import os
import socket

os.environ["MAVLINK20"] = "1"

from pymavlink.dialects.v20 import common as mavlink

from airborne_telemetry.mavlink_router import Router


def heartbeat(component):
    mav = mavlink.MAVLink(None, srcSystem=1, srcComponent=component)
    return mav.heartbeat_encode(2, 12, 0, 0, 0).pack(mav)


def udp():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", 0))
    sock.settimeout(2)
    return sock


def run(router, steps=5):
    for _ in range(steps):
        router.step(timeout=0.05)


def test_router_finds_qgc_by_broadcast_then_relays_everything_both_ways():
    master, slave = os.openpty()
    qgc, bridge = udp(), udp()
    seen = []
    router = Router(os.ttyname(slave), 115200, "127.0.0.1", gcs_port=0,
                    bridge=bridge.getsockname(), on_gcs=seen.append)
    # A test can't receive a real broadcast, so "broadcast" goes to the fake QGC's port.
    router.broadcast = qgc.getsockname()

    # Before QGC answers, only the autopilot's heartbeat reaches it; the bridge gets everything.
    other = heartbeat(component=192)
    os.write(master, heartbeat(component=1) + other)
    run(router)
    assert mavlink.MAVLink(None).parse_buffer(qgc.recv(4096))[0].get_srcComponent() == 1
    received = b""
    while len(received) < 2 * len(other):
        received += bridge.recv(4096)

    # QGC answers: its bytes go to the Pixhawk and the bridge, and it is announced for the video.
    command = b"qgc-bytes"
    qgc.sendto(command, ("127.0.0.1", router.gcs.getsockname()[1]))
    run(router)
    assert os.read(master, 100) == command
    assert bridge.recv(100) == command
    assert seen == ["127.0.0.1"]

    # Now the whole Pixhawk stream and the bridge's replies go to QGC.
    os.write(master, b"px4-stream")
    run(router)
    assert qgc.recv(100) == b"px4-stream"
    bridge.sendto(b"bridge-reply", router.bridge.getsockname())
    run(router)
    assert qgc.recv(100) == b"bridge-reply"
    assert os.read(master, 100) == b"bridge-reply"
