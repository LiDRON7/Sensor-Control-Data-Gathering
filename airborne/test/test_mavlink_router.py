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
                    bridge=bridge.getsockname(), on_gcs=seen.append, ignore_loopback=False)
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


def test_router_survives_the_pixhawk_usb_going_away_and_reopens_it():
    master, slave = os.openpty()
    qgc, bridge = udp(), udp()
    router = Router(os.ttyname(slave), 115200, "127.0.0.1", gcs_port=0, bridge=bridge.getsockname(),
                    log=lambda text: None, ignore_loopback=False)
    os.close(master)  # Pixhawk unplugged or rebooting: reads fail with an I/O error
    run(router)
    assert router.px4 is None
    # QGC traffic still reaches the bridge with the Pixhawk gone.
    qgc.sendto(b"qgc-bytes", ("127.0.0.1", router.gcs.getsockname()[1]))
    run(router)
    assert bridge.recv(100) == b"qgc-bytes"
    # The Pixhawk comes back (here on a new port): the router reopens it within a second.
    master, slave = os.openpty()
    router.serial = os.ttyname(slave)
    for _ in range(30):
        router.step(timeout=0.05)
    assert router.px4 is not None
    os.write(master, b"px4-again")
    run(router)
    assert qgc.recv(100) == b"px4-again"


def test_a_tool_on_the_pi_gets_mavlink_but_not_the_video():
    master, slave = os.openpty()
    tool, bridge = udp(), udp()
    seen = []
    router = Router(os.ttyname(slave), 115200, "127.0.0.1", gcs_port=0, bridge=bridge.getsockname(),
                    on_gcs=seen.append, log=lambda text: None)
    tool.sendto(b"tool-bytes", ("127.0.0.1", router.gcs.getsockname()[1]))
    run(router)
    assert os.read(master, 100) == b"tool-bytes"
    os.write(master, b"px4-reply")
    run(router)
    assert tool.recv(100) == b"px4-reply"
    assert seen == []
