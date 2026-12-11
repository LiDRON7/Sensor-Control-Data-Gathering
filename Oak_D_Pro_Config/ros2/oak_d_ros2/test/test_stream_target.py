from types import SimpleNamespace

from std_msgs.msg import String

from oak_d_ros2.node import OakDistanceNode


def fake_node():
    calls = []
    node = SimpleNamespace(stream_host='', calls=calls,
                           get_logger=lambda: SimpleNamespace(info=lambda text: None))
    node._stop_gstreamer = lambda: calls.append('stop')
    node._start_stream = lambda host: (calls.append(host), setattr(node, 'stream_host', host))
    return node


def test_video_follows_the_qgc_laptop_and_stops_when_it_leaves():
    node = fake_node()
    OakDistanceNode._on_gcs(node, String(data='10.42.0.11'))
    OakDistanceNode._on_gcs(node, String(data='10.42.0.11'))  # same laptop again: keep streaming, no restart
    OakDistanceNode._on_gcs(node, String(data='10.42.0.12'))
    OakDistanceNode._on_gcs(node, String(data=''))
    assert node.calls == ['stop', '10.42.0.11', 'stop', '10.42.0.12', 'stop']
    assert node.stream_host == ''
