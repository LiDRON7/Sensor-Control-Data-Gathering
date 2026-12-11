"""Destination selection using real MAVLink mission message encoding."""

import io
import time
from unittest.mock import Mock, call

import pytest
from pymavlink import mavutil

from airborne_telemetry.command_bridge import CommandBridge, CMD_START, CMD_ABORT
from test_command_bridge import bridge, action_bridge

mav = mavutil.mavlink


@pytest.fixture
def plan_bridge(action_bridge):
    node = action_bridge
    node.system_id, node.component_id = 1, 192
    node.connection = Mock()
    node.destination_client = Mock()
    node.destination_client.service_is_ready.return_value = True
    for name in ("request_plan", "send_plan_request", "reject_plan", "finish_command",
                 "handle_plan_message"):
        getattr(node, name).side_effect = getattr(CommandBridge, name).__get__(node)
    return node


def receive(node, message, source_system=1, source_component=1):
    buffer = io.BytesIO()
    encoder = mav.MAVLink(buffer, srcSystem=source_system, srcComponent=source_component)
    encoder.send(message)
    decoded = mav.MAVLink(None).parse_buffer(buffer.getvalue())[0]
    CommandBridge.handle_plan_message(node, decoded)


def count(node, size):
    receive(node, mav.MAVLink_mission_count_message(1, 192, size, 0))


def waypoint(node, sequence, latitude=18.1, longitude=-66.2,
             command=mav.MAV_CMD_NAV_WAYPOINT, frame=mav.MAV_FRAME_GLOBAL_RELATIVE_ALT, altitude=9999.0):
    receive(node, mav.MAVLink_mission_item_int_message(
        1, 192, sequence, frame, command, 0, 1, 0, 0, 0, 0,
        round(latitude * 1e7), round(longitude * 1e7), altitude, 0))


def start(node):
    CommandBridge.request_plan(node, CMD_START, 254, 190)


def test_last_waypoint_and_updated_plan_are_read_on_each_start(plan_bridge):
    node = plan_bridge
    for latitude in (18.1, 18.2):
        start(node)
        count(node, 3)
        waypoint(node, 0, latitude=18.0)
        waypoint(node, 1, latitude=latitude)
        waypoint(node, 2, command=mav.MAV_CMD_NAV_RETURN_TO_LAUNCH)
        request = node.destination_client.call_async.call_args.args[0]
        assert request.latitude == latitude
        assert request.longitude == -66.2
        assert request.use_cruise_altitude is True
        assert request.altitude == 0.0
        assert request.cruise_altitude_m == 0.0
        node.request_start_authorization.assert_not_called()
        future = node.pending_command["future"]
        future.done.return_value = True
        future.result.return_value = Mock(accepted=True)
        CommandBridge.process_pending_command(node)
        node.request_start_authorization.assert_called_once_with(CMD_START, 254, 190)
        node.request_start_authorization.reset_mock()
    assert node.connection.mav.mission_request_list_send.call_count == 2


@pytest.mark.parametrize("size", [0, 65536])
def test_empty_or_invalid_count_does_not_reuse_destination(plan_bridge, size):
    start(plan_bridge)
    # Out-of-range counts cannot be encoded as uint16; exercise validation directly.
    message = Mock(target_system=1, target_component=192, mission_type=0, count=size)
    message.get_type.return_value = "MISSION_COUNT"
    message.get_srcSystem.return_value = message.get_srcComponent.return_value = 1
    CommandBridge.handle_plan_message(plan_bridge, message)
    assert plan_bridge.pending_command is None
    plan_bridge.destination_client.call_async.assert_not_called()
    plan_bridge.request_start_authorization.assert_not_called()


@pytest.mark.parametrize("frame,latitude", [(mav.MAV_FRAME_LOCAL_NED, 18.0),
                                           (mav.MAV_FRAME_GLOBAL_INT, 91.0)])
def test_invalid_waypoint_rejected(plan_bridge, frame, latitude):
    start(plan_bridge)
    count(plan_bridge, 1)
    waypoint(plan_bridge, 0, latitude=latitude, frame=frame)
    assert plan_bridge.pending_command is None
    plan_bridge.destination_client.call_async.assert_not_called()


def test_no_waypoint_rejected(plan_bridge):
    start(plan_bridge)
    count(plan_bridge, 1)
    waypoint(plan_bridge, 0, command=mav.MAV_CMD_NAV_TAKEOFF)
    assert plan_bridge.pending_command is None
    plan_bridge.destination_client.call_async.assert_not_called()


def test_unrelated_source_and_mission_type_ignored(plan_bridge):
    start(plan_bridge)
    receive(plan_bridge, mav.MAVLink_mission_count_message(1, 192, 1, 0), 2)
    receive(plan_bridge, mav.MAVLink_mission_count_message(1, 192, 1, 1))
    receive(plan_bridge, mav.MAVLink_mission_count_message(1, 190, 1, 0))
    assert plan_bridge.pending_command["stage"] == "PLAN_COUNT"
    plan_bridge.destination_client.call_async.assert_not_called()


def test_out_of_order_item_requests_expected_item(plan_bridge):
    start(plan_bridge)
    count(plan_bridge, 2)
    waypoint(plan_bridge, 1)
    plan_bridge.connection.mav.mission_request_int_send.assert_called_with(1, 1, 0, 0)
    assert plan_bridge.pending_command["last_waypoint"] is None


def test_timeout_retries_then_fails_without_start(plan_bridge):
    start(plan_bridge)
    for _ in range(6):
        plan_bridge.pending_command["deadline"] = time.monotonic() - 1
        CommandBridge.process_pending_command(plan_bridge)
    assert plan_bridge.connection.mav.mission_request_list_send.call_count == 6
    assert plan_bridge.pending_command is None
    plan_bridge.request_start_authorization.assert_not_called()


@pytest.mark.parametrize("accepted", [False, True])
def test_destination_response_controls_authorization(plan_bridge, accepted):
    start(plan_bridge)
    count(plan_bridge, 1)
    waypoint(plan_bridge, 0)
    future = plan_bridge.pending_command["future"]
    future.done.return_value = True
    future.result.return_value = Mock(accepted=accepted, message="mission is active")
    CommandBridge.process_pending_command(plan_bridge)
    assert plan_bridge.request_start_authorization.called is accepted


def test_abort_cancels_download_and_late_items_cannot_start(plan_bridge):
    start(plan_bridge)
    count(plan_bridge, 1)
    CommandBridge.request_mission_action(plan_bridge, CMD_ABORT, 254, 190)
    waypoint(plan_bridge, 0)
    assert plan_bridge.pending_command is None
    plan_bridge.connection.mav.mission_ack_send.assert_called_with(
        1, 1, mav.MAV_MISSION_OPERATION_CANCELLED, 0)
    plan_bridge.destination_client.call_async.assert_not_called()
    plan_bridge.request_start_authorization.assert_not_called()


def test_slow_plan_reports_progress_until_abort(plan_bridge, monkeypatch):
    node = plan_bridge
    clock = Mock()
    monkeypatch.setattr("airborne_telemetry.command_bridge.time", clock)
    clock.monotonic.return_value = 100.0
    node.state_received_at = 100.0
    start(node)

    for now in (100.0, 100.25, 100.5, 101.0, 101.5, 101.55):
        clock.monotonic.return_value = now
        CommandBridge.process_pending_command(node)

    progress = call(CMD_START, mav.MAV_RESULT_IN_PROGRESS, 254, 190)
    assert node.send_ack.call_args_list == [progress] * 4
    assert node.connection.mav.mission_request_list_send.call_count == 2
    node.request_start_authorization.assert_not_called()

    CommandBridge.request_mission_action(node, CMD_ABORT, 254, 190)
    count(node, 1)
    waypoint(node, 0)
    assert node.send_ack.call_args_list == [
        *([progress] * 4), call(CMD_START, mav.MAV_RESULT_FAILED, 254, 190),
        call(CMD_ABORT, mav.MAV_RESULT_ACCEPTED, 254, 190),
    ]
    assert node.pending_command is None
    node.destination_client.call_async.assert_not_called()
    node.request_start_authorization.assert_not_called()


def test_failed_download_cancellation_does_not_block_abort(plan_bridge):
    start(plan_bridge)
    plan_bridge.connection.mav.mission_ack_send.side_effect = OSError("link lost")
    CommandBridge.request_mission_action(plan_bridge, CMD_ABORT, 254, 190)
    plan_bridge.abort_client.call_async.assert_called_once()
    plan_bridge.connection.mav.command_long_send.assert_called_once()
    assert plan_bridge.pending_command is None


def test_lost_item_is_re_requested(plan_bridge):
    start(plan_bridge)
    count(plan_bridge, 2)
    waypoint(plan_bridge, 0)
    plan_bridge.pending_command["deadline"] = time.monotonic() - 1
    CommandBridge.process_pending_command(plan_bridge)
    plan_bridge.connection.mav.mission_request_int_send.assert_called_with(1, 1, 1, 0)
    waypoint(plan_bridge, 1)
    plan_bridge.destination_client.call_async.assert_called_once()


def test_destination_service_unavailable_rejects_start(plan_bridge):
    plan_bridge.destination_client.service_is_ready.return_value = False
    start(plan_bridge)
    count(plan_bridge, 1)
    waypoint(plan_bridge, 0)
    assert plan_bridge.pending_command is None
    plan_bridge.request_start_authorization.assert_not_called()


def test_px4_download_rejection_does_not_start(plan_bridge):
    start(plan_bridge)
    receive(plan_bridge, mav.MAVLink_mission_ack_message(1, 192, mav.MAV_MISSION_DENIED, 0))
    assert plan_bridge.pending_command is None
    plan_bridge.request_start_authorization.assert_not_called()


def test_takeoff_altitude_sets_cruise_height(plan_bridge):
    start(plan_bridge)
    count(plan_bridge, 2)
    waypoint(plan_bridge, 0, command=mav.MAV_CMD_NAV_TAKEOFF, altitude=8.0)
    waypoint(plan_bridge, 1)
    request = plan_bridge.destination_client.call_async.call_args.args[0]
    assert request.cruise_altitude_m == 8.0


def test_takeoff_altitude_above_sea_level_rejected(plan_bridge):
    start(plan_bridge)
    count(plan_bridge, 2)
    waypoint(plan_bridge, 0, command=mav.MAV_CMD_NAV_TAKEOFF, frame=mav.MAV_FRAME_GLOBAL)
    assert plan_bridge.pending_command is None
    plan_bridge.destination_client.call_async.assert_not_called()
