"""Unit tests for the MAVLink command bridge."""

import time
from unittest.mock import Mock
import json
import pytest
from airborne_telemetry.command_bridge import (
    CommandBridge,
    CMD_CHECK,
    CMD_START,
    CMD_PAUSE,
    CMD_RESUME,
    CMD_ABORT,
)
from pymavlink import mavutil
from std_srvs.srv import Trigger, SetBool
from std_msgs.msg import String
from interfaces.srv import StartMission, StartPreflight

@pytest.fixture
def bridge():
    node = Mock(spec=CommandBridge)
    node.mission_state = "IDLE"
    node.state_received_at = time.monotonic()
    node.px4_connected = True

    node.is_mission_state_fresh.side_effect = (lambda: CommandBridge.is_mission_state_fresh(node))
    return node

def test_fresh_mission_state(bridge):
    assert CommandBridge.is_mission_state_fresh(bridge) is True

def test_stale_mission_state(bridge):
    bridge.state_received_at = time.monotonic() - 3.0
    assert CommandBridge.is_mission_state_fresh(bridge) is False

def test_missing_mission_state(bridge):
    bridge.mission_state = None
    assert CommandBridge.is_mission_state_fresh(bridge) is False

def test_missing_state_timestamp(bridge):
    bridge.state_received_at = None
    assert CommandBridge.is_mission_state_fresh(bridge) is False

def test_mission_status_format(bridge):
    CommandBridge.send_mission_status(bridge)
    bridge.send_statustext.assert_called_once_with("LIDRON_STATE:IDLE", 6)

def test_stale_status_not_transmitted(bridge):
    bridge.state_received_at = time.monotonic() - 3.0
    CommandBridge.send_mission_status(bridge)
    bridge.send_statustext.assert_not_called()

def test_disconnected_status_not_transmitted(bridge):
    bridge.px4_connected = False
    CommandBridge.send_mission_status(bridge)
    bridge.send_statustext.assert_not_called()

def test_invalid_mission_state(bridge):
    message = Mock()
    message.data = "INVALID_STATE"
    CommandBridge.on_mission_state(bridge, message)

    assert bridge.mission_state is None
    assert bridge.state_received_at is None
    bridge.send_mission_status.assert_not_called()

def test_repeated_mission_state(bridge):
    message = Mock()
    message.data = "IDLE"
    CommandBridge.on_mission_state(bridge, message)

    assert bridge.mission_state == "IDLE"
    bridge.send_mission_status.assert_not_called()

def test_mission_state_change(bridge):
    message = Mock()
    message.data = "COMPLETE"
    CommandBridge.on_mission_state(bridge, message)

    assert bridge.mission_state == "COMPLETE"
    bridge.send_mission_status.assert_called_once()

def test_mission_state_timestamp_updated(bridge):
    bridge.state_received_at = time.monotonic() - 10.0

    message = Mock()
    message.data = "IDLE"
    CommandBridge.on_mission_state(bridge, message)
    assert CommandBridge.is_mission_state_fresh(bridge)

@pytest.fixture
def preflight_bridge(bridge):
    bridge.preflight_result = {
        "success": True,
        "checked_at_s": 100.0,
        "authorization_token": "a" * 32
    }
    bridge.preflight_received_at = 51.0
    bridge.preflight_result_count = 1

    bridge.get_clock.return_value.now.return_value.nanoseconds = (105_000_000_000)
    pending = {
        "requested_at_ros": 99.0,
        "requested_at_monotonic": 50.0,
        "authorization_token": "a" * 32
    }

    return bridge, pending

def test_valid_preflight(preflight_bridge):
    bridge, pending = preflight_bridge
    assert CommandBridge.is_preflight_valid(bridge, pending)

def test_failed_preflight(preflight_bridge):
    bridge, pending = preflight_bridge
    bridge.preflight_result["success"] = False

    assert not CommandBridge.is_preflight_valid(bridge, pending)

def test_missing_preflight(preflight_bridge):
    bridge, pending = preflight_bridge
    bridge.preflight_result = None

    assert not CommandBridge.is_preflight_valid(bridge, pending)

def test_missing_preflight_timestamp(preflight_bridge):
    bridge, pending = preflight_bridge
    bridge.preflight_received_at = None
    assert not CommandBridge.is_preflight_valid(bridge, pending)

def test_previous_preflight_reception(preflight_bridge):
    bridge, pending = preflight_bridge
    bridge.preflight_received_at = 49.0

    assert not CommandBridge.is_preflight_valid(bridge, pending)

def test_previous_preflight_timestamp(preflight_bridge):
    bridge, pending = preflight_bridge
    bridge.preflight_result["checked_at_s"] = 98.0

    assert not CommandBridge.is_preflight_valid(bridge, pending)

def test_expired_preflight(preflight_bridge):
    bridge, pending = preflight_bridge
    bridge.get_clock.return_value.now.return_value.nanoseconds = (131_000_000_000)
    assert not CommandBridge.is_preflight_valid(bridge, pending)

def test_preflight_at_30_second_limit(preflight_bridge):
    bridge, pending = preflight_bridge
    bridge.get_clock.return_value.now.return_value.nanoseconds = (130_000_000_000)
    assert CommandBridge.is_preflight_valid(bridge, pending)

def test_future_preflight(preflight_bridge):
    bridge, pending = preflight_bridge
    bridge.preflight_result["checked_at_s"] = 106.0
    assert not CommandBridge.is_preflight_valid(bridge, pending)

def test_multiple_preflight_results(preflight_bridge):
    bridge, pending = preflight_bridge
    bridge.preflight_result_count = 2
    assert not CommandBridge.is_preflight_valid(bridge, pending)

def test_invalid_preflight_json(bridge):
    bridge.pending_command = None
    bridge.preflight_result = {"success": True}
    bridge.preflight_received_at = time.monotonic()

    message = Mock()
    message.data = "invalid JSON"

    CommandBridge.on_preflight_result(bridge, message)

    assert bridge.preflight_result is None
    assert bridge.preflight_received_at is None

def test_ack_preserves_command_and_recipient(bridge):
    bridge.connection = Mock()

    CommandBridge.send_ack(bridge, 31010, 0, 254, 190)

    bridge.connection.mav.command_ack_send.assert_called_once_with(
        31010, 0, 0, 0, 254, 190
    )

def test_finish_command_clears_pending(bridge):
    bridge.pending_command = {
        "command_id": 31010,
        "source_system": 254,
        "source_component": 190
    }

    CommandBridge.finish_command(bridge, 0)

    assert bridge.pending_command is None
    bridge.send_ack.assert_called_once_with(31010, 0, 254, 190)

def test_finish_command_without_pending(bridge):
    bridge.pending_command = None
    CommandBridge.finish_command(bridge, 0)
    bridge.send_ack.assert_not_called()

@pytest.fixture
def action_bridge(bridge):
    bridge.pending_command = None
    bridge.command_timeout_s = 5.0

    bridge.prepare_start_client = Mock()
    bridge.prepare_start_client.service_is_ready.return_value = True

    bridge.start_client = Mock()
    bridge.start_client.service_is_ready.return_value = True

    bridge.preflight_client = Mock()
    bridge.preflight_client.service_is_ready.return_value = True

    bridge.start_preflight_client = Mock()
    bridge.start_preflight_client.service_is_ready.return_value = True

    bridge.enable_client = Mock()
    bridge.enable_client.service_is_ready.return_value = True

    bridge.resume_client = Mock()
    bridge.resume_client.service_is_ready.return_value = True

    bridge.abort_client = Mock()
    bridge.abort_client.service_is_ready.return_value = True

    bridge.system_id = 1
    bridge.connection = Mock()
    bridge.abort.side_effect = lambda *args: CommandBridge.abort(bridge, *args)

    return bridge


def assert_abort_returned_home(node, source=(254, 190)):
    node.connection.mav.command_long_send.assert_called_once()
    assert node.connection.mav.command_long_send.call_args.args[:3] == (1, 1, mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH)
    node.abort_client.call_async.assert_called_once()
    assert node.send_ack.call_args == ((CMD_ABORT, mavutil.mavlink.MAV_RESULT_ACCEPTED, *source),)
    assert node.pending_command is None

def test_pause_requests_enable_false(action_bridge):
    CommandBridge.request_mission_action(action_bridge, CMD_PAUSE, 254, 190)
    action_bridge.enable_client.call_async.assert_called_once()
    request = (action_bridge.enable_client.call_async.call_args.args[0])

    assert isinstance(request, SetBool.Request)
    assert request.data is False
    assert action_bridge.pending_command["command_id"] == CMD_PAUSE
    assert action_bridge.pending_command["stage"] == "MISSION_ACTION"
    action_bridge.send_ack.assert_not_called()

def test_resume_requests_explicit_trigger(action_bridge):
    action_bridge.mission_state = "HOLD"

    CommandBridge.request_mission_action(action_bridge, CMD_RESUME, 254, 190)
    action_bridge.resume_client.call_async.assert_called_once()
    action_bridge.enable_client.call_async.assert_not_called()

    request = (action_bridge.resume_client.call_async.call_args.args[0])

    assert isinstance(request, Trigger.Request)
    assert action_bridge.pending_command["command_id"] == CMD_RESUME
    action_bridge.send_ack.assert_not_called()

def test_resume_rejected_outside_hold(action_bridge):
    action_bridge.mission_state = "IDLE"

    CommandBridge.request_mission_action(action_bridge, CMD_RESUME, 254, 190)
    action_bridge.enable_client.call_async.assert_not_called()
    action_bridge.resume_client.call_async.assert_not_called()
    action_bridge.send_ack.assert_called_once_with(
        CMD_RESUME,
        mavutil.mavlink.MAV_RESULT_DENIED,
        254,
        190
    )
    assert action_bridge.pending_command is None

def test_resume_rejected_with_stale_state(action_bridge):
    action_bridge.mission_state = "HOLD"
    action_bridge.state_received_at = time.monotonic() - 3.0

    CommandBridge.request_mission_action(action_bridge, CMD_RESUME, 254, 190)
    action_bridge.enable_client.call_async.assert_not_called()
    action_bridge.resume_client.call_async.assert_not_called()
    action_bridge.send_ack.assert_called_once_with(
        CMD_RESUME,
        mavutil.mavlink.MAV_RESULT_DENIED,
        254,
        190
    )
    assert action_bridge.pending_command is None

def test_abort_returns_home_through_px4_and_is_accepted(action_bridge):
    CommandBridge.request_mission_action(action_bridge, CMD_ABORT, 254, 190)
    action_bridge.enable_client.call_async.assert_not_called()
    assert isinstance(action_bridge.abort_client.call_async.call_args.args[0], Trigger.Request)
    assert_abort_returned_home(action_bridge)


def test_abort_returns_home_even_without_autonomy(action_bridge):
    action_bridge.abort_client.service_is_ready.return_value = False
    CommandBridge.request_mission_action(action_bridge, CMD_ABORT, 254, 190)
    action_bridge.connection.mav.command_long_send.assert_called_once()
    action_bridge.send_ack.assert_called_once_with(CMD_ABORT, mavutil.mavlink.MAV_RESULT_ACCEPTED, 254, 190)

def test_mission_action_rejected_when_busy(action_bridge):
    pending = {"command_id": CMD_START}
    action_bridge.pending_command = pending

    CommandBridge.request_mission_action(
        action_bridge, CMD_PAUSE, 254, 190
    )

    action_bridge.enable_client.call_async.assert_not_called()
    action_bridge.abort_client.call_async.assert_not_called()

    action_bridge.send_ack.assert_called_once_with(
        CMD_PAUSE,
        mavutil.mavlink.MAV_RESULT_TEMPORARILY_REJECTED,
        254,
        190
    )

    assert action_bridge.pending_command is pending


def test_mission_action_service_unavailable(action_bridge):
    action_bridge.enable_client.service_is_ready.return_value = False
    CommandBridge.request_mission_action(action_bridge, CMD_PAUSE, 254, 190)
    action_bridge.enable_client.call_async.assert_not_called()

    action_bridge.send_ack.assert_called_once_with(
        CMD_PAUSE,
        mavutil.mavlink.MAV_RESULT_FAILED,
        254,
        190
    )
    assert action_bridge.pending_command is None

def test_mission_action_request_exception(action_bridge):
    action_bridge.enable_client.call_async.side_effect = (RuntimeError("Service request failed"))
    CommandBridge.request_mission_action(action_bridge, CMD_PAUSE, 254, 190)

    action_bridge.send_ack.assert_called_once_with(
        CMD_PAUSE,
        mavutil.mavlink.MAV_RESULT_FAILED,
        254,
        190
    )
    assert action_bridge.pending_command is None

def test_service_response_accepted(bridge):
    future = Mock()
    future.done.return_value = True

    response = Mock()
    response.success = True
    response.message = "Operation accepted"

    future.result.return_value = response

    CommandBridge.process_service_response(bridge, future)

    bridge.finish_command.assert_called_once_with(mavutil.mavlink.MAV_RESULT_ACCEPTED)

def test_service_response_denied(bridge):
    future = Mock()
    future.done.return_value = True

    response = Mock()
    response.success = False
    response.message = "Operation denied"

    future.result.return_value = response

    bridge.pending_command = {"command_id": CMD_ABORT}

    CommandBridge.process_service_response(bridge, future)

    bridge.finish_command.assert_called_once_with(mavutil.mavlink.MAV_RESULT_DENIED)

def test_service_response_exception(bridge):
    future = Mock()
    future.done.return_value = True
    future.result.side_effect = RuntimeError("Response failed")

    bridge.pending_command = {"command_id": CMD_ABORT}

    CommandBridge.process_service_response(bridge, future)

    bridge.finish_command.assert_called_once_with(mavutil.mavlink.MAV_RESULT_FAILED)

def test_service_response_not_ready(bridge):
    future = Mock()
    future.done.return_value = False

    CommandBridge.process_service_response(bridge, future)

    future.result.assert_not_called()
    bridge.finish_command.assert_not_called()

def test_process_without_pending_command(action_bridge):
    action_bridge.pending_command = None

    CommandBridge.process_pending_command(action_bridge)

    action_bridge.finish_command.assert_not_called()
    action_bridge.send_ack.assert_not_called()

def test_pending_command_timeout(action_bridge):
    future = Mock()
    future.done.return_value = False

    action_bridge.pending_command = {
        "command_id": CMD_CHECK,
        "source_system": 254,
        "source_component": 190,
        "future": future,
        "stage": "PREFLIGHT",
        "deadline": time.monotonic() - 1.0
    }

    CommandBridge.process_pending_command(action_bridge)

    future.cancel.assert_called_once()

    action_bridge.finish_command.assert_called_once_with(mavutil.mavlink.MAV_RESULT_FAILED)

def test_pending_preflight_waits_for_response(action_bridge):
    future = Mock()
    future.done.return_value = False

    action_bridge.pending_command = {
        "command_id": CMD_CHECK,
        "source_system": 254,
        "source_component": 190,
        "future": future,
        "stage": "PREFLIGHT",
        "deadline": time.monotonic() + 5.0
    }

    CommandBridge.process_pending_command(action_bridge)

    future.result.assert_not_called()
    action_bridge.finish_command.assert_not_called()

    assert action_bridge.pending_command["stage"] == "PREFLIGHT"

def test_valid_preflight_message(action_bridge):
    action_bridge.pending_command = {"command_id": CMD_CHECK}
    action_bridge.preflight_result_count = 0

    message = Mock()
    message.data = json.dumps({
        "success": True,
        "checked_at_s": 100.0})

    before = time.monotonic()

    CommandBridge.on_preflight_result(action_bridge, message)

    assert action_bridge.preflight_result["success"] is True
    assert action_bridge.preflight_result["checked_at_s"] == 100.0
    assert action_bridge.preflight_received_at >= before

@pytest.mark.parametrize("payload", [
    [],
    None,
    {},
    {"success": "true", "checked_at_s": 100.0},
    {"success": True, "checked_at_s": "100"},
    {"success": True, "checked_at_s": True},
    {"success": True, "checked_at_s": float("nan")},
    {"success": True, "checked_at_s": float("inf")},
])

def test_invalid_preflight_payload(action_bridge, payload):
    action_bridge.pending_command = {"command_id": CMD_CHECK}
    action_bridge.preflight_result_count = 0
    action_bridge.preflight_result = {"success": True}
    action_bridge.preflight_received_at = time.monotonic()

    message = Mock()
    message.data = json.dumps(payload)

    CommandBridge.on_preflight_result(action_bridge, message)

    assert action_bridge.preflight_result is None
    assert action_bridge.preflight_received_at is None

def test_preflight_result_count_increment(action_bridge):
    action_bridge.pending_command = {"command_id": CMD_CHECK}
    action_bridge.preflight_result_count = 0

    message = Mock()
    message.data = json.dumps({
        "success": True,
        "checked_at_s": 100.0 })

    CommandBridge.on_preflight_result(action_bridge, message)

    assert action_bridge.preflight_result_count == 1

    CommandBridge.on_preflight_result(action_bridge, message)

    assert action_bridge.preflight_result_count == 2

@pytest.mark.parametrize("success, expected_result, severity", [
    (True,
    mavutil.mavlink.MAV_RESULT_ACCEPTED,
    mavutil.mavlink.MAV_SEVERITY_INFO),
    (False,
    mavutil.mavlink.MAV_RESULT_DENIED,
    mavutil.mavlink.MAV_SEVERITY_WARNING),
])

def test_check_service_response(action_bridge, success, expected_result, severity):
    future = Mock()
    future.done.return_value = True

    response = Mock()
    response.success = success
    response.message = "Preflight test result"

    future.result.return_value = response

    action_bridge.pending_command = {
        "command_id": CMD_CHECK,
        "source_system": 254,
        "source_component": 190,
        "future": future,
        "stage": "PREFLIGHT",
        "deadline": time.monotonic() + 5.0
    }

    CommandBridge.process_pending_command(action_bridge)
    action_bridge.send_statustext.assert_called_once_with("LIDRON_CHECK:Preflight test result", severity)
    action_bridge.finish_command.assert_called_once_with(expected_result)
    action_bridge.enable_client.call_async.assert_not_called()

@pytest.mark.parametrize("command_id", [CMD_CHECK, CMD_START])

def test_request_preflight_creates_pending(action_bridge, command_id):
    action_bridge.preflight_client = Mock()
    action_bridge.preflight_client.service_is_ready.return_value = True

    action_bridge.get_clock.return_value.now.return_value.nanoseconds = (100_000_000_000)

    action_bridge.preflight_result = {"success": True}
    action_bridge.preflight_received_at = time.monotonic()
    action_bridge.preflight_result_count = 1

    CommandBridge.request_preflight(action_bridge, command_id, 254, 190)

    pending = action_bridge.pending_command

    assert pending["command_id"] == command_id
    assert pending["stage"] == "PREFLIGHT"
    assert pending["source_system"] == 254
    assert pending["source_component"] == 190
    assert pending["requested_at_ros"] == 100.0

    assert action_bridge.preflight_result is None
    assert action_bridge.preflight_received_at is None
    assert action_bridge.preflight_result_count == 0

    action_bridge.preflight_client.call_async.assert_called_once()
    action_bridge.send_ack.assert_not_called()

@pytest.mark.parametrize("command_id", [CMD_CHECK, CMD_START])

def test_preflight_service_unavailable(action_bridge, command_id):
    action_bridge.preflight_client = Mock()
    action_bridge.preflight_client.service_is_ready.return_value = False

    CommandBridge.request_preflight(action_bridge, command_id, 254, 190)

    action_bridge.preflight_client.call_async.assert_not_called()

    action_bridge.send_ack.assert_called_once_with(
        command_id,
        mavutil.mavlink.MAV_RESULT_FAILED,
        254,
        190
    )

    assert action_bridge.pending_command is None

def test_start_successful_lifecycle(action_bridge):
    future = Mock()
    future.done.return_value = True
    future.result.return_value = Mock(
        success=True,
        message="Preflight passed"
    )

    action_bridge.pending_command = {
        "command_id": CMD_START,
        "authorization_token": "a" * 32,
        "source_system": 254,
        "source_component": 190,
        "future": future,
        "stage": "PREFLIGHT",
        "deadline": time.monotonic() + 5.0
    }

    action_bridge.preflight_result_count = 1
    action_bridge.is_preflight_valid.return_value = True

    # Stage 1: Preflight service response
    CommandBridge.process_pending_command(action_bridge)

    assert action_bridge.pending_command["stage"] == ("WAIT_PREFLIGHT_RESULT")
    action_bridge.start_client.call_async.assert_not_called()

    # Stage 2: Published result validation
    CommandBridge.process_pending_command(action_bridge)

    assert action_bridge.pending_command["stage"] == ("READY_TO_START")
    action_bridge.start_client.call_async.assert_not_called()

    # Stage 3: Request explicit Start
    CommandBridge.process_pending_command(action_bridge)

    assert action_bridge.pending_command["stage"] == "START"

    action_bridge.start_client.call_async.assert_called_once()

    request = action_bridge.start_client.call_async.call_args.args[0]

    assert isinstance(request, StartMission.Request)
    assert request.authorization_token == "a" * 32
    action_bridge.enable_client.call_async.assert_not_called()

    # Stage 4: Start service response
    start_future = action_bridge.pending_command["future"]

    start_future.done.return_value = True
    start_future.result.return_value = Mock(
        success=True,
        message="Autonomy enabled"
    )

    action_bridge.process_service_response.side_effect = (
        lambda future: CommandBridge.process_service_response(action_bridge, future)
    )

    CommandBridge.process_pending_command(action_bridge)

    action_bridge.finish_command.assert_called_once_with( mavutil.mavlink.MAV_RESULT_ACCEPTED)

def test_start_failed_preflight(action_bridge):
    future = Mock()
    future.done.return_value = True
    future.result.return_value = Mock(
        success=False,
        message="Preflight failed"
    )

    action_bridge.pending_command = {
        "command_id": CMD_START,
        "source_system": 254,
        "source_component": 190,
        "future": future,
        "stage": "PREFLIGHT",
        "deadline": time.monotonic() + 5.0
    }

    CommandBridge.process_pending_command(action_bridge)

    action_bridge.finish_command.assert_called_once_with(mavutil.mavlink.MAV_RESULT_DENIED)

    action_bridge.enable_client.call_async.assert_not_called()

    action_bridge.send_statustext.assert_called_once_with(
        "LIDRON_START:Preflight failed",
        mavutil.mavlink.MAV_SEVERITY_WARNING
    )

@pytest.mark.parametrize("count, valid", [
    (1, False),
    (2, True),
    (3, True),
])

def test_start_rejects_invalid_preflight(
    action_bridge, count, valid
):
    action_bridge.pending_command = {
        "command_id": CMD_START,
        "source_system": 254,
        "source_component": 190,
        "future": Mock(),
        "stage": "WAIT_PREFLIGHT_RESULT",
        "deadline": time.monotonic() + 5.0
    }

    action_bridge.preflight_result_count = count
    action_bridge.is_preflight_valid.return_value = valid

    CommandBridge.process_pending_command(action_bridge)

    action_bridge.finish_command.assert_called_once_with(mavutil.mavlink.MAV_RESULT_DENIED)

    action_bridge.enable_client.call_async.assert_not_called()

@pytest.mark.parametrize("state, fresh, valid, ready, expected", [
    ("HOLD", True, True, True, mavutil.mavlink.MAV_RESULT_DENIED),
    ("NAVIGATING", True, True, True, mavutil.mavlink.MAV_RESULT_DENIED),
    ("IDLE", False, True, True, mavutil.mavlink.MAV_RESULT_DENIED),
    ("IDLE", True, False, True, mavutil.mavlink.MAV_RESULT_DENIED),
    ("IDLE", True, True, False, mavutil.mavlink.MAV_RESULT_FAILED),
])

def test_start_final_validation(action_bridge, state, fresh, valid, ready, expected):
    action_bridge.pending_command = {
        "command_id": CMD_START,
        "authorization_token": "a" * 32,
        "source_system": 254,
        "source_component": 190,
        "future": Mock(),
        "stage": "READY_TO_START",
        "deadline": time.monotonic() + 5.0
    }

    action_bridge.mission_state = state

    action_bridge.state_received_at = (time.monotonic() if fresh else time.monotonic() - 10.0)

    action_bridge.is_preflight_valid.return_value = valid
    action_bridge.start_client.service_is_ready.return_value = ready

    CommandBridge.process_pending_command(action_bridge)

    action_bridge.finish_command.assert_called_once_with(expected)
    action_bridge.enable_client.call_async.assert_not_called()
    action_bridge.start_client.call_async.assert_not_called()

@pytest.mark.parametrize("command_id, handler", [
    (CMD_CHECK, "request_preflight"),
    (CMD_START, "request_plan"),
    (CMD_PAUSE, "request_mission_action"),
    (CMD_RESUME, "request_mission_action"),
    (CMD_ABORT, "request_mission_action"),
])
def test_mavlink_command_routing(action_bridge, command_id, handler):
    action_bridge.system_id = 1
    action_bridge.component_id = 192

    message = Mock()
    message.target_system = 1
    message.target_component = 192
    message.command = command_id
    message.get_srcSystem.return_value = 254
    message.get_srcComponent.return_value = 190

    CommandBridge.handle_command(action_bridge, message)

    getattr(action_bridge, handler).assert_called_once_with(command_id, 254, 190)

    action_bridge.send_ack.assert_not_called()

@pytest.mark.parametrize("system, component", [
    (2, 192),
    (1, 1),
    (1, 0),
])
def test_ignore_wrong_mavlink_target(action_bridge, system, component):
    action_bridge.system_id = 1
    action_bridge.component_id = 192

    message = Mock()
    message.target_system = system
    message.target_component = component
    message.command = CMD_START

    CommandBridge.handle_command(action_bridge, message)

    action_bridge.request_preflight.assert_not_called()
    action_bridge.request_mission_action.assert_not_called()
    action_bridge.send_ack.assert_not_called()

def test_unsupported_mavlink_command(action_bridge):
    action_bridge.system_id = 1
    action_bridge.component_id = 192

    message = Mock()
    message.target_system = 1
    message.target_component = 192
    message.command = 9999
    message.get_srcSystem.return_value = 254
    message.get_srcComponent.return_value = 190

    CommandBridge.handle_command(action_bridge, message)

    action_bridge.send_ack.assert_called_once_with(
        9999,
        mavutil.mavlink.MAV_RESULT_UNSUPPORTED,
        254,
        190
    )

    action_bridge.request_preflight.assert_not_called()
    action_bridge.request_mission_action.assert_not_called()

def test_heartbeat_when_connected(action_bridge):
    action_bridge.px4_connected = True
    action_bridge.connection = Mock()

    CommandBridge.send_heartbeat(action_bridge)

    action_bridge.connection.mav.heartbeat_send.assert_called_once_with(
        mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
        mavutil.mavlink.MAV_AUTOPILOT_INVALID,
        0,
        0,
        mavutil.mavlink.MAV_STATE_ACTIVE
    )

    action_bridge.send_mission_status.assert_called_once()


def test_heartbeat_when_disconnected(action_bridge):
    action_bridge.px4_connected = False
    action_bridge.connection = Mock()

    CommandBridge.send_heartbeat(action_bridge)

    action_bridge.connection.mav.heartbeat_send.assert_not_called()
    action_bridge.send_mission_status.assert_not_called()

def test_short_statustext(action_bridge):
    action_bridge.connection = Mock()

    CommandBridge.send_statustext(
        action_bridge,
        "LIDRON_CHECK:Preflight passed",
        mavutil.mavlink.MAV_SEVERITY_INFO
    )

    action_bridge.connection.mav.statustext_send.assert_called_once_with(
        mavutil.mavlink.MAV_SEVERITY_INFO,
        b"LIDRON_CHECK:Preflight passed",
        0,
        0
    )


@pytest.mark.parametrize("length", [50, 75, 100, 120])
def test_long_statustext_chunking(action_bridge, length):
    action_bridge.connection = Mock()
    action_bridge.statustext_id = 0

    text = "A" * length

    CommandBridge.send_statustext(
        action_bridge,
        text,
        mavutil.mavlink.MAV_SEVERITY_INFO
    )

    calls = action_bridge.connection.mav.statustext_send.call_args_list

    reconstructed = b"".join(call.args[1] for call in calls)

    assert reconstructed == text.encode("utf-8") + b"\x00"

    for index, call in enumerate(calls):
        severity, chunk, message_id, sequence = call.args

        assert severity == mavutil.mavlink.MAV_SEVERITY_INFO
        assert len(chunk) <= 50
        assert message_id == 1
        assert sequence == index

@pytest.mark.parametrize("stage", [
    "PREPARE_START",
    "PREFLIGHT",
    "WAIT_PREFLIGHT_RESULT",
    "READY_TO_START",
    "START",
])
def test_abort_interrupts_pending_start(action_bridge, stage):
    old_future = Mock()
    old_future.done.return_value = False

    action_bridge.pending_command = {
        "command_id": CMD_START,
        "source_system": 254,
        "source_component": 190,
        "future": old_future,
        "stage": stage,
        "deadline": time.monotonic() + 5.0,
    }

    action_bridge.finish_command.side_effect = (
        lambda result: CommandBridge.finish_command(
            action_bridge, result
        )
    )

    abort_future = Mock()
    abort_future.done.return_value = False
    action_bridge.abort_client.call_async.return_value = abort_future

    CommandBridge.request_mission_action(
        action_bridge, CMD_ABORT, 255, 190
    )

    old_future.cancel.assert_called_once()

    assert action_bridge.send_ack.call_args_list[0] == ((CMD_START, mavutil.mavlink.MAV_RESULT_FAILED, 254, 190),)
    assert_abort_returned_home(action_bridge, (255, 190))
    assert action_bridge.preflight_result is None
    assert action_bridge.preflight_received_at is None
    assert action_bridge.preflight_result_count == 0

    # A late Start response must not restart the local sequence.
    old_future.done.return_value = True
    old_future.result.return_value = Mock(success=True)

    CommandBridge.process_pending_command(action_bridge)

    old_future.result.assert_not_called()
    action_bridge.enable_client.call_async.assert_not_called()
    action_bridge.start_client.call_async.assert_not_called()
    action_bridge.start_preflight_client.call_async.assert_not_called()
    action_bridge.prepare_start_client.call_async.assert_not_called()

    assert action_bridge.pending_command is None


def test_repeated_abort_is_never_rejected(action_bridge):
    for _ in range(3):
        CommandBridge.request_mission_action(action_bridge, CMD_ABORT, 254, 190)
    assert action_bridge.connection.mav.command_long_send.call_count == 3
    assert action_bridge.send_ack.call_args_list == [
        ((CMD_ABORT, mavutil.mavlink.MAV_RESULT_ACCEPTED, 254, 190),)] * 3


def test_start_requests_authorization(action_bridge):
    CommandBridge.request_start_authorization(
        action_bridge, CMD_START, 254, 190
    )

    action_bridge.prepare_start_client.call_async.assert_called_once()

    request = action_bridge.prepare_start_client.call_async.call_args.args[0]

    assert isinstance(request, Trigger.Request)
    assert action_bridge.pending_command["stage"] == "PREPARE_START"
    assert action_bridge.pending_command["command_id"] == CMD_START
    assert action_bridge.pending_command["source_system"] == 254
    assert action_bridge.pending_command["source_component"] == 190

    action_bridge.start_preflight_client.call_async.assert_not_called()
    action_bridge.start_client.call_async.assert_not_called()
    action_bridge.enable_client.call_async.assert_not_called()
    action_bridge.send_ack.assert_not_called()


def test_start_authorization_service_unavailable(action_bridge):
    action_bridge.prepare_start_client.service_is_ready.return_value = False

    CommandBridge.request_start_authorization(
        action_bridge, CMD_START, 254, 190
    )

    action_bridge.prepare_start_client.call_async.assert_not_called()
    action_bridge.start_preflight_client.call_async.assert_not_called()
    action_bridge.start_client.call_async.assert_not_called()

    action_bridge.send_ack.assert_called_once_with(
        CMD_START,
        mavutil.mavlink.MAV_RESULT_FAILED,
        254,
        190
    )

    assert action_bridge.pending_command is None


def test_start_authorization_rejected_when_busy(action_bridge):
    pending = {"command_id": CMD_CHECK}
    action_bridge.pending_command = pending

    CommandBridge.request_start_authorization(
        action_bridge, CMD_START, 254, 190
    )

    action_bridge.prepare_start_client.call_async.assert_not_called()

    action_bridge.send_ack.assert_called_once_with(
        CMD_START,
        mavutil.mavlink.MAV_RESULT_TEMPORARILY_REJECTED,
        254,
        190
    )

    assert action_bridge.pending_command is pending


def test_start_authorization_request_exception(action_bridge):
    action_bridge.prepare_start_client.call_async.side_effect = (
        RuntimeError("Service request failed")
    )

    CommandBridge.request_start_authorization(
        action_bridge, CMD_START, 254, 190
    )

    action_bridge.send_ack.assert_called_once_with(
        CMD_START,
        mavutil.mavlink.MAV_RESULT_FAILED,
        254,
        190
    )

    action_bridge.start_preflight_client.call_async.assert_not_called()
    action_bridge.start_client.call_async.assert_not_called()

    assert action_bridge.pending_command is None


def test_prepare_start_success_continues_to_preflight(action_bridge):
    CommandBridge.request_start_authorization(
        action_bridge, CMD_START, 254, 190
    )

    future = action_bridge.pending_command["future"]
    future.done.return_value = True
    future.result.return_value = Mock(
        success=True,
        message="a" * 32
    )

    action_bridge.preflight_result = {"success": True}
    action_bridge.preflight_received_at = time.monotonic()
    action_bridge.preflight_result_count = 1

    action_bridge.get_clock.return_value.now.return_value.nanoseconds = (
        100_000_000_000
    )

    CommandBridge.process_pending_command(action_bridge)

    pending = action_bridge.pending_command

    assert pending["stage"] == "PREFLIGHT"
    assert pending["authorization_token"] == "a" * 32
    assert pending["requested_at_ros"] == 100.0
    assert pending["command_id"] == CMD_START

    assert action_bridge.preflight_result is None
    assert action_bridge.preflight_received_at is None
    assert action_bridge.preflight_result_count == 0

    action_bridge.start_preflight_client.call_async.assert_called_once()
    action_bridge.start_client.call_async.assert_not_called()
    action_bridge.enable_client.call_async.assert_not_called()
    action_bridge.finish_command.assert_not_called()


def test_prepare_start_denied_reports_reason(action_bridge):
    CommandBridge.request_start_authorization(
        action_bridge, CMD_START, 254, 190
    )

    future = action_bridge.pending_command["future"]
    future.done.return_value = True
    future.result.return_value = Mock(
        success=False,
        message="mission state does not allow Start"
    )

    CommandBridge.process_pending_command(action_bridge)

    action_bridge.send_statustext.assert_called_once_with(
        "LIDRON_START:mission state does not allow Start",
        mavutil.mavlink.MAV_SEVERITY_WARNING
    )

    action_bridge.finish_command.assert_called_once_with(
        mavutil.mavlink.MAV_RESULT_DENIED
    )

    action_bridge.start_preflight_client.call_async.assert_not_called()
    action_bridge.start_client.call_async.assert_not_called()
    action_bridge.enable_client.call_async.assert_not_called()


@pytest.mark.parametrize("token", [
    "",
    "invalid-token",
    "g" * 32,
    "a" * 31,
    "a" * 33,
])
def test_prepare_start_rejects_invalid_token(action_bridge, token):
    CommandBridge.request_start_authorization(
        action_bridge, CMD_START, 254, 190
    )

    future = action_bridge.pending_command["future"]
    future.done.return_value = True
    future.result.return_value = Mock(
        success=True,
        message=token
    )

    CommandBridge.process_pending_command(action_bridge)

    action_bridge.finish_command.assert_called_once_with(
        mavutil.mavlink.MAV_RESULT_FAILED
    )

    action_bridge.start_preflight_client.call_async.assert_not_called()
    action_bridge.start_client.call_async.assert_not_called()
    action_bridge.enable_client.call_async.assert_not_called()


def test_prepare_start_waits_for_response(action_bridge):
    CommandBridge.request_start_authorization(
        action_bridge, CMD_START, 254, 190
    )

    future = action_bridge.pending_command["future"]
    future.done.return_value = False

    CommandBridge.process_pending_command(action_bridge)

    assert action_bridge.pending_command["stage"] == "PREPARE_START"

    future.result.assert_not_called()
    action_bridge.start_preflight_client.call_async.assert_not_called()
    action_bridge.start_client.call_async.assert_not_called()
    action_bridge.finish_command.assert_not_called()


def test_prepare_start_preflight_unavailable(action_bridge):
    CommandBridge.request_start_authorization(
        action_bridge, CMD_START, 254, 190
    )

    future = action_bridge.pending_command["future"]
    future.done.return_value = True
    future.result.return_value = Mock(
        success=True,
        message="a" * 32
    )

    action_bridge.start_preflight_client.service_is_ready.return_value = False

    CommandBridge.process_pending_command(action_bridge)

    action_bridge.finish_command.assert_called_once_with(
        mavutil.mavlink.MAV_RESULT_FAILED
    )

    action_bridge.start_preflight_client.call_async.assert_not_called()
    action_bridge.start_client.call_async.assert_not_called()
    action_bridge.enable_client.call_async.assert_not_called()


def test_prepare_start_response_exception(action_bridge):
    CommandBridge.request_start_authorization(
        action_bridge, CMD_START, 254, 190
    )

    future = action_bridge.pending_command["future"]
    future.done.return_value = True
    future.result.side_effect = RuntimeError("Service response failed")

    CommandBridge.process_pending_command(action_bridge)

    action_bridge.finish_command.assert_called_once_with(
        mavutil.mavlink.MAV_RESULT_FAILED
    )

    action_bridge.start_preflight_client.call_async.assert_not_called()
    action_bridge.start_client.call_async.assert_not_called()
    action_bridge.enable_client.call_async.assert_not_called()


def test_complete_authorized_start_lifecycle(action_bridge):
    token = "a" * 32

    action_bridge.get_clock.return_value.now.return_value.nanoseconds = (
        100_000_000_000
    )

    action_bridge.is_preflight_valid.side_effect = (
        lambda pending: CommandBridge.is_preflight_valid(
            action_bridge, pending
        )
    )

    action_bridge.finish_command.side_effect = (
        lambda result: CommandBridge.finish_command(
            action_bridge, result
        )
    )

    action_bridge.process_service_response.side_effect = (
        lambda future: CommandBridge.process_service_response(
            action_bridge, future
        )
    )

    # Stage 1: Request Start authorization.
    CommandBridge.request_start_authorization(
        action_bridge, CMD_START, 254, 190
    )

    assert action_bridge.pending_command["stage"] == "PREPARE_START"

    prepare_future = action_bridge.pending_command["future"]
    prepare_future.done.return_value = True
    prepare_future.result.return_value = Mock(
        success=True,
        message=token
    )

    # Stage 2: Authorization accepted; request preflight.
    CommandBridge.process_pending_command(action_bridge)

    assert action_bridge.pending_command["stage"] == "PREFLIGHT"
    assert action_bridge.pending_command["authorization_token"] == token

    preflight_future = action_bridge.pending_command["future"]
    preflight_future.done.return_value = True
    preflight_future.result.return_value = Mock(
        success=True,
        message="Preflight passed"
    )

    action_bridge.get_clock.return_value.now.return_value.nanoseconds = (
        101_000_000_000
    )

    CommandBridge.on_preflight_result(
        action_bridge,
        Mock(data=json.dumps({
            "success": True,
            "checked_at_s": 101.0,
            "authorization_token": token
        }))
    )

    # Stage 3: Process preflight service response.
    CommandBridge.process_pending_command(action_bridge)

    assert action_bridge.pending_command["stage"] == "WAIT_PREFLIGHT_RESULT"

    action_bridge.start_client.call_async.assert_not_called()

    # Stage 4: Validate published preflight result.
    CommandBridge.process_pending_command(action_bridge)

    assert action_bridge.pending_command["stage"] == "READY_TO_START"

    action_bridge.start_client.call_async.assert_not_called()

    # Stage 5: Request explicit Start.
    CommandBridge.process_pending_command(action_bridge)

    assert action_bridge.pending_command["stage"] == "START"

    action_bridge.start_client.call_async.assert_called_once()

    request = action_bridge.start_client.call_async.call_args.args[0]

    assert isinstance(request, StartMission.Request)
    assert request.authorization_token == token

    action_bridge.enable_client.call_async.assert_not_called()
    action_bridge.send_ack.assert_not_called()

    # Stage 6: Process Start service response.
    start_future = action_bridge.pending_command["future"]
    start_future.done.return_value = True
    start_future.result.return_value = Mock(
        success=True,
        message="preflight started"
    )

    CommandBridge.process_pending_command(action_bridge)

    assert action_bridge.pending_command is None

    action_bridge.send_ack.assert_called_once_with(
        CMD_START,
        mavutil.mavlink.MAV_RESULT_ACCEPTED,
        254,
        190
    )

    action_bridge.prepare_start_client.call_async.assert_called_once()
    action_bridge.start_preflight_client.call_async.assert_called_once()
    action_bridge.start_client.call_async.assert_called_once()
    action_bridge.enable_client.call_async.assert_not_called()


def test_start_without_authorization_is_denied(action_bridge):
    action_bridge.pending_command = {
        "command_id": CMD_START,
        "source_system": 254,
        "source_component": 190,
        "future": Mock(),
        "stage": "READY_TO_START",
        "deadline": time.monotonic() + 5.0
    }

    action_bridge.is_preflight_valid.return_value = True
    action_bridge.mission_state = "IDLE"
    action_bridge.state_received_at = time.monotonic()

    CommandBridge.process_pending_command(action_bridge)

    action_bridge.finish_command.assert_called_once_with(
        mavutil.mavlink.MAV_RESULT_DENIED
    )

    action_bridge.send_statustext.assert_called_once_with(
        "LIDRON_START:Missing Start authorization",
        mavutil.mavlink.MAV_SEVERITY_WARNING
    )

    action_bridge.start_client.call_async.assert_not_called()
    action_bridge.enable_client.call_async.assert_not_called()


def test_complete_start_failed_preflight(action_bridge):
    action_bridge.get_clock.return_value.now.return_value.nanoseconds = (
        100_000_000_000
    )

    action_bridge.finish_command.side_effect = (
        lambda result: CommandBridge.finish_command(
            action_bridge, result
        )
    )

    CommandBridge.request_start_authorization(
        action_bridge, CMD_START, 254, 190
    )

    prepare_future = action_bridge.pending_command["future"]
    prepare_future.done.return_value = True
    prepare_future.result.return_value = Mock(
        success=True,
        message="a" * 32
    )

    CommandBridge.process_pending_command(action_bridge)

    assert action_bridge.pending_command["stage"] == "PREFLIGHT"

    preflight_future = action_bridge.pending_command["future"]
    preflight_future.done.return_value = True
    preflight_future.result.return_value = Mock(
        success=False,
        message="PX4 preflight checks have not passed"
    )

    CommandBridge.process_pending_command(action_bridge)

    assert action_bridge.pending_command is None

    action_bridge.send_statustext.assert_called_once_with(
        "LIDRON_START:PX4 preflight checks have not passed",
        mavutil.mavlink.MAV_SEVERITY_WARNING
    )

    action_bridge.send_ack.assert_called_once_with(
        CMD_START,
        mavutil.mavlink.MAV_RESULT_DENIED,
        254,
        190
    )

    action_bridge.prepare_start_client.call_async.assert_called_once()
    action_bridge.start_preflight_client.call_async.assert_called_once()

    action_bridge.start_client.call_async.assert_not_called()
    action_bridge.enable_client.call_async.assert_not_called()
    action_bridge.resume_client.call_async.assert_not_called()

    # A subsequent processing cycle must not restart Start.
    CommandBridge.process_pending_command(action_bridge)

    action_bridge.start_client.call_async.assert_not_called()
    assert action_bridge.send_ack.call_count == 1


def test_abort_still_accepted_when_autonomy_call_raises(action_bridge):
    action_bridge.abort_client.call_async.side_effect = RuntimeError("Service request failed")
    CommandBridge.request_mission_action(action_bridge, CMD_ABORT, 254, 190)
    action_bridge.connection.mav.command_long_send.assert_called_once()
    action_bridge.send_ack.assert_called_once_with(CMD_ABORT, mavutil.mavlink.MAV_RESULT_ACCEPTED, 254, 190)


def test_abort_timeout_reports_unconfirmed(action_bridge):
    future = Mock()
    future.done.return_value = False

    action_bridge.pending_command = {
        "command_id": CMD_ABORT,
        "source_system": 254,
        "source_component": 190,
        "future": future,
        "stage": "MISSION_ACTION",
        "deadline": time.monotonic() - 1.0
    }

    CommandBridge.process_pending_command(action_bridge)

    future.cancel.assert_called_once()

    action_bridge.send_statustext.assert_called_once_with(
        "LIDRON_ABORT:Timeout; not confirmed",
        mavutil.mavlink.MAV_SEVERITY_WARNING
    )

    action_bridge.finish_command.assert_called_once_with(
        mavutil.mavlink.MAV_RESULT_FAILED
    )


def test_start_timeout_reports_outcome_not_confirmed(action_bridge):
    future = Mock()
    future.done.return_value = False

    action_bridge.pending_command = {
        "command_id": CMD_START,
        "source_system": 254,
        "source_component": 190,
        "future": future,
        "stage": "START",
        "deadline": time.monotonic() - 1.0
    }

    CommandBridge.process_pending_command(action_bridge)

    action_bridge.send_statustext.assert_called_once_with(
        "LIDRON_START:Timeout; outcome not confirmed",
        mavutil.mavlink.MAV_SEVERITY_WARNING
    )

    action_bridge.finish_command.assert_called_once_with(
        mavutil.mavlink.MAV_RESULT_FAILED
    )


def test_status_reporting_after_start_timeout(bridge):
    bridge.pending_command = None
    bridge.mission_state = "PREFLIGHT"
    bridge.state_received_at = time.monotonic()

    CommandBridge.send_mission_status(bridge)

    bridge.send_statustext.assert_called_once_with(
        "LIDRON_STATE:PREFLIGHT",
        mavutil.mavlink.MAV_SEVERITY_INFO
    )


def test_state_update_after_start_timeout(action_bridge):
    bridge = action_bridge

    bridge.finish_command.side_effect = (
        lambda result: CommandBridge.finish_command(
            bridge, result
        )
    )

    bridge.send_mission_status.side_effect = (
        lambda: CommandBridge.send_mission_status(bridge)
    )

    future = Mock()
    future.done.return_value = False

    bridge.pending_command = {
        "command_id": CMD_START,
        "source_system": 254,
        "source_component": 190,
        "future": future,
        "stage": "START",
        "deadline": time.monotonic() - 1.0
    }

    CommandBridge.process_pending_command(bridge)

    assert bridge.pending_command is None

    bridge.send_statustext.assert_any_call(
        "LIDRON_START:Timeout; outcome not confirmed",
        mavutil.mavlink.MAV_SEVERITY_WARNING
    )

    message = Mock()
    message.data = "PREFLIGHT"

    CommandBridge.on_mission_state(bridge, message)

    assert bridge.mission_state == "PREFLIGHT"

    bridge.send_statustext.assert_any_call(
        "LIDRON_STATE:PREFLIGHT",
        mavutil.mavlink.MAV_SEVERITY_INFO
    )


def test_start_after_pilot_override_downloads_plan(action_bridge):
    # Landed after a takeover: Start must reach the mission node, which checks disarmed itself (2026-12-08).
    action_bridge.mission_state = "PILOT_OVERRIDE"
    action_bridge.connection = Mock()
    CommandBridge.request_plan(action_bridge, CMD_START, 254, 190)
    action_bridge.send_ack.assert_not_called()
    assert action_bridge.pending_command["stage"] == "PLAN_COUNT"


def test_transition_reason_goes_to_px4_log(bridge):
    bridge.px4_connected = True
    CommandBridge.on_mission_status(bridge, String(data='{"state": "HOLD", "reason": "no safe path found"}'))
    CommandBridge.on_mission_status(bridge, String(data='{"state": "IDLE", "reason": ""}'))
    CommandBridge.on_mission_status(bridge, String(data="not json"))
    bridge.send_statustext.assert_called_once_with("LIDRON_WHY:no safe path found", mavutil.mavlink.MAV_SEVERITY_INFO)
