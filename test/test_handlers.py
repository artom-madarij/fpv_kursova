from types import SimpleNamespace
from unittest.mock import MagicMock

from nav_msgs.msg import Odometry

from fpv_kursova.flight_state import FlightState
from fpv_kursova.handlers.arming import ArmingHandler
from fpv_kursova.handlers.landing import LandingHandler
from fpv_kursova.handlers.setting_guided import SettingGuidedHandler
from fpv_kursova.handlers.taking_off import TakingOffHandler
from fpv_kursova.handlers.target_waiting_for_system import TargetWaitingForSystemHandler
from fpv_kursova.handlers.waiting_for_landing import WaitingForLandingHandler
from fpv_kursova.handlers.waiting_obstacle import WaitingObstacleHandler


def answer(**fields):
    future = MagicMock()
    future.result.return_value = SimpleNamespace(**fields)
    return future


def broken():
    future = MagicMock()
    future.result.side_effect = RuntimeError("timeout")
    return future


def test_arming(node):
    node.arm_client.call_async = MagicMock()
    ArmingHandler().handle(node)
    assert node.request_in_progress
    ArmingHandler().arm_callback(node, answer(result=True))
    assert node.state == FlightState.TAKING_OFF
    ArmingHandler().arm_callback(node, answer(result=False))
    assert node.state == FlightState.ERROR


def test_guided_and_land_modes(node):
    SettingGuidedHandler().guided_mode_callback(node, answer(status=True, curr_mode=4))
    assert node.state == FlightState.ARMING
    SettingGuidedHandler().guided_mode_callback(node, answer(status=False, curr_mode=0))
    assert node.state == FlightState.ERROR
    LandingHandler().land_mode_callback(node, answer(status=True, curr_mode=9))
    assert node.state == FlightState.WAITING_FOR_LANDING
    LandingHandler().land_mode_callback(node, broken())
    assert node.state == FlightState.ERROR


def test_takeoff(node):
    TakingOffHandler().takeoff_callback(node, answer(status=True))
    assert node.state == FlightState.HOVERING and node.hover_started_at is not None
    TakingOffHandler().takeoff_callback(node, answer(status=False))
    assert node.state == FlightState.ERROR


def test_landing_finishes_when_on_ground(node):
    node.state = FlightState.WAITING_FOR_LANDING
    node.status = SimpleNamespace(flying=True)
    WaitingForLandingHandler().handle(node)
    assert node.state == FlightState.WAITING_FOR_LANDING
    node.status = SimpleNamespace(flying=False)
    WaitingForLandingHandler().handle(node)
    assert node.state == FlightState.FINISHED


def test_wait_obstacle_then_replan(node):
    node.state = FlightState.WAITING_OBSTACLE
    node.current_path = [(1.0, 1.0)]
    handler = WaitingObstacleHandler()
    handler.handle(node)
    assert node.state == FlightState.WAITING_OBSTACLE
    handler.started_at -= node.replan_cooldown
    handler.handle(node)
    assert node.state == FlightState.PLANNING
    assert node.replan_count == 1 and node.current_path == []


def test_startup_check(node):
    handler = TargetWaitingForSystemHandler()
    handler.handle(node)
    assert node.state == FlightState.WAITING_FOR_SYSTEM
    handler.started_at -= node.startup_check_timeout + 1
    handler.handle(node)
    assert node.state == FlightState.ERROR

    node.state = FlightState.WAITING_FOR_SYSTEM
    node.status = SimpleNamespace(armed=False)
    node.services_ready = lambda: True
    node.scan = object()
    node.tf_buffer.can_transform = lambda *args: True
    TargetWaitingForSystemHandler().handle(node)
    assert node.state == FlightState.WAITING_FOR_SYSTEM

    node.odometry = Odometry()
    TargetWaitingForSystemHandler().handle(node)
    assert node.state == FlightState.PREARM_CHECK
