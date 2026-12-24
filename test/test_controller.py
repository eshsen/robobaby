"""Check clamping, PID sign and stale-input zeros."""

import math

from drive.controller import AngularPid, command_from_inputs, is_fresh
from drive.settings import Settings, updated_settings, validate_settings
import pytest


def test_fresh_command_clamps_speed_and_turns_against_error():
    """Positive error with positive kp produces negative angular speed."""
    settings = validate_settings(Settings(
        max_linear_speed=0.10,
        max_angular_speed=0.30,
        kp=1.0,
        ki=0.0,
        kd=0.0,
    ))
    pid = AngularPid()
    linear, angular = command_from_inputs(
        0.40, 0.20, True, True, pid, 0.1, settings,
    )
    assert linear == pytest.approx(0.10)
    assert angular == pytest.approx(-0.20)


def test_angular_output_is_clamped():
    """A large error cannot exceed max_angular_speed."""
    settings = validate_settings(Settings(kp=2.0, max_angular_speed=0.30))
    pid = AngularPid()
    _, angular = command_from_inputs(
        0.05, 1.0, True, True, pid, 0.1, settings,
    )
    assert angular == pytest.approx(-0.30)


def test_optional_error_clamp_limits_the_measurement():
    """A positive max_angular_error clips the PID measurement."""
    settings = validate_settings(Settings(
        kp=1.0, max_angular_error=0.10, max_angular_speed=1.0,
    ))
    pid = AngularPid()
    _, angular = command_from_inputs(
        0.05, 0.50, True, True, pid, 0.1, settings,
    )
    assert angular == pytest.approx(-0.10)


def test_stale_input_publishes_zero_and_resets_pid():
    """Missing or stale inputs produce a zero command."""
    settings = validate_settings(Settings())
    pid = AngularPid()
    command_from_inputs(0.05, 0.20, True, True, pid, 0.1, settings)
    linear, angular = command_from_inputs(
        0.05, 0.20, True, False, pid, 0.1, settings,
    )
    assert linear == 0.0
    assert angular == 0.0


def test_nonfinite_speed_publishes_zero():
    """NaN on the speed input is treated as an invalid command."""
    settings = validate_settings(Settings())
    pid = AngularPid()
    linear, angular = command_from_inputs(
        math.nan, 0.0, True, True, pid, 0.1, settings,
    )
    assert linear == 0.0
    assert angular == 0.0


def test_timeout_uses_receive_age():
    """A sample older than the timeout is stale."""
    assert is_fresh(1.0, 1.2, 0.25) is True
    assert is_fresh(1.0, 1.3, 0.25) is False
    assert is_fresh(None, 1.0, 0.25) is False


def test_invalid_limit_is_rejected():
    """A non-positive speed limit is not accepted."""
    with pytest.raises(ValueError):
        validate_settings(Settings(max_linear_speed=0.0))
    current = validate_settings(Settings())
    with pytest.raises(ValueError):
        updated_settings(current, {'control_rate': 0.0})
