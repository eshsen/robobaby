"""Compute a clamped Twist command from speed and angular error."""

import math


def clamp(value, limit):
    """Clamp value to the closed interval [-limit, limit]."""
    if value > limit:
        return limit
    if value < -limit:
        return -limit
    return value


def clamp_angular_error(angular_error, max_angular_error):
    """Optionally clamp the measured angular error.

    A non-positive max_angular_error disables the clamp.
    """
    if max_angular_error > 0.0:
        return clamp(angular_error, max_angular_error)
    return angular_error


def is_fresh(received_at, now, timeout):
    """Return True when a sample exists and is not older than timeout."""
    if received_at is None:
        return False
    age = now - received_at
    return 0.0 <= age <= timeout


class AngularPid:
    """Drive angular error to the setpoint 0 and emit angular velocity."""

    def __init__(self):
        """Start with a cleared integrator and no previous sample."""
        self.reset()

    def reset(self):
        """Clear integral and derivative history."""
        self._integral = 0.0
        self._previous_error = None

    def step(self, angular_error, dt, kp, ki, kd, max_angular_speed,
             max_angular_error):
        """Return clamped angular velocity for one control period.

        The PID setpoint is 0 and the measurement is angular_error, so
        the controller error is ``0 - angular_error``. A positive
        angular_error therefore produces a negative angular velocity
        when kp is positive.
        """
        if not math.isfinite(angular_error):
            self.reset()
            return 0.0

        measurement = clamp_angular_error(angular_error, max_angular_error)
        error = 0.0 - measurement

        if dt <= 0.0 or not math.isfinite(dt):
            derivative = 0.0
        elif self._previous_error is None:
            derivative = 0.0
        else:
            derivative = (error - self._previous_error) / dt

        self._integral += error * max(dt, 0.0)
        if ki != 0.0:
            integral_limit = max_angular_speed / abs(ki)
            self._integral = clamp(self._integral, integral_limit)
        else:
            self._integral = 0.0

        output = kp * error + ki * self._integral + kd * derivative
        self._previous_error = error

        if not math.isfinite(output):
            self.reset()
            return 0.0
        return clamp(output, max_angular_speed)


def command_from_inputs(
    linear_speed,
    angular_error,
    speed_fresh,
    error_fresh,
    pid,
    dt,
    settings,
):
    """Return (linear.x, angular.z). Stale or invalid inputs yield zeros."""
    if not speed_fresh or not error_fresh:
        pid.reset()
        return 0.0, 0.0
    if linear_speed is None or angular_error is None:
        pid.reset()
        return 0.0, 0.0
    if not math.isfinite(linear_speed) or not math.isfinite(angular_error):
        pid.reset()
        return 0.0, 0.0

    linear = clamp(float(linear_speed), settings.max_linear_speed)
    angular = pid.step(
        float(angular_error),
        dt,
        settings.kp,
        settings.ki,
        settings.kd,
        settings.max_angular_speed,
        settings.max_angular_error,
    )
    return linear, angular
