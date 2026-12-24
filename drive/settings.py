"""Validate drive settings without starting ROS."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Settings:
    """Store validated drive, PID and topic settings."""

    max_linear_speed: float = 0.10
    max_angular_speed: float = 0.30
    max_angular_error: float = 0.0
    kp: float = 1.0
    ki: float = 0.0
    kd: float = 0.0
    control_rate: float = 10.0
    input_timeout: float = 0.25
    linear_speed_topic: str = '/delta/linear_speed'
    angular_error_topic: str = '/delta/angular_error'
    cmd_vel_topic: str = '/cmd_vel'
    frame_id: str = 'base_link'


_NUMERIC_LIMITS = (
    ('max_linear_speed', 0.0, None, False),
    ('max_angular_speed', 0.0, None, False),
    ('max_angular_error', 0.0, None, True),
    ('kp', None, None, True),
    ('ki', None, None, True),
    ('kd', None, None, True),
    ('control_rate', 1.0, 50.0, True),
    ('input_timeout', 0.0, 5.0, False),
)

_TOPIC_FIELDS = (
    'linear_speed_topic',
    'angular_error_topic',
    'cmd_vel_topic',
)


def _as_float(name, value):
    """Return a finite float or raise ValueError."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f'{name} must be a number')
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f'{name} must be finite')
    return number


def _as_topic(name, value):
    """Return a non-empty topic name or raise ValueError."""
    if not isinstance(value, str):
        raise ValueError(f'{name} must be a string')
    topic = value.strip()
    if not topic:
        raise ValueError(f'{name} must not be empty')
    if any(char.isspace() for char in topic):
        raise ValueError(f'{name} must not contain whitespace')
    return topic


def validate_settings(settings):
    """Reject nonnumeric, nonfinite or out-of-range settings."""
    values = {
        'max_linear_speed': settings.max_linear_speed,
        'max_angular_speed': settings.max_angular_speed,
        'max_angular_error': settings.max_angular_error,
        'kp': settings.kp,
        'ki': settings.ki,
        'kd': settings.kd,
        'control_rate': settings.control_rate,
        'input_timeout': settings.input_timeout,
    }

    for name, minimum, maximum, inclusive_min in _NUMERIC_LIMITS:
        number = _as_float(name, values[name])
        if minimum is not None:
            if inclusive_min and number < minimum:
                raise ValueError(f'{name} must be >= {minimum}')
            if not inclusive_min and number <= minimum:
                raise ValueError(f'{name} must be > {minimum}')
        if maximum is not None and number > maximum:
            raise ValueError(f'{name} must be <= {maximum}')

    for name in _TOPIC_FIELDS:
        _as_topic(name, getattr(settings, name))

    frame_id = settings.frame_id
    if not isinstance(frame_id, str) or not frame_id.strip():
        raise ValueError('frame_id must be a non-empty string')
    if any(char.isspace() for char in frame_id):
        raise ValueError('frame_id must not contain whitespace')

    return Settings(
        max_linear_speed=float(settings.max_linear_speed),
        max_angular_speed=float(settings.max_angular_speed),
        max_angular_error=float(settings.max_angular_error),
        kp=float(settings.kp),
        ki=float(settings.ki),
        kd=float(settings.kd),
        control_rate=float(settings.control_rate),
        input_timeout=float(settings.input_timeout),
        linear_speed_topic=_as_topic(
            'linear_speed_topic', settings.linear_speed_topic,
        ),
        angular_error_topic=_as_topic(
            'angular_error_topic', settings.angular_error_topic,
        ),
        cmd_vel_topic=_as_topic('cmd_vel_topic', settings.cmd_vel_topic),
        frame_id=frame_id.strip(),
    )


def updated_settings(current, changes):
    """Return a validated candidate without modifying current settings."""
    values = {
        'max_linear_speed': current.max_linear_speed,
        'max_angular_speed': current.max_angular_speed,
        'max_angular_error': current.max_angular_error,
        'kp': current.kp,
        'ki': current.ki,
        'kd': current.kd,
        'control_rate': current.control_rate,
        'input_timeout': current.input_timeout,
        'linear_speed_topic': current.linear_speed_topic,
        'angular_error_topic': current.angular_error_topic,
        'cmd_vel_topic': current.cmd_vel_topic,
        'frame_id': current.frame_id,
    }

    unknown = set(changes) - set(values)
    if unknown:
        raise ValueError(f'Unknown settings: {sorted(unknown)}')

    values.update(changes)
    return validate_settings(Settings(**values))
