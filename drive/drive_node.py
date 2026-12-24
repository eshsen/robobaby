"""Publish TwistStamped from linear speed and angular error."""

from drive.controller import AngularPid, command_from_inputs, is_fresh
from drive.settings import Settings, updated_settings, validate_settings
from geometry_msgs.msg import TwistStamped
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float32


class DriveNode(Node):
    """Pass through clamped speed and steer with a PID on angular error."""

    def __init__(self):
        """Declare parameters and create ROS entities."""
        super().__init__('drive_node')

        self.declare_parameter('max_linear_speed', 0.10)
        self.declare_parameter('max_angular_speed', 0.30)
        self.declare_parameter('max_angular_error', 0.0)
        self.declare_parameter('kp', 1.0)
        self.declare_parameter('ki', 0.0)
        self.declare_parameter('kd', 0.0)
        self.declare_parameter('control_rate', 10.0)
        self.declare_parameter('input_timeout', 0.25)
        self.declare_parameter('linear_speed_topic', '/delta/linear_speed')
        self.declare_parameter('angular_error_topic', '/delta/angular_error')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('frame_id', 'base_link')

        self._settings = validate_settings(self._read_settings())
        self._pid = AngularPid()
        self._linear_speed = None
        self._angular_error = None
        self._speed_time = None
        self._error_time = None
        self._last_control_time = None
        self._stale_logged = False

        self._speed_sub = None
        self._error_sub = None
        self._cmd_pub = None
        self._timer = None
        self._connect_interfaces()

        self.add_on_set_parameters_callback(self._validate_parameters)
        self.add_post_set_parameters_callback(self._apply_parameters)

    def _read_settings(self):
        """Read the currently declared parameter values."""
        return Settings(
            max_linear_speed=self.get_parameter('max_linear_speed').value,
            max_angular_speed=self.get_parameter('max_angular_speed').value,
            max_angular_error=self.get_parameter('max_angular_error').value,
            kp=self.get_parameter('kp').value,
            ki=self.get_parameter('ki').value,
            kd=self.get_parameter('kd').value,
            control_rate=self.get_parameter('control_rate').value,
            input_timeout=self.get_parameter('input_timeout').value,
            linear_speed_topic=self.get_parameter('linear_speed_topic').value,
            angular_error_topic=self.get_parameter(
                'angular_error_topic',
            ).value,
            cmd_vel_topic=self.get_parameter('cmd_vel_topic').value,
            frame_id=self.get_parameter('frame_id').value,
        )

    def _connect_interfaces(self):
        """Create subscriptions, the publisher and the control timer."""
        self._speed_sub = self.create_subscription(
            Float32,
            self._settings.linear_speed_topic,
            self._on_linear_speed,
            10,
        )
        self._error_sub = self.create_subscription(
            Float32,
            self._settings.angular_error_topic,
            self._on_angular_error,
            10,
        )
        self._cmd_pub = self.create_publisher(
            TwistStamped, self._settings.cmd_vel_topic, 10,
        )
        self._timer = self.create_timer(
            1.0 / self._settings.control_rate, self._on_timer,
        )

    def _disconnect_interfaces(self):
        """Drop subscriptions, the publisher and the control timer."""
        if self._timer is not None:
            self._timer.cancel()
            self.destroy_timer(self._timer)
            self._timer = None
        if self._speed_sub is not None:
            self.destroy_subscription(self._speed_sub)
            self._speed_sub = None
        if self._error_sub is not None:
            self.destroy_subscription(self._error_sub)
            self._error_sub = None
        if self._cmd_pub is not None:
            self.destroy_publisher(self._cmd_pub)
            self._cmd_pub = None

    def _candidate_settings(self, parameters):
        """Build a validated candidate from the requested changes."""
        names = {
            'max_linear_speed',
            'max_angular_speed',
            'max_angular_error',
            'kp',
            'ki',
            'kd',
            'control_rate',
            'input_timeout',
            'linear_speed_topic',
            'angular_error_topic',
            'cmd_vel_topic',
            'frame_id',
        }
        changes = {
            parameter.name: parameter.value
            for parameter in parameters
            if parameter.name in names
        }
        return updated_settings(self._settings, changes)

    def _validate_parameters(self, parameters):
        """Validate without changing active state or ROS entities."""
        try:
            self._candidate_settings(parameters)
        except ValueError as error:
            return SetParametersResult(
                successful=False, reason=str(error),
            )
        return SetParametersResult(successful=True)

    def _apply_parameters(self, parameters):
        """Apply settings after the parameter update succeeds."""
        candidate = self._candidate_settings(parameters)
        reconnect = (
            candidate.linear_speed_topic != self._settings.linear_speed_topic
            or candidate.angular_error_topic
            != self._settings.angular_error_topic
            or candidate.cmd_vel_topic != self._settings.cmd_vel_topic
            or candidate.control_rate != self._settings.control_rate
        )
        gains_changed = (
            candidate.kp != self._settings.kp
            or candidate.ki != self._settings.ki
            or candidate.kd != self._settings.kd
            or candidate.max_angular_speed != self._settings.max_angular_speed
            or candidate.max_angular_error != self._settings.max_angular_error
        )

        self._settings = candidate
        if gains_changed:
            self._pid.reset()
        if reconnect:
            self._linear_speed = None
            self._angular_error = None
            self._speed_time = None
            self._error_time = None
            self._last_control_time = None
            self._pid.reset()
            self._disconnect_interfaces()
            self._connect_interfaces()
            self.get_logger().info(
                'Drive interfaces updated: '
                f'speed={candidate.linear_speed_topic} '
                f'error={candidate.angular_error_topic} '
                f'cmd={candidate.cmd_vel_topic} '
                f'rate={candidate.control_rate} Hz'
            )

    def _on_linear_speed(self, message):
        """Store the latest linear speed and its receive time."""
        self._linear_speed = float(message.data)
        self._speed_time = self._now_seconds()

    def _on_angular_error(self, message):
        """Store the latest angular error and its receive time."""
        self._angular_error = float(message.data)
        self._error_time = self._now_seconds()

    def _now_seconds(self):
        """Return the ROS clock in seconds."""
        return self.get_clock().now().nanoseconds * 1e-9

    def _publish(self, linear, angular):
        """Publish one TwistStamped command."""
        message = TwistStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self._settings.frame_id
        message.twist.linear.x = float(linear)
        message.twist.angular.z = float(angular)
        self._cmd_pub.publish(message)

    def _on_timer(self):
        """Publish a command from the latest fresh inputs."""
        now = self._now_seconds()
        nominal_dt = 1.0 / self._settings.control_rate
        if self._last_control_time is None:
            dt = nominal_dt
        else:
            dt = now - self._last_control_time
            if dt <= 0.0 or dt > 2.0 * nominal_dt:
                dt = nominal_dt
        self._last_control_time = now

        speed_fresh = is_fresh(
            self._speed_time, now, self._settings.input_timeout,
        )
        error_fresh = is_fresh(
            self._error_time, now, self._settings.input_timeout,
        )
        linear, angular = command_from_inputs(
            self._linear_speed,
            self._angular_error,
            speed_fresh,
            error_fresh,
            self._pid,
            dt,
            self._settings,
        )

        stale = linear == 0.0 and angular == 0.0 and (
            not speed_fresh or not error_fresh
        )
        if stale and not self._stale_logged:
            self.get_logger().warn(
                'Linear speed or angular error is stale; publishing zero'
            )
            self._stale_logged = True
        elif not stale:
            self._stale_logged = False

        self._publish(linear, angular)

    def stop(self):
        """Publish a final zero command when the node shuts down."""
        if self._cmd_pub is not None:
            self._publish(0.0, 0.0)


def main(args=None):
    """Initialize ROS, spin the node and clean up."""
    rclpy.init(args=args)
    node = DriveNode()

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
