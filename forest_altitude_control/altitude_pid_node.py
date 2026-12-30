import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from px4_msgs.msg import (
    VehicleLocalPosition,
    VehicleControlMode,
    OffboardControlMode,
    TrajectorySetpoint,
)

from std_msgs.msg import Float32, Bool
from geometry_msgs.msg import Vector3


class AltitudePID(Node):

    def __init__(self):
        super().__init__('altitude_pid')

        # Controller parameters
        self.declare_parameter('kp', 0.5)
        self.declare_parameter('ki', 0.0)
        self.declare_parameter('kd', 0.0)

        self.kp = self.get_parameter('kp').value
        self.ki = self.get_parameter('ki').value
        self.kd = self.get_parameter('kd').value

        self.declare_parameter('initial_target_altitude', 2.0)
        self.declare_parameter('min_target_altitude', 1.0)
        self.declare_parameter('max_target_altitude', 4.0)

        self.target_altitude = float(
            self.get_parameter('initial_target_altitude').value
        )

        self.min_target_altitude = float(
            self.get_parameter('min_target_altitude').value
        )

        self.max_target_altitude = float(
            self.get_parameter('max_target_altitude').value
        )

        if not (
            0.0 < self.min_target_altitude
            <= self.target_altitude
            <= self.max_target_altitude
        ):
            raise ValueError('Invalid altitude parameters')
        self.max_velocity = 0.8
        self.integral_limit = 4.0

        self.integral = 0.0
        self.dt = 0.05
        self.last_control_time = time.monotonic()

        self.position = None
        self.mode = None

        self.last_position = 0.0
        self.last_mode = 0.0
        self.last_log = 0.0

        self.engaged = False
        self.stopped = False

        self.stable_since = None

        self.nav_yaw = None
        self.last_yaw_command = 0.0

        # Horizontal navigation
        self.nav_vx = 0.0
        self.nav_vy = 0.0
        self.last_nav_command = 0.0
        self.max_horizontal_speed = 0.5

        # PX4 feedback
        self.position_sub = self.create_subscription(
            VehicleLocalPosition,
            '/fmu/out/vehicle_local_position_v1',
            self.position_callback,
            qos_profile_sensor_data
        )

        self.mode_sub = self.create_subscription(
            VehicleControlMode,
            '/fmu/out/vehicle_control_mode',
            self.mode_callback,
            qos_profile_sensor_data
        )

        # Target altitude input
        self.target_sub = self.create_subscription(
            Float32,
            '/ai/target_altitude',
            self.target_callback,
            10
        )

        # Horizontal navigation command
        self.nav_sub = self.create_subscription(
            Vector3,
            '/nav/velocity_cmd',
            self.nav_callback,
            10
        )

        self.yaw_sub = self.create_subscription(
            Float32,
            '/nav/yaw_setpoint',
            self.yaw_callback,
            10
        )

        # PX4 command publishers
        self.offboard_pub = self.create_publisher(
            OffboardControlMode,
            '/fmu/in/offboard_control_mode',
            10
        )

        self.trajectory_pub = self.create_publisher(
            TrajectorySetpoint,
            '/fmu/in/trajectory_setpoint',
            10
        )

        # Feedback publishers for computer vision
        self.altitude_pub = self.create_publisher(
            Float32,
            '/drone/current_altitude',
            10
        )

        self.velocity_pub = self.create_publisher(
            Float32,
            '/drone/vertical_velocity',
            10
        )

        self.stable_pub = self.create_publisher(
            Bool,
            '/drone/altitude_stable',
            10
        )

        self.timer = self.create_timer(
            self.dt,
            self.control_loop
        )

        self.get_logger().info(
            f'Altitude Controller Started | '
            f'Kp={self.kp}, Ki={self.ki}, Kd={self.kd}'
        )

    def position_callback(self, msg):
        self.position = msg
        self.last_position = time.monotonic()

    def mode_callback(self, msg):
        self.mode = msg
        self.last_mode = time.monotonic()

    def target_callback(self, msg):

        target = float(msg.data)

        # Initial test limits for empty simulation world
        if not math.isfinite(target) or not self.min_target_altitude <= target <= self.max_target_altitude:
            self.get_logger().warning(
                'Rejected altitude target'
            )
            return

        if (
            self.stopped
            or self.mode is None
            or time.monotonic() - self.last_mode >= 2.0
            or not self.mode.flag_armed
            or not self.mode.flag_control_offboard_enabled
        ):
            return

        if abs(target - self.target_altitude) > 0.001:
            self.target_altitude = target
            self.integral = 0.0
            self.stable_since = None

            self.get_logger().info(
                f'New altitude target: {target:.2f} m'
            )

    def nav_callback(self, msg):

        if (
            self.stopped
            or self.mode is None
            or time.monotonic() - self.last_mode >= 2.0
            or not self.mode.flag_armed
            or not self.mode.flag_control_offboard_enabled
        ):
            self.nav_vx = 0.0
            self.nav_vy = 0.0
            return

        vx = float(msg.x)
        vy = float(msg.y)

        if not math.isfinite(vx) or not math.isfinite(vy):
            self.nav_vx = 0.0
            self.nav_vy = 0.0
            return

        speed = math.hypot(vx, vy)

        if speed > self.max_horizontal_speed:
            scale = self.max_horizontal_speed / speed
            vx *= scale
            vy *= scale

        self.nav_vx = vx
        self.nav_vy = vy
        self.last_nav_command = time.monotonic()

    def yaw_callback(self, msg):

        yaw = float(msg.data)

        if (
            self.stopped
            or self.mode is None
            or time.monotonic() - self.last_mode >= 2.0
            or not self.mode.flag_armed
            or not self.mode.flag_control_offboard_enabled
            or not math.isfinite(yaw)
        ):
            self.nav_yaw = None
            return

        self.nav_yaw = math.atan2(
            math.sin(yaw),
            math.cos(yaw)
        )

        self.last_yaw_command = time.monotonic()

    def timestamp(self):
        return self.get_clock().now().nanoseconds // 1000

    def clamp(self, value, lower, upper):
        return max(lower, min(value, upper))

    def control_loop(self):

        now = time.monotonic()

        dt = self.clamp(
            now - self.last_control_time,
            0.005,
            0.2
        )

        self.last_control_time = now

        if self.stopped:
            self.stable_pub.publish(Bool(data=False))
            return

        valid = (
            self.position is not None
            and self.mode is not None
            and now - self.last_position < 0.5
            and now - self.last_mode < 2.0
            and self.position.z_valid
            and self.position.v_z_valid
            and self.position.v_xy_valid
            and math.isfinite(self.position.z)
            and math.isfinite(self.position.vz)
        )

        if not valid:

            self.integral = 0.0
            self.stable_since = None
            self.stable_pub.publish(Bool(data=False))

            if self.engaged:
                self.stopped = True
                self.get_logger().error(
                    'Invalid feedback. Offboard stream stopped.'
                )

            return

        offboard_active = (
            self.mode.flag_control_offboard_enabled
        )

        armed = self.mode.flag_armed

        if self.engaged and not offboard_active:
            self.stopped = True
            self.stable_pub.publish(Bool(data=False))
            self.get_logger().info(
                'Offboard exited. Controller stopped.'
            )
            return

        # Altitude feedback in positive-up coordinates
        altitude = -float(self.position.z)
        velocity = -float(self.position.vz)

        error = self.target_altitude - altitude

        # Publish altitude feedback
        self.altitude_pub.publish(
            Float32(data=altitude)
        )

        self.velocity_pub.publish(
            Float32(data=velocity)
        )

        # Stability detection
        if (
            armed
            and offboard_active
            and abs(error) < 0.15
            and abs(velocity) < 0.10
        ):
            if self.stable_since is None:
                self.stable_since = now

        else:
            self.stable_since = None

        stable = (
            self.stable_since is not None
            and now - self.stable_since >= 2.0
        )

        self.stable_pub.publish(Bool(data=stable))

        if armed and not offboard_active:
            return

        # ==========================
        # CUSTOM PID CONTROLLER
        # ==========================

        p_term = self.kp * error

        if not armed or not offboard_active:
            self.integral = 0.0

        # Derivative on measurement
        d_term = -self.kd * velocity

        # Conditional integration / anti-windup
        if armed and offboard_active and self.ki > 0:

            candidate = self.clamp(
                self.integral + error * dt,
                -self.integral_limit,
                self.integral_limit
            )

            candidate_output = (
                p_term
                + self.ki * candidate
                + d_term
            )

            if (
                abs(candidate_output) <= self.max_velocity
                or (
                    candidate_output > self.max_velocity
                    and error < 0
                )
                or (
                    candidate_output < -self.max_velocity
                    and error > 0
                )
            ):
                self.integral = candidate

        i_term = self.ki * self.integral

        v_up = self.clamp(
            p_term + i_term + d_term,
            -self.max_velocity,
            self.max_velocity
        )

        # Offboard heartbeat
        heartbeat = OffboardControlMode()

        heartbeat.timestamp = self.timestamp()
        heartbeat.position = False
        heartbeat.velocity = True

        self.offboard_pub.publish(heartbeat)

        # Send command only in Offboard mode
        if offboard_active:

            self.engaged = True
            nan = float('nan')

            setpoint = TrajectorySetpoint()

            setpoint.timestamp = self.timestamp()

            setpoint.position = [nan, nan, nan]

            # Horizontal movement
            if (
                not armed
                or not stable
                or now - self.last_nav_command > 1.0
            ):
                vx = 0.0
                vy = 0.0

            else:
                vx = self.nav_vx
                vy = self.nav_vy

            setpoint.velocity = [vx, vy, -v_up]

            setpoint.acceleration = [nan, nan, nan]
            setpoint.jerk = [nan, nan, nan]
            if (
                armed
                and stable
                and self.nav_yaw is not None
                and now - self.last_yaw_command < 1.0
            ):
                setpoint.yaw = self.nav_yaw
            else:
                setpoint.yaw = nan
            setpoint.yawspeed = nan

            self.trajectory_pub.publish(setpoint)

        if now - self.last_log >= 1.0:

            self.get_logger().info(
                f'Target: {self.target_altitude:.2f} m | '
                f'Actual: {altitude:.2f} m | '
                f'Error: {error:.2f} m | '
                f'Output: {v_up:.2f} m/s | '
                f'Stable: {stable} | '
                f'Offboard: {offboard_active}'
            )

            self.last_log = now


def main(args=None):

    rclpy.init(args=args)
    node = AltitudePID()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
