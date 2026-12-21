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


class AltitudePID(Node):

    def __init__(self):
        super().__init__('altitude_pid')

        # ==========================
        # CONTROLLER PARAMETERS
        # ==========================

        self.target_altitude = 2.0
        self.kp = 0.5
        self.max_velocity = 0.8
        self.dt = 0.05

        self.position = None
        self.mode = None

        self.last_position = 0.0
        self.last_mode = 0.0
        self.last_log = 0.0

        self.engaged = False
        self.stopped = False

        # ==========================
        # SUBSCRIBERS
        # ==========================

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

        # ==========================
        # PUBLISHERS
        # ==========================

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

        # Control loop: 20 Hz
        self.timer = self.create_timer(
            self.dt,
            self.control_loop
        )

        self.get_logger().info(
            'Custom Altitude Controller Started'
        )

    def position_callback(self, msg):
        self.position = msg
        self.last_position = time.monotonic()

    def mode_callback(self, msg):
        self.mode = msg
        self.last_mode = time.monotonic()

    def timestamp(self):
        return self.get_clock().now().nanoseconds // 1000

    def control_loop(self):

        if self.stopped:
            return

        now = time.monotonic()

        # Validate feedback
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
            if self.engaged:
                self.stopped = True
                self.get_logger().error(
                    'Feedback invalid. Stopping Offboard stream.'
                )
            return

        offboard_active = (
            self.mode.flag_control_offboard_enabled
        )

        # Do not override another flight mode
        if self.engaged and not offboard_active:
            self.stopped = True
            self.get_logger().info(
                'Offboard exited. Controller stopped.'
            )
            return

        if self.mode.flag_armed and not offboard_active:
            return

        # ==========================
        # ALTITUDE FEEDBACK
        # ==========================

        current_altitude = -float(self.position.z)
        vertical_velocity = -float(self.position.vz)

        # ==========================
        # P CONTROLLER
        # ==========================

        error = self.target_altitude - current_altitude

        v_up = self.kp * error

        # Output saturation
        v_up = max(
            -self.max_velocity,
            min(self.max_velocity, v_up)
        )

        # ==========================
        # OFFBOARD HEARTBEAT
        # ==========================

        heartbeat = OffboardControlMode()

        heartbeat.timestamp = self.timestamp()
        heartbeat.position = False
        heartbeat.velocity = True
        heartbeat.acceleration = False
        heartbeat.attitude = False
        heartbeat.body_rate = False

        self.offboard_pub.publish(heartbeat)

        # ==========================
        # SEND VELOCITY SETPOINT
        # ==========================

        if offboard_active:

            self.engaged = True

            nan = float('nan')

            setpoint = TrajectorySetpoint()

            setpoint.timestamp = self.timestamp()

            setpoint.position = [nan, nan, nan]

            setpoint.velocity = [
                0.0,
                0.0,
                -v_up
            ]

            setpoint.acceleration = [nan, nan, nan]
            setpoint.jerk = [nan, nan, nan]

            setpoint.yaw = nan
            setpoint.yawspeed = nan

            self.trajectory_pub.publish(setpoint)

        # ==========================
        # MONITORING
        # ==========================

        if now - self.last_log >= 1.0:

            self.get_logger().info(
                f'Target: {self.target_altitude:.2f} m | '
                f'Actual: {current_altitude:.2f} m | '
                f'Error: {error:.2f} m | '
                f'Velocity: {vertical_velocity:.2f} m/s | '
                f'Output: {v_up:.2f} m/s | '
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
