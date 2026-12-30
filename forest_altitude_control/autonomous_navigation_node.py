import math
import random
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import Vector3
from std_msgs.msg import Bool, Float32, String
from sensor_msgs.msg import LaserScan

from px4_msgs.msg import (
    VehicleLocalPosition,
    VehicleControlMode,
)


class AutonomousNavigation(Node):

    def __init__(self):
        super().__init__('autonomous_navigation')

        # Navigation parameters
        self.speed = 0.25
        self.safe_distance = 1.4
        self.emergency_distance = 0.55
        self.turn_interval = 7.0

        # Exploration boundary
        self.boundary_radius = 3.3
        self.return_radius = 2.5

        self.center_x = None
        self.center_y = None
        self.returning = False

        # Feedback
        self.position = None
        self.mode = None
        self.scan = None

        self.altitude_stable = False
        self.mission_state = "CRUISE"

        self.last_position = 0.0
        self.last_mode = 0.0
        self.last_stable = 0.0
        self.last_scan = 0.0

        self.target_heading = None

        self.last_turn = time.monotonic()
        self.last_log = 0.0

        self.rng = random.Random(7)

        # Subscribers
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

        self.stable_sub = self.create_subscription(
            Bool,
            '/drone/altitude_stable',
            self.stable_callback,
            10
        )

        self.scan_sub = self.create_subscription(
            LaserScan,
            '/drone/lidar_scan',
            self.scan_callback,
            qos_profile_sensor_data
        )

        self.mission_sub = self.create_subscription(
            String,
            '/ai/mission_state',
            self.mission_callback,
            10
        )

        # Publishers
        self.velocity_pub = self.create_publisher(
            Vector3,
            '/nav/velocity_cmd',
            10
        )

        self.yaw_pub = self.create_publisher(
            Float32,
            '/nav/yaw_setpoint',
            10
        )

        self.timer = self.create_timer(
            0.1,
            self.navigation_loop
        )

        self.get_logger().info(
            'Reactive Obstacle Avoidance Started'
        )

    def position_callback(self, msg):
        self.position = msg
        self.last_position = time.monotonic()

    def mode_callback(self, msg):
        self.mode = msg
        self.last_mode = time.monotonic()

    def stable_callback(self, msg):
        self.altitude_stable = msg.data
        self.last_stable = time.monotonic()

    def scan_callback(self, msg):
        self.scan = msg
        self.last_scan = time.monotonic()

    def mission_callback(self, msg):
        self.mission_state = msg.data.strip().upper()

    def wrap(self, angle):
        return math.atan2(
            math.sin(angle),
            math.cos(angle)
        )

    def publish_command(self, vx, vy, yaw=None):

        self.velocity_pub.publish(
            Vector3(
                x=float(vx),
                y=float(vy),
                z=0.0
            )
        )

        if yaw is not None:
            self.yaw_pub.publish(
                Float32(data=float(self.wrap(yaw)))
            )

    def clearance(self, center_deg, half_width=20):

        if self.scan is None:
            return 0.0

        center = math.radians(center_deg)
        width = math.radians(half_width)

        # Do not move into unobserved sectors
        if (
            center - width < self.scan.angle_min
            or center + width > self.scan.angle_max
        ):
            return 0.0

        distances = []

        for i, value in enumerate(self.scan.ranges):

            angle = (
                self.scan.angle_min
                + i * self.scan.angle_increment
            )

            if abs(angle - center) > width:
                continue

            # Positive infinity: no return in simulation
            if math.isinf(value) and value > 0:
                distances.append(self.scan.range_max)

            elif (
                math.isfinite(value)
                and self.scan.range_min <= value
                <= self.scan.range_max
            ):
                distances.append(float(value))

            else:
                # Unknown or out of range: conservative stop
                distances.append(0.0)

        if len(distances) < 5:
            return 0.0

        return min(distances)

    def choose_heading(self, yaw, preferred):

        choices = []

        for angle in [-90, -60, -35, 0, 35, 60, 90]:

            distance = self.clearance(angle)

            if distance < self.safe_distance:
                continue

            # ROS scan angle is positive counterclockwise
            # PX4 NED yaw is clockwise-positive
            candidate = self.wrap(
                yaw - math.radians(angle)
            )

            deviation = abs(
                self.wrap(candidate - preferred)
            )

            if self.returning:
                if math.cos(deviation) <= 0.15:
                    continue

            score = min(distance, 3.0) - 0.8 * deviation

            choices.append((score, candidate))

        if choices:
            return max(
                choices,
                key=lambda item: item[0]
            )[1]

        # No safe translation available:
        # rotate in place and scan another direction
        return self.wrap(yaw + math.pi / 2)

    def log_state(self, state, front, x, y):

        now = time.monotonic()

        if now - self.last_log >= 1.0:

            self.get_logger().info(
                f'State: {state} | '
                f'Front: {front:.2f} m | '
                f'X: {x:.2f} | Y: {y:.2f}'
            )

            self.last_log = now

    def navigation_loop(self):

        now = time.monotonic()

        valid = (
            self.position is not None
            and self.mode is not None
            and self.scan is not None
            and now - self.last_position < 0.5
            and now - self.last_mode < 2.0
            and now - self.last_scan < 0.8
            and now - self.last_stable < 1.0
            and self.position.xy_valid
            and self.position.v_xy_valid
            and math.isfinite(self.position.heading)
            and math.isfinite(self.position.x)
            and math.isfinite(self.position.y)
            and math.isfinite(self.position.vx)
            and math.isfinite(self.position.vy)
            and self.scan.angle_increment > 0.0
            and self.scan.range_max > self.safe_distance
            and len(self.scan.ranges) > 10
        )

        if not valid:
            self.publish_command(0.0, 0.0)
            self.target_heading = None
            return

        if (
            not self.mode.flag_armed
            or not self.mode.flag_control_offboard_enabled
        ):
            self.publish_command(0.0, 0.0)
            self.center_x = None
            self.center_y = None
            self.target_heading = None
            self.returning = False
            return

        # Pause exploration during altitude transition
        # or AI inspection mission
        if (
            not self.altitude_stable
            or self.mission_state not in [
                "CRUISE",
                "PATROL",
                "TAKEOFF_CRUISE",
                "RESUME"
            ]
        ):
            self.publish_command(0.0, 0.0)
            self.target_heading = None
            self.last_turn = now
            return

        x = float(self.position.x)
        y = float(self.position.y)
        yaw = float(self.position.heading)

        horizontal_speed = math.hypot(
            self.position.vx,
            self.position.vy
        )

        if self.center_x is None:
            self.center_x = x
            self.center_y = y

        if self.target_heading is None:
            self.target_heading = yaw
            self.last_turn = now

        dx = x - self.center_x
        dy = y - self.center_y

        distance = math.hypot(dx, dy)

        inward = math.atan2(-dy, -dx)

        front = self.clearance(0, 25)

        # Emergency stop for detected close obstacles
        finite_ranges = [
            r for r in self.scan.ranges
            if math.isfinite(r) and r >= 0.0
        ]

        if (
            finite_ranges
            and min(finite_ranges) < self.emergency_distance
        ):
            self.publish_command(0.0, 0.0, yaw)
            self.log_state('EMERGENCY_STOP', front, x, y)
            return

        # Boundary management
        if (
            distance >= self.boundary_radius
            and not self.returning
        ):
            self.returning = True
            self.target_heading = inward
            self.last_turn = now

        if self.returning and distance <= self.return_radius:
            self.returning = False
            self.last_turn = now

        heading_error = abs(
            self.wrap(self.target_heading - yaw)
        )

        # Stop translation before rotating
        if heading_error > math.radians(12):

            if horizontal_speed > 0.12:
                self.publish_command(0.0, 0.0, yaw)
                self.log_state('BRAKING', front, x, y)

            else:
                self.publish_command(
                    0.0,
                    0.0,
                    self.target_heading
                )

                self.log_state('TURNING', front, x, y)

            return

        # Avoid obstacles and outward movement at boundary
        outward = (
            self.returning
            and math.cos(self.wrap(yaw - inward)) <= 0.15
        )

        if front < self.safe_distance or outward:

            preferred = inward if self.returning else yaw

            self.target_heading = self.choose_heading(
                yaw,
                preferred
            )

            self.last_turn = now

            self.publish_command(0.0, 0.0, yaw)
            self.log_state('AVOIDING', front, x, y)

            return

        # Change exploration direction periodically
        if (
            not self.returning
            and now - self.last_turn >= self.turn_interval
        ):

            change = self.rng.choice([
                -math.pi / 2,
                math.pi / 2
            ])

            self.target_heading = self.wrap(yaw + change)

            self.last_turn = now

            self.publish_command(0.0, 0.0, yaw)

            return

        # Move forward using current NED heading
        vx = self.speed * math.cos(yaw)
        vy = self.speed * math.sin(yaw)

        self.publish_command(
            vx,
            vy,
            self.target_heading
        )

        state = (
            'BOUNDARY_RETURN'
            if self.returning
            else 'EXPLORING'
        )

        self.log_state(state, front, x, y)


def main(args=None):

    rclpy.init(args=args)
    node = AutonomousNavigation()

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
