
#!/usr/bin/env python3
import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import JointState


class ThreeWheelIK(Node):
    def __init__(self):
        super().__init__('three_wheel_ik')

        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('joint_states_topic', '/joint_states')
        self.declare_parameter('publish_rate', 50.0)

        self.declare_parameter('wheel_radius', 0.05)

        self.declare_parameter(
            'steer_joint_names',
            ['steer_joint_0', 'steer_joint_1', 'steer_joint_2']
        )
        self.declare_parameter(
            'wheel_joint_names',
            ['wheel_joint_0', 'wheel_joint_1', 'wheel_joint_2']
        )

        self.declare_parameter('steer_signs', [1, 1, 1])
        self.declare_parameter('wheel_signs', [1, 1, 1])
        self.declare_parameter('steer_offsets', [0.0, 0.0, 0.0])

        self.declare_parameter('module0_x', 0.200)
        self.declare_parameter('module0_y', 0.000)
        self.declare_parameter('module1_x', -0.100)
        self.declare_parameter('module1_y', 0.1732)
        self.declare_parameter('module2_x', -0.100)
        self.declare_parameter('module2_y', -0.1732)

        # ガタガタ対策
        self.declare_parameter('steer_hold_speed', 0.03)     # これ以下なら角度保持
        self.declare_parameter('flip_margin', 0.35)          # 180度反転の余裕幅 [rad]
        self.declare_parameter('max_steer_rate', 4.0)        # ステア最大角速度 [rad/s]
        self.declare_parameter('max_wheel_accel', 20.0)      # ホイール角加速度制限 [rad/s^2]

        self.cmd_vel_topic = self.get_parameter('cmd_vel_topic').value
        self.joint_states_topic = self.get_parameter('joint_states_topic').value
        self.publish_rate = float(self.get_parameter('publish_rate').value)
        self.wheel_radius = float(self.get_parameter('wheel_radius').value)

        self.steer_joint_names = list(self.get_parameter('steer_joint_names').value)
        self.wheel_joint_names = list(self.get_parameter('wheel_joint_names').value)

        self.steer_signs = [float(v) for v in self.get_parameter('steer_signs').value]
        self.wheel_signs = [float(v) for v in self.get_parameter('wheel_signs').value]
        self.steer_offsets = [float(v) for v in self.get_parameter('steer_offsets').value]

        self.module_positions = [
            (
                float(self.get_parameter('module0_x').value),
                float(self.get_parameter('module0_y').value),
            ),
            (
                float(self.get_parameter('module1_x').value),
                float(self.get_parameter('module1_y').value),
            ),
            (
                float(self.get_parameter('module2_x').value),
                float(self.get_parameter('module2_y').value),
            ),
        ]

        self.steer_hold_speed = float(self.get_parameter('steer_hold_speed').value)
        self.flip_margin = float(self.get_parameter('flip_margin').value)
        self.max_steer_rate = float(self.get_parameter('max_steer_rate').value)
        self.max_wheel_accel = float(self.get_parameter('max_wheel_accel').value)

        self.cmd_sub = self.create_subscription(
            Twist,
            self.cmd_vel_topic,
            self.cmd_vel_callback,
            10
        )

        self.joint_pub = self.create_publisher(
            JointState,
            self.joint_states_topic,
            10
        )

        self.cmd_vx = 0.0
        self.cmd_vy = 0.0
        self.cmd_wz = 0.0

        self.current_steer_angles = [0.0, 0.0, 0.0]
        self.current_wheel_positions = [0.0, 0.0, 0.0]
        self.current_wheel_omegas = [0.0, 0.0, 0.0]

        self.last_time = self.get_clock().now()
        self.timer = self.create_timer(1.0 / self.publish_rate, self.update)

        self.get_logger().info('three_wheel_ik started')
        self.get_logger().info(f'module_positions = {self.module_positions}')
        self.get_logger().info(f'wheel_radius = {self.wheel_radius}')

    def cmd_vel_callback(self, msg: Twist):
        self.cmd_vx = float(msg.linear.x)
        self.cmd_vy = float(msg.linear.y)
        self.cmd_wz = float(msg.angular.z)

    @staticmethod
    def normalize_angle(angle: float) -> float:
        return math.atan2(math.sin(angle), math.cos(angle))

    def step_toward_angle(self, current: float, target: float, max_step: float) -> float:
        error = self.normalize_angle(target - current)
        if error > max_step:
            error = max_step
        elif error < -max_step:
            error = -max_step
        return self.normalize_angle(current + error)

    def step_toward_value(self, current: float, target: float, max_step: float) -> float:
        delta = target - current
        if delta > max_step:
            delta = max_step
        elif delta < -max_step:
            delta = -max_step
        return current + delta

    def choose_best_steer_angle(self, desired: float, current: float):
        desired = self.normalize_angle(desired)
        current = self.normalize_angle(current)

        alt = self.normalize_angle(desired + math.pi)

        err_normal = abs(self.normalize_angle(desired - current))
        err_flipped = abs(self.normalize_angle(alt - current))

        # alt が少し良い程度では反転しない
        if err_flipped + self.flip_margin < err_normal:
            return alt, -1.0

        return desired, 1.0

    def update(self):
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds * 1e-9
        if dt <= 0.0:
            dt = 1.0 / self.publish_rate
        self.last_time = now

        joint_msg = JointState()
        joint_msg.header.stamp = now.to_msg()

        names = []
        positions = []
        velocities = []

        max_steer_step = self.max_steer_rate * dt
        max_wheel_step = self.max_wheel_accel * dt

        for i, (x_i, y_i) in enumerate(self.module_positions):
            vix = self.cmd_vx - self.cmd_wz * y_i
            viy = self.cmd_vy + self.cmd_wz * x_i

            speed = math.hypot(vix, viy)

            # 低速時は角度を保持してホイールをなめらかに停止
            if speed < self.steer_hold_speed:
                target_wheel_omega = 0.0
            else:
                desired_angle = math.atan2(viy, vix)
                best_angle, drive_sign = self.choose_best_steer_angle(
                    desired_angle,
                    self.current_steer_angles[i]
                )

                self.current_steer_angles[i] = self.step_toward_angle(
                    self.current_steer_angles[i],
                    best_angle,
                    max_steer_step
                )

                target_wheel_omega = drive_sign * speed / self.wheel_radius

            self.current_wheel_omegas[i] = self.step_toward_value(
                self.current_wheel_omegas[i],
                target_wheel_omega,
                max_wheel_step
            )

            self.current_wheel_positions[i] += (
                self.wheel_signs[i] * self.current_wheel_omegas[i] * dt
            )

            steer_joint_pos = (
                self.steer_offsets[i] +
                self.steer_signs[i] * self.current_steer_angles[i]
            )
            wheel_joint_pos = self.current_wheel_positions[i]
            wheel_joint_vel = self.wheel_signs[i] * self.current_wheel_omegas[i]

            names.append(self.steer_joint_names[i])
            positions.append(float(steer_joint_pos))
            velocities.append(0.0)

            names.append(self.wheel_joint_names[i])
            positions.append(float(wheel_joint_pos))
            velocities.append(float(wheel_joint_vel))

        joint_msg.name = names
        joint_msg.position = positions
        joint_msg.velocity = velocities

        self.joint_pub.publish(joint_msg)


def main(args=None):
    rclpy.init(args=args)
    node = ThreeWheelIK()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
