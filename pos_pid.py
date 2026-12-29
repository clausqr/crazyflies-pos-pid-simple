#!/usr/bin/env python3
"""Joystick moves a position setpoint, a PID sends world velocity commands."""
from crazyflie_interfaces.msg import VelocityWorld
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Joy

DT = 0.02  # s, control period


def clamp(v, lo, hi):
    return min(max(v, lo), hi)


class PosPid(Node):

    def __init__(self):
        super().__init__('pos_pid')
        p = lambda name, default: self.declare_parameter(name, default).value
        ns = p('ns', 'cf1')
        self.kp, self.ki, self.kd = p('kp', 1.5), p('ki', 0.0), p('kd', 0.0)
        self.v_max = p('v_max', 0.8)          # m/s, limit of the command
        self.i_max = p('i_max', 0.2)          # m/s, limit of the integral part
        self.speed = p('stick_speed', 0.7)    # m/s of the setpoint at full stick
        self.deadzone = p('deadzone', 0.1)
        # Logitech Extreme 3D: 0 stick left +, 1 stick forward +, 2 twist ccw +, 3 throttle up +
        # The throttle does not spring back: z follows its movement from where it was at the start.
        self.axes = [p('axis_x', 1), p('axis_y', 0), p('axis_z', 3)]
        self.axis_yaw = p('axis_yaw', 2)
        self.yaw_rate_max = p('yaw_rate_max', 20.0)  # deg/s at full twist, the firmware reads deg/s
        self.yaw_sign = p('yaw_sign', -1.0)  # cpp backend negates yaw_rate; +1 for cflib
        # Mellinger holds no heading at yaw_rate 0, so the node holds it from the odom yaw.
        self.yaw_kp = p('yaw_kp', 2.0)             # 1/s, 0 = open loop (twist = rate only)
        self.yaw_ki = p('yaw_ki', 0.5)             # 1/s^2, cancels the constant yaw torque (about 25 deg/s seen)
        self.yaw_i = 0.0
        self.yaw_limit = p('yaw_limit', 45.0)      # deg/s, limit of the yaw command
        self.yaw = self.yaw_sp = None              # deg, ccw positive
        self.z_ref = None
        self.yaw_stick = 0.0
        self.lo = [p('x_min', -1.5), p('y_min', -1.5), p('z_min', 0.2)]
        self.hi = [p('x_max', 1.5), p('y_max', 1.5), p('z_max', 1.5)]
        self.pos = self.prev = self.sp = None
        self.stick = [0.0] * 3
        self.integral = [0.0] * 3
        self.pos_t = self.joy_t = 0.0
        self.pub = self.create_publisher(VelocityWorld, f'/{ns}/cmd_velocity_world', 10)
        self.sp_pub = self.create_publisher(PointStamped, f'/{ns}/pos_pid/setpoint', 10)
        self.create_subscription(Odometry, f'/{ns}/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(PointStamped, f'/{ns}/pos_setpoint', self.on_setpoint, 10)
        self.create_subscription(Joy, '/joy', self.on_joy, 10)
        self.create_timer(DT, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def clip(self, point):
        return [clamp(v, lo, hi) for v, lo, hi in zip(point, self.lo, self.hi)]

    def on_odom(self, msg):
        q = msg.pose.pose.position
        self.pos, self.pos_t = [q.x, q.y, q.z], self.now()
        o = msg.pose.pose.orientation
        self.yaw = math.degrees(math.atan2(2 * (o.w * o.z + o.x * o.y), 1 - 2 * (o.y * o.y + o.z * o.z)))
        if self.yaw_sp is None:
            self.yaw_sp = self.yaw
        if self.sp is None:  # start where the drone is
            self.sp = self.clip(self.pos)

    def on_setpoint(self, msg):
        self.sp = self.clip([msg.point.x, msg.point.y, msg.point.z])

    def on_joy(self, msg):
        dz = lambda a: a if abs(a) > self.deadzone else 0.0
        if self.z_ref is None:
            self.z_ref = msg.axes[self.axes[2]]
        z = clamp(msg.axes[self.axes[2]] - self.z_ref, -1.0, 1.0)
        self.stick = [dz(msg.axes[self.axes[0]]), dz(msg.axes[self.axes[1]]), dz(z)]
        self.yaw_stick = dz(msg.axes[self.axis_yaw])
        self.joy_t = self.now()

    def tick(self):
        if self.pos is None or self.pub.get_subscription_count() == 0:
            return
        now = self.now()
        cmd = [0.0] * 3
        if now - self.pos_t > 0.3:  # no feedback: stop, forget the integral
            self.get_logger().warn('odom is stale, sending zero', throttle_duration_sec=1.0)
            self.integral, self.prev, self.yaw_i = [0.0] * 3, None, 0.0
        else:
            if now - self.joy_t < 0.5:
                self.sp = self.clip([s + a * self.speed * DT
                                     for s, a in zip(self.sp, self.stick)])
            for i in range(3):
                err = self.sp[i] - self.pos[i]
                self.integral[i] = clamp(self.integral[i] + self.ki * err * DT,
                                         -self.i_max, self.i_max)
                # D on the measurement: moving the setpoint gives no kick
                rate = 0.0 if self.prev is None else (self.pos[i] - self.prev[i]) / DT
                cmd[i] = clamp(self.kp * err + self.integral[i] - self.kd * rate,
                               -self.v_max, self.v_max)
            self.prev = self.pos
        m = VelocityWorld()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'world'
        m.vel.x, m.vel.y, m.vel.z = cmd
        if now - self.joy_t < 0.5 and now - self.pos_t <= 0.3:
            rate = self.yaw_stick * self.yaw_rate_max
            if self.yaw_kp > 0:
                self.yaw_sp += rate * DT
                err = (self.yaw_sp - self.yaw + 180.0) % 360.0 - 180.0
                err = clamp(err, -45.0, 45.0)  # no windup while the drone lags
                self.yaw_sp = self.yaw + err
                self.yaw_i = clamp(self.yaw_i + self.yaw_ki * err * DT, -30.0, 30.0)
                rate = clamp(self.yaw_kp * err + self.yaw_i, -self.yaw_limit, self.yaw_limit)
            m.yaw_rate = self.yaw_sign * rate
        self.pub.publish(m)
        s = PointStamped(header=m.header)
        s.point.x, s.point.y, s.point.z = self.sp
        self.sp_pub.publish(s)


def main():
    rclpy.init()
    try:
        rclpy.spin(PosPid())
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
