""""Firmware số" của một robot: nhận lệnh lưới, bám vạch bằng pose Gazebo, xuất cmd_vel.

Vào  fms/cmd  : chuỗi 'F'/'L'/'R' (vd 'FFR'), '!B' phanh, '!K' nhả, 'CLEAR',
                'POS,x,y,h,phiên' đặt lại vị trí (chỉ nhận khi robot thật sự đã ở ô đó)
Ra   fms/event: 'ONLINE' (1 Hz), 'POSACK,x,y,h,phiên', 'DONE,<lệnh>,x,y,h,phiên'

'DONE,F' được báo khi còn EARLY_M mét tới tâm ô, để lệnh F kế tiếp kịp tới và xe chạy
liền mạch thay vì dừng ở từng ô. Vòng điều khiển chạy theo odom, tức theo thời gian mô phỏng.
"""
import math
import os
import sys
from collections import deque

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String

from agv_gazebo.twin_config import DIR, HEADING_YAW, LEFT, RIGHT, wrap, yaw_of

EARLY_M = 0.12


def clamp(value, limit):
    return max(-limit, min(limit, value))


class AgvController(Node):
    def __init__(self):
        super().__init__('agv_controller')
        p = self.declare_parameter
        self.cell = p('cell_m', 0.5).value
        self.vmax = p('linear_speed', 0.6).value
        self.acc = p('linear_accel', 1.5).value
        self.wmax = p('angular_speed', 2.5).value
        self.wacc = p('angular_accel', 8.0).value
        self.kinematic = p('mode', 'gazebo').value == 'kinematic'

        self.gx, self.gy, self.h = 0, 0, 'N'
        self.epoch = None               # phiên đặt vị trí đã xác nhận
        self.wanted = None              # POS đang chờ robot tới đúng chỗ
        self.queue = deque()
        self.cur = None
        self.reported = False           # đã báo DONE sớm cho lệnh F hiện tại
        self.settle = 0
        self.braked = False
        self.v = self.w = 0.0
        self.pose = (0.0, 0.0, 0.0) if self.kinematic else None
        self.stamp = None

        self.pub_event = self.create_publisher(String, 'fms/event', 50)
        self.pub_vel = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(String, 'fms/cmd', self.on_cmd, 50)
        if self.kinematic:
            self.pub_odom = self.create_publisher(Odometry, 'odom', 10)
            self.create_timer(0.02, self.kinematic_step)
        else:
            self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.create_timer(1.0, lambda: self.pose is not None and self.emit('ONLINE'))

    def emit(self, text):
        self.pub_event.publish(String(data=text))

    # ---------------------------------------------------------------- lệnh
    def on_cmd(self, msg):
        text = msg.data.strip().upper()
        if text in ('!B', '!K'):
            self.braked = text == '!B'
        elif text == 'CLEAR':
            self.queue.clear()
            self.cur = None
        elif text.startswith('POS,'):
            try:
                _, x, y, h, epoch = text.split(',')
                HEADING_YAW[h]
                self.wanted = int(x), int(y), h, int(epoch)
            except (ValueError, KeyError):
                self.get_logger().warning(f'POS sai định dạng: {text}')
                return
            if self.wanted[3] == self.epoch:        # bản gửi lặp: chỉ xác nhận lại
                self.emit('POSACK,{},{},{},{}'.format(*self.wanted))
                self.wanted = None
                return
            self.queue.clear()
            self.cur = None
            if self.kinematic:
                self.pose = int(x) * self.cell, int(y) * self.cell, HEADING_YAW[h]
        elif text and set(text) <= set('FLR'):
            self.queue.extend(text)
        else:
            self.get_logger().warning(f'Lệnh không hỗ trợ: {text}')

    def accept_position(self):
        x, y, h, epoch = self.wanted
        px, py, yaw = self.pose
        if math.hypot(px - x * self.cell, py - y * self.cell) > 0.08 or abs(wrap(yaw - HEADING_YAW[h])) > 0.2:
            return                                  # Gazebo chưa dời robot xong
        self.gx, self.gy, self.h, self.epoch, self.wanted = x, y, h, epoch, None
        self.emit(f'POSACK,{x},{y},{h},{epoch}')

    # ---------------------------------------------------------- điều khiển
    def on_odom(self, msg):
        p = msg.pose.pose
        self.pose = p.position.x, p.position.y, yaw_of(p.orientation)
        now = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        dt = 0.02 if self.stamp is None else min(max(now - self.stamp, 0.0), 0.1)
        self.stamp = now
        self.control(dt)
        t = Twist()
        t.linear.x, t.angular.z = float(self.v), float(self.w)
        self.pub_vel.publish(t)

    def kinematic_step(self):
        dt = 0.02
        self.control(dt)
        x, y, yaw = self.pose
        self.pose = x + self.v * math.cos(yaw) * dt, y + self.v * math.sin(yaw) * dt, wrap(yaw + self.w * dt)
        o = Odometry()
        o.header.stamp = self.get_clock().now().to_msg()
        o.header.frame_id = 'world'
        o.pose.pose.position.x, o.pose.pose.position.y = self.pose[:2]
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(self.pose[2] / 2), math.cos(self.pose[2] / 2)
        self.pub_odom.publish(o)

    def control(self, dt):
        if self.wanted:
            self.accept_position()
        if self.braked or self.wanted or self.epoch is None:
            self.v = self.w = 0.0
            return
        if self.cur is None and self.queue:
            self.start_next()
        if self.cur == 'F':
            self.forward(dt)
        elif self.cur:
            self.turn(dt)
        else:
            self.v = self.w = 0.0

    def start_next(self):
        self.cur = self.queue.popleft() if self.queue else None
        self.reported = False
        self.settle = 0

    def forward(self, dt):
        dx, dy = DIR[self.h]
        along = ((self.gx + dx) * self.cell - self.pose[0]) * dx + ((self.gy + dy) * self.cell - self.pose[1]) * dy
        if along <= EARLY_M and not self.reported:
            self.reported = True
            self.emit(f'DONE,F,{self.gx + dx},{self.gy + dy},{self.h},{self.epoch}')
        chained = bool(self.queue) and self.queue[0] == 'F'
        if along <= (0.0 if chained else 0.005):
            self.gx, self.gy = self.gx + dx, self.gy + dy
            self.start_next()
            if self.cur != 'F':
                self.v = self.w = 0.0
                return
            along += self.cell
            chained = bool(self.queue) and self.queue[0] == 'F'
        remaining = max(along + (self.cell if chained else 0.0), 0.0)
        target = max(0.03, min(self.vmax, math.sqrt(1.6 * self.acc * remaining)))
        self.v = min(target, self.v + self.acc * dt)
        lateral = (self.pose[1] - self.gy * self.cell) * dx - (self.pose[0] - self.gx * self.cell) * dy
        self.w = clamp(5.0 * wrap(HEADING_YAW[self.h] - self.pose[2]) - 8.0 * lateral, 1.0)

    def turn(self, dt):
        self.v = 0.0
        new = (LEFT if self.cur == 'L' else RIGHT)[self.h]
        error = wrap(HEADING_YAW[new] - self.pose[2])
        if abs(error) < 0.02:
            self.w = 0.0
            self.settle += 1
            if self.settle >= 3:
                self.h = new
                self.emit(f'DONE,{self.cur},{self.gx},{self.gy},{self.h},{self.epoch}')
                self.cur = None
            return
        self.settle = 0
        speed = min(self.wmax, math.sqrt(1.4 * self.wacc * abs(error)), max(0.15, 8.0 * abs(error)),
                    abs(self.w) + self.wacc * dt)
        self.w = math.copysign(speed, error)


def main():
    rclpy.init()
    node = AgvController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    sys.stdout.flush()
    os._exit(0)         # Ctrl+C có thể tới hai lần (terminal và launch): thoát ngay, không dọn dở dang
