"""Gateway ROS 2: thay robot ảo của phần mềm bằng robot trong Gazebo.

Kế thừa comms.virtual_gateway.VirtualGateway, nên cấp phép từng ô, RFID, log, pin... chạy
nguyên bản. RobotLink giữ đúng giao diện của core.virtual_robot_sim.VirtualRobotSim.

Callback ROS chạy ở luồng riêng và chỉ ghi vào deque/biến; mọi xử lý nằm ở luồng giao diện.
"""
import math
import time
from collections import deque

from comms.virtual_gateway import VirtualGateway
from config.settings import VIRTUAL_BLOCKED_ABORT_TICKS
from geometry_msgs.msg import Pose
from nav_msgs.msg import Odometry
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose
from std_msgs.msg import String

from agv_gazebo.cargo import Cargo
from agv_gazebo.twin_config import DIR, HEADING_YAW, LEFT, RIGHT, WORLD, parking_pose, yaw_of

OFFLINE_S = 3.0             # im lặng lâu hơn mức này thì coi là mất liên lạc


class RobotLink:
    """Một robot Gazebo, nhìn từ phần mềm như một VirtualRobotSim."""

    def __init__(self, node, index, cell):
        self.index, self.ns, self.cell = index, f'tb{index + 1}', cell
        self.odom = None
        self.speed = 0.0                    # tốc độ thật trong Gazebo (m/s, cộng cả quay rad/s)
        self.epoch = 0
        self.inbox = deque()
        self.pub = node.create_publisher(String, f'/{self.ns}/fms/cmd', 50)
        node.create_subscription(String, f'/{self.ns}/fms/event', lambda m: self.inbox.append(m.data), 50)
        node.create_subscription(Odometry, f'/{self.ns}/odom', self._on_odom, 10)
        self.bind(None, 0, 0, 'N')

    def _on_odom(self, msg):
        p = msg.pose.pose
        self.odom = p.position.x / self.cell, p.position.y / self.cell, yaw_of(p.orientation)
        v = msg.twist.twist
        self.speed = math.hypot(v.linear.x, v.linear.y) + abs(v.angular.z)

    def bind(self, name, x, y, heading):
        self.name, self.x, self.y, self.heading = name, x, y, heading
        self.epoch += 1
        self.placed = False                 # robot đã xác nhận đứng đúng ô (POSACK)
        self.online = True
        self.last_seen = time.monotonic()
        self.pending_commands = []
        self.current_cmd = None             # lệnh đã gửi, đang chờ DONE
        self.busy = False
        self.blocked = 0
        self.is_cell_free = None
        self.handling = False               # đang bốc/trả hàng: chưa được chạy tiếp
        self.send('CLEAR')

    def send(self, text):
        self.pub.publish(String(data=text))

    def send_position(self):
        self.send(f'POS,{self.x},{self.y},{self.heading},{self.epoch}')

    def poll(self):
        """Đọc phản hồi. Gọi cả khi hệ thống chưa khởi động. Trả các lệnh vừa xong."""
        done = []
        while self.inbox:
            parts = self.inbox.popleft().split(',')
            self.last_seen = time.monotonic()
            if parts[0] == 'POSACK' and parts[-1] == str(self.epoch):
                self.placed = True
            elif parts[0] == 'DONE' and parts[-1] == str(self.epoch):
                done.append(parts[1])
        return done

    # ------------------------------------------------ giao diện VirtualRobotSim
    def accept_batch(self, commands):
        self.pending_commands.extend(commands)
        self.busy = True
        self._send_next()

    def visual_pose(self, fraction=0.0):
        if self.odom is None or not self.placed:
            return float(self.x), float(self.y)
        return self.odom[0], self.odom[1]

    def _send_next(self):
        if self.handling or self.current_cmd or not self.pending_commands or not self.placed or self.is_cell_free is None:
            return
        cmd = self.pending_commands[0]
        if cmd == 'F':
            dx, dy = DIR[self.heading]
            if not self.is_cell_free(self.x + dx, self.y + dy):
                self.blocked += 1
                if self.blocked >= VIRTUAL_BLOCKED_ABORT_TICKS:
                    self.pending_commands.clear()
                    self.blocked = 0
                return
        self.blocked = 0
        self.current_cmd = self.pending_commands.pop(0)
        self.send(self.current_cmd)

    def tick(self, is_cell_free=None):
        self.is_cell_free = is_cell_free
        events = []
        silent = time.monotonic() - self.last_seen > OFFLINE_S
        for cmd in self.finished:
            if cmd != self.current_cmd:
                continue
            self.current_cmd = None
            if cmd == 'F':
                dx, dy = DIR[self.heading]
                self.x, self.y = self.x + dx, self.y + dy
                events.append(('STEP', self.heading, 1))
            else:
                self.heading = (LEFT if cmd == 'L' else RIGHT)[self.heading]
                events.append(('TURN', cmd))
        self.finished = []
        if self.online and silent:
            self.online = False
        elif not self.online and not silent:
            self.online = True
            events.insert(0, ('ONLINE',))
        self._send_next()
        if self.busy and not self.current_cmd and not self.pending_commands:
            self.busy = False
            events.append(('BATCH_DONE',))
        return events

    finished = ()


class Ros2Gateway(VirtualGateway):
    def __init__(self, node, count, cell, gazebo=True):
        super().__init__()
        self.node, self.cell, self.gazebo = node, cell, gazebo
        self.links = [RobotLink(node, i, cell) for i in range(count)]
        self.client = node.create_client(SetEntityPose, f'/world/{WORLD}/set_pose') if gazebo else None
        self.cargos = [Cargo(node, i, cell, self._send_pose, self._log, self._cell_clear) for i in range(count)] if gazebo else []
        self.moves = deque()                # các đợt dời robot còn phải làm
        self.futures = []
        self.sent_at = 0.0
        self.held = None                    # trạng thái phanh toàn đội đã gửi
        self.held_at = 0.0
        self.pos_at = 0.0
        self.min_gap = math.inf             # khoảng cách tâm-tâm nhỏ nhất giữa 2 robot (m)

    def set_robots(self, robots_dict):
        self.robots = robots_dict
        self._sims = {}
        for link, (name, r) in zip(self.links, robots_dict.items()):
            link.bind(name, r.x, r.y, r.heading)
            self._sims[name] = link
        for link in self.links[len(robots_dict):]:
            link.bind(None, 0, 0, 'N')
        if self.connected:
            for r in robots_dict.values():
                r.alive = True
        for cargo in self.cargos:
            cargo.reset()
        self.dispatcher.reset()
        self.audit_block_count = 0
        self._audit_logged.clear()
        self.min_gap = math.inf
        # Dời cả đội ra chỗ đỗ trước rồi mới đặt vào ô: không lúc nào hai robot chồng lên nhau.
        self.futures = []
        self.moves = deque(['park', 'place'] if self.gazebo else [])

    def set_pose(self, target, x, y, heading):
        super().set_pose(target, x, y, heading)
        link = self._sims.get(target)
        if link is not None:
            link.bind(target, x, y, str(heading).strip().upper())
            if self.cargos:
                self.cargos[link.index].reset()
            self.moves = deque(['park', 'place'] if self.gazebo else [])

    def pump_queues(self):
        """Như bản gốc, thêm: chưa cho xe vào ô trả khi thùng đang trôi vào đó."""
        if not self.connected or not self.robots:
            return
        reserved = {c.drop for c in self.cargos if c.phase == 'drifting'}

        def allow(r):
            if self.dispatch_allow is not None and not self.dispatch_allow(r):
                return False
            return not reserved or self.dispatcher.cut_segment(r.path_queue, r.x, r.y, r.heading)[1] not in reserved

        self.dispatcher.pump(self.robots, self.send_batch, allow=allow)

    def _cell_clear(self, cell):
        """Không robot nào đang ở, còn sát, hoặc đã được cấp phép vào ô này."""
        return (cell not in self.dispatcher.snapshot().values()
                and all((k.x, k.y) != cell and (k.odom is None or math.dist(k.odom[:2], cell) > 0.95)
                        for k in self._sims.values()))

    def ready(self):
        return bool(self._sims) and not self.moves and all(link.placed for link in self._sims.values())

    # ------------------------------------------------------- dời robot trong Gazebo
    def _request(self, link, stage):
        if stage == 'park':
            x, y = parking_pose(link.index, self.cell)
            yaw = HEADING_YAW['N']
        else:
            x, y, yaw = link.x * self.cell, link.y * self.cell, HEADING_YAW[link.heading]
        return self._send_pose(link.ns, x, y, 0.002, yaw)

    def _send_pose(self, model, x, y, z, yaw):
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = float(x), float(y), float(z)
        pose.orientation.z, pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        request = SetEntityPose.Request(entity=Entity(name=model, type=Entity.MODEL), pose=pose)
        return self.client.call_async(request)

    def _move_robots(self, now):
        if not self.futures:
            if self.client.service_is_ready() and all(c.released() for c in self.cargos):
                stage = self.moves[0]
                targets = [k for k in self.links if (stage == 'park' or k.name) and not k.placed]
                self.futures = [self._request(k, stage) for k in targets]
                self.sent_at = now
                if not targets:
                    self.moves.popleft()
        elif all(f.done() for f in self.futures):
            ok = all(f.result() is not None and f.result().success for f in self.futures)
            self.futures = []
            if ok:
                self.moves.popleft()
        elif now - self.sent_at > 3.0:
            self.futures = []               # Gazebo đang tải: gửi lại

    def service(self, hold):
        """Gọi đều đặn từ luồng giao diện, kể cả khi hệ thống đang dừng."""
        now = time.monotonic()
        for link in self.links:
            link.finished = [*link.finished, *link.poll()]
        if self.moves:
            self._move_robots(now)
        elif now - self.pos_at > 0.3:
            self.pos_at = now
            for link in self._sims.values():
                if not link.placed:
                    link.send_position()
        hold = hold or not self.connected
        if self.client is not None and self.client.service_is_ready():
            for link, cargo in zip(self.links, self.cargos):
                cargo.step(link, self.robots.get(link.name) if self.robots else None, hold)
                link.handling = cargo.busy
        if hold != self.held or now - self.held_at > 1.0:
            self.held, self.held_at = hold, now
            for link in self._sims.values():
                link.send('!B' if hold else '!K')
        if self.ready():
            spots = [k.odom for k in self._sims.values() if k.odom]
            for i, a in enumerate(spots):
                for b in spots[i + 1:]:
                    self.min_gap = min(self.min_gap, math.dist(a[:2], b[:2]) * self.cell)

    def tick(self, now_tick):
        if not self.connected or not self.robots:
            return
        for name, link in self._sims.items():
            r = self.robots.get(name)
            if r is not None and link.busy:     # đang chạy thật thì không tính là mất gói
                r.hardware_busy_timeout = max(r.hardware_busy_timeout, 200)
        super().tick(now_tick)
        for name, link in self._sims.items():
            if not link.online and name in self.robots and name != self.offline_demo:
                self.robots[name].alive = False
