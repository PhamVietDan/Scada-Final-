"""Thùng hàng của một robot: kệ -> khay robot (gắn khớp) -> trạm trả.

Lấy hàng: thùng trượt từ kệ ra trên khay, hạ xuống, rồi DetachableJoint gắn nó vào robot.
Trả hàng: tháo khớp, thùng nhấc lên, trượt sang vùng cấm cạnh ô trả (vị trí trạm sản xuất)
và hạ xuống sàn. Khi robot đã rời ô trả (và không xe nào khác đang vào), thùng mới trôi từ
vùng cấm vào giữa ô trả, chìm xuống sàn và biến mất.
Trong lúc bốc/trả, robot không nhận lệnh di chuyển kế tiếp (thuộc tính `busy`).
"""
import math
import time

from config import settings
from std_msgs.msg import Empty, String

from agv_gazebo.twin_config import CARGO_SIZE, SHELF_OFFSET, SHELF_Z, TRAY_Z, parking_pose

MOVE_S = 1.2                # thời gian một lần bốc hoặc trả
DRIFT_S = 1.4               # thời gian thùng trôi vào ô trả rồi chìm xuống
LIFT_Z = 0.45               # độ cao khi đưa thùng ngang từ khay sang trạm
HIDDEN_Z = -1.0


def mix(a, b, t):
    t = min(max(t, 0.0), 1.0)
    t = t * t * (3 - 2 * t)
    return tuple(p + (q - p) * t for p, q in zip(a, b))


class Cargo:
    def __init__(self, node, index, cell, set_pose, log, is_clear):
        self.name, self.index, self.cell = f'cargo_tb{index + 1}', index, cell
        self.set_pose, self.log, self.is_clear = set_pose, log, is_clear
        self.drop = None                    # ô trả của thùng đang nằm ở vùng cấm
        self.attached = None                # chưa biết cho tới khi Gazebo báo
        self.loaded = self.delivered = self.absorbed = 0
        ns = f'/tb{index + 1}/cargo'
        self.pub_attach = node.create_publisher(Empty, f'{ns}/attach', 10)
        self.pub_detach = node.create_publisher(Empty, f'{ns}/detach', 10)
        node.create_subscription(String, f'{ns}/state', self._on_state, 10)
        self.reset()

    def _on_state(self, msg):
        self.attached = msg.data == 'attached'

    def reset(self):
        self.phase = 'stow'
        self.next_waiting = False           # robot đã tới kệ khi thùng cũ còn đang trôi
        self.progress = self.waited = 0.0
        self.route = ()
        self.yaw = 0.0
        self.sent_at = 0.0
        self.asked = 0
        self.last = time.monotonic()

    @property
    def busy(self):
        return self.next_waiting or self.phase in ('stow', 'loading', 'attaching', 'detaching', 'unloading')

    def released(self):
        return self.attached is False

    def _ask(self, publisher, now):
        """Gửi lặp tới khi Gazebo xác nhận.

        Gazebo chỉ báo khi trạng thái THAY ĐỔI, và tin đó có thể mất nếu cầu nối chưa kịp kết nối
        lúc khởi động. Hỏi mãi không thấy trả lời thì gửi lệnh ngược lại một lần để nó báo lại.
        """
        if self.sent_at == 0.0:
            self.asked = 0
        if now - self.sent_at > 0.3:
            self.sent_at = now
            self.asked += 1
            if self.asked % 5 == 0:
                publisher = self.pub_attach if publisher is self.pub_detach else self.pub_detach
            publisher.publish(Empty())

    def _hide(self):
        x, y = parking_pose(self.index, self.cell)
        self.set_pose(self.name, x, y, HIDDEN_Z, 0.0)

    def _follow(self, dt, duration=MOVE_S):
        """Đi dọc các đoạn của route; trả True khi tới cuối."""
        self.progress = min(1.0, self.progress + dt / duration)
        n = len(self.route) - 1
        k = min(int(self.progress * n), n - 1)
        self.set_pose(self.name, *mix(self.route[k], self.route[k + 1], self.progress * n - k), self.yaw)
        return self.progress >= 1.0

    def _side(self, x, y, loading):
        """Hướng từ ô (x, y) tới kệ (khi lấy) hoặc tới trạm trong vùng cấm (khi trả)."""
        if loading:
            if y == 0: return 0, -1
            if y == settings.GRID_H - 1: return 0, 1
            if x == 0: return -1, 0
            if x == settings.GRID_W - 1: return 1, 0
        else:
            for dx, dy in ((0, 1), (1, 0), (0, -1), (-1, 0)):
                if (x + dx, y + dy) in settings.FORBIDDEN_NODES:
                    return dx, dy
        return 0.7, 0.7                     # không có kệ/trạm: góc ô, ngoài lối xe chạy

    def _tray(self, link):
        x, y, self.yaw = link.odom
        return x * self.cell, y * self.cell, TRAY_Z

    def _settled(self, link, dt):
        """Robot báo tới ô sớm vài cm: chờ nó dừng hẳn giữa ô rồi mới bốc/trả."""
        self.waited += dt
        stopped = link.speed < 0.01         # tháo khớp khi xe còn lăn thì thùng sẽ trôi theo quán tính
        centred = math.dist(link.odom[:2], (link.x, link.y)) * self.cell < 0.015
        return link.current_cmd is None and stopped and (centred or self.waited > 2.0)

    def _point(self, link, side, z):
        return ((link.x + side[0] * SHELF_OFFSET) * self.cell, (link.y + side[1] * SHELF_OFFSET) * self.cell, z)

    def step(self, link, robot, paused):
        now = time.monotonic()
        dt, self.last = min(now - self.last, 0.1), now
        if self.phase == 'stow':
            if self.attached is not False:
                self._ask(self.pub_detach, now)
            else:
                self._hide()
                self.phase = 'empty'
            return
        if paused or robot is None or not link.placed or link.odom is None:
            return
        here = robot.x, robot.y
        if self.phase in ('empty', 'left', 'drifting'):
            wants = robot.state in ('PICKING', 'TO_DELIVERY') and robot.current_job_pickup == here
            self.next_waiting = wants and self.phase == 'drifting'
            if wants and self.phase != 'drifting':
                self.phase, self.progress, self.waited, self.route = 'loading', 0.0, 0.0, ()
            elif self.phase == 'left':
                self.set_pose(self.name, *self.route[-1], self.yaw)     # giữ thùng nằm yên
                if self.is_clear(self.drop):
                    x, y = self.drop[0] * self.cell, self.drop[1] * self.cell
                    floor = self.route[-1]
                    self.route = floor, (x, y, floor[2]), (x, y, -CARGO_SIZE)
                    self.phase, self.progress = 'drifting', 0.0
            elif self.phase == 'drifting' and self._follow(dt, DRIFT_S):
                self._hide()
                self.phase, self.next_waiting = 'empty', False
                self.absorbed += 1
                self.log(f'[Gazebo] Thùng hàng đã vào ô trả {self.drop}')
        elif self.phase == 'loading':
            if not self.route:
                if not self._settled(link, dt):
                    return
                tray, shelf = self._tray(link), self._point(link, self._side(*here, True), SHELF_Z)
                self.route = shelf, (*tray[:2], SHELF_Z), tray
            if self._follow(dt):
                self.phase, self.sent_at = 'attaching', 0.0
        elif self.phase == 'attaching':
            if self.attached:
                self.phase = 'loaded'
                self.loaded += 1
                self.log(f'[Gazebo] {link.name} đã nhận thùng hàng tại {here}')
            else:
                self._ask(self.pub_attach, now)
        elif self.phase == 'loaded':
            if robot.state in ('DROPPING', 'IDLE', 'TO_PICKUP', 'TO_CHARGE', 'CHARGING'):
                self.phase, self.waited, self.sent_at, self.route = 'detaching', 0.0, 0.0, ()
        elif self.phase == 'detaching':
            if not self._settled(link, dt):
                return
            if self.attached:
                self._ask(self.pub_detach, now)
                return
            tray = self._tray(link)
            floor = self._point(link, self._side(*here, False), CARGO_SIZE / 2 + 0.004)
            self.route = tray, (*tray[:2], LIFT_Z), (*floor[:2], LIFT_Z), floor
            self.phase, self.progress = 'unloading', 0.0
        elif self.phase == 'unloading' and self._follow(dt):
            self.phase, self.drop = 'left', here
            self.delivered += 1
            self.log(f'[Gazebo] {link.name} đã trả thùng hàng tại {here}')
