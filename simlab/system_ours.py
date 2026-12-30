# ============================================================
# SIMLAB | Hệ của nhóm: PSO + CA* (+ tránh va chạm cục bộ) — logic mode REAL
# ============================================================
"""Dựng đúng kiến trúc server mode REAL của software_v2:

  FleetManager(hardware_mode=True)  — phân nhiệm (PSO/Hungarian...) + CA* + state machine
  gateway gửi TRỌN batch F/L/R, khoá robot (wait_robot) tới BATCH_DONE
  vị trí server CHỈ cập nhật từ phản hồi STEP/TURN của robot
  tránh va chạm cục bộ = algorithms/local_avoidance.py (đúng module mode REAL dùng)

Gateway ở đây theo VirtualGateway của HETHONG/Toàn (pump_queues, xử lý STEP/TURN/
BATCH_DONE, quét RFID) nhưng mọi lệnh/phản hồi đi qua simlab.channel, và KHÔNG có
chốt is_cell_free. Định vị như Toàn: tầng phanh dùng tư thế THẬT của xe — tư thế
mà server NHẬN ĐƯỢC qua kênh (mất kết nối thì đứng ở giá trị cuối).

local_avoidance=False: chỉ còn tránh va chạm bằng CHỜ theo bảng đặt chỗ không
gian - thời gian của CA* (TN1 — cấu hình đối chứng).

Định vị (params.perfect_localization, mặc định BẬT — giả thuyết 18/10): server luôn
có vị trí + hướng THẬT của mọi xe, kể cả xe mất kết nối; kênh chỉ giữ lệnh và phản
hồi. Watchdog liên lạc (core/comm_watchdog.py) chạy như mode REAL: gọi lại xe im
lặng, xe mất liên lạc không được lập kế hoạch, xe TREO (mất kết nối + đứng yên)
thành vật cản tĩnh, nối lại thì được phân lại đường đi. Xe KẸT (còn liên lạc,
không đổi vị trí) vẫn do FleetManager xử lý như cũ."""
import math

from algorithms.local_avoidance import BRAKE, RELEASE, LocalCollisionAvoidance
from simlab.params import TICK_MS

_DIR = {'N': (0, 1), 'E': (1, 0), 'S': (0, -1), 'W': (-1, 0)}
# Sau !R phá vòng chờ: CA* tránh chỗ các xe khác trong vòng trong ngần này tick (10 s).
AVOID_AFTER_ABORT_TICKS = 200
_LEFT = {'N': 'W', 'W': 'S', 'S': 'E', 'E': 'N'}
_RIGHT = {'N': 'E', 'E': 'S', 'S': 'W', 'W': 'N'}


def _project_cells(x, y, heading, commands):
    """Các ô batch sẽ đi vào, theo thứ tự (như SerialGateway._project_cells)."""
    cells = []
    for command in commands:
        if command == 'L':
            heading = _LEFT[heading]
        elif command == 'R':
            heading = _RIGHT[heading]
        elif command == 'F':
            dx, dy = _DIR[heading]
            x, y = x + dx, y + dy
            cells.append((x, y))
    return cells


def _turn_cells(x, y, heading, commands):
    """Các ô batch QUAY TẠI CHỖ, cộng ô cuối (batch sau có thể quay ngay ở đó)."""
    cells = []
    for command in commands:
        if command in ('L', 'R'):
            cells.append((x, y))
        elif command == 'F':
            dx, dy = _DIR[heading]
            x, y = x + dx, y + dy
        if command == 'L':
            heading = _LEFT[heading]
        elif command == 'R':
            heading = _RIGHT[heading]
    cells.append((x, y))
    return cells


class SimGateway:
    """Phía server của kênh — cùng giao diện FleetManager/thống kê cần."""

    def __init__(self, system, channel, params, avoidance, slot_pacing=True, truth=None):
        self.system = system
        self.slot_pacing = slot_pacing
        self.channel = channel
        self.p = params
        self.avoidance = avoidance
        self._braked = avoidance.braked if avoidance else {}
        self._braked_ticks = avoidance.braked_ticks if avoidance else {}
        self._last_motion = {}
        self.poses_cm = {}                  # tư thế server biết (cm)
        self.truth = truth                  # {tên: simlab.robot.Robot} khi định vị hoàn hảo
        self._last_move_tick = {}           # tick cuối cùng tư thế thật thay đổi
        self._inflight_path = {}            # ô batch đang chạy sẽ đi vào (watchdog dùng)
        self._inflight_turns = {}           # ô batch đang chạy sẽ quay tại chỗ (+ ô cuối)
        self._pending_ack = {}              # (không dùng — giao diện chung với SerialGateway)
        self.watchdog = None
        self.robots = None
        self.coop = None
        self.dispatch_allow = None
        self.on_log = None
        self.counts = dict(batches=0, brake_cmd=0, release_cmd=0, brake_decisions=0,
                           distance_releases=0, deadlock_breaks=0, deadlock_aborts=0)

    def _log(self, message):
        if self.on_log:
            self.on_log(message)

    def set_robots(self, robots):
        self.robots = robots
        if self.avoidance:
            self.avoidance.reset()
        self._last_motion.clear()
        for name, r in robots.items():
            self.poses_cm[name] = (r.x * self.p.cell_cm, r.y * self.p.cell_cm)

    # ---------------- định vị hoàn hảo ----------------
    def sync_truth(self):
        """Chép tư thế THẬT của mọi xe sang server (gọi mỗi tick, sau khi robot chạy)."""
        cell = self.p.cell_cm
        tick = self.system.tick_counter
        for name, robot in self.truth.items():
            r = self.robots.get(name)
            if r is None:
                continue
            x, y, _angle = robot.pose()
            pose = (x * cell, y * cell)
            if self.poses_cm.get(name) != pose:
                self._last_move_tick[name] = tick
            self.poses_cm[name] = pose
            self._copy_truth(name, r)

    def _copy_truth(self, name, r):
        robot = self.truth[name]
        if (r.x, r.y) != (robot.x, robot.y):
            r.x, r.y = robot.x, robot.y
            self._last_motion[name] = 'STEP'
        if r.heading != robot.heading:
            r.heading = r.visual_heading = robot.heading
            self._last_motion[name] = 'TURN'

    def stationary(self, name):
        """Đứng yên >= 2 bước thời gian (motion delay chỉ giữ xe 1 bước)."""
        last = self._last_move_tick.get(name, 0)
        return self.system.tick_counter - last >= 2 * max(1, self.p.action_ticks)

    def true_cells(self, name, r=None):
        """Ô xe đang chiếm theo tư thế thật (2 ô nếu đứng giữa hai tâm ô)."""
        x, y, _angle = self.truth[name].pose()
        return {(math.floor(x + 1e-6), math.floor(y + 1e-6)), (math.ceil(x - 1e-6), math.ceil(y - 1e-6))}

    # ---------------- lệnh xuống ----------------
    def send_raw_line(self, line):
        name, command = line.split()
        if command == BRAKE:
            self.counts["brake_cmd"] += 1
        elif command == RELEASE:
            self.counts["release_cmd"] += 1
        self._log(f">>> {line}")
        self.channel.send_down(name, command)

    def send_batch(self, name, commands):
        self.counts["batches"] += 1
        self._log(f">>> SENT BATCH: {name} {''.join(commands)}")
        self.channel.send_down(name, ('BATCH', list(commands)))
        return True

    def pump_queues(self):
        """slot_pacing=False: gửi trọn chuỗi F/L/R đầu path_queue — như SerialGateway mode REAL.
        slot_pacing=True (lập kế hoạch an toàn, chỉ mô phỏng): gửi TỪNG hành động, hành
        động kế chỉ gửi khi đã hết slot action_ticks kể từ lần gửi trước — xe không thể
        chạy nhanh hơn lịch CA*. Vật lý robot không đổi."""
        if not self.robots:
            return
        for name, r in self.robots.items():
            if r.wait_robot or not r.alive or not r.path_queue:
                continue
            if getattr(r, 'hung', False) or not getattr(r, 'comm_ok', True):   # lệnh tới muộn, lịch cũ
                continue
            if self.dispatch_allow is not None and not self.dispatch_allow(r):
                continue
            # Chưa tới slot (slot_pacing) / chưa hết đoạn ĐỨNG CHỜ của CA* (WaitToken).
            if getattr(r, 'dispatch_tick', 0) < getattr(r, 'dispatch_not_before', 0):
                continue
            commands = []
            for command in r.path_queue:
                if command not in ('F', 'L', 'R'):
                    break
                commands.append(command)
            if not commands:
                continue
            if name in self._braked:          # cờ phanh treo: nhả trước, nếu không robot nuốt batch
                self.send_raw_line(f"{name} {RELEASE}")
                self._braked.pop(name, None)
            if self.slot_pacing:
                commands = commands[:1]
            if self.send_batch(name, commands):
                if self.slot_pacing:
                    r.dispatch_not_before = getattr(r, 'dispatch_tick', 0) + max(1, self.coop.action_ticks)
                r.wait_robot = True
                r.hardware_busy_timeout = len(commands) * 20 + 200   # công thức SerialGateway
                self._inflight_path[name] = _project_cells(r.x, r.y, r.heading, commands)
                self._inflight_turns[name] = _turn_cells(r.x, r.y, r.heading, commands)
                r.path_queue = r.path_queue[len(commands):]
                if self.watchdog is not None:
                    self.watchdog.on_progress(name)       # bắt đầu đếm timeout tiến độ

    # ---------------- tránh va chạm cục bộ ----------------
    def check_collisions_and_brake(self):
        if not self.avoidance or not self.robots:
            return
        pos, hd = {}, {}
        for name, r in self.robots.items():
            if not r.alive or getattr(r, 'hung', False):
                continue
            pos[name] = self.poses_cm[name]
            hd[name] = r.heading
        static, uncontrollable = None, ()
        if hasattr(self.avoidance, 'inflight'):
            self.avoidance.inflight = self._inflight_path
            self.avoidance.turns = self._inflight_turns
        if self.watchdog is not None:
            static = self.watchdog.static_points_cm(self.p.cell_cm)
            uncontrollable = self.watchdog.uncontrollable()
        for action in self.avoidance.step(pos, hd, self._last_motion,
                                          static=static, uncontrollable=uncontrollable):
            self._log(action.message)
            if action.reason == 'deadlock_abort':
                # Vòng chờ không xe nào có đường trống -> huỷ batch, CA* tìm đường khác.
                self.counts["deadlock_aborts"] += 1
                self.system.event("DEADLOCK_ABORT", action.robot)
                r = self.robots.get(action.robot)
                fleet = self.system.fleet
                if r is not None and hasattr(fleet, 'avoid_for'):
                    # CA* lập lại đường cho xe này phải tránh chỗ các xe khác trong vòng.
                    fleet.avoid_for(action.robot, self._cycle_cells(action), AVOID_AFTER_ABORT_TICKS)
                if r is not None and self.watchdog is not None:
                    self.watchdog._abort(action.robot, r, "phá deadlock")
                    if not getattr(r, 'wait_robot', False):
                        self.send_raw_line(f"{action.robot} {RELEASE}")   # không batch -> chỉ mở phanh
                continue
            self.send_raw_line(f"{action.robot} {action.command}")
            if action.reason == 'brake':
                self.counts["brake_decisions"] += 1
                self.system.event("BRAKE", action.robot, b=action.blocker, d=round(action.distance_cm, 1))
            else:
                self.counts["distance_releases" if action.reason == 'release' else "deadlock_breaks"] += 1
                self.system.event("RELEASE" if action.reason == 'release' else "DEADLOCK", action.robot)
                r = self.robots.get(action.robot)
                if r is not None and action.braked_ticks > 0 and self.coop is not None:
                    self.coop.shift_reservations(action.robot, action.braked_ticks, (r.x, r.y))
                    self._delay_planned_waits(r, action.braked_ticks)
        for name in self._braked:
            r = self.robots.get(name)
            if r is not None:
                r.hardware_busy_timeout = max(r.hardware_busy_timeout, 200)

    def _cycle_cells(self, action):
        """Ô các xe KHÁC trong vòng chờ đang chiếm (2 ô nếu đứng giữa hai tâm ô) và ô kế
        tiếp trên batch đang chạy của chúng — CA* phải tránh khi lập lại đường sau !R."""
        cells, size = set(), self.p.cell_cm
        for m in action.members:
            r = self.robots.get(m)
            if m == action.robot or r is None:
                continue
            x, y = self.poses_cm.get(m, (r.x * size, r.y * size))
            cells.add((math.floor(x / size + 1e-6), math.floor(y / size + 1e-6)))
            cells.add((math.ceil(x / size - 1e-6), math.ceil(y / size - 1e-6)))
            path = self._inflight_path.get(m) or []
            index = path.index((r.x, r.y)) + 1 if (r.x, r.y) in path else 0
            if index < len(path):
                cells.add(tuple(path[index]))
        return cells

    def _delay_planned_waits(self, r, delay):
        """Xe vừa đứng phanh `delay` tick -> cả kế hoạch của nó trễ `delay` tick: bảng
        đặt chỗ đã dời (shift_reservations), các đoạn ĐỨNG CHỜ còn lại của CA* cũng
        phải dời theo, nếu không xe sẽ rời chỗ chờ sớm hơn lịch đã dời."""
        from simlab.safe_planning import WaitToken
        r.path_queue = [WaitToken(c.until + delay) if c == 'WAIT' and hasattr(c, 'until') else c
                        for c in r.path_queue]
        if getattr(r, 'dispatch_not_before', 0) > getattr(r, 'dispatch_tick', 0):
            r.dispatch_not_before += delay

    # ---------------- phản hồi lên ----------------
    def on_up(self, name, event):
        r = self.robots.get(name) if self.robots else None
        if r is None:
            return
        if self.watchdog is not None:
            self.watchdog.on_frame(name)
            if event[0] in ('STEP', 'TURN', 'RFID', 'BATCH_DONE'):
                self.watchdog.on_progress(name)
        kind = event[0]
        if kind == 'POSE':
            self.poses_cm[name] = event[1]
        elif kind == 'STEP':
            if self.truth is not None:
                self._copy_truth(name, r)       # vị trí đến từ định vị, không cộng dồn
            else:
                heading = event[1]
                dx, dy = _DIR[heading]
                r.x += dx
                r.y += dy
                r.heading = r.visual_heading = heading
            r.step_backlog += 1
            self._last_motion[name] = 'STEP'
            r.hardware_busy_timeout = max(r.hardware_busy_timeout, 60)
        elif kind == 'TURN':
            if self.truth is not None:
                self._copy_truth(name, r)
            else:
                r.heading = r.visual_heading = event[2]
            self._last_motion[name] = 'TURN'
            r.hardware_busy_timeout = max(r.hardware_busy_timeout, 60)
        elif kind == 'BATCH_DONE':
            self._inflight_path.pop(name, None)
            self._inflight_turns.pop(name, None)
            # SerialGateway._apply_event: mở khoá, chờ >= 2 tick trước khi lập kế
            # hoạch lại, gỡ cờ phanh treo bằng !K, bơm ngay batch còn chờ.
            r.wait_robot = False
            r.wait_timer = max(r.wait_timer, 2)
            if name in self._braked:
                self.send_raw_line(f"{name} {RELEASE}")
                self._braked.pop(name, None)
            self.pump_queues()
            if self.watchdog is not None:
                self.watchdog.on_batch_done(name)          # xác nhận vị trí sau !R (nếu đang chờ)
        elif kind == 'RFID':
            self.system.fleet.handle_rfid_scan(name, event[1])


class OurSystem:
    """Tổ hợp thuật toán của nhóm trên nền tảng mô phỏng."""

    def __init__(self, sim, algorithm, local_avoidance, safe_planning=True, slot_pacing=False):
        """safe_planning=True: CA* + FleetManager của simlab.safe_planning (bản sửa 17/10 —
        CHỈ mô phỏng). False: đúng logic mode REAL hiện tại.
        slot_pacing=False (mặc định): gửi TRỌN đường đi như SerialGateway mode REAL, xe chạy
        liên tục. True: gửi từng hành động theo slot CA* (phần 1 của bản sửa 17/10)."""
        from config import settings
        from algorithms.traffic import TrafficManager
        from core.fleet_manager import FleetManager
        from core.robot_proxy import SimulationProxy
        from core.robot_state import RobotState
        from simlab.algorithms import make_algorithm
        from simlab.safe_planning import SafeFleetManager, set_work_times

        p = sim.params
        self.sim = sim
        self.settings = settings
        self.safe_planning = safe_planning
        # Bốc/trả hàng theo thông số vật lý (2s) — FleetManager v2 đọc hằng số module.
        set_work_times(p.ticks(p.pickup_s) if p.pickup_s else 0, p.ticks(p.drop_s) if p.drop_s else 0)

        n = settings.GRID_N
        traffic = TrafficManager(n, settings.REMOVE_NODES)
        planner, allocator = make_algorithm(algorithm, n, traffic, safe=safe_planning)
        planner.action_ticks = p.action_ticks
        # Hệ đối chuẩn (Liu et al. 2021) mang bộ điều phối riêng: đi từng bước theo slot,
        # không dùng tầng phanh / CA* an toàn / watchdog của nhóm.
        own_fleet = getattr(planner, 'fleet_class', None)
        if own_fleet is not None:
            local_avoidance, slot_pacing = False, True
        if safe_planning and not slot_pacing:
            # Gửi trọn đường đi: lịch CA* theo thời lượng THẬT của xe (đo trên mô hình robot).
            from simlab.safe_planning import kinematic_timing
            planner.timing = kinematic_timing(p)
        self.planner = planner
        fleet_class = own_fleet or (SafeFleetManager if safe_planning else FleetManager)
        self.fleet = fleet = fleet_class(n, traffic, planner, SimulationProxy(), sub=settings.SUB,
                                         algorithm_mode=algorithm, allocator_class=allocator)
        fleet.hardware_mode = True
        fleet.index_rest_cells = True
        for name, x, y, heading in sim.start:
            robot = RobotState(name, "#1D86FE", sub=settings.SUB)
            robot.x, robot.y, robot.heading = x, y, heading
            robot.visual_heading = heading
            robot.sync_sub_from_grid()
            robot.alive = True
            fleet.robots[name] = robot
            planner.reservations[(x, y, 0)] = name
        sim.orders.install(fleet)

        avoidance = None
        if local_avoidance:
            from simlab.deadlock_break import make_avoidance
            avoidance = make_avoidance(p, TICK_MS)
        truth = sim.robots if p.perfect_localization else None
        self.gateway = gw = SimGateway(self, sim.channel, p, avoidance, slot_pacing=slot_pacing,
                                       truth=truth)
        gw.set_robots(fleet.robots)
        gw.coop = planner
        gw.dispatch_allow = lambda r: fleet.is_running and not fleet.is_paused and not r.paused
        gw.on_log = sim.log
        fleet.proxy.gateway = gw
        fleet.is_running = True
        fleet.start_time = sim.clock.seconds()

        if hasattr(fleet, 'make_comm_monitor'):
            # Hệ Liu: nhịp tim + K-step của bài báo nằm trong bộ điều phối của nó.
            self.progress_timeout_s = None
            self.watchdog = fleet.make_comm_monitor(sim, gw)
            gw.watchdog = self.watchdog
            return

        # Watchdog liên lạc — cùng module với mode REAL; đồng hồ mô phỏng.
        # comm_model='ack': chế độ tiến độ (giao thức chốt an toàn 2 nút {A, B}) với
        # T_timeout = T_step (hành động dài nhất theo động học thật) + biên.
        from core.comm_watchdog import CommWatchdog
        progress_timeout = None
        if p.comm_model == 'ack':
            timing = getattr(planner, 'timing', None)
            step_ticks = (max(timing["f_start"], timing["f_next"], timing["turn"] + timing["f_stop"])
                          if timing else max(1, p.action_ticks))
            progress_timeout = step_ticks * TICK_MS / 1000.0 + p.comm_timeout_margin_s
        self.progress_timeout_s = progress_timeout
        ack = progress_timeout is not None
        self.watchdog = CommWatchdog(
            fleet, gw, now=sim.clock.seconds, timeout_s=p.hung_timeout_s,
            cells_of=gw.true_cells if (truth is not None and not ack) else None,
            stationary=gw.stationary if (truth is not None and not ack) else None,
            log=sim.log, event=sim.event, progress_timeout_s=progress_timeout)
        gw.watchdog = self.watchdog

    # ---------------- giao diện với runner ----------------
    def event(self, kind, robot, **data):
        self.sim.event(kind, robot, **data)

    def tick(self):
        self.fleet.update_tick()
        self.gateway.pump_queues()
        self.gateway.check_collisions_and_brake()
        self.watchdog.tick()                # như main.py mode REAL: sau tầng phanh

    def on_up(self, name, event):
        self.gateway.on_up(name, event)

    @property
    def tick_counter(self):
        return self.fleet.tick_counter

    @property
    def delivered(self):
        return self.fleet.rfid_total_delivered

    def braked(self):
        return self.gateway._braked

    def robot_state(self, name):
        r = self.fleet.robots.get(name)
        return r.state if r is not None and not r.hung else 'OFFLINE'

    def counts(self):
        return {**self.gateway.counts, **self.watchdog.counts}

    @staticmethod
    def distance_cm(a, b):
        return math.dist(a, b)
