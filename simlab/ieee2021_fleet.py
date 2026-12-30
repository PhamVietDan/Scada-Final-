# ============================================================
# SIMLAB | Bộ điều phối Liu et al. 2021 (TN2) — CHỈ mô phỏng
# ============================================================
"""Bộ điều phối của khung Liu et al. 2021 (algorithms/ieee2021_framework.py) trên nền tảng
simlab, dùng cho thuật toán 'ieee2021' thay FleetManager của nhóm. KHÔNG sửa nền tảng
(robot, kênh, nhiễu, thống kê giống hệt TN1) và không sửa core/ (chỉ kế thừa FleetManager).
Máy trạng thái đơn hàng và phần kế toán (RFID, sổ đơn, thống kê) giữ ĐÚNG như FleetManager
mode REAL để hai hệ đo cùng một thước; phần điều phối là của bài báo.

Mỗi bước thời gian (slot = action_ticks tick = 1 s) — mục IV, V của bài báo:
  1. Nhịp tim (V-B): server gửi mỗi xe một gói nhịp tim; kênh 'ack' của nền tảng cho biết gói
     có tới không. Xe mất kết nối -> đóng VÙNG K BƯỚC của nó (các ô nó có thể đi tới theo kế
     hoạch đã nhận, tối đa K bước), xe khác đang ở trong vùng phải dừng. Liên lạc lại được hai
     bước liền (bước đầu để báo cáo dồn về) -> mở vùng, lập lại kế hoạch. Mất kết nối quá
     hung_timeout_s (đặc tả: 10 s) -> đánh dấu TREO (chỉ ảnh hưởng số liệu mất kết nối).
  2. Đường sector (IV): lập khi xe nhận chặng mới; lập lại khi xe vào sector mới mà số
     sector đông Γ (M_j > α·C_j) vượt β·Ns. Đường mức ô dự kiến = ghép đường ngắn nhất
     giữa các sector liên tiếp — đầu vào của dự báo lưu lượng.
  3. Hệ đặt chỗ lối vào (V-A): xe tới lối ra của sector xin quyền vào sector kế; lối vào
     chưa bị chiếm và chưa ai giữ -> cấp, không giao cho ai khác tới khi xe đã vào và rời
     khỏi ô lối vào.
  4. Lập đường mức ô (V-A): cooperative A* cục bộ cho MỌI xe đang đi (tới lối ra, hoặc ô
     đích ở sector cuối), mỗi xe chỉ đi 1 bước. Gói lệnh mang kèm K bước kế tiếp (V-B).

Cài ĐÚNG bài báo, không thêm luật để thuật toán "chạy được" (Trường chốt 20/10 — đánh giá
công bằng). Bài báo dựa vào cảm biến trên xe để an toàn khi xe mất kết nối tự chạy K bước;
nền tảng không mô phỏng cảm biến cho hệ nào, nên va chạm (nếu có) được giữ nguyên làm kết quả.

Xe rảnh: map của nhóm không có trạm đỗ xe (C1, C5 của bài báo) -> đứng tại chỗ tới khi
được giao đơn mới."""
from collections import Counter, defaultdict

import core.fleet_manager as _fleet_module
from core.fleet_manager import FleetManager
from simlab.params import TICK_MS
from simlab.system_ours import _project_cells, _turn_cells

_DIR = {'N': (0, 1), 'E': (1, 0), 'S': (0, -1), 'W': (-1, 0)}
_LEFT = {'N': 'W', 'W': 'S', 'S': 'E', 'E': 'N'}
_RIGHT = {'N': 'E', 'E': 'S', 'S': 'W', 'W': 'N'}
MOVING = ('TO_PICKUP', 'TO_DELIVERY')
HEARTBEAT = ('BATCH', [])           # gói rỗng: nền tảng chuyển tới robot như một batch không lệnh
STALL_REPORT_TICKS = 1200          # xe đang đi mà đứng một ô >= 60 s: đếm vào chỉ số kẹt


def _apply(x, y, h, action):
    if action == 'F':
        dx, dy = _DIR[h]
        return x + dx, y + dy, h
    if action == 'L':
        return x, y, _LEFT[h]
    if action == 'R':
        return x, y, _RIGHT[h]
    return x, y, h


class LiuFirmware:
    """Phần mềm trên xe của hệ Liu — K-step (mục V-B). Gắn lên đối tượng robot của nền tảng
    (không sửa simlab/robot.py). Mỗi biên bước xe nhận một gói (lệnh của bước + K bước kế
    tiếp, hoặc nhịp tim). Biên bước không nhận được gói nào = mất kết nối -> tự làm bước kế
    tiếp của kế hoạch đã nhận, tối đa K bước. Báo cáo không có ACK được giữ lại (outbox của
    nền tảng, gửi lại khi liên lạc lại); xe KHÔNG dừng như chốt {A, B} của nhóm."""

    def __init__(self, robot, clock, slot_ticks, k_step, others=None):
        self.robot = robot
        self.clock = clock
        self.slot = max(1, slot_ticks)
        self.k = k_step
        self.plan = []
        self.used = 0
        self.heard_at = None
        self.moves = 0
        # Biến thể L+: cảm biến trên xe mà bài báo giả định cho K-step ("each robot can detect
        # collisions by its onboard sensors") — chỉ dùng khi xe TỰ chạy K bước: ô phía trước
        # đang có xe đứng / có xe đang chạy vào thì đứng chờ. None = Liu gốc (L).
        self.others = others
        self.sensor_stops = 0
        self._tick = robot.tick
        robot.tick = self.tick
        robot.interlock = self.keep_reports

    def receive(self, tick, plan=None):
        """Gói của server đã tới xe ở tick này (nhịp tim; kèm kế hoạch mới nếu có)."""
        self.heard_at = tick
        if plan is not None:
            self.plan = list(plan)
            self.used = 0

    def keep_reports(self, unsent):
        self.robot.outbox.extend(unsent)

    def _blocked_ahead(self):
        robot = self.robot
        dx, dy = _DIR[robot.heading]
        cell = (robot.x + dx, robot.y + dy)
        for other in self.others():
            if other is robot:
                continue
            if (other.x, other.y) == cell:
                return True
            if other.cmd == 'F':
                ox, oy = _DIR[other.heading]
                if (other.x + ox, other.y + oy) == cell:
                    return True
        return False

    def tick(self):
        robot = self.robot
        now = self.clock()
        if (now % self.slot == 0 and self.heard_at != now and self.plan and self.used < self.k
                and robot.cmd is None and not robot.pending and not robot.locked and not robot.halted):
            if self.plan[0] == 'F' and self.others is not None and self._blocked_ahead():
                self.sensor_stops += 1
                return self._tick()
            action = self.plan.pop(0)
            self.used += 1
            if action in ('F', 'L', 'R'):
                self.moves += 1
                robot.accept_batch([action])
        return self._tick()


class LiuCommMonitor:
    """Thay CommWatchdog cho hệ Liu: SimGateway gọi các móc dưới đây. Nhịp tim và vùng K bước
    do LiuFleetManager làm ở đầu mỗi bước. counts: chỉ số của hệ Liu, gộp vào kết quả phiên."""

    def __init__(self):
        self.counts = dict(comm_lost=0, hung_events=0, rejoins=0, kstep_frozen=0, kstep_moves=0)

    def on_frame(self, name, ts=None):
        pass

    def on_progress(self, name):
        pass

    def on_batch_done(self, name):
        pass

    def tick(self):
        pass

    def static_points_cm(self, cell_cm):
        return {}

    def uncontrollable(self):
        return set()


class LiuFleetManager(FleetManager):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.allocator = None
        self.gateway = None
        self.firmware = {}                  # tên -> LiuFirmware
        # L+: cảm biến trên xe khi tự chạy K bước (make_algorithm đặt cờ trên planner).
        self.onboard_sensor = getattr(self.coop_manager, 'onboard_sensor', False)
        self.hung_ticks = 200
        self.monitor = LiuCommMonitor()
        self.routes = {}                    # tên -> chặng: đích, đường sector, đường mức ô
        self.entrance_owner = {}            # ô lối vào -> xe đang giữ quyền
        self.lost = {}                      # tên -> [tick mất, vùng K bước, tick liên lạc lại]
        self.frozen_by = defaultdict(set)   # xe phải dừng -> các xe mất kết nối gây ra
        self.delivered_plan = {}            # tên -> (x, y, h, [hành động]) gói cuối xe đã nhận
        self.buffer_sent = {}               # tên -> K bước kế tiếp xe đang giữ
        self.moved_at = {}                  # tên -> (ô, tick đổi ô gần nhất)
        self.metrics = Counter()
        self.max_stall_ticks = 0
        self._heat = [0.0, 0.0, 0]          # Σ h TB mọi sector, Σ h TB sector có xe, số bước
        self._counts = Counter()
        # LUẬT GIAO THÔNG CỦA MAP (Trường chốt 20/10, áp cho MỌI thuật toán khi bật): vòng giao
        # lộ 4 ô chứa tối đa (số ô − 1) xe. False = không có luật này.
        self.intersection_cap = getattr(self.coop_manager, 'intersection_cap', False)
        self._loop_load = Counter()

    def make_comm_monitor(self, sim, gateway):
        """OurSystem gọi thay cho CommWatchdog: gắn K-step lên từng robot của nền tảng."""
        if sim.params.comm_model != 'ack':
            raise ValueError("Hệ Liu chạy trên mô hình kênh 'ack' của nền tảng (mất gói + ACK), như TN1.")
        self.gateway = gateway
        slot = max(1, self.coop_manager.action_ticks)
        others = (lambda: sim.robots.values()) if self.onboard_sensor else None
        for name, robot in sim.robots.items():
            self.firmware[name] = LiuFirmware(robot, lambda: self.tick_counter, slot,
                                              self.coop_manager.k_step, others)
        self.hung_ticks = max(1, int(round(sim.params.hung_timeout_s * 1000 / TICK_MS)))
        return self.monitor

    def _gw(self):
        return self.gateway or self.proxy.gateway

    # ------------------------------------------------------------------
    # Mỗi tick: phân nhiệm + máy trạng thái; đầu mỗi bước: nhịp tim + lập kế hoạch
    # ------------------------------------------------------------------
    def update_tick(self):
        if not self.is_running:
            return None
        self.tick_counter += 1
        tick = self.tick_counter
        boundary = tick % max(1, self.coop_manager.action_ticks) == 0
        if self.allocator is None:
            self.allocator = self.allocator_class(self)
        if boundary and not self.is_paused:
            self._heartbeat(tick)
        assignments = {}
        if not self.is_paused:
            idle = [r for r in self.robots.values()
                    if r.state == 'IDLE' and r.alive and r.comm_ok and not r.hung and not r.paused]
            if idle:
                assignments = self._run_algorithm(lambda: self.allocator.run(idle))
        for name, r in self.robots.items():
            if r.paused:
                continue
            r.dispatch_tick = tick
            if not r.alive or not r.comm_ok or self.is_paused:
                continue
            if r.wait_robot:
                r.hardware_busy_timeout -= 1
                if r.hardware_busy_timeout > 0:
                    continue
                # Mất BATCH_DONE (không xảy ra khi còn kết nối): coi như xong lệnh.
                if self.statistics and self.statistics.active:
                    self.statistics.timeout(r)
                r.wait_robot = False
                self._gw()._inflight_path.pop(name, None)
                self._gw()._inflight_turns.pop(name, None)
            if r.state in MOVING:
                r.wait_timer = 0            # nhịp chờ 2 tick sau BATCH_DONE (mode REAL): không dùng
            elif r.wait_timer > 0:
                r.wait_timer -= 1           # đang bốc / trả hàng
                continue
            self._advance(name, r, assignments)
        if boundary and not self.is_paused:
            self._run_algorithm(lambda: self._plan_slot(tick))
        return None

    def _advance(self, name, r, assignments):
        """Máy trạng thái đơn hàng — cùng các bước và mốc thời gian với FleetManager."""
        state = r.state
        if state == 'IDLE':
            job = assignments.get(name)
            if job is None:
                return
            pickup = tuple(job['pickup'])
            r.target_node = pickup
            r.current_job_pickup = pickup
            r.future_delivery_logical_id = job['logical_id']
            self.routes.pop(name, None)
            if (r.x, r.y) == pickup:
                r.state = 'PICKING'             # như FleetManager: đứng sẵn ở trạm -> nhận ngay
                self._notify_order_taken(r)
                r.wait_timer = 0
            else:
                r.state = 'TO_PICKUP'
        elif state == 'TO_PICKUP':
            if (r.x, r.y) == tuple(r.target_node):
                r.state = 'PICKING'
                self._notify_order_taken(r)
                r.wait_timer = _fleet_module.WAIT_TIMER_PICK
                self.routes.pop(name, None)
        elif state == 'PICKING':
            cell = self.allocator.choose_delivery(r)
            if cell is not None:                # None: C4 — mọi ô của địa chỉ đang bận, chờ
                r.target_node = cell
                r.state = 'TO_DELIVERY'
                self.routes.pop(name, None)
        elif state == 'TO_DELIVERY':
            if (r.x, r.y) == tuple(r.target_node):
                r.state = 'DROPPING'
                r.wait_timer = _fleet_module.WAIT_TIMER_DROP
                self.routes.pop(name, None)
                self._commit_rfid(name, r)
        elif state == 'DROPPING':
            if self.statistics and self.statistics.active:
                self.statistics.complete(r, (r.x, r.y))
            pickup = r.current_job_pickup
            r.state = 'IDLE'
            r.target_node = None
            r.future_delivery_logical_id = None
            r.current_job_pickup = None
            self._reassign_pickup_order(pickup)

    def _commit_rfid(self, name, r):
        """Chốt đơn cho lần quét RFID đã ghi nhớ lúc xe còn chạy (như FleetManager)."""
        info = getattr(r, 'scanned_delivery_rfid', None)
        if not info or tuple(info.get("coord", ())) != tuple(r.target_node):
            return
        cell_id = info["cell"]
        self.rfid_cell_count[cell_id] = self.rfid_cell_count.get(cell_id, 0) + 1
        self.rfid_total_delivered += 1
        r.delivered_count += 1
        record = {"robot": name, "uid": info.get("uid", ""), "cell": cell_id, "coord": info["coord"],
                  "name": info["name"], "time": _fleet_module.time.time(),
                  "count": self.rfid_cell_count[cell_id], "is_delivery": True}
        self.rfid_delivery_log.append(record)
        r.last_rfid_event = record
        r.scanned_delivery_rfid = None

    # ------------------------------------------------------------------
    # 1. Nhịp tim + K-step (mục V-B)
    # ------------------------------------------------------------------
    def _send(self, name, message, tick, plan=None):
        """Gửi một gói qua kênh của nền tảng; tới nơi -> phần mềm trên xe ghi nhận."""
        if not self._gw().channel.send_down(name, message):
            return False
        firmware = self.firmware.get(name)
        if firmware is not None:
            firmware.receive(tick, plan)
        return True

    def _heartbeat(self, tick):
        for name, r in self.robots.items():
            if not self._send(name, HEARTBEAT, tick):
                entry = self.lost.get(name)
                if entry is None:
                    self._on_lost(name, r, tick)
                else:
                    entry[2] = None
                    if not r.hung and tick - entry[0] >= self.hung_ticks:
                        self._on_hung(name, r)
            elif name in self.lost:
                entry = self.lost[name]
                if entry[2] is None:
                    entry[2] = tick         # liên lạc lại: chờ một bước cho báo cáo dồn về
                else:
                    self._on_recovered(name, r, tick)

    def _kstep_area(self, name, r):
        """Vùng K bước: ô xe đang ở (+ ô lệnh đang chạy tới) và mọi ô của kế hoạch xe đã
        nhận — lệnh của bước đó + tối đa K bước kế tiếp."""
        cells = {(r.x, r.y)}
        cells.update(tuple(c) for c in self._gw()._inflight_path.get(name) or ())
        plan = self.delivered_plan.get(name)
        if plan is not None:
            x, y, h, actions = plan
            cells.add((x, y))
            for action in actions[:1 + self.coop_manager.k_step]:
                x, y, h = _apply(x, y, h, action)
                cells.add((x, y))
        return cells

    def _kstep_turn_cells(self, name):
        """Các ô mà xe mất kết nối có thể tự quay tại chỗ (theo kế hoạch đã nhận)."""
        cells = set()
        plan = self.delivered_plan.get(name)
        if plan is not None:
            x, y, h, actions = plan
            for action in actions[:1 + self.coop_manager.k_step]:
                if action in ('L', 'R'):
                    cells.add((x, y))
                x, y, h = _apply(x, y, h, action)
        return cells

    def _on_lost(self, name, r, tick):
        area = frozenset(self._kstep_area(name, r))
        self.lost[name] = [tick, area, None]
        r.comm_ok = False
        self.monitor.counts["comm_lost"] += 1
        # "command the robots that are currently located in that area to stop immediately"
        gw = self._gw()
        for other, o in self.robots.items():
            if other == name or other in self.lost:
                continue
            cells = {(o.x, o.y)}
            cells.update(tuple(c) for c in gw._inflight_path.get(other) or ())
            if cells & area:
                if not self.frozen_by.get(other):
                    self._send_stop(other, o, tick, force=True)
                    self.monitor.counts["kstep_frozen"] += 1
                self.frozen_by[other].add(name)
        self._event("COMM_SILENT", name, cells=sorted(area))
        self._log(f">>> [K-STEP] {name} mất kết nối — đóng vùng K bước {sorted(area)}")

    def _on_hung(self, name, r):
        r.hung = True
        r.alive = False
        self.monitor.counts["hung_events"] += 1
        self._unfreeze(name)
        self._event("HUNG", name, cells=sorted(self.lost[name][1]))
        self._log(f">>> [TREO] {name} mất kết nối quá {self.hung_ticks * TICK_MS / 1000:.0f}s — "
                  f"vùng K bước vẫn đóng.")

    def _on_recovered(self, name, r, tick):
        self.lost.pop(name, None)
        if r.hung:
            r.hung = False
            r.alive = True
            self.monitor.counts["rejoins"] += 1
            self._event("REJOIN", name)
        r.comm_ok = True
        self._unfreeze(name)
        self._send_stop(name, r, tick, force=True)   # bỏ phần kế hoạch K bước còn lại trên xe
        self._event("COMM_OK", name, at=[r.x, r.y])
        self._log(f">>> [K-STEP] {name} liên lạc lại tại ({r.x},{r.y},{r.heading}) — mở vùng, lập lại kế hoạch.")

    def _unfreeze(self, name):
        for other in list(self.frozen_by):
            self.frozen_by[other].discard(name)
            if not self.frozen_by[other]:
                del self.frozen_by[other]

    def _send_stop(self, name, r, tick, force=False):
        """Gói không lệnh, kế hoạch rỗng: xe dừng sau lệnh đang chạy, bỏ K bước đang giữ."""
        if not force and not self.buffer_sent.get(name):
            return
        if self._send(name, ('BATCH', [], []), tick, plan=[]):
            self.buffer_sent[name] = []
            self.delivered_plan[name] = (r.x, r.y, r.heading, ['WAIT'])

    def _event(self, kind, robot, **data):
        system = getattr(self._gw(), 'system', None)
        if system is not None:
            system.event(kind, robot, **data)

    def _log(self, message):
        log = getattr(self._gw(), '_log', None)
        if log is not None:
            log(message)

    # ------------------------------------------------------------------
    # 2-4. Một bước điều phối
    # ------------------------------------------------------------------
    def _plannable(self, name, r):
        return (r.state in MOVING and r.alive and r.comm_ok and not r.hung and not r.paused
                and not r.wait_robot and not self.frozen_by.get(name)
                and r.target_node is not None and (r.x, r.y) != tuple(r.target_node))

    def _plan_slot(self, tick):
        planner = self.coop_manager
        sec = planner.sectors
        gw = self._gw()
        robots = self.robots
        positions = {name: (r.x, r.y) for name, r in robots.items()}
        self._observe(tick, positions)
        occupied = set(positions.values())
        inflight = set()
        for name, r in robots.items():
            if r.wait_robot:
                inflight.update(tuple(c) for c in gw._inflight_path.get(name) or ())
        closed = {}
        for name, (_since, area, _contact) in self.lost.items():
            for cell in area:
                closed.setdefault(cell, name)
        self._release_entrances(positions)
        # Số xe trong / sắp vào mỗi vòng giao lộ (kể cả xe đã có quyền vào thẳng vòng).
        self._loop_load = Counter()
        if self.intersection_cap:
            for name, r in robots.items():
                cells = {positions[name]}
                if r.wait_robot:
                    cells.update(tuple(c) for c in gw._inflight_path.get(name) or ())
                for j in {sec.loop_sector[c] for c in cells if c in sec.loop_sector}:
                    self._loop_load[j] += 1
            for cell, owner in self.entrance_owner.items():
                if cell in sec.loop_sector and positions[owner] != cell:
                    self._loop_load[sec.loop_sector[cell]] += 1

        # Bảng đặt chỗ của bước: vùng đóng, xe không lập kế hoạch (vật cản suốt cửa sổ),
        # vị trí k = 0 của mọi xe.
        planner.begin_slot()
        table = planner.slot_table
        for cell, owner in closed.items():
            planner.hold(owner, cell)
        if planner.body_turn_guard:
            # L+: xe mất kết nối có thể tự quay ở các ô trong kế hoạch K bước bất cứ lúc nào.
            for name in self.lost:
                for cell in self._kstep_turn_cells(name):
                    planner.hold_turn(name, cell, 0, planner.window)
        movers = []
        for name, r in robots.items():
            cell = positions[name]
            if self._plannable(name, r):
                table[(cell[0], cell[1], 0)] = name
                if cell in closed:
                    planner.hold(name, cell)    # đứng trong vùng đóng: chỉ được rời đi
                movers.append((name, r))
            elif name not in self.lost:
                planner.hold(name, cell)
                if r.wait_robot:
                    path = gw._inflight_path.get(name) or ()
                    for c in path:
                        planner.hold(name, tuple(c))
                    if not path and planner.body_turn_guard:
                        planner.hold_turn(name, cell)   # L+: lệnh quay bị trễ, đang quay dở

        # Đường sector, đích cục bộ, quyền lối vào.
        crowded = self._crowded()
        jobs = []
        for name, r in movers:
            route = self._ensure_route(name, r, tick, crowded)
            if route is None:
                self.metrics["no_route"] += 1
                planner.hold(name, positions[name])
                continue
            goal, extra = self._local_goal(name, r, route, occupied, inflight, closed)
            jobs.append((name, r, goal, extra))
        for cell, owner in self.entrance_owner.items():
            for k in range(planner.window + 1):
                table.setdefault((cell[0], cell[1], k), owner)

        # Cooperative A* cục bộ theo thứ tự ưu tiên: xe đã có quyền vào sector kế, rồi xe
        # gần đích cục bộ hơn (đi trước trên làn), rồi xe chờ lâu hơn.
        def priority(job):
            name, r, goal, extra = job
            here = (r.x, r.y)
            near = sec.local_distances(sec.sector_of(*here), goal, extra).get(here, 99)
            waited = tick - self.moved_at.get(name, (here, tick))[1]
            return (extra is None, near, -waited, name)

        jobs.sort(key=priority)
        planned = set()
        load = self._loop_load
        for name, r, goal, extra in jobs:
            here = (r.x, r.y)
            s = sec.sector_of(*here)
            region = sec.region(s, extra)
            ring = sec.loop.get(s) if self.intersection_cap else None
            if ring is not None and here not in ring and load[s] >= len(ring) - 1:
                region = region - ring          # luật giao lộ: vòng đã đủ xe, chưa được vào
            planner.set_local_context(region, sec.local_distances(s, goal, extra))
            if here == goal:
                actions, states = [], []        # đứng ở lối ra chờ quyền vào sector kế
            else:
                actions, states = planner.find_path_space_time((r.x, r.y, r.heading), goal, tick, name)
            planner.reserve_path(name, states, 0, (r.x, r.y, r.heading, 0))
            if self.intersection_cap and actions and actions[0] == 'F':
                dest = (states[0][0], states[0][1])
                j = sec.loop_sector.get(dest)
                if j is not None and here not in sec.loop[j] and dest != extra:
                    load[j] += 1
            first = actions[0] if actions else 'WAIT'
            self._send_plan(name, r, first, self._ahead(actions, states), tick)
            planned.add(name)
        # Xe không đi bước này mà còn giữ kế hoạch K bước -> xoá (mất kết nối sau đó thì đứng
        # yên, không chạy theo kế hoạch đã cũ).
        for name, r in robots.items():
            if name not in planned and name not in self.lost:
                self._send_stop(name, r, tick)
        self._publish(tick)

    # ---------------- đường sector (mục IV) ----------------
    def _crowded(self):
        """IV-C: Γ = số sector có M_j > α·C_j; lập lại đường sector khi Γ > β·Ns."""
        planner = self.coop_manager
        sec = planner.sectors
        gamma = sum(1 for j, m in self._counts.items() if m > planner.alpha * sec.capacity[j])
        return gamma > planner.beta * len(sec.cells)

    def _ensure_route(self, name, r, tick, crowded):
        sec = self.coop_manager.sectors
        target = tuple(r.target_node)
        here = (r.x, r.y)
        s = sec.sector_of(*here)
        route = self.routes.get(name)
        if route is not None and route['target'] == target and s in route['sectors']:
            sectors = route['sectors']
            if sectors[0] != s:
                route['sectors'] = sectors[sectors.index(s):]
            entered = s != route['sector']
            route['sector'] = s
            if entered and crowded:
                self.metrics["route_replans"] += 1
            elif here in sec.local_distances(s, self._route_goal(route, s)):
                return route
        route = self._plan_route(here, s, target, tick)
        if route is None:
            self.routes.pop(name, None)
        else:
            self.routes[name] = route
        return route

    def _route_goal(self, route, s):
        """Đích cục bộ của chặng trong sector s: lối ra sang sector kế / ô đích."""
        sec = self.coop_manager.sectors
        sectors = route['sectors']
        if len(sectors) > 1:
            return sec.entries[(s, sectors[1])][0]
        if route['final'] is not None:
            return sec.entries[route['final']][0]
        return route['target']

    def _plan_route(self, here, s, target, tick):
        planner = self.coop_manager
        sec = planner.sectors
        dest, final = sec.approach(target)
        goal = target if final is None else sec.entries[final][0]
        if s == dest and here in sec.local_distances(s, goal):
            sectors = [s]
        else:
            # Xe đứng ở ô nối chỉ ra được một lối; ở sector đích mà không tới được đích cục bộ
            # thì phải ra ngoài rồi vào lại.
            hops = [j for j in sec.out_edges[s] if here in sec.local_distances(s, sec.entries[(s, j)][0])]
            first_hops = hops if (s == dest or len(hops) < len(sec.out_edges[s])) else None
            sectors = planner.sector_path(s, dest, self._prediction(tick), first_hops)
            if sectors is None:
                return None
        self.metrics["route_plans"] += 1
        return dict(target=target, sectors=sectors, final=final, sector=s,
                    road=self._road(here, sectors, final, target), ri=0)

    def _road(self, here, sectors, final, target):
        """Đường mức ô dự kiến (IV-B): ghép đường ngắn nhất giữa các sector liên tiếp."""
        sec = self.coop_manager.sectors
        road, current = [here], here
        for a, b in zip(sectors, sectors[1:]):
            exit_cell, entrance = sec.entries[(a, b)]
            piece = sec.local_path(a, current, exit_cell)
            if piece is None:
                return road
            road.extend(piece[1:])
            road.append(entrance)
            current = entrance
        last = sectors[-1]
        if final is not None:
            exit_cell, entrance = sec.entries[final]
            piece = sec.local_path(last, current, exit_cell)
            if piece is not None:
                road.extend(piece[1:])
                road.append(entrance)
        else:
            piece = sec.local_path(last, current, target)
            if piece is not None:
                road.extend(piece[1:])
        return road

    def _prediction(self, tick):
        """Dự báo (1)-(4) — một lần mỗi bước, chỉ khi có xe cần lập đường sector. Xe có
        nhiệm vụ: phần còn lại của đường mức ô dự kiến; xe đang bốc/trả: đứng tại chỗ.
        Xe rảnh không tính (mục IV-A)."""
        trajectories = {}
        for name, r in self.robots.items():
            if r.state == 'IDLE':
                continue
            here = (r.x, r.y)
            route = self.routes.get(name)
            trajectories[name] = self._road_suffix(route, here) if route is not None else [here]
        return self.coop_manager.predict_traffic_flow(trajectories, slot=tick)

    def _road_suffix(self, route, here):
        road, start = route['road'], route['ri']
        for i in range(start, min(len(road), start + 16)):
            if road[i] == here:
                route['ri'] = i
                return road[i:i + self.coop_manager.H]
        route['road'] = self._road(here, route['sectors'], route['final'], route['target'])
        route['ri'] = 0
        return route['road'][:self.coop_manager.H]

    # ---------------- hệ đặt chỗ lối vào (mục V-A) ----------------
    def _next_entrance(self, name):
        route = self.routes.get(name)
        if route is None:
            return None
        sec = self.coop_manager.sectors
        r = self.robots[name]
        s = sec.sector_of(r.x, r.y)
        sectors = route['sectors']
        if s not in sectors:
            return None
        i = sectors.index(s)
        if i + 1 < len(sectors):
            return sec.entries[(s, sectors[i + 1])][1]
        if route['final'] is not None and route['final'][0] == s:
            return sec.entries[route['final']][1]
        return None

    def _release_entrances(self, positions):
        """Nhả lối vào khi xe giữ quyền đã vào sector kế và rời khỏi ô lối vào."""
        sec = self.coop_manager.sectors
        for cell, owner in list(self.entrance_owner.items()):
            r = self.robots.get(owner)
            if r is None:
                del self.entrance_owner[cell]
                continue
            here = positions[owner]
            if here == cell or owner in self.lost or r.wait_robot:
                continue
            exit_cell = sec.entries[sec.entrance_edge[cell]][0]
            if here == exit_cell and self._next_entrance(owner) == cell:
                continue
            del self.entrance_owner[cell]

    def _grant(self, name, entrance, occupied, inflight, closed):
        owner = self.entrance_owner.get(entrance)
        if owner == name:
            return True
        if owner is not None or entrance in occupied or entrance in inflight or entrance in closed:
            return False
        ring = self.coop_manager.sectors.loop_sector.get(entrance) if self.intersection_cap else None
        if ring is not None:
            if self._loop_load[ring] >= len(self.coop_manager.sectors.loop[ring]) - 1:
                return False                    # luật giao lộ: lối vào nằm trên vòng đã đủ xe
            self._loop_load[ring] += 1
        self.entrance_owner[entrance] = name
        self.metrics["entrance_grants"] += 1
        return True

    def _local_goal(self, name, r, route, occupied, inflight, closed):
        """(đích cục bộ, ô lối vào được phép đi thêm). Xe tới lối ra xin quyền vào sector kế:
        được cấp -> đích là ô lối vào; chưa được -> đứng ở lối ra."""
        sec = self.coop_manager.sectors
        here = (r.x, r.y)
        s = sec.sector_of(*here)
        sectors = route['sectors']
        if len(sectors) > 1:
            edge = (s, sectors[1])
        elif route['final'] is not None:
            edge = route['final']
        else:
            return route['target'], None
        exit_cell, entrance = sec.entries[edge]
        if here == exit_cell:
            if self._grant(name, entrance, occupied, inflight, closed):
                return entrance, entrance
            self.metrics["entrance_waits"] += 1
        return exit_cell, None

    # ---------------- gửi lệnh từng bước + K bước kế tiếp ----------------
    def _ahead(self, actions, states):
        """K bước sau bước đầu của kế hoạch (mục V-B), dừng ở lối ra của sector."""
        if len(actions) <= 1:
            return []
        sec = self.coop_manager.sectors
        s = sec.sector_of(states[0][0], states[0][1])
        ahead = []
        for action, (x, y, _h, _k) in zip(actions[1:], states[1:]):
            if len(ahead) >= self.coop_manager.k_step or sec.sector_of(x, y) != s:
                break
            ahead.append(action)
        while ahead and ahead[-1] == 'WAIT':
            ahead.pop()
        return ahead

    def _send_plan(self, name, r, first, ahead, tick):
        gw = self._gw()
        commands = [first] if first in ('F', 'L', 'R') else []
        if not commands and not ahead and not self.buffer_sent.get(name):
            self.delivered_plan[name] = (r.x, r.y, r.heading, ['WAIT'])
            return
        if not self._send(name, ('BATCH', commands, list(ahead)), tick, plan=ahead):
            return
        self.delivered_plan[name] = (r.x, r.y, r.heading, [first] + list(ahead))
        self.buffer_sent[name] = list(ahead)
        if commands:
            gw.counts["batches"] += 1
            gw._log(f">>> SENT BATCH: {name} {first} + {''.join(a[0] for a in ahead)}")
            r.wait_robot = True
            r.hardware_busy_timeout = 20 + 200
            gw._inflight_path[name] = _project_cells(r.x, r.y, r.heading, commands)
            gw._inflight_turns[name] = _turn_cells(r.x, r.y, r.heading, commands)

    # ---------------- số liệu ----------------
    def _observe(self, tick, positions):
        sec = self.coop_manager.sectors
        for name, cell in positions.items():
            last = self.moved_at.get(name)
            if last is None or last[0] != cell:
                self.moved_at[name] = (cell, tick)
            elif self.robots[name].state in MOVING:
                self.max_stall_ticks = max(self.max_stall_ticks, tick - last[1])
        self._counts = counts = Counter(sec.sector_of(x, y) for x, y in positions.values())
        heats = [m / max(1.0, sec.capacity[j] - m) for j, m in counts.items()]
        self._heat[0] += sum(heats) / len(sec.cells)
        self._heat[1] += sum(heats) / len(heats) if heats else 0.0
        self._heat[2] += 1

    def _publish(self, tick):
        planner = self.coop_manager
        steps = self._heat[2]
        stalled = sum(1 for name, r in self.robots.items()
                      if r.state in MOVING and tick - self.moved_at.get(name, (None, tick))[1] >= STALL_REPORT_TICKS)
        self.monitor.counts.update(
            kstep_moves=sum(f.moves for f in self.firmware.values()),
            kstep_sensor_stops=sum(f.sensor_stops for f in self.firmware.values()),
            liu_route_plans=self.metrics["route_plans"], liu_route_replans=self.metrics["route_replans"],
            liu_predictions=planner.stats["prediction"], liu_sector_searches=planner.stats["sector_path"],
            liu_local_searches=planner.stats["local_search"], liu_no_route=self.metrics["no_route"],
            entrance_grants=self.metrics["entrance_grants"], entrance_waits=self.metrics["entrance_waits"],
            ave_ave_heat=self._heat[0] / steps if steps else 0.0,
            ave_heat_occupied=self._heat[1] / steps if steps else 0.0,
            max_stall_s=self.max_stall_ticks * TICK_MS / 1000.0, stalled_60s=stalled,
            lost_now=len(self.lost))
