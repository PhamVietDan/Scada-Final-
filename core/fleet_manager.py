# ============================================================
# Fleet Manager | Bộ não trung tâm điều phối
# Hợp nhất: base = Simulation (allocator pluggable, batch PSO dispatch,
# pickup_orders tập trung, deterministic spawn, cơ chế phá deadlock nâng cao)
# + ghép hardware_mode & xử lý RFID (Hardware)
# ============================================================
import random
import heapq
import time
from collections import Counter
from collections.abc import Set

import config.settings as settings
from config.settings import (
    WAIT_TIMER_PICK, WAIT_TIMER_DROP, TEST_DURATION,
    BENCHMARK_TICKS_LIMIT,
    FRONT_LOOKAHEAD_CELLS, RESERVATION_KEEP_ACTIONS,
    CA_MAX_ALT_TARGETS,
)
from core.robot_state import RobotState
from algorithms.pso_allocator import PSO_TaskAllocator


class _RestCellsView(Set):
    """Tập ô robot ĐỨNG chiếm, trừ đúng 1 robot, KHÔNG sao chép ô của cả đội.

    Chỉ dùng khi bật index_rest_cells (mô phỏng quy mô lớn). _occupied_rest_cells
    bản thường dựng lại một set O(n) cho MỖI robot MỖI tick → O(n²)/tick; với hàng
    trăm xe đó là phần tốn nhất của update_tick. View này trả lời `in` bằng bộ
    đếm dựng 1 lần/tick, nên kết quả `in` y hệt set dựng lại (port từ HETHONG)."""

    def __init__(self, counts, excluded):
        self._counts = counts
        self._excluded = excluded

    def __contains__(self, cell):
        count = self._counts.get(cell, 0)
        if cell == self._excluded:
            count -= 1
        return count > 0

    def __iter__(self):
        for cell, count in self._counts.items():
            if count - (cell == self._excluded) > 0:
                yield cell

    def __len__(self):
        return sum(1 for _ in self)


class FleetManager:
    """Bộ não trung tâm: quản lý trạng thái robot + state machine điều phối.

    Dùng chung cho cả 2 chế độ REAL (hardware_mode=True, điều khiển robot thật
    qua SerialGateway) và SIMULATION (hardware_mode=False, tự thực thi lệnh nội
    bộ qua SimulationProxy). Việc chọn chế độ nào do main.py quyết định lúc khởi
    động, dựa trên config/run_mode.json.
    """

    def __init__(self, grid_n, traffic_mgr, coop_planner, robot_proxy, sub=10,
                 algorithm_mode="ca_pso", allocator_class=PSO_TaskAllocator):
        self.grid_n = grid_n
        self.traffic_mgr = traffic_mgr
        self.coop_manager = coop_planner
        self.proxy = robot_proxy
        self.SUB = sub
        self.robots = {}
        self.tick_counter = 0
        self.is_running = False
        # TẠM DỪNG: khác với is_running=False (dừng hẳn). Khi is_paused=True, robot
        # CHẠY NỐT path_queue đang có (pump lo) rồi đứng, server KHÔNG phân nhiệm/
        # KHÔNG lập kế hoạch mới. Giờ chạy được đóng băng (dashboard lo). Nhấn tiếp
        # tục → is_paused=False, mọi thứ chạy lại.
        self.is_paused = False
        self.is_benchmark_mode = False
        self.start_time = None
        self.TEST_DURATION = TEST_DURATION
        self.algorithm_mode = algorithm_mode
        self.allocator_class = allocator_class  # None → fallback greedy per-robot

        # === HARDWARE MODE ===
        # Khi True: KHÔNG pop/execute commands từ path_queue trực tiếp; pump_queues
        # (SerialGateway) gửi TOÀN BỘ batch, vị trí chỉ update từ STEP feedback.
        self.hardware_mode = False

        # === RFID DELIVERY TRACKING (dùng khi hardware_mode=True) ===
        self.rfid_delivery_log = []       # Lịch sử: [{robot, uid, cell, time}, ...]
        self.rfid_cell_count = {}         # cell_id → số lần giao
        self.rfid_total_delivered = 0     # Tổng hàng xác nhận qua RFID
        self._rfid_last_scan = {}

        # === MÓC CHO MÔ PHỎNG QUY MÔ LỚN (simlab) — mặc định TẮT ===
        # statistics: bộ đo 15 chỉ số (simlab.statistics.SessionStatistics) tự gắn
        #   vào đây. None → mọi lời gọi móc bên dưới bị bỏ qua, hành vi y hệt cũ.
        # scenario: bộ đo đọc thuộc tính này; hệ hiện chưa có kịch bản → luôn None.
        # index_rest_cells: tối ưu _occupied_rest_cells cho hàng trăm xe; cho
        #   KẾT QUẢ y hệt (xem _RestCellsView). Mode REAL/Ảo không bật.
        self.statistics = None
        self.scenario = None
        self.order_queue = None
        self.index_rest_cells = False

        # === XE TREO = VẬT CẢN TĨNH (core/comm_watchdog.py) ===
        # {tên xe treo: frozenset ô} — CA* không vạch đường vào các ô này
        # (_occupied_rest_cells). Rỗng -> hành vi y hệt cũ.
        self.static_obstacles = {}

        # Pin và sạc (core/battery.py) — chỉ HMI mô phỏng gắn vào; None -> như không có pin.
        self.energy = None
        # Lỗi trạm (core/station_faults.py) — chỉ phiên mô phỏng gắn vào; None -> trạm luôn tốt.
        self.station_faults = None

        # Hệ thống đơn hàng tập trung: mỗi pickup có 1 logical_id (địa chỉ giao)
        # hiện tại. Tất cả allocator đọc từ đây thay vì tự tính lấy.
        self._init_pickup_orders()

    def _station_down(self, cell):
        return self.station_faults is not None and cell in self.station_faults.down

    def _init_pickup_orders(self):
        _lids = [k for k, v in settings.CONFIG_DELIVERY_LOCATIONS.items() if len(v) > 0]
        if not _lids:
            _lids = list(range(1, 13))
        self.pickup_orders = {node: random.choice(_lids) for node in settings.PICKUP_NODES}

    # ============================================================
    # XỬ LÝ RFID — Nhận diện thẻ + xác nhận giao hàng
    # ============================================================
    def handle_rfid_scan(self, robot_name, uid):
        """Xử lý khi robot quét được thẻ RFID."""
        info = settings.RFID_DELIVERY_MAP.get(uid)
        if not info:
            return None

        # === RFID DEDUPLICATION === Không đếm trùng cùng UID+robot trong 2 giây
        now = time.time()
        dedup_key = f"{robot_name}:{uid}"
        if dedup_key in self._rfid_last_scan:
            if now - self._rfid_last_scan[dedup_key] < 2.0:
                return None  # Skip duplicate scan
        self._rfid_last_scan[dedup_key] = now

        cell_id = info["cell"]
        coord = info["coord"]
        cell_name = info["name"]
        is_delivery = False

        if robot_name in self.robots:
            r = self.robots[robot_name]
            # CHỈ tính là giao hàng khi robot đang đi giao VÀ thẻ đúng ô đích đã plan
            if r.state in ["TO_DELIVERY", "DROPPING"] and r.target_node == coord:
                is_delivery = True
                info_with_uid = dict(info)
                info_with_uid["uid"] = uid
                r.scanned_delivery_rfid = info_with_uid

                # Ở mode REAL, nếu robot còn đang chạy nốt batch (wait_robot) thì
                # CHƯA chốt đơn — chỉ ghi nhớ lần quét. Nhánh TO_DELIVERY trong
                # update_tick sẽ chốt khi robot báo BATCH_DONE (tức đã dừng hẳn),
                # để thời gian trả hàng bắt đầu đúng lúc robot đứng yên.
                # Ô trả đang lỗi cũng vậy: chốt khi ô phục hồi.
                if not (self.hardware_mode and getattr(r, 'wait_robot', False)) and not self._station_down(coord):
                    self.rfid_cell_count[cell_id] = self.rfid_cell_count.get(cell_id, 0) + 1
                    self.rfid_total_delivered += 1
                    r.delivered_count += 1

                    pickup = r.current_job_pickup
                    r.state = "DROPPING"
                    r.wait_timer = WAIT_TIMER_DROP   # bắt đầu đếm giờ trả hàng
                    r.target_node = None
                    r.future_delivery_logical_id = None
                    r.current_job_pickup = None
                    self._reassign_pickup_order(pickup)
                    r.scanned_delivery_rfid = None

        record = {
            "robot": robot_name,
            "uid": uid,
            "cell": cell_id,
            "coord": coord,
            "name": cell_name,
            "time": time.time(),
            "count": self.rfid_cell_count.get(cell_id, 0),
            "is_delivery": is_delivery,
        }

        if robot_name in self.robots:
            r = self.robots[robot_name]
            r.last_rfid_event = record
            if is_delivery and not (self.hardware_mode and getattr(r, 'wait_robot', False)) and not self._station_down(coord):
                self.rfid_delivery_log.append(record)

        return record

    # ============================================================
    # Re-assign đơn hàng cho 1 pickup vừa phục vụ xong.
    # Địa chỉ giao (1-12) chọn NGẪU NHIÊN — mô phỏng dòng đơn ngẫu nhiên.
    # (Việc chọn Ô cụ thể trong địa chỉ vẫn do resolve_best_delivery_node lo,
    # theo "gần nhất" — KHÔNG đổi.) Chỉ là bookkeeping đơn hàng, không ảnh
    # hưởng an toàn vận hành.
    # ============================================================
    def _reassign_pickup_order(self, pickup):
        if self.order_queue is not None:
            self.order_queue.publish()
            return
        if not pickup or pickup not in settings.PICKUP_NODES:
            return
        _lids = [k for k, v in settings.CONFIG_DELIVERY_LOCATIONS.items() if len(v) > 0]
        if not _lids:
            _lids = list(range(1, 13))
        self.pickup_orders[pickup] = random.choice(_lids)
        if self.statistics and self.statistics.active:
            self.statistics.offer_order(pickup)

    def _notify_order_taken(self, robot):
        """Móc thống kê: robot vừa nhận hàng tại trạm (chuyển sang PICKING)."""
        if self.statistics and self.statistics.active:
            self.statistics.order_taken(robot)

    def _run_algorithm(self, operation):
        """Chạy 1 lời gọi phân nhiệm; nếu đang đo thì tính giờ (chỉ thuật toán)."""
        if self.statistics and self.statistics.active:
            return self.statistics.timed_algorithm(operation)
        return operation()

    def _greedy_assignment(self, robot, name):
        """Phân nhiệm tham lam dự phòng — tách nguyên văn từ update_tick để đo giờ."""
        best_cost, best_scenario = float('inf'), None
        for p in settings.PICKUP_NODES:
            if self.order_queue is not None and not self.order_queue.available(p):
                continue
            occupied = False
            for rn, rb in self.robots.items():
                if rn == name: continue
                if rb.target_node == p and rb.state in ["TO_PICKUP", "PICKING"]:
                    occupied = True; break
            if occupied: continue
            lid = self.pickup_orders.get(p, 1)
            if self.energy is not None and not self.energy.can_serve(robot, p, lid):
                continue
            cost = self.coop_manager.get_heuristic((robot.x, robot.y, robot.heading), p)
            if cost < best_cost:
                best_cost = cost
                best_scenario = {'pickup': p, 'logical_id': lid}
        return best_scenario

    # ============================================================
    # SETUP ROBOTS
    # ============================================================
    def setup_robots(self, count):
        self.robots.clear()
        if self.energy is not None:
            self.energy.reset()
        self.tick_counter = 0
        self.coop_manager.reservations.clear()
        self.coop_manager.cell_seq.clear()   # ADG: xóa thứ tự-ô kế hoạch cũ

        # Nếu có START_POSES từ cấu hình map tùy chỉnh
        if getattr(settings, 'START_POSES', None):
            start_poses = settings.START_POSES
            robot_names = list(start_poses.keys())[:count]
            for i, name in enumerate(robot_names):
                pose = start_poses[name]
                sx, sy, heading = pose[0], pose[1], pose[2]
                color = "#1D86FE"
                r = RobotState(name, color, sub=self.SUB)
                r.x, r.y, r.heading = sx, sy, heading
                r.visual_heading = heading
                r.alive = True
                r.sync_sub_from_grid()
                self.coop_manager.reservations[(sx, sy, 0)] = name
                self.robots[name] = r
            return

        valid_spawns = []
        for x in range(self.grid_n):
            for y in range(self.grid_n):
                if (x, y) not in settings.REMOVE_NODES | settings.CHARGING_NODES | settings.WAITING_NODES:
                    if x not in settings.SKIP_COLS or y not in settings.SKIP_ROWS:
                        valid_spawns.append((x, y))
        starts = []
        if self.energy is not None:
            starts = self.energy.start_cells()          # vùng đệm là chỗ xuất phát
            valid_spawns = [c for c in valid_spawns if c not in self.energy.trapped_cells()]
        random.shuffle(valid_spawns)
        valid_spawns += reversed(starts)
        for i in range(count):
            if not valid_spawns: break
            sx, sy = valid_spawns.pop()
            name = f"ESP{i+1:02d}"
            color = "#1D86FE"
            heading = 'N'
            if sx in self.traffic_mgr.COLS_UP: heading = 'N'
            elif sx in self.traffic_mgr.COLS_DOWN: heading = 'S'
            elif sy in self.traffic_mgr.ROWS_RIGHT: heading = 'E'
            elif sy in self.traffic_mgr.ROWS_LEFT: heading = 'W'
            r = RobotState(name, color, sub=self.SUB)
            r.x, r.y, r.heading = sx, sy, heading
            r.visual_heading = heading
            r.alive = True  # Simulation: robot coi như online ngay khi spawn
            r.sync_sub_from_grid()
            self.coop_manager.reservations[(sx, sy, 0)] = name
            self.robots[name] = r

    def setup_robots_deterministic(self, count):
        """Spawn robot tại vị trí cố định gần pickup nodes.
        Cùng N → cùng vị trí mọi lần chạy, bất kể thuật toán (dùng cho benchmark)."""
        self.robots.clear()
        if self.energy is not None:
            self.energy.reset()
        self.tick_counter = 0
        self.coop_manager.reservations.clear()
        self.coop_manager.cell_seq.clear()   # ADG: xóa thứ tự-ô kế hoạch cũ

        spawn_pool = self._build_deterministic_spawn_pool()

        for i in range(min(count, len(spawn_pool))):
            sx, sy = spawn_pool[i]
            name = f"ESP{i+1:02d}"
            color = "#1D86FE"
            heading = 'N'
            if sx in self.traffic_mgr.COLS_UP: heading = 'N'
            elif sx in self.traffic_mgr.COLS_DOWN: heading = 'S'
            elif sy in self.traffic_mgr.ROWS_RIGHT: heading = 'E'
            elif sy in self.traffic_mgr.ROWS_LEFT: heading = 'W'
            r = RobotState(name, color, sub=self.SUB)
            r.x, r.y, r.heading = sx, sy, heading
            r.visual_heading = heading
            r.alive = True
            r.sync_sub_from_grid()
            self.coop_manager.reservations[(sx, sy, 0)] = name
            self.robots[name] = r

    def _nearest_alt_targets(self, r, candidates, exclude):
        alts = [c for c in candidates if c != exclude]
        alts.sort(key=lambda c: abs(c[0] - r.x) + abs(c[1] - r.y))
        return alts[:max(1, CA_MAX_ALT_TARGETS)]

    def _build_deterministic_spawn_pool(self):
        valid_cells = set()
        for x in range(self.grid_n):
            for y in range(self.grid_n):
                if (x, y) not in settings.REMOVE_NODES:
                    if x not in settings.SKIP_COLS or y not in settings.SKIP_ROWS:
                        valid_cells.add((x, y))

        delivery_set = set(settings.DELIVERY_NODES)
        valid_cells -= delivery_set

        def min_dist_to_pickup(pos):
            return min(abs(pos[0] - p[0]) + abs(pos[1] - p[1]) for p in settings.PICKUP_NODES)

        sorted_cells = sorted(valid_cells, key=lambda pos: (min_dist_to_pickup(pos), pos[0], pos[1]))

        groups = {p: [] for p in settings.PICKUP_NODES}
        assigned = set()
        for cell in sorted_cells:
            if cell in settings.PICKUP_NODES:
                continue
            nearest_pickup = min(settings.PICKUP_NODES,
                                  key=lambda p: (abs(cell[0]-p[0]) + abs(cell[1]-p[1]), p[0], p[1]))
            groups[nearest_pickup].append(cell)

        spawn_pool = []
        pickup_list = sorted(settings.PICKUP_NODES)
        max_group_size = max(len(g) for g in groups.values()) if groups else 0
        for idx in range(max_group_size):
            for p in pickup_list:
                if idx < len(groups[p]):
                    cell = groups[p][idx]
                    if cell not in assigned:
                        spawn_pool.append(cell)
                        assigned.add(cell)

        return spawn_pool

    # ============================================================
    # UTILITY
    # ============================================================
    def get_path_cost(self, start_pose, target_xy):
        return self.coop_manager.get_heuristic(start_pose, target_xy)

    def resolve_best_delivery_node(self, logical_id, robot_instance):
        candidates = settings.CONFIG_DELIVERY_LOCATIONS.get(logical_id, [])
        if not candidates: return None
        candidates = [c for c in candidates if not self._station_down(c)] or candidates
        occupied_targets = set()
        for name, r in self.robots.items():
            if name == robot_instance.name: continue
            if self.hardware_mode and not getattr(r, 'alive', True): continue
            occupied_targets.add((r.x, r.y))
            if r.target_node:
                occupied_targets.add(r.target_node)
        available = [pos for pos in candidates if pos not in occupied_targets]
        if not available: available = candidates
        best_node = None
        min_cost = float('inf')
        start_pose = (robot_instance.x, robot_instance.y, robot_instance.heading)
        for pos in available:
            cost = self.coop_manager.get_heuristic(start_pose, pos)
            if cost < min_cost:
                min_cost = cost
                best_node = pos
        return best_node if best_node else candidates[0]

    def _estimate_blocking_time(self, x, y, heading, robot_name):
        DIR = {'N': (0, 1), 'E': (1, 0), 'S': (0, -1), 'W': (-1, 0)}
        dx, dy = DIR.get(heading, (0, 0))
        front_x, front_y = x + dx, y + dy
        for name, r in self.robots.items():
            if name == robot_name: continue
            # Bỏ qua robot chưa online trong hardware mode
            if self.hardware_mode and not getattr(r, 'alive', True): continue
            if (r.x, r.y) == (front_x, front_y):
                if r.state in ["PICKING", "DROPPING"]:
                    return r.wait_timer + 2
                elif r.path_queue:
                    return min(len(r.path_queue), 5)
                else:
                    return 3
        for t_offset in range(1, 10):
            key = (front_x, front_y, self.tick_counter + t_offset)
            if key not in self.coop_manager.reservations:
                return t_offset
        return 5

    def _has_free_neighbor(self, cx, cy, check_time):
        moves = [(0, 1), (0, -1), (1, 0), (-1, 0)]
        for dx, dy in moves:
            nx, ny = cx + dx, cy + dy
            allowed, _ = self.traffic_mgr.is_valid_move((cx, cy), (nx, ny))
            if allowed:
                if (nx, ny, check_time) not in self.coop_manager.reservations:
                    return True
        return False

    def _is_adjacent_blocked_by_working(self, r, robot_name):
        """Kiểm tra: đích đến CÓ ngay sát bên VÀ đang bị robot PICKING/DROPPING chắn.
        Nếu True → ĐỨNG YÊN CHỜ — KHÔNG replan, KHÔNG xoay.
        Returns: int - Số tick cần chờ (0 nếu không bị chắn)
        """
        if not r.target_node:
            return 0
        tx, ty = r.target_node
        if abs(r.x - tx) + abs(r.y - ty) > 2:
            return 0
        for other_name, other_r in self.robots.items():
            if other_name == robot_name:
                continue
            # Bỏ qua robot chưa online trong hardware mode
            if self.hardware_mode and not getattr(other_r, 'alive', True):
                continue
            if (other_r.x, other_r.y) == (tx, ty) and other_r.state in ["PICKING", "DROPPING"]:
                return other_r.wait_timer + 2
        return 0

    def _is_front_blocked(self, r, robot_name):
        """Kiểm tra tối đa FRONT_LOOKAHEAD_CELLS ô phía trước (theo hướng đang
        quay) có robot nào đang đứng không. Nếu có → nên chờ thay vì xoay/reroute
        (robot thật đi chậm). Chỉ xét ô xa hơn khi đường tới nó THÔNG (không tường
        / không cấm chiều) — tránh "nhìn xuyên tường".
        Returns: int - Số tick nên chờ (0 nếu các ô trước đều trống)
        """
        DIR = {'N': (0, 1), 'E': (1, 0), 'S': (0, -1), 'W': (-1, 0)}
        dx, dy = DIR.get(r.heading, (0, 0))
        if (dx, dy) == (0, 0):
            return 0
        cx, cy = r.x, r.y
        for _ in range(max(1, FRONT_LOOKAHEAD_CELLS)):
            nx, ny = cx + dx, cy + dy
            # Chỉ nhìn tiếp nếu bước từ ô hiện tại sang ô kế là hợp lệ (không tường)
            allowed, _traffic = self.traffic_mgr.is_valid_move((cx, cy), (nx, ny))
            if not allowed:
                break
            for other_name, other_r in self.robots.items():
                if other_name == robot_name:
                    continue
                # Bỏ qua robot chưa online trong hardware mode (tránh đứng chờ robot ma)
                if self.hardware_mode and not getattr(other_r, 'alive', True):
                    continue
                if (other_r.x, other_r.y) == (nx, ny):
                    if other_r.state in ["PICKING", "DROPPING"]:
                        return other_r.wait_timer + 3
                    elif other_r.path_queue:
                        return min(len(other_r.path_queue) + 1, 8)
                    else:
                        return 3
            cx, cy = nx, ny  # bước sang ô kế để quét tiếp
        return 0

    def _attempt_escape(self, r, robot_name):
        moves = [(0, 1), (0, -1), (1, 0), (-1, 0)]
        random.shuffle(moves)
        for dx, dy in moves:
            nx, ny = r.x + dx, r.y + dy
            allowed, _ = self.traffic_mgr.is_valid_move((r.x, r.y), (nx, ny))
            if allowed and not (self.energy is not None and (nx, ny) in settings.CHARGING_NODES | settings.WAITING_NODES):
                physical_free = True
                for o_name, o_r in self.robots.items():
                    if o_name != robot_name:
                        # Bỏ qua robot chưa online trong hardware mode
                        if self.hardware_mode and not getattr(o_r, 'alive', True):
                            continue
                        if (o_r.x, o_r.y) == (nx, ny):
                            physical_free = False
                            break
                        if o_r.path_queue and o_r.path_queue[0] == 'F':
                            DIR = {'N': (0, 1), 'E': (1, 0), 'S': (0, -1), 'W': (-1, 0)}
                            odx, ody = DIR.get(o_r.heading, (0, 0))
                            if (o_r.x + odx, o_r.y + ody) == (nx, ny):
                                physical_free = False
                                break

                if not physical_free:
                    continue

                if dx == 0 and dy == 1: head = 'N'
                elif dx == 0 and dy == -1: head = 'S'
                elif dx == 1 and dy == 0: head = 'E'
                else: head = 'W'

                cmds = []
                if r.heading != head:
                    if (r.heading == 'N' and head == 'S') or \
                       (r.heading == 'S' and head == 'N') or \
                       (r.heading == 'E' and head == 'W') or \
                       (r.heading == 'W' and head == 'E'):
                        cmds = ['L', 'L']
                    elif (r.heading == 'N' and head == 'W') or \
                         (r.heading == 'W' and head == 'S') or \
                         (r.heading == 'S' and head == 'E') or \
                         (r.heading == 'E' and head == 'N'):
                        cmds = ['L']
                    else:
                        cmds = ['R']
                cmds.append('F')

                duration = len(cmds)
                safe = True
                for t_offset in range(1, duration + 2):
                    if (nx, ny, self.tick_counter + t_offset) in self.coop_manager.reservations:
                        res = self.coop_manager.reservations[(nx, ny, self.tick_counter + t_offset)]
                        if res != robot_name:
                            safe = False
                            break
                if not safe:
                    continue

                r.path_queue = cmds
                self.coop_manager.clear_reservation(robot_name, self.tick_counter, (r.x, r.y))

                t = self.tick_counter
                self.coop_manager.reservations[(r.x, r.y, t)] = robot_name
                t += 1
                for _ in range(len(cmds) - 1):
                    self.coop_manager.reservations[(r.x, r.y, t)] = robot_name
                    t += 1
                self.coop_manager.reservations[(nx, ny, t)] = robot_name
                self.coop_manager.reservations[(nx, ny, t + 1)] = robot_name
                self.coop_manager.reservations[(nx, ny, t + 2)] = robot_name

                r.stuck_counter = 0
                return True
        return False

    def _occupied_rest_cells(self, exclude_name):
        """Ô đang bị robot khác ĐỨNG CHIẾM (chưa báo rời) — chặn CA* vạch đường
        xuyên qua. Chỉ tính robot ĐỨNG YÊN (không đang chạy batch: wait_robot=False)
        để KHÔNG phá việc bám đuôi robot đang di chuyển (đã do reservation theo tick
        lo). Nhờ vậy 'không giải phóng ô hiện tại cho tới khi robot báo đã rời' —
        ô chỉ hết chặn khi vị trí xác nhận (STEP) của chủ đổi sang ô khác.
        Chỉ áp ở hardware_mode; simulation trả rỗng (giữ nguyên hành vi)."""
        if not self.hardware_mode:
            return set()
        if getattr(self, '_indexed_rest_positions', None) is not None:
            view = _RestCellsView(self._indexed_rest_counts,
                                  self._indexed_rest_positions.get(exclude_name))
            if self.static_obstacles:
                return set(view) | self.obstacle_cells(exclude_name)
            return view
        cells = self.obstacle_cells(exclude_name) if self.static_obstacles else set()
        for on, o in self.robots.items():
            if on == exclude_name:
                continue
            if not getattr(o, 'alive', True):
                continue
            if getattr(o, 'wait_robot', False):   # đang chạy batch → reservation lo
                continue
            cells.add((o.x, o.y))
        return cells

    # ============================================================
    # XE TREO — vật cản tĩnh (do core/comm_watchdog.py đặt / gỡ)
    # ============================================================
    def set_obstacle(self, name, cells):
        self.static_obstacles[name] = frozenset(cells)

    def clear_obstacle(self, name):
        self.static_obstacles.pop(name, None)

    def obstacle_cells(self, exclude_name=None):
        cells = set()
        for owner, owned in self.static_obstacles.items():
            if owner != exclude_name:
                cells.update(owned)
        return cells

    @staticmethod
    def _comm_blocked(r):
        """Xe TREO hoặc đang MẤT LIÊN LẠC: không lập kế hoạch / không hết giờ chờ —
        lệnh gửi lúc này tới xe muộn và chạy theo lịch đã cũ."""
        return getattr(r, 'hung', False) or not getattr(r, 'comm_ok', True)

    # ============================================================
    # UPDATE TICK — Logic trung tâm điều phối
    # ============================================================
    def update_tick(self):
        if not self.is_running:
            return None

        self.tick_counter += 1

        # Benchmark: dừng theo SỐ TICK (không phải wall-clock) để so sánh công bằng
        # giữa các thuật toán/tốc độ chạy khác nhau (đúng cách hiệu chuẩn báo cáo mục 4.2.1)
        if self.is_benchmark_mode:
            if self.tick_counter >= BENCHMARK_TICKS_LIMIT:
                self.is_running = False
                total_delivered = sum(r.delivered_count for r in self.robots.values())
                elapsed = time.time() - self.start_time
                return {'event': 'benchmark_done', 'total_delivered': total_delivered,
                        'total': total_delivered, 'elapsed': elapsed}

        # Chỉ mục ô robot đứng chiếm, dựng 1 lần/tick (xem _RestCellsView). Trong
        # update_tick vị trí robot không đổi và wait_robot chỉ đổi ở nhánh timeout
        # (đã cập nhật chỉ mục tại đó), nên chỉ mục luôn khớp bản dựng lại.
        if self.hardware_mode and self.index_rest_cells:
            self._indexed_rest_positions = {
                n: (rr.x, rr.y) for n, rr in self.robots.items()
                if getattr(rr, 'alive', True) and not getattr(rr, 'wait_robot', False)}
            self._indexed_rest_counts = Counter(self._indexed_rest_positions.values())

        # Dọn dẹp đặt chỗ.
        #  - MODE REAL: truyền vị trí THẬT → xóa THUẦN theo tiến độ vật lý (robot đã
        #    đi qua ô nào thì nhả ô đó NGAY, không chờ đủ tick). Tham số tick bị bỏ
        #    qua ở nhánh này (RESERVATION_KEEP_ACTIONS chỉ còn tác dụng cho SIM).
        #  - MODE SIMULATION: robot_positions=None → giữ luật cũ thuần tick.
        keep = RESERVATION_KEEP_ACTIONS * max(1, self.coop_manager.action_ticks)
        robot_positions = ({n: (rr.x, rr.y) for n, rr in self.robots.items()}
                           if self.hardware_mode else None)
        self.coop_manager.clear_old_reservations(self.tick_counter - keep, robot_positions)

        # Xử lý assignment hàng loạt ban đầu (PSO Batch — 1 lần/tick cho cả đàn IDLE)
        # Lưu ý: gate theo CHÍNH allocator_class (không theo chuỗi algorithm_mode) để
        # batch dispatch luôn kích hoạt đúng khi allocator là PSO_TaskAllocator, bất kể
        # planner đi kèm là CA* hay A* (fix lỗi kế thừa từ bản Simulation cũ: benchmark
        # "A* + PSO Extended" dùng mode="a_pso" không khớp danh sách ["pso","ca_pso"] cũ
        # nên chưa bao giờ thực sự chạy PSO batch).
        if self.energy is not None and not self.is_paused:
            self.energy.update()
        batch_assignments = {}
        # issubclass thay vì `is`: các allocator so sánh của simlab (DistancePSO,
        # BatchHungarian) kế thừa PSO_TaskAllocator và cũng phân nhiệm theo lô.
        # Không allocator nào khác của hệ kế thừa nó → với mode REAL/Ảo y hệt cũ.
        is_batch_allocator = (self.allocator_class is not None
                              and isinstance(self.allocator_class, type)
                              and issubclass(self.allocator_class, PSO_TaskAllocator))
        if is_batch_allocator and not self.is_paused:
            idle_robots = [r for n, r in self.robots.items()
                           if r.state == "IDLE" and not r.needs_charge and (not self.hardware_mode
                                                     or (r.alive and not self._comm_blocked(r)))]
            if idle_robots:
                batch_assignments = self._run_algorithm(
                    lambda: self.allocator_class(self).run(idle_robots, self.tick_counter))
                if self.energy is not None:
                    batch_assignments = self.energy.filter(batch_assignments)
                limit = getattr(self.order_queue, 'limit_assignments', None)
                if limit is not None:
                    batch_assignments = limit(batch_assignments)

        # Robot nào bị kẹt lâu nhất được xử lý trước — phá vỡ deadlock do thứ tự tĩnh
        sorted_robots = sorted(self.robots.items(), key=lambda item: item[1].stuck_counter, reverse=True)

        for name, r in sorted_robots:
            # Lưu ý: step_backlog là bộ đếm HOẠT ẢNH (chỉ dùng bởi _anim_tick của UI
            # để nội suy sprite trượt giữa 2 ô) — KHÔNG gate logic điều phối theo nó,
            # nếu không state machine sẽ đứng hình khi chạy headless (không có UI
            # animation loop nào decrement giá trị này).
            if r.paused:
                continue

            # === HARDWARE: Robot chưa online → KHÔNG xử lý ===
            # Tránh tính path từ vị trí START_POSE khi robot thật ở vị trí khác
            if self.hardware_mode and not r.alive:
                continue

            # === TREO / MẤT LIÊN LẠC (core/comm_watchdog.py) ===
            # Chỉ giữ chỗ ô hiện tại; không timeout, không lập kế hoạch lại.
            if self.hardware_mode and self._comm_blocked(r):
                if not getattr(r, 'hung', False):
                    self.coop_manager.reservations[(r.x, r.y, self.tick_counter)] = name
                    self.coop_manager.reservations[(r.x, r.y, self.tick_counter + 1)] = name
                continue

            # === TẠM DỪNG ===
            # Ngay lập tức KHÔNG xử lý gì thêm cho robot: KHÔNG lập kế hoạch mới,
            # KHÔNG đụng path_queue, KHÔNG timeout. path_queue được GIỮ NGUYÊN để
            # gửi tiếp khi Tiếp tục. Robot tự chạy nốt batch ĐÃ NHẬN (BATCH_DONE
            # cập nhật từ luồng serial) rồi đứng. Chỉ giữ chỗ ô hiện tại.
            # (Việc CHẶN gửi batch mới do _dispatch_allow lo — pump không gửi khi paused.)
            if self.is_paused:
                self.coop_manager.reservations[(r.x, r.y, self.tick_counter)] = name
                self.coop_manager.reservations[(r.x, r.y, self.tick_counter + 1)] = name
                continue

            # === HARDWARE MODE: Robot đang chờ BATCH_DONE từ phần cứng ===
            if self.hardware_mode and r.wait_robot:
                if hasattr(r, 'hardware_busy_timeout'):
                    r.hardware_busy_timeout -= 1
                    if r.hardware_busy_timeout <= 0:
                        if self.statistics and self.statistics.active:
                            self.statistics.timeout(r)
                        r.wait_robot = False
                        if getattr(self, '_indexed_rest_positions', None) is not None \
                                and name not in self._indexed_rest_positions:
                            self._indexed_rest_positions[name] = (r.x, r.y)
                            self._indexed_rest_counts[(r.x, r.y)] += 1
                        # KHÔNG reset stuck_counter — để cơ chế phá deadlock
                        # (escape/replan ở ngưỡng 15/20/150) vẫn hoạt động khi
                        # robot timeout nhiều lần liên tiếp. Reset ở đây từng khiến
                        # robot kẹt vĩnh viễn tại nút cổ chai (VD (8,10)) vì
                        # stuck_counter luôn bắt đầu từ 0, không bao giờ chạm ngưỡng.
                        # Xóa path_queue cũ: reservation đã hết hạn, path cũ có thể
                        # xung đột với robot khác đã replan trong lúc chờ.
                        r.path_queue.clear()
                self.coop_manager.reservations[(r.x, r.y, self.tick_counter)] = name
                self.coop_manager.reservations[(r.x, r.y, self.tick_counter + 1)] = name
                if r.wait_robot:
                    continue

            if r.wait_timer > 0:
                for t_offset in range(r.wait_timer + 2):
                    self.coop_manager.reservations[(r.x, r.y, self.tick_counter + t_offset)] = name
                r.wait_timer -= 1
                continue

            if self.energy is not None:
                if r.state == "CHARGING":
                    self.energy.charge(r)
                    continue
                if name in self.energy.dead or r.needs_charge:
                    # Hết pin, hoặc chờ trạm sạc trống: đứng yên (xe chờ vẫn né nếu chắn đường).
                    self.energy._hold(r)
                    if name in self.energy.dead:
                        continue

            # Stuck detection
            current_pos = (r.x, r.y)
            if r.last_position == current_pos:
                r.stuck_counter += 1
            else:
                r.stuck_counter = 0
                r.last_position = current_pos

            # Tier 2.5: Physical Escape (Breaking Cyclical Deadlocks)
            if r.stuck_counter >= 15 and r.stuck_counter % 3 == 0 and (
                    self.energy is None or self.energy.may_wander(r)):
                if self._attempt_escape(r, name):
                    r.total_stuck_events += 1
                    continue

            # Tier 3: Hard Reset hoặc Soft Reset
            if r.stuck_counter >= 20 and r.state not in ["IDLE", "PICKING", "DROPPING", "TO_DELIVERY"]:
                r.path_queue.clear()
                r.state = "IDLE"
                r.target_node = None
                r.current_job_pickup = None
                r.future_delivery_logical_id = None
                self.coop_manager.clear_reservation(name, self.tick_counter, (r.x, r.y))
                self.coop_manager.reservations[(r.x, r.y, self.tick_counter)] = name
                self.coop_manager.reservations[(r.x, r.y, self.tick_counter + 1)] = name
                r.stuck_counter = 0
                r.total_stuck_events += 1
                continue
            elif r.stuck_counter >= 25 and r.state == "TO_DELIVERY":
                # Không làm rơi kiện hàng, nhưng ép reset đường đi và chọn đài trả mới
                r.path_queue.clear()
                self.coop_manager.clear_reservation(name, self.tick_counter, (r.x, r.y))
                self.coop_manager.reservations[(r.x, r.y, self.tick_counter)] = name
                self.coop_manager.reservations[(r.x, r.y, self.tick_counter + 1)] = name
                r.stuck_counter = 10
                r.total_stuck_events += 1

                # Plow: Vô hiệu hóa path của các robot xung quanh (stuck thấp hơn) để nhường đường
                for dx, dy in [(0, 1), (0, -1), (1, 0), (-1, 0), (1, 1), (-1, -1), (1, -1), (-1, 1)]:
                    nx, ny = r.x + dx, r.y + dy
                    for o_name, o_r in self.robots.items():
                        if o_name != name and o_r.x == nx and o_r.y == ny and o_r.stuck_counter < 15:
                            o_r.path_queue.clear()
                            self.coop_manager.clear_reservation(o_name, self.tick_counter, (o_r.x, o_r.y))
                            self.coop_manager.reservations[(o_r.x, o_r.y, self.tick_counter)] = o_name
                            self.coop_manager.reservations[(o_r.x, o_r.y, self.tick_counter + 1)] = o_name
                # Không continue — để state machine tự động replan ngay lập tức

            # Tier 1: Soft Replan
            if r.stuck_counter == r.MAX_STUCK and r.path_queue:
                r.path_queue.clear()
                self.coop_manager.clear_reservation(name, self.tick_counter, (r.x, r.y))
                self.coop_manager.reservations[(r.x, r.y, self.tick_counter)] = name
                self.coop_manager.reservations[(r.x, r.y, self.tick_counter + 1)] = name
                # KHÔNG reset stuck_counter — để nó tiếp tục đếm lên Tầng 2/3

            # 1. Execute path queue
            if r.path_queue:
                if r.target_node and (r.x, r.y) == r.target_node:
                    r.path_queue.clear()
                    self.coop_manager.clear_reservation(name, self.tick_counter, (r.x, r.y))
                    self.coop_manager.reservations[(r.x, r.y, self.tick_counter)] = name
                    self.coop_manager.reservations[(r.x, r.y, self.tick_counter + 1)] = name
                elif self.hardware_mode:
                    # === HARDWARE MODE ===
                    # Chỉ xử lý WAIT (ý nghĩa trên server); F/L/R giữ nguyên trong
                    # queue để pump_queues (SerialGateway) gửi cả batch xuống robot
                    # thật — vị trí CHỈ update từ STEP/POS feedback, không tự pop.
                    cmd = r.path_queue[0] if r.path_queue else None
                    if cmd == 'WAIT':
                        r.path_queue.pop(0)
                        r.total_wait_ticks += 1
                        self.coop_manager.reservations[(r.x, r.y, self.tick_counter)] = name
                        self.coop_manager.reservations[(r.x, r.y, self.tick_counter + 1)] = name
                        continue
                    else:
                        self.coop_manager.reservations[(r.x, r.y, self.tick_counter)] = name
                        self.coop_manager.reservations[(r.x, r.y, self.tick_counter + 1)] = name
                        # Nhường lệnh di chuyển cho pump_queues (gateway) xử lý
                else:
                    cmd = r.path_queue.pop(0)
                    if cmd == 'WAIT':
                        r.total_wait_ticks += 1
                        wait_count = 1
                        for next_cmd in r.path_queue:
                            if next_cmd == 'WAIT': wait_count += 1
                            else: break
                        if wait_count >= 10:
                            r.path_queue.clear()
                            self.coop_manager.clear_reservation(name, self.tick_counter, (r.x, r.y))
                            self.coop_manager.reservations[(r.x, r.y, self.tick_counter)] = name
                            self.coop_manager.reservations[(r.x, r.y, self.tick_counter + 1)] = name
                        else:
                            self.coop_manager.reservations[(r.x, r.y, self.tick_counter)] = name
                            self.coop_manager.reservations[(r.x, r.y, self.tick_counter + 1)] = name
                            continue
                    else:
                        if cmd == 'F':
                            r.total_distance += 1
                        self.proxy.execute_command(r, cmd, name, self.robots, self.tick_counter, self.coop_manager)
                        continue

            # 2. State Machine
            if r.manual_override:
                continue

            # Ô bị robot khác đang ĐỨNG chiếm → CA* né, không vạch đường xuyên qua.
            blocked = self._occupied_rest_cells(name)
            if self.energy is not None:
                blocked = blocked | self.energy.keep_out(r)
                if r.needs_charge:
                    continue

            if r.state == "IDLE":
                # Lấy kết quả từ batch PSO (nếu có), hoặc fallback per-robot
                if name in batch_assignments:
                    best_scenario = batch_assignments[name]
                elif self.allocator_class and not is_batch_allocator:
                    # Allocator khác (Hungarian, Random, PSO cơ bản, ...) chạy per-robot
                    best_scenario = self._run_algorithm(
                        lambda: self.allocator_class((r.x, r.y, r.heading), r.heading, self, name).run())
                else:
                    # Fallback greedy: robot vừa IDLE nhưng không có batch assignment
                    best_scenario = self._run_algorithm(lambda: self._greedy_assignment(r, name))
                    if best_scenario is None:
                        self.coop_manager.reservations[(r.x, r.y, self.tick_counter)] = name
                        self.coop_manager.reservations[(r.x, r.y, self.tick_counter + 1)] = name
                        continue
                if best_scenario is None:
                    continue
                pickup = best_scenario['pickup']
                if self.order_queue is not None and not self.order_queue.available(pickup):
                    continue
                future_l_id = best_scenario['logical_id']
                if pickup:
                    r.target_node = pickup
                    r.future_delivery_logical_id = future_l_id
                    r.current_job_pickup = pickup
                    if (r.x, r.y) == pickup:
                        r.state = "PICKING"
                        self._notify_order_taken(r)
                        r.wait_timer = 0
                    else:
                        self.coop_manager.clear_reservation(name, self.tick_counter, (r.x, r.y))
                        path, states = self.coop_manager.find_path_space_time(
                            (r.x, r.y, r.heading), pickup, self.tick_counter, name, blocked_cells=blocked)
                        if path is not None:
                            r.path_queue = path
                            start_pos = (r.x, r.y, r.heading, self.tick_counter)
                            self.coop_manager.reserve_path(name, states, 0, start_pos)
                            r.state = "TO_PICKUP"
                        else:
                            best_alt_path = None
                            best_alt_pickup = None
                            best_alt_states = None
                            best_alt_len = float('inf')
                            has_exit = self._has_free_neighbor(r.x, r.y, self.tick_counter + 1)
                            if has_exit:
                                for alt_pickup in self._nearest_alt_targets(r, settings.PICKUP_NODES, pickup):
                                    if self.order_queue is not None and not self.order_queue.available(alt_pickup):
                                        continue
                                    if self.energy is not None and not self.energy.can_serve(
                                            r, alt_pickup, self.pickup_orders.get(alt_pickup)):
                                        continue
                                    alt_path, alt_states = self.coop_manager.find_path_space_time(
                                        (r.x, r.y, r.heading), alt_pickup, self.tick_counter, name, blocked_cells=blocked)
                                    if alt_path is not None and len(alt_path) < best_alt_len:
                                        best_alt_len = len(alt_path)
                                        best_alt_path = alt_path
                                        best_alt_pickup = alt_pickup
                                        best_alt_states = alt_states
                            if best_alt_path is not None:
                                r.path_queue = best_alt_path
                                r.target_node = best_alt_pickup
                                r.current_job_pickup = best_alt_pickup
                                start_pos = (r.x, r.y, r.heading, self.tick_counter)
                                self.coop_manager.reserve_path(name, best_alt_states, 0, start_pos)
                                r.state = "TO_PICKUP"
                            else:
                                r.path_queue.clear()   # KHONG sinh WAIT: dung yen do khong co lenh, tick sau tu replan
                                for t_off in range(5):
                                    self.coop_manager.reservations[(r.x, r.y, self.tick_counter + t_off)] = name

            elif r.state == "TO_PICKUP":
                if (r.x, r.y) == r.target_node:
                    has_goods = getattr(self.order_queue, 'has_goods', None)
                    if has_goods is not None and not has_goods(r.current_job_pickup):
                        # Kho đã hết chuyến (xe khác lấy trước): không chở hàng ma, chờ phân lại.
                        r.path_queue.clear()
                        r.state = "IDLE"
                        r.target_node = None
                        r.future_delivery_logical_id = None
                        r.current_job_pickup = None
                        continue
                    r.state = "PICKING"
                    self._notify_order_taken(r)
                    r.wait_timer = WAIT_TIMER_PICK
                else:
                    adj_wait = self._is_adjacent_blocked_by_working(r, name)
                    if adj_wait > 0:
                        wait_ticks = min(adj_wait, 8)
                        r.path_queue.clear()   # KHONG sinh WAIT: dung yen do khong co lenh, tick sau tu replan
                        for t_off in range(wait_ticks + 2):
                            self.coop_manager.reservations[(r.x, r.y, self.tick_counter + t_off)] = name
                        continue
                    front_wait = self._is_front_blocked(r, name)
                    if front_wait > 0:
                        wait_ticks = min(front_wait, 5)
                        r.path_queue.clear()   # KHONG sinh WAIT: dung yen do khong co lenh, tick sau tu replan
                        for t_off in range(wait_ticks + 2):
                            self.coop_manager.reservations[(r.x, r.y, self.tick_counter + t_off)] = name
                        continue
                    self.coop_manager.clear_reservation(name, self.tick_counter, (r.x, r.y))
                    path, states = self.coop_manager.find_path_space_time(
                        (r.x, r.y, r.heading), r.target_node, self.tick_counter, name, blocked_cells=blocked)
                    if path is not None:
                        r.path_queue = path
                        start_pos = (r.x, r.y, r.heading, self.tick_counter)
                        self.coop_manager.reserve_path(name, states, 0, start_pos)
                    else:
                        blocking_time = self._estimate_blocking_time(r.x, r.y, r.heading, name)
                        best_alt_path = None
                        best_alt_pickup = None
                        best_alt_states = None
                        best_alt_len = float('inf')

                        for alt_pickup in self._nearest_alt_targets(r, settings.PICKUP_NODES, r.target_node):
                            if self.order_queue is not None and not self.order_queue.available(alt_pickup):
                                continue
                            if self.energy is not None and not self.energy.can_serve(
                                    r, alt_pickup, self.pickup_orders.get(alt_pickup)):
                                continue
                            alt_path, alt_states = self.coop_manager.find_path_space_time(
                                (r.x, r.y, r.heading), alt_pickup, self.tick_counter, name, blocked_cells=blocked)
                            if alt_path is not None and len(alt_path) < best_alt_len:
                                best_alt_len = len(alt_path)
                                best_alt_path = alt_path
                                best_alt_pickup = alt_pickup
                                best_alt_states = alt_states
                        if blocking_time <= 8:
                            wait_ticks = min(blocking_time + 2, 8)
                            r.path_queue.clear()   # KHONG sinh WAIT: dung yen do khong co lenh, tick sau tu replan
                            for t_offset in range(wait_ticks + 2):
                                self.coop_manager.reservations[(r.x, r.y, self.tick_counter + t_offset)] = name
                        elif best_alt_path is not None and best_alt_len < blocking_time:
                            r.path_queue = best_alt_path
                            r.target_node = best_alt_pickup
                            r.current_job_pickup = best_alt_pickup
                            start_pos = (r.x, r.y, r.heading, self.tick_counter)
                            self.coop_manager.reserve_path(name, best_alt_states, 0, start_pos)
                        else:
                            escaped = False
                            if r.stuck_counter > 16:
                                escaped = self._attempt_escape(r, name)
                            if not escaped:
                                r.path_queue.clear()   # KHONG sinh WAIT: dung yen do khong co lenh, tick sau tu replan
                                for t_off in range(5):
                                    self.coop_manager.reservations[(r.x, r.y, self.tick_counter + t_off)] = name

            elif r.state == "TO_CHARGE":
                if (r.x, r.y) == r.target_node:
                    if r.target_node in settings.WAITING_NODES:
                        self.energy.park(r)
                        continue
                    r.path_queue.clear()
                    r.state = "CHARGING"
                    self.energy.charges += 1
                    self.energy._hold(r)
                    continue
                self.coop_manager.clear_reservation(name, self.tick_counter, (r.x, r.y))
                front_wait = self._is_front_blocked(r, name)
                path = None
                if front_wait == 0:
                    path, states = self.coop_manager.find_path_space_time(
                        (r.x, r.y, r.heading), r.target_node, self.tick_counter, name, blocked_cells=blocked)
                if path is not None and self.energy.should_wait(r, path):
                    path = None
                if path is not None:
                    r.path_queue = path
                    self.coop_manager.reserve_path(name, states, 0, (r.x, r.y, r.heading, self.tick_counter))
                else:
                    r.path_queue.clear()   # đứng chờ, tick sau tìm lại
                    for t_off in range(min(front_wait, 5) + 2 if front_wait else 5):
                        self.coop_manager.reservations[(r.x, r.y, self.tick_counter + t_off)] = name

            elif r.state == "PICKING":
                l_id = r.future_delivery_logical_id
                if l_id is None:
                    _avail_lids = [k for k, v in settings.CONFIG_DELIVERY_LOCATIONS.items() if len(v) > 0]
                    l_id = random.choice(_avail_lids if _avail_lids else list(range(1, 13)))
                real_delivery_node = self.resolve_best_delivery_node(l_id, r)
                self.coop_manager.clear_reservation(name, self.tick_counter, (r.x, r.y))
                has_exit = self._has_free_neighbor(r.x, r.y, self.tick_counter + 1)
                path, states = (None, None)
                if has_exit:
                    path, states = self.coop_manager.find_path_space_time(
                        (r.x, r.y, r.heading), real_delivery_node, self.tick_counter, name, blocked_cells=blocked)
                if path is not None:
                    r.path_queue = path
                    start_pos = (r.x, r.y, r.heading, self.tick_counter)
                    self.coop_manager.reserve_path(name, states, 0, start_pos)
                    r.target_node = real_delivery_node
                    r.state = "TO_DELIVERY"
                else:
                    r.path_queue.clear()   # KHONG sinh WAIT: dung yen do khong co lenh, tick sau tu replan
                    r.target_node = real_delivery_node
                    r.state = "TO_DELIVERY"
                    self.coop_manager.reservations[(r.x, r.y, self.tick_counter)] = name
                    self.coop_manager.reservations[(r.x, r.y, self.tick_counter + 1)] = name
                    self.coop_manager.reservations[(r.x, r.y, self.tick_counter + 2)] = name

            elif r.state == "TO_DELIVERY" and (r.x, r.y) == r.target_node and self._station_down(r.target_node):
                # Mọi ô trả của trạm này đều lỗi: chờ phục hồi, chỉ né khi chắn xe đang chạy.
                r.path_queue.clear()
                self.coop_manager.reservations[(r.x, r.y, self.tick_counter)] = name
                self.coop_manager.reservations[(r.x, r.y, self.tick_counter + 1)] = name
                if not any(o is not r and o.state in ("TO_PICKUP", "TO_DELIVERY", "TO_CHARGE")
                           and abs(o.x - r.x) + abs(o.y - r.y) == 1 for o in self.robots.values()):
                    r.stuck_counter = 0

            elif r.state == "TO_DELIVERY":
                # Đã tới đích VÀ (ở mode REAL) đã báo BATCH_DONE — tức robot đã
                # DỪNG HẲN, không còn chạy nốt lệnh. Giờ trả hàng đếm từ đây.
                if (r.x, r.y) == r.target_node and not (
                        self.hardware_mode and getattr(r, 'wait_robot', False)):
                    r.state = "DROPPING"
                    r.wait_timer = WAIT_TIMER_DROP

                    # Chốt đơn cho lần quét RFID đã ghi nhớ lúc robot còn đang chạy
                    # (handle_rfid_scan để dành khi wait_robot=True).
                    rfid_info = getattr(r, 'scanned_delivery_rfid', None)
                    if rfid_info and rfid_info.get("coord") == r.target_node:
                        cell_id = rfid_info["cell"]
                        self.rfid_cell_count[cell_id] = self.rfid_cell_count.get(cell_id, 0) + 1
                        self.rfid_total_delivered += 1
                        r.delivered_count += 1
                        record = {
                            "robot": name,
                            "uid": rfid_info.get("uid", ""),
                            "cell": cell_id,
                            "coord": rfid_info["coord"],
                            "name": rfid_info["name"],
                            "time": time.time(),
                            "count": self.rfid_cell_count[cell_id],
                            "is_delivery": True,
                        }
                        self.rfid_delivery_log.append(record)
                        r.last_rfid_event = record
                        r.scanned_delivery_rfid = None
                else:
                    adj_wait = self._is_adjacent_blocked_by_working(r, name)
                    if adj_wait > 0:
                        wait_ticks = min(adj_wait, 8)
                        r.path_queue.clear()   # KHONG sinh WAIT: dung yen do khong co lenh, tick sau tu replan
                        for t_off in range(wait_ticks + 2):
                            self.coop_manager.reservations[(r.x, r.y, self.tick_counter + t_off)] = name
                        continue
                    front_wait = self._is_front_blocked(r, name)
                    if front_wait > 0:
                        wait_ticks = min(front_wait, 5)
                        r.path_queue.clear()   # KHONG sinh WAIT: dung yen do khong co lenh, tick sau tu replan
                        for t_off in range(wait_ticks + 2):
                            self.coop_manager.reservations[(r.x, r.y, self.tick_counter + t_off)] = name
                        continue
                    self.coop_manager.clear_reservation(name, self.tick_counter, (r.x, r.y))
                    path, states = self.coop_manager.find_path_space_time(
                        (r.x, r.y, r.heading), r.target_node, self.tick_counter, name, blocked_cells=blocked)
                    if path is not None and self.energy is not None and self.energy.should_wait(
                            r, path, settings.SIM_DELIVERY_PATIENCE_S):
                        r.path_queue.clear()   # chờ ô phía trước trống, đỡ tốn pin hơn vòng cả khối đường
                        self.coop_manager.reservations[(r.x, r.y, self.tick_counter)] = name
                        self.coop_manager.reservations[(r.x, r.y, self.tick_counter + 1)] = name
                        continue
                    if path is not None:
                        r.path_queue = path
                        start_pos = (r.x, r.y, r.heading, self.tick_counter)
                        self.coop_manager.reserve_path(name, states, 0, start_pos)
                    else:
                        found_alternative = False
                        l_id = r.future_delivery_logical_id
                        if l_id and l_id in settings.CONFIG_DELIVERY_LOCATIONS:
                            for alt_delivery in settings.CONFIG_DELIVERY_LOCATIONS[l_id]:
                                if alt_delivery == r.target_node or self._station_down(alt_delivery): continue
                                alt_path, alt_states = self.coop_manager.find_path_space_time(
                                    (r.x, r.y, r.heading), alt_delivery, self.tick_counter, name, blocked_cells=blocked)
                                if alt_path is not None:
                                    if self.energy is not None and self.energy.should_wait(
                                            r, alt_path, settings.SIM_DELIVERY_PATIENCE_S):
                                        continue       # ô khác quá xa: chờ ô hiện tại thêm một lúc
                                    r.path_queue = alt_path
                                    r.target_node = alt_delivery
                                    start_pos = (r.x, r.y, r.heading, self.tick_counter)
                                    self.coop_manager.reserve_path(name, alt_states, 0, start_pos)
                                    found_alternative = True
                                    break
                        # KHÔNG thử địa chỉ khác: một nhiệm vụ chỉ có MỘT địa chỉ giao —
                        # đổi địa chỉ là giao sai đơn. Chỉ chọn trong các ô của đúng địa chỉ.
                        if not found_alternative:
                            escaped = False
                            if r.stuck_counter > 16:
                                escaped = self._attempt_escape(r, name)
                            if not escaped:
                                r.path_queue.clear()   # KHONG sinh WAIT: dung yen do khong co lenh, tick sau tu replan
                                for t_off in range(5):
                                    self.coop_manager.reservations[(r.x, r.y, self.tick_counter + t_off)] = name

            elif r.state == "DROPPING":
                if self.statistics and self.statistics.active:
                    self.statistics.complete(r, (r.x, r.y))
                # Hardware mode: đếm qua RFID (handle_rfid_scan), KHÔNG đếm ở đây
                # Simulation mode: đếm ở đây vì không có RFID
                if not self.hardware_mode:
                    r.delivered_count += 1
                pickup = r.current_job_pickup
                r.state = "IDLE"
                r.target_node = None
                r.future_delivery_logical_id = None
                r.current_job_pickup = None
                self._reassign_pickup_order(pickup)
                self.coop_manager.clear_reservation(name, self.tick_counter, (r.x, r.y))
                self.coop_manager.reservations[(r.x, r.y, self.tick_counter)] = name
                self.coop_manager.reservations[(r.x, r.y, self.tick_counter + 1)] = name

        return None

    # ============================================================
    # PATHFINDING CŨ CHO MANUAL MODE
    # ============================================================
    def find_path_old(self, start_pose, target_xy):
        """Backup hàm A* cũ cho chế độ Manual"""
        sx, sy, sh = start_pose
        tx, ty = target_xy
        if (sx, sy) == (tx, ty): return []
        queue = []
        heapq.heappush(queue, (0, 0, sx, sy, sh, []))
        visited_costs = {}
        DIR = {'N': (0, 1), 'E': (1, 0), 'S': (0, -1), 'W': (-1, 0)}
        LEFT = {'N': 'W', 'W': 'S', 'S': 'E', 'E': 'N'}
        RIGHT = {'N': 'E', 'E': 'S', 'S': 'W', 'W': 'N'}
        while queue:
            _, cost, cx, cy, ch, path = heapq.heappop(queue)
            if (cx, cy) == (tx, ty): return path
            state = (cx, cy, ch)
            if state in visited_costs and visited_costs[state] <= cost: continue
            visited_costs[state] = cost
            dx, dy = DIR[ch]
            nx, ny = cx + dx, cy + dy
            allowed, penalty = self.traffic_mgr.is_valid_move((cx, cy), (nx, ny))
            if allowed:
                new_cost = cost + penalty
                heuristic = (abs(nx - tx) + abs(ny - ty))
                heapq.heappush(queue, (new_cost + heuristic, new_cost, nx, ny, ch, path + ['F']))
            nh = RIGHT[ch]; new_cost = cost + 2
            heapq.heappush(queue, (new_cost + abs(cx-tx)+abs(cy-ty), new_cost, cx, cy, nh, path + ['R']))
            nh = LEFT[ch]; new_cost = cost + 2
            heapq.heappush(queue, (new_cost + abs(cx-tx)+abs(cy-ty), new_cost, cx, cy, nh, path + ['L']))
        return None
