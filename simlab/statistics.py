# ============================================================
# SIMLAB | Đo 15 chỉ số thống kê (port từ HETHONG/Toàn core/statistics.py)
# ============================================================
"""Giữ NGUYÊN định nghĩa 15 mục (5 nhóm) của tài liệu thống kê HETHONG. Chỉ đổi:

  - Đồng hồ: thời gian MÔ PHỎNG (mỗi logic tick = LOGIC_INTERVAL_MS), không phải
    giờ tường — phiên chạy nhanh hơn thời gian thực không làm sai số liệu.
  - Giao đúng cần XÁC NHẬN RFID như mode REAL (delivered_count phải tăng), vì
    simlab chạy đúng luồng RFID thật (robot số phát HT khi đi qua thẻ).
  - Bộ đếm thiết bị: không có ESP-NOW thật → lấy số liệu từ gateway số.

Bộ đo bọc fleet.update_tick và planner.find_path_space_time từ BÊN NGOÀI và chỉ
nhận móc gọi ngược có điều kiện từ FleetManager (statistics.timeout/complete/
offer_order/order_taken/timed_algorithm) — không đổi quyết định điều phối."""
import math
import time
from collections import Counter, OrderedDict, deque

from config import settings


def _map_shape():
    return settings.GRID_W, settings.GRID_H


class SimDevices:
    """Thay DeviceStatistics: thời gian ở từng trạng thái của mỗi xe."""

    def __init__(self, fleet):
        self.fleet = fleet
        self.state_seconds = Counter()
        self.radio = None
        self.gateway = None

    def observe(self, dt):
        for name, r in self.fleet.robots.items():
            self.state_seconds[(name, r.state if r.alive else 'OFFLINE')] += dt

    def snapshot(self):
        braked = getattr(self.gateway, '_braked', {}) if self.gateway is not None else {}
        robots = [dict(name=n, state=r.state, online=bool(r.alive), x=r.x, y=r.y, heading=r.heading,
                       braked=n in braked, tx_total=None, tx_success=None, tx_fail=None, fail_pct=None,
                       last_sample_at=None, note='Mô phỏng: không có bộ đếm ESP-NOW thật')
                  for n, r in self.fleet.robots.items()]
        states = [dict(name=n, state=s, seconds=v) for (n, s), v in sorted(self.state_seconds.items())]
        gateways = []
        if self.radio is not None:
            for gw in self.radio.gateway_stats():
                gateways.append(dict(name=gw['name'], port='SIM', online=True, online_s=None, offline_s=0,
                                     disconnects=0, tx_total=None, tx_success=None, tx_fail=None, fail_pct=None,
                                     uart_dropped=None, gateway_tx=gw['uart_tx'],
                                     step_compensated=gw['step_compensated'], free_ram_bytes=None,
                                     last_sample_at=None, note='Gateway số'))
        return dict(robots=robots, robot_states=states, gateways=gateways)


class SessionStatistics:
    def __init__(self, fleet, gateway=None, tick_s=None):
        self.fleet = fleet
        self.mode = 'simulation'
        self.require_rfid = True
        self.tick_s = tick_s if tick_s is not None else settings.LOGIC_INTERVAL_MS / 1000.0
        self.cell_cm = 15.0
        self.elapsed_s = self.compute_s = self.robot_s = 0.0
        self.cycles = self.plan_calls = self.replans = self.failed_plans = 0
        self.station_busy, self.density = Counter(), Counter()
        self.trips, self.tasks, self.rows, self.previous = [], {}, {}, {}
        self.offline, self.previous_online = {}, {}
        self.online_checks = self.disconnect_events = self.reconnect_events = 0
        self.task_numbers, self.station_taken = Counter(), Counter()
        self.births = {tuple(p): 0.0 for p in settings.PICKUP_NODES}
        self.assignments = {}
        self.journey_origins, self.journey_distances = {}, {}
        self.distance_cache = OrderedDict()
        self.plan_routes, self.last_conflicts = {}, {}
        self.pending_replans, self.plan_failures, self.unreachable = set(), {}, {}
        self.wait_conditions = {}
        self.wait_episodes = self.deadlock_episodes = 0
        self.algorithm_depth = 0
        self._resting_cells = {}
        self.journey_faults = {}
        self.fault_counts = Counter()
        self.active, self.final = True, None
        self.fixed_limits = {}
        self.fixed_total = 0
        self.fixed_delivered, self.fixed_failed = set(), set()
        self.makespan_s = None
        self.offered_orders = len(settings.PICKUP_NODES)
        self.devices = SimDevices(fleet)
        self.devices.gateway = gateway
        self._original_update = fleet.update_tick
        self._original_plan = fleet.coop_manager.find_path_space_time
        fleet.update_tick, fleet.coop_manager.find_path_space_time = self._update, self._plan
        fleet.statistics = self
        for name, robot in fleet.robots.items():
            self._add_robot(name, robot)

    def _add_robot(self, name, robot):
        self.rows[name] = dict(name=name, distance_cm=0.0, empty_distance_cm=0.0, completed=0,
                               failed=0, disconnects=0, longest_disconnect_s=0.0, replans=0)
        self.previous[name] = (float(robot.x), float(robot.y), robot.state)
        self.previous_online[name] = bool(robot.alive)
        self.journey_origins[name] = (robot.x, robot.y)
        self.journey_distances[name] = 0.0

    def _update(self):
        self._resting_cells = {(r.x, r.y): name for name, r in self.fleet.robots.items()
                               if r.alive and not r.wait_robot}
        try:
            return self._original_update()
        finally:
            if self.active:
                self.cycles += 1

    def timed_algorithm(self, operation, *args, **kwargs):
        outer = self.algorithm_depth == 0
        start = time.perf_counter() if outer else None
        self.algorithm_depth += 1
        try:
            return operation(*args, **kwargs)
        finally:
            self.algorithm_depth -= 1
            if outer and self.active:
                self.compute_s += time.perf_counter() - start

    def _route_conflicts(self, name, current_time):
        previous = self.plan_routes.get(name)
        if not previous or previous['task'] != self.task_numbers[name]:
            return set()
        conflicts = set()
        horizon = current_time + max(1, self.fleet.coop_manager.action_ticks)
        for x, y, heading, tick in previous['states']:
            if tick <= current_time:
                continue
            owner = self.fleet.coop_manager.reservations.get((x, y, tick))
            if owner is not None and owner != name:
                conflicts.add((x, y, owner))
            blocker = self._resting_cells.get((x, y))
            if tick <= horizon and blocker is not None and blocker != name:
                conflicts.add((x, y, blocker))
        return conflicts

    def _notice_conflicts(self, name, conflicts):
        if conflicts - self.last_conflicts.get(name, set()) and name in self.plan_routes:
            self.pending_replans.add(name)
        self.last_conflicts[name] = conflicts

    def _plan(self, *args, **kwargs):
        target = tuple(args[1] if len(args) > 1 else kwargs['target_xy'])
        current_time = args[2] if len(args) > 2 else kwargs['current_time']
        name = args[3] if len(args) > 3 else kwargs['robot_name']
        if self.active:
            self.plan_calls += 1
            self._notice_conflicts(name, self._route_conflicts(name, current_time) |
                                   self.last_conflicts.get(name, set()))
            if name in self.pending_replans:
                self.replans += 1
                self.rows[name]['replans'] += 1
                self.pending_replans.discard(name)
        result = self.timed_algorithm(self._original_plan, *args, **kwargs)
        if self.active:
            if result[0] is None:
                self.failed_plans += 1
                self.plan_failures[name] = target
                robot = self.fleet.robots[name]
                if not self._reachable((robot.x, robot.y), target):
                    self.unreachable[name] = target
                else:
                    self.unreachable.pop(name, None)
            else:
                self.plan_routes[name] = dict(task=self.task_numbers[name], states=list(result[1] or ()))
                self.plan_failures.pop(name, None)
                self.unreachable.pop(name, None)
        return result

    def _reachable(self, source, target):
        """Tìm thất bại do giới hạn độ sâu KHÔNG chứng minh map không có đường."""
        # S7 (simlab.static_tables): cùng đồ thị get_valid_neighbors -> "tới được" đúng
        # bằng "khoảng cách < 9999", tra bảng giữ cố định thay vì dựng lại đồ thị ngược.
        tables = getattr(self.fleet.coop_manager, 'static_tables', None)
        if tables is not None and tables.pinned and settings.GRID_N == tables.n:
            return tables.heuristic(source, target) < 9999
        if target not in self.distance_cache:
            reverse = {}
            nx, ny = _map_shape()
            for x in range(nx):
                for y in range(ny):
                    for neighbor, _ in self.fleet.traffic_mgr.get_valid_neighbors(x, y):
                        reverse.setdefault(tuple(neighbor), []).append((x, y))
            reached, pending = {target}, deque([target])
            while pending:
                for previous in reverse.get(pending.popleft(), ()):
                    if previous not in reached:
                        reached.add(previous)
                        pending.append(previous)
            self.distance_cache[target] = reached
            if len(self.distance_cache) > 128:
                self.distance_cache.popitem(last=False)
        self.distance_cache.move_to_end(target)
        return tuple(source) in self.distance_cache[target]

    def shortest(self, source, target):
        # Lưới 4 hướng không vật cản; không tính tường, đặt chỗ hay xe khác.
        return (abs(source[0] - target[0]) + abs(source[1] - target[1])) * self.cell_cm

    def offer_order(self, pickup):
        self.births.setdefault(tuple(pickup), self._event_time())

    def _fault(self, name, reason):
        task = self.tasks.get(name)
        if task and not task['fault']:
            task['fault'] = reason
            self.rows[name]['failed'] += 1
            self.fault_counts[reason] += 1
            if getattr(self, 'on_fault', None):
                self.on_fault(name, reason)

    def timeout(self, robot):
        if robot.name in self.tasks:
            self._fault(robot.name, 'timeout')
        elif robot.state == 'TO_PICKUP':
            self.journey_faults[robot.name] = 'timeout'

    def _clear_routes(self, name):
        self.plan_routes.pop(name, None)
        self.pending_replans.discard(name)
        self.last_conflicts.pop(name, None)
        self.unreachable.pop(name, None)
        self.plan_failures.pop(name, None)
        self.wait_conditions.pop(name, None)

    def order_taken(self, robot):
        if robot.current_job_pickup is None:
            return
        pickup = tuple(robot.current_job_pickup)
        if robot.name in self.tasks:
            self.cancel(robot.name, 'replaced')
        self.task_numbers[robot.name] += 1
        self.station_taken[pickup] += 1
        index = self.station_taken[pickup]
        self.tasks[robot.name] = dict(pickup=pickup, order_number=index,
            assigned=self.assignments.pop((robot.name, pickup), self._event_time()),
            expected_code=robot.future_delivery_logical_id or self.fleet.pickup_orders.get(pickup),
            born=self.births.pop(pickup, self.elapsed_s), picked=self._event_time(),
            confirmed_start=robot.delivered_count,
            origin=self.journey_origins[robot.name], distance_start=self.journey_distances[robot.name],
            fault=None, batch_id=(pickup[0], pickup[1], index) if index <= self.fixed_limits.get(pickup, 0) else None)
        if robot.name in self.journey_faults:
            self._fault(robot.name, self.journey_faults.pop(robot.name))
        self._clear_routes(robot.name)
        self.births[pickup] = self._event_time()
        self.offered_orders += 1

    def cancel(self, name, reason='cancelled'):
        task = self.tasks.get(name)
        if task is None:
            return
        self._fault(name, reason)
        if task['batch_id'] is not None:
            self.fixed_failed.add(task['batch_id'])
        self.tasks.pop(name)
        self._clear_routes(name)
        robot = self.fleet.robots.get(name)
        if robot:
            self.journey_origins[name] = (robot.x, robot.y)
        self.journey_distances[name] = self.rows[name]['distance_cm']

    def complete(self, robot, coord):
        task = self.tasks.get(robot.name)
        if task is None:
            return
        actual = next((int(code) for code, nodes in settings.CONFIG_DELIVERY_LOCATIONS.items()
                       if tuple(coord) in nodes), None)
        delivered = actual == task['expected_code'] and (not self.require_rfid or
                    robot.delivered_count > task['confirmed_start'])
        if not delivered:
            self._fault(robot.name, 'wrong_destination_or_unconfirmed')
        success = delivered and task['fault'] is None
        if success:
            self.rows[robot.name]['completed'] += 1
        finished_at = self._event_time()
        self.trips.append(dict(robot=robot.name, origin=list(task['origin']), pickup=list(task['pickup']),
            order_id=f"{task['pickup'][0]}:{task['pickup'][1]}-{task['order_number']}",
            created_s=task['born'], assigned_s=task['assigned'], finished_s=finished_at,
            queue_s=max(0, task['assigned'] - task['born']), execution_s=max(0, finished_at - task['assigned']),
            destination=list(coord), expected_code=task['expected_code'], actual_code=actual,
            response_s=max(0, finished_at - task['born']),
            wait_s=max(0, task['picked'] - task['born']),
            distance_cm=max(0, self.rows[robot.name]['distance_cm'] - task['distance_start']),
            shortest_cm=self.shortest(task['origin'], task['pickup']) + self.shortest(task['pickup'], coord),
            success=success, delivered_correct=delivered, fault=task['fault'], batch_id=task['batch_id']))
        self.tasks.pop(robot.name)
        self._clear_routes(robot.name)
        self.journey_origins[robot.name] = tuple(coord)
        self.journey_distances[robot.name] = self.rows[robot.name]['distance_cm']

    def _event_time(self):
        return self.elapsed_s + self.tick_s

    @staticmethod
    def _cycle_groups(edges):
        cyclic, visited = {}, set()
        for start in edges:
            chain, offsets, node = [], {}, start
            while node in edges and node not in visited:
                if node in offsets:
                    group = frozenset(chain[offsets[node]:])
                    cyclic.update({member: group for member in group})
                    break
                offsets[node] = len(chain)
                chain.append(node)
                node = edges[node]
            visited.update(chain)
        return cyclic

    def _observe_waits(self, distances, gateway):
        robots = self.fleet.robots
        travel = {n: r for n, r in robots.items() if r.alive and not r.paused and not r.manual_override
                  and r.state in ('TO_PICKUP', 'TO_DELIVERY')}
        positions = {(r.x, r.y): n for n, r in robots.items() if r.alive}
        edges = {}
        for name, info in getattr(gateway, '_braked', {}).items():
            blocker = info.get('blocker')
            if name in travel and blocker in travel and distances.get(name, 0) < 1e-6:
                edges[name] = blocker
        directions = {'N': (0, 1), 'S': (0, -1), 'E': (1, 0), 'W': (-1, 0)}
        for name, robot in travel.items():
            if robot.wait_robot or distances.get(name, 0) > 1e-6 or not robot.path_queue or robot.path_queue[0] != 'F':
                continue
            dx, dy = directions[robot.heading]
            ahead = (robot.x + dx, robot.y + dy)
            if not self.fleet.traffic_mgr.is_valid_move((robot.x, robot.y), ahead)[0]:
                continue
            blocker = positions.get(ahead)
            if blocker and blocker != name:
                edges[name] = blocker
        cyclic = self._cycle_groups(edges)
        for name, robot in travel.items():
            condition = None
            if name in cyclic:
                condition = ('cycle', cyclic[name])
            elif name in self.unreachable and tuple(robot.target_node or ()) == self.unreachable[name]:
                condition = ('unreachable', self.unreachable[name])
            elif name in edges:
                condition = ('waiting_for', edges[name])
            elif name in self.plan_failures and tuple(robot.target_node or ()) == self.plan_failures[name]:
                condition = ('search_failed', self.plan_failures[name])
            if condition is not None and self.wait_conditions.get(name) != condition:
                self.wait_episodes += 1
                if condition[0] in ('cycle', 'unreachable'):
                    self.deadlock_episodes += 1
            self.wait_conditions[name] = condition
            conflicts = self._route_conflicts(name, self.fleet.tick_counter)
            if name in edges:
                blocker = robots[edges[name]]
                conflicts.add((blocker.x, blocker.y, blocker.name))
            self._notice_conflicts(name, conflicts)
        for name in self.wait_conditions.keys() - travel.keys():
            self.wait_conditions[name] = None

    def observe(self, positions=None, gateway=None):
        """Gọi 1 lần mỗi logic tick. positions: {tên: (x, y)} THẬT theo đơn vị ô."""
        if not self.active:
            return
        dt = self.tick_s
        self.elapsed_s += dt
        assigned_now = {(r.name, r.current_job_pickup) for r in self.fleet.robots.values()
                        if r.state == 'TO_PICKUP' and r.current_job_pickup is not None}
        self.assignments = {key: self.assignments.get(key, self.elapsed_s) for key in assigned_now}
        positions, stations, distances = positions or {}, set(), {}
        self._resting_cells = {(r.x, r.y): name for name, r in self.fleet.robots.items()
                               if r.alive and not r.wait_robot}
        nx, ny = _map_shape()
        for name in self.rows.keys() | self.fleet.robots.keys():
            robot = self.fleet.robots.get(name)
            if name not in self.rows:
                self._add_robot(name, robot)
            row = self.rows[name]
            online, was_online = bool(robot and robot.alive), self.previous_online[name]
            if was_online:
                self.online_checks += 1
            self.previous_online[name] = online
            if not online:
                if was_online and name not in self.offline:
                    self.offline[name] = self.elapsed_s - dt
                    row['disconnects'] += 1
                    self.disconnect_events += 1
                if name in self.offline:
                    row['longest_disconnect_s'] = max(row['longest_disconnect_s'], self.elapsed_s - self.offline[name])
                continue
            reconnected = name in self.offline
            if reconnected:
                row['longest_disconnect_s'] = max(row['longest_disconnect_s'], self.elapsed_s - self.offline.pop(name))
                self.reconnect_events += 1
            x, y = positions.get(name, (robot.x, robot.y))[:2]
            old_x, old_y, old_state = self.previous[name]
            distance = 0 if reconnected else math.hypot(x - old_x, y - old_y) * self.cell_cm
            distances[name] = distance
            row['distance_cm'] += distance
            if old_state == 'TO_PICKUP' or (old_state == 'IDLE' and robot.state == 'TO_PICKUP'):
                row['empty_distance_cm'] += distance
            self.previous[name] = (x, y, robot.state)
            if name in self.tasks and robot.state not in ('PICKING', 'TO_DELIVERY', 'DROPPING'):
                self.cancel(name)
            if name not in self.tasks and robot.state not in ('TO_PICKUP', 'PICKING', 'TO_DELIVERY', 'DROPPING'):
                self.journey_origins[name] = (x, y)
                self.journey_distances[name] = row['distance_cm']
                self.journey_faults.pop(name, None)
            self.robot_s += dt
            region = f'{max(0, min(2, int(x * 3 / max(1, nx - 1)))) + 1},{max(0, min(2, int(y * 3 / max(1, ny - 1)))) + 1}'
            self.density[region] += dt
            if robot.state in ('PICKING', 'DROPPING'):
                stations.add(('pickup' if robot.state == 'PICKING' else 'delivery', robot.x, robot.y))
        for station in stations:
            self.station_busy[station] += dt
        self._observe_waits(distances, gateway)
        self.devices.observe(dt)

    def snapshot(self, ended=False):
        if self.final is not None:
            return self.final
        rows = [dict(row) for row in self.rows.values()]
        delivered = [trip for trip in self.trips if trip['delivered_correct']]
        done = len(delivered)
        successful, failed = sum(r['completed'] for r in rows), sum(r['failed'] for r in rows)
        pending = sum(task['fault'] is None for task in self.tasks.values())
        processed = successful + failed            # đơn đã có kết quả (đúng hoặc lỗi)
        ratios = [t['distance_cm'] / t['shortest_cm'] for t in delivered if t['shortest_cm']]
        per_robot = {}
        for trip in delivered:
            per_robot.setdefault(trip['robot'], []).append(trip)
        for row in rows:
            trips = per_robot.get(row['name'], [])
            row['delivered_orders'] = len(trips)
            row['average_trip_cm'] = sum(t['distance_cm'] for t in trips) / len(trips) if trips else None
            valid = [t['distance_cm'] / t['shortest_cm'] for t in trips if t['shortest_cm']]
            row['stretch_factor'] = sum(valid) / len(valid) if valid else None
        stations = [dict(kind=kind, x=x, y=y, busy_s=self.station_busy[kind, x, y],
                         utilization_pct=self.station_busy[kind, x, y] * 100 / self.elapsed_s if self.elapsed_s else 0)
                    for kind, points in (('pickup', settings.PICKUP_NODES), ('delivery', settings.DELIVERY_NODES))
                    for x, y in points]
        total_density = sum(self.density.values())
        density = [dict(region=f'{x},{y}', robot_seconds=self.density[f'{x},{y}'],
                        average_robots=self.density[f'{x},{y}'] / self.elapsed_s if self.elapsed_s else 0,
                        share_pct=self.density[f'{x},{y}'] * 100 / total_density if total_density else 0)
                   for x in range(1, 4) for y in range(1, 4)]
        values = []

        def add(key, name, value, unit='', note=''):
            values.append(dict(key=key, name=name, value=value, unit=unit, note=note))

        add('completion_offered', 'Hoàn thành trên tổng đơn đã phát',
            100 * successful / self.offered_orders if self.offered_orders else None, '%',
            'Bao gồm cả đơn chờ và đơn đang thực hiện trong mẫu số.')
        add('dispatch_wait', 'Chờ giao xe trung bình',
            sum(t['queue_s'] for t in delivered) / done if done else None, 's')
        add('execution', 'Thực hiện lệnh trung bình (giao xe → trả xong)',
            sum(t['execution_s'] for t in delivered) / done if done else None, 's')
        add('pickup_wait', 'Thời gian từ phát đơn đến bắt đầu bốc',
            sum(t['wait_s'] for t in delivered) / done if done else None, 's')
        add('fulfillment_after_pickup', 'Thời gian từ bắt đầu bốc đến trả xong',
            sum(t['response_s'] - t['wait_s'] for t in delivered) / done if done else None, 's')

        add('makespan', 'Tổng thời gian hoàn thành tác vụ (MakespanT)', self.makespan_s, 's',
            'Không áp dụng cho đơn ngẫu nhiên liên tục; cần kịch bản có tập đơn cho trước.')
        add('throughput', 'Thông lượng hệ thống (Throughput)', done * 3600 / self.elapsed_s if self.elapsed_s else 0,
            'đơn/giờ', 'Số đơn đã trả đúng ô (xác nhận RFID) sau khi thao tác trả hàng kết thúc / thời gian phiên.')
        add('response', 'Thời gian đáp ứng dịch vụ trung bình', sum(t['response_s'] for t in delivered) / done if done else None,
            's', 'Từ lúc đơn xuất hiện tới khi trả xong đúng ô; đơn ngẫu nhiên xuất hiện khi trạm bổ sung sau nhận đơn trước.')
        add('empty_distance', 'Quãng đường chạy không tải', sum(r['empty_distance_cm'] for r in rows), 'cm',
            'Chỉ đo xe từ bãi/điểm trả trước tới trạm nhận.')
        add('total_distance', 'Tổng quãng đường di chuyển', sum(r['distance_cm'] for r in rows), 'cm',
            'Hành trình THẬT của thân xe (robot số), cả đội.')
        faults = ', '.join(f'{k}: {v}' for k, v in self.fault_counts.items()) or 'không có'
        add('success', 'Tỷ lệ phân loại thành công', successful * 100 / processed if processed else None, '%',
            f'Đơn trả đúng, không hủy/timeout / đơn ĐÃ CÓ KẾT QUẢ ({successful} đúng + {failed} lỗi; '
            f'lỗi: {faults}). Không tính đơn còn dở lúc kết thúc phiên.')
        add('pending', 'Số đơn đang dở lúc kết thúc phiên', pending, 'đơn',
            'Đơn xe đã bốc nhưng chưa trả xong khi phiên dừng — chưa có kết quả, không phải lỗi.')
        add('trip_distance', 'Độ dài hành trình trung bình', sum(t['distance_cm'] for t in delivered) / done if done else None,
            'cm/chuyến', 'Một chuyến: bãi/ô trả trước → trạm nhận → ô trả mới; chỉ chuyến đã trả đúng.')
        add('stretch', 'Hệ số kéo dài hành trình', sum(ratios) / len(ratios) if ratios else None, 'lần',
            'Hành trình thực / đường Manhattan không vật cản qua trạm nhận.')
        add('compute', 'Thời gian tính toán trung bình mỗi bước', self.compute_s * 1000 / self.cycles if self.cycles else None,
            'ms', 'Chỉ phân công nhiệm vụ và tìm đường / số chu kỳ logic; không tính mô phỏng vật lý, ghi record hay thống kê.')
        add('replans', 'Số lần tái lập kế hoạch', self.replans, 'lần',
            'Chỉ đếm khi tuyến đã lập gặp xung đột MỚI về đặt chỗ hoặc xe chắn/phanh.')
        add('deadlock', 'Tỷ lệ tắc nghẽn (deadlock)', self.deadlock_episodes * 100 / self.wait_episodes if self.wait_episodes else None,
            '%', 'Tình huống xác nhận khoá vòng chờ hoặc không có đường / tình huống chờ đã quan sát.')
        add('disconnect_rate', 'Xác suất disconnect',
            dict(probability_pct=self.disconnect_events * 100 / self.online_checks if self.online_checks else None,
                 frequency_per_robot_hour=self.disconnect_events * 3600 / self.robot_s if self.robot_s else None,
                 reconnect_pct=min(self.reconnect_events, self.disconnect_events) * 100 / self.disconnect_events if self.disconnect_events else None), '',
            'Lần online→offline (watchdog server) / lượt kiểm tra xe online.')
        add('disconnected_robots', 'Số xe rớt mạng và thời gian rớt mạng lâu nhất',
            dict(robots=sum(r['disconnects'] > 0 for r in rows), longest_s=max((r['longest_disconnect_s'] for r in rows), default=0)), '',
            'Đếm xe từng chuyển online→offline; thời gian theo đồng hồ mô phỏng.')
        add('density', 'Mức tập trung mật độ robot trên map', max((d['share_pct'] for d in density), default=0), '%',
            'Tỷ trọng robot·giây ở vùng tập trung nhất trong 9 vùng.')
        add('station_load', 'Mức tải trung bình của trạm', sum(s['utilization_pct'] for s in stations) / len(stations) if stations else None,
            '%', 'Trung bình tỷ lệ thời gian trạm đang nhận/trả hàng / thời gian phiên.')
        return dict(version=2, mode='simlab', ended=ended, metrics=values, robots=rows, stations=stations,
                    devices=self.devices.snapshot(),
                    density=density, trips=list(self.trips), plan_calls=self.plan_calls, failed_plans=self.failed_plans,
                    cycles=self.cycles, calculation_context=dict(elapsed_s=self.elapsed_s, offered_orders=self.offered_orders,
                    collected_orders=sum(self.station_taken.values()), delivered_orders=done, successful_orders=successful,
                    failed_orders=failed, pending_orders=pending, active_orders=len(self.tasks),
                    wait_episodes=self.wait_episodes,
                    deadlock_episodes=self.deadlock_episodes, online_checks=self.online_checks,
                    disconnect_events=self.disconnect_events, reconnect_events=self.reconnect_events,
                    fault_counts=dict(self.fault_counts)))

    def finish(self):
        self.final = self.snapshot(ended=True)
        self.active = False
        self.fleet.update_tick, self.fleet.coop_manager.find_path_space_time = self._original_update, self._original_plan
        return self.final
