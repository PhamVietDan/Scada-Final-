# ============================================================
# PSO Task Allocator | Batch PSO — Phân bổ nhiệm vụ tối ưu toàn cục
# Fitness 6 thành phần ĐÚNG lý thuyết báo cáo khoa học (mục 3.4.2):
#
#   Fitness = W1*Total + W2*Max + W3*Dup + W4*Cong_sum + W5*Col + W6*Traffic_Penalty
# ============================================================
import random

# Đọc PICKUP_NODES / CONFIG_DELIVERY_LOCATIONS qua module (không qua tên đã import)
# để map nạp/sinh lúc chạy (map editor, simlab) được thấy ngay.
import config.settings as settings
from config.settings import (
    PICKUP_NODES, CONFIG_DELIVERY_LOCATIONS,
    FITNESS_W1, FITNESS_W2, FITNESS_W3, FITNESS_W4, FITNESS_W5, FITNESS_W6,
    TRAFFIC_THETA, CONGESTION_HORIZON, FITNESS_W7,
)


class PSO_TaskAllocator:
    """
    Batch PSO Allocator — Phân bổ TẤT CẢ robot IDLE cùng lúc.

    Fitness = W1*Total + W2*Max + W3*Dup + W4*Cong_sum + W5*Col + W6*Traffic_Penalty
    - Total (W1)   : Tổng quãng đường tất cả robot trong batch (hiệu suất năng lượng)
    - Max (W2)     : Quãng đường robot vất vả nhất (cân bằng tải)
    - Dup (W3)     : Phạt khi 2+ robot cùng nhắm 1 pickup
    - Cong_sum (W4): Phạt ùn tắc tại pickup — trạng thái thực tại t + dự báo H bước
    - Col (W5)     : Phạt va chạm cục bộ — duyệt quỹ đạo dự phóng của CẢ batch theo trục thời gian
    - Traffic_Penalty (W6): Phạt khi quỹ đạo dự phóng của 1 robot đi qua vùng có mật độ vượt ngưỡng an toàn θ

    Mở rộng: − W7*Urgency — ưu tiên kho có chuyến sát hạn. Chỉ có tác dụng khi hàng đợi
    lệnh cung cấp urgency() (core/supply_queue.py); nơi khác bằng 0, kết quả như cũ.
    """
    def __init__(self, app):
        self.app = app
        self.coop = app.coop_manager

        self.num_particles = 20
        self.iterations = 20
        self.mutation_rate = 0.20

        # Trọng số Fitness
        self.w1 = FITNESS_W1                    # Total
        self.w2 = FITNESS_W2                    # Max
        self.beta_dup_pickup = FITNESS_W3       # Dup
        self.gamma_congestion = FITNESS_W4      # Cong_sum
        self.w5_col = FITNESS_W5                # Col
        self.w6_traffic = FITNESS_W6            # Traffic_Penalty
        self.w7_urgency = FITNESS_W7            # Urgency
        self.theta = TRAFFIC_THETA              # θ — ngưỡng mật độ an toàn
        self.horizon = CONGESTION_HORIZON       # H — số bước dự báo cho Cong_sum

        self._traj_cache = {}
        self._traffic_penalty_cache = {}

    def build_scenarios(self):
        scenarios = []
        urgency = getattr(self.app.order_queue, 'urgency', None)
        for p in settings.PICKUP_NODES:
            if self.app.order_queue is not None and not self.app.order_queue.available(p):
                continue
            logical_id = self.app.pickup_orders.get(p, 1)
            scenarios.append({'pickup': p, 'logical_id': logical_id, 'urgency': urgency(p) if urgency else 0.0})
        return scenarios

    def _best_delivery_node(self, pickup, logical_id):
        candidates = settings.CONFIG_DELIVERY_LOCATIONS.get(logical_id, [])
        if not candidates:
            return None, 9999
        sim_start = (pickup[0], pickup[1], 'N')
        best_node, best_dist = None, 9999
        for d in candidates:
            dist = self.coop.get_heuristic(sim_start, d)
            if dist < best_dist:
                best_dist, best_node = dist, d
        return best_node, best_dist

    def _congestion_score(self, pickup, now_t, exclude_name=None):
        px, py = pickup
        c = 0
        for name, r in self.app.robots.items():
            if name == exclude_name:
                continue
            if (r.x, r.y) == pickup:
                c += 30
            if r.target_node == pickup and r.state in ["TO_PICKUP", "PICKING"]:
                dist = abs(r.x - px) + abs(r.y - py)
                if dist <= 3:
                    c += 25
                elif dist <= 6:
                    c += 15
                else:
                    c += 5
            if getattr(r, 'current_job_pickup', None) == pickup:
                c += 20
        logical_id = self.app.pickup_orders.get(pickup, 1)
        delivery_locs = settings.CONFIG_DELIVERY_LOCATIONS.get(logical_id, [])
        for d in delivery_locs:
            for name, r in self.app.robots.items():
                if name == exclude_name:
                    continue
                if (r.x, r.y) == d and r.state in ["TO_DELIVERY", "DROPPING"]:
                    c += 10
        for dt in range(1, self.horizon + 1):
            key = (px, py, now_t + dt)
            if key in self.coop.reservations and self.coop.reservations[key] != exclude_name:
                c += 2
        return c

    def _robot_cost(self, robot, scenario, now_t):
        # Ghi nhớ trong ĐÚNG MỘT lượt run(): trong một lượt vị trí robot và bảng
        # đặt chỗ không đổi nên kết quả y hệt tính lại; PSO gọi lại cùng cặp
        # (robot, kịch bản) hàng trăm lần qua các hạt/vòng lặp.
        cache = getattr(self, '_cost_cache', None)
        key = (robot.name, scenario['pickup'], scenario['logical_id'], now_t)
        if cache is not None and key in cache:
            return cache[key]
        pickup = scenario['pickup']
        logical_id = scenario['logical_id']
        energy = getattr(self.app, 'energy', None)
        if energy is not None and not energy.can_serve(robot, pickup, logical_id):
            return 1e9, 999999  # không đủ pin cho cả chuyến
        d1 = self.coop.get_heuristic((robot.x, robot.y, robot.heading), pickup)
        if d1 >= 9999:
            return 1e9, 999999  # unreachable
        _, d2 = self._best_delivery_node(pickup, logical_id)
        cong = self._congestion_score(pickup, now_t, robot.name)
        result = (d1 + d2, cong)
        if cache is not None:
            cache[key] = result
        return result

    def _get_trajectory(self, robot, scenario_idx, scenario):
        key = (robot.name, scenario_idx)
        if key in self._traj_cache:
            return self._traj_cache[key]
        pickup = scenario['pickup']
        logical_id = scenario['logical_id']
        leg1 = self.coop.get_shortest_path_cells((robot.x, robot.y, robot.heading), pickup)
        if not leg1:
            traj = [(robot.x, robot.y)]
            self._traj_cache[key] = traj
            return traj
        traj = list(leg1)
        delivery_node, _ = self._best_delivery_node(pickup, logical_id)
        if delivery_node is not None:
            leg2 = self.coop.get_shortest_path_cells((pickup[0], pickup[1], 'N'), delivery_node)
            if leg2:
                traj.extend(leg2[1:])
        self._traj_cache[key] = traj
        return traj

    def _get_traffic_penalty(self, robot, scenario_idx, scenario, now_t):
        key = (robot.name, scenario_idx)
        if key in self._traffic_penalty_cache:
            return self._traffic_penalty_cache[key]
        traj = self._get_trajectory(robot, scenario_idx, scenario)
        penalty = 0.0
        NEI = [(0, 0), (1, 0), (-1, 0), (0, 1), (0, -1)]
        reservations = self.coop.reservations
        for t, (vx, vy) in enumerate(traj):
            abs_tick = (getattr(self, '_now_t', None) if getattr(self, '_now_t', None) is not None else now_t) + t
            names_here = set()
            for dx, dy in NEI:
                nm = reservations.get((vx + dx, vy + dy, abs_tick))
                if nm:
                    names_here.add(nm)
            names_here.discard(robot.name)
            density = len(names_here)
            if density > self.theta:
                penalty += (density - self.theta)
        self._traffic_penalty_cache[key] = penalty
        return penalty

    def _calculate_fitness(self, assignment, robots, scenarios, now_t):
        pickups = []
        cong_sum = 0.0
        total = 0.0
        max_cost = 0.0
        traffic_penalty = 0.0
        trajectories = []

        for i, s_idx in enumerate(assignment):
            robot = robots[i]
            scenario = scenarios[s_idx]
            base_cost, cong = self._robot_cost(robot, scenario, now_t)
            cong_sum += cong
            total += base_cost
            if base_cost > max_cost:
                max_cost = base_cost
            pickups.append(scenario['pickup'])
            traffic_penalty += self._get_traffic_penalty(robot, s_idx, scenario, now_t)
            trajectories.append(self._get_trajectory(robot, s_idx, scenario))

        dup = len(pickups) - len(set(pickups))
        # Mỗi kho tính một lần: hai xe cùng tới một kho không được thưởng gấp đôi.
        urgency = sum({scenarios[s]['pickup']: scenarios[s].get('urgency', 0.0) for s in assignment}.values())

        col = 0
        n = len(trajectories)
        if n > 1:
            tmax = max(len(t) for t in trajectories) - 1
            for t in range(tmax + 1):
                occupied = set()
                for traj in trajectories:
                    idx = min(t, len(traj) - 1)
                    occupied.add(traj[idx])
                col += (n - len(occupied))

        return (self.w1 * total) + (self.w2 * max_cost) + \
               (self.beta_dup_pickup * dup) + (self.gamma_congestion * cong_sum) + \
               (self.w5_col * col) + (self.w6_traffic * traffic_penalty) - \
               (self.w7_urgency * urgency)

    def _greedy_assignment(self, robots, scenarios, scenarios_by_pickup, now_t):
        if not robots or not scenarios:
            return []
        cost_of = {}
        for i, r in enumerate(robots):
            for j, s in enumerate(scenarios):
                cost_of[(i, j)] = self._robot_cost(r, s, now_t)[0]

        out = []
        for cheapest_first in (True, False):
            sign = 1 if cheapest_first else -1
            order = sorted(range(len(robots)),
                           key=lambda i: sign * min(cost_of[(i, j)]
                                                    for j in range(len(scenarios))))
            used_pickup = set()
            slot = {}
            for i in order:
                best_j, best_c = None, float('inf')
                for j, s in enumerate(scenarios):
                    if s['pickup'] in used_pickup:
                        continue
                    if cost_of[(i, j)] < best_c:
                        best_c, best_j = cost_of[(i, j)], j
                if best_j is None:
                    best_j = min(range(len(scenarios)), key=lambda j: cost_of[(i, j)])
                else:
                    used_pickup.add(scenarios[best_j]['pickup'])
                slot[i] = best_j
            out.append([slot[i] for i in range(len(robots))])
        return out

    def _repair(self, assign, scenarios_count):
        for i in range(len(assign)):
            if assign[i] < 0: assign[i] = 0
            if assign[i] >= scenarios_count: assign[i] = scenarios_count - 1
        return assign

    def run(self, idle_robots, now_t):
        try:
            return self._run(idle_robots, now_t)
        finally:
            self._cost_cache = None

    def _run(self, idle_robots, now_t):
        self._cost_cache = {}
        self._now_t = now_t
        self._traj_cache.clear()
        self._traffic_penalty_cache.clear()

        scenarios = self.build_scenarios()
        if not idle_robots or not scenarios:
            return {}

        robots = sorted(idle_robots, key=lambda r: r.name)
        k = min(len(robots), len(settings.PICKUP_NODES))
        robots = robots[:k]
        S = len(scenarios)

        if k == 1:
            robot = robots[0]
            best_idx = 0
            best_cost = float('inf')
            for i in range(S):
                cost, cong = self._robot_cost(robot, scenarios[i], now_t)
                traffic_penalty = self._get_traffic_penalty(robot, i, scenarios[i], now_t)
                fit = (self.w1 + self.w2) * cost + self.gamma_congestion * cong + \
                      self.w6_traffic * traffic_penalty - \
                      self.w7_urgency * scenarios[i].get('urgency', 0.0)
                if fit < best_cost:
                    best_cost = fit
                    best_idx = i
            return {robot.name: scenarios[best_idx]}

        scenarios_by_pickup = {}
        for idx, sc in enumerate(scenarios):
            p = sc['pickup']
            if p not in scenarios_by_pickup:
                scenarios_by_pickup[p] = []
            scenarios_by_pickup[p].append(idx)
        unique_pickups = list(scenarios_by_pickup.keys())

        gbest_a = None
        gbest_fit = float('inf')
        particles = []

        seeded = self._greedy_assignment(robots, scenarios, scenarios_by_pickup, now_t)

        # 1. Init Population
        for pi in range(self.num_particles):
            if pi < len(seeded):
                a = seeded[pi][:]
            elif k <= len(unique_pickups):
                chosen = random.sample(unique_pickups, k)
                a = [random.choice(scenarios_by_pickup[p]) for p in chosen]
                random.shuffle(a)
            else:
                a = random.sample(range(S), k) if S >= k else [random.randrange(S) for _ in range(k)]

            fit = self._calculate_fitness(a, robots, scenarios, now_t)
            if fit < gbest_fit:
                gbest_fit = fit
                gbest_a = a[:]

            particles.append({
                'a': a,
                'pbest_a': a[:],
                'pbest_fit': fit,
            })

        # 2. Main Loop
        for _ in range(self.iterations):
            for p in particles:
                a = p['a'][:]
                pbest_a = p['pbest_a']

                for i in range(k):
                    if random.random() < 0.4:
                        a[i] = pbest_a[i]
                    elif random.random() < 0.4:
                        a[i] = gbest_a[i]

                if random.random() < self.mutation_rate:
                    mut_type = random.random()
                    if mut_type < 0.4:
                        idx = random.randrange(k)
                        curr_p = scenarios[a[idx]]['pickup']
                        options = scenarios_by_pickup.get(curr_p, [])
                        if len(options) > 1:
                            a[idx] = random.choice(options)
                    elif mut_type < 0.8:
                        i1, i2 = random.randrange(k), random.randrange(k)
                        a[i1], a[i2] = a[i2], a[i1]
                    else:
                        a[random.randrange(k)] = random.randrange(S)

                a = self._repair(a, S)
                new_fit = self._calculate_fitness(a, robots, scenarios, now_t)
                p['a'] = a

                if new_fit < p['pbest_fit']:
                    p['pbest_fit'] = new_fit
                    p['pbest_a'] = a[:]
                    if new_fit < gbest_fit:
                        gbest_fit = new_fit
                        gbest_a = a[:]

        if gbest_a is None:
            return {}
        return {robots[i].name: scenarios[gbest_a[i]] for i in range(k)}
