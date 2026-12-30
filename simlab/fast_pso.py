# ============================================================
# SIMLAB | PSO tăng tốc cho quy mô lớn — CHỈ dùng trong mô phỏng
# ============================================================
"""Cùng thuật toán, cùng kết quả, chạy nhanh hơn. algorithms/pso_allocator.py
(mode REAL) GIỮ NGUYÊN.

Đo trên 50 xe / map 26x26: 97% thời gian mô phỏng nằm trong PSO, chủ yếu ở
_calculate_fitness. Hai chỗ tốn:

  1. Gọi lại với CÙNG một phương án: các hạt hội tụ nên một phương án được đánh
     giá hàng chục lần trong một lượt. Trong một lượt run() mọi đầu vào của hàm
     (robot, kịch bản, now_t, bảng đặt chỗ) đều cố định -> nhớ theo phương án.
  2. Đếm xung đột quỹ đạo (Col) bằng vòng Python từng tick, từng xe. Thay bằng
     duyệt CỘT: kéo dài mọi quỹ đạo tới tmax bằng ô cuối (đúng min(t, len-1) của
     bản gốc) rồi zip -> set theo cột.

Các phép cộng dấu phẩy động giữ ĐÚNG thứ tự bản gốc nên kết quả trùng tới từng
bit; không dùng thêm số ngẫu nhiên nào nên chuỗi random của PSO không đổi
(simlab.tests.test_fast_pso kiểm chứng)."""
from algorithms.comparison_allocators import BatchHungarianAllocator, DistancePSOAllocator
from algorithms.pso_allocator import PSO_TaskAllocator


class _StaticDelivery:
    """S1 (simlab.static_tables): (trạm, địa chỉ) -> ô trả gần nhất tra bảng tính sẵn
    thay vì đo lại cho từng cặp (xe, trạm). Không có bảng -> đúng hàm gốc."""

    def _best_delivery_node(self, pickup, logical_id):
        tables = getattr(self.coop, 'static_tables', None)
        if tables is not None:
            hit = tables.best_delivery.get((tuple(pickup), logical_id))
            if hit is not None:
                return hit
        return super()._best_delivery_node(pickup, logical_id)


class _FitnessMemo(_StaticDelivery):
    """Nhớ hàm thích nghi theo phương án trong ĐÚNG MỘT lượt _run()."""

    def _run(self, idle_robots, now_t):
        self._fitness_memo = {}
        try:
            return super()._run(idle_robots, now_t)
        finally:
            self._fitness_memo = None

    def _calculate_fitness(self, assignment, robots, scenarios, now_t):
        memo = getattr(self, '_fitness_memo', None)
        if memo is None:
            return self._fitness(assignment, robots, scenarios, now_t)
        key = tuple(assignment)
        value = memo.get(key)
        if value is None:
            value = memo[key] = self._fitness(assignment, robots, scenarios, now_t)
        return value

    def _fitness(self, assignment, robots, scenarios, now_t):
        return super()._calculate_fitness(assignment, robots, scenarios, now_t)


class FastPSOAllocator(_FitnessMemo, PSO_TaskAllocator):
    def _run(self, idle_robots, now_t):
        self._rows = {}
        self._congestion = {}
        self._unloading_at = None
        try:
            return super()._run(idle_robots, now_t)
        finally:
            self._rows = self._congestion = self._unloading_at = None

    def _unloading_index(self):
        """A5: {ô: [xe đang TO_DELIVERY/DROPPING đứng ở ô đó]} — lập MỘT lần mỗi lượt _run()
        (vị trí và trạng thái xe không đổi trong một lượt), thay cho việc duyệt cả đội
        lại cho từng ô trả của từng trạm."""
        index = getattr(self, '_unloading_at', None)
        if index is None:
            index = {}
            for name, r in self.app.robots.items():
                if r.state in ["TO_DELIVERY", "DROPPING"]:
                    index.setdefault((r.x, r.y), []).append(name)
            if getattr(self, '_congestion', None) is not None:      # đang trong một lượt _run()
                self._unloading_at = index
        return index

    def _congestion_score(self, pickup, now_t, exclude_name=None):
        """PSO_TaskAllocator._congestion_score: điểm là TỔNG SỐ NGUYÊN các phần đóng góp
        của từng xe và từng ô đặt chỗ -> tính tổng một lần mỗi trạm, rồi trừ phần của
        xe bị loại. Kết quả y hệt (phép cộng số nguyên không phụ thuộc thứ tự)."""
        cache = getattr(self, '_congestion', None)
        if cache is None:
            return super()._congestion_score(pickup, now_t, exclude_name)
        entry = cache.get((pickup, now_t))
        if entry is None:
            entry = cache[(pickup, now_t)] = self._congestion_parts(pickup, now_t)
        total, per_robot, reserved_by = entry
        return total - per_robot.get(exclude_name, 0) - 2 * reserved_by.get(exclude_name, 0)

    def _congestion_parts(self, pickup, now_t):
        from config import settings
        px, py = pickup
        per_robot = {}
        for name, r in self.app.robots.items():
            c = 0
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
            per_robot[name] = c
        logical_id = self.app.pickup_orders.get(pickup, 1)
        unloading = self._unloading_index()
        for d in settings.CONFIG_DELIVERY_LOCATIONS.get(logical_id, []):
            for name in unloading.get(tuple(d), ()):
                per_robot[name] += 10
        reserved_by = {}
        reserved = 0
        for dt in range(1, self.horizon + 1):
            key = (px, py, now_t + dt)
            if key in self.coop.reservations:
                owner = self.coop.reservations[key]
                reserved += 1
                reserved_by[owner] = reserved_by.get(owner, 0) + 1
        # exclude_name=None (không loại xe nào) khớp bản gốc: None không phải tên xe.
        return sum(per_robot.values()) + 2 * reserved, per_robot, reserved_by

    def _row(self, robots, i, s_idx, scenarios, now_t):
        """(chi phí, ùn tắc, phạt giao thông, quỹ đạo) của cặp (xe i, kịch bản) — cùng
        giá trị các hàm gốc trả về, tính một lần mỗi lượt."""
        key = (i, s_idx)
        row = self._rows.get(key)
        if row is None:
            robot, scenario = robots[i], scenarios[s_idx]
            base_cost, cong = self._robot_cost(robot, scenario, now_t)
            row = self._rows[key] = (base_cost, cong, scenario['pickup'],
                                     self._get_traffic_penalty(robot, s_idx, scenario, now_t),
                                     self._get_trajectory(robot, s_idx, scenario))
        return row

    def _fitness(self, assignment, robots, scenarios, now_t):
        """PSO_TaskAllocator._calculate_fitness, cùng thứ tự phép tính; Col theo cột."""
        pickups = []
        cong_sum = 0.0
        total = 0.0
        max_cost = 0.0
        traffic_penalty = 0.0
        trajectories = []

        rows = self._rows
        for i, s_idx in enumerate(assignment):
            row = rows.get((i, s_idx)) if rows is not None else None
            if row is None:
                row = self._row(robots, i, s_idx, scenarios, now_t) if rows is not None else None
            if row is None:                    # gọi ngoài _run: đúng đường gốc
                robot, scenario = robots[i], scenarios[s_idx]
                base_cost, cong = self._robot_cost(robot, scenario, now_t)
                row = (base_cost, cong, scenario['pickup'],
                       self._get_traffic_penalty(robot, s_idx, scenario, now_t),
                       self._get_trajectory(robot, s_idx, scenario))
            base_cost, cong, pickup, penalty, trajectory = row
            cong_sum += cong
            total += base_cost
            if base_cost > max_cost:
                max_cost = base_cost
            pickups.append(pickup)
            traffic_penalty += penalty
            trajectories.append(trajectory)

        dup = len(pickups) - len(set(pickups))

        col = 0
        n = len(trajectories)
        if n > 1:
            length = max(len(t) for t in trajectories)
            padded = [traj if len(traj) == length else traj + [traj[-1]] * (length - len(traj))
                      for traj in trajectories]
            for column in zip(*padded):
                col += n - len(set(column))

        return (self.w1 * total) + (self.w2 * max_cost) + \
               (self.beta_dup_pickup * dup) + (self.gamma_congestion * cong_sum) + \
               (self.w5_col * col) + (self.w6_traffic * traffic_penalty)


class FastDistancePSOAllocator(_FitnessMemo, DistancePSOAllocator):
    pass


FAST_ALLOCATORS = {
    PSO_TaskAllocator: FastPSOAllocator,
    DistancePSOAllocator: FastDistancePSOAllocator,
    BatchHungarianAllocator: BatchHungarianAllocator,      # không chạy PSO
}
