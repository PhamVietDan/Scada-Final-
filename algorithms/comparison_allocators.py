# ============================================================
# Allocator SO SÁNH (mốc đối chứng thực nghiệm) — port từ HETHONG/Toàn
# ============================================================
"""Các mốc phân nhiệm theo LÔ, dùng chung kịch bản và bảng khoảng cách với PSO
để so sánh công bằng (simlab):

  DistancePSOAllocator   — PSO bỏ phần cải tiến: giữ tìm kiếm bầy đàn, cân bằng
                           tải và phạt trùng trạm, BỎ phạt ùn tắc / giao thông.
  BatchHungarianAllocator — gán trạm nhận KHÁC NHAU cho cả đàn cùng lúc, tối thiểu
                           TỔNG khoảng cách trên map (Hungarian).

Cả hai kế thừa PSO_TaskAllocator nên FleetManager gọi theo lô (issubclass)."""
from algorithms.pso_allocator import PSO_TaskAllocator
from algorithms.hungarian_allocator import _hungarian_solve
from config import settings


class DistancePSOAllocator(PSO_TaskAllocator):
    """Keep search, load balancing and duplicate constraint; omit traffic penalties."""
    def __init__(self, app):
        super().__init__(app)
        self.gamma_congestion = self.w5_col = self.w6_traffic = 0.0

    def _calculate_fitness(self, assignment, robots, scenarios, now_t):
        costs = [self._robot_cost(robot, scenarios[index], now_t)[0]
                 for robot, index in zip(robots, assignment)]
        pickups = [scenarios[index]['pickup'] for index in assignment]
        return (self.w1 * sum(costs) + self.w2 * max(costs, default=0)
                + self.beta_dup_pickup * (len(pickups) - len(set(pickups))))


class BatchHungarianAllocator(PSO_TaskAllocator):
    """Assign distinct pickup stations jointly, minimizing total map distance."""
    def run(self, idle_robots, now_t):
        self._cost_cache = {}
        try:
            scenarios = self.build_scenarios()
            robots = sorted(idle_robots, key=lambda robot: robot.name)
            pickups = list(dict.fromkeys(scenario['pickup'] for scenario in scenarios))
            if not robots or not pickups:
                return {}
            robots = robots[:min(len(robots), len(settings.PICKUP_NODES))]
            choices, matrix = {}, []
            for row, robot in enumerate(robots):
                costs = []
                for col, pickup in enumerate(pickups):
                    options = [scenario for scenario in scenarios if scenario['pickup'] == pickup]
                    best = min(options, key=lambda scenario: self._robot_cost(robot, scenario, now_t)[0])
                    costs.append(self._robot_cost(robot, best, now_t)[0])
                    choices[row, col] = best
                matrix.append(costs)
            return {robots[row].name: choices[row, col]
                    for row, col in _hungarian_solve(matrix) if matrix[row][col] < 1e9}
        finally:
            self._cost_cache = None
