# ============================================================
# Standard A* Planner — A* KHÔNG cooperative (không đặt chỗ không-thời gian)
# Dùng cho tổ hợp so sánh: A* + PSO cải tiến (simlab, khoá 'a_pso')
# ============================================================
"""Mốc so sánh A*: KHÔNG đặt chỗ tương lai, nhưng vẫn giữ nguyên các lớp an
toàn lúc chạy của fleet/gateway (phanh !B/!K, ô bị xe đứng chiếm).

Kế thừa CooperativePlanner để dùng chung bảng khoảng cách (kể cả chế độ lười
cho map lớn), action_ticks và API reservation mà FleetManager/gateway gọi —
chỉ thay đúng 2 điểm khác biệt về thuật toán:
  - reserve_path: không ghi đặt chỗ → các xe khác KHÔNG né kế hoạch của xe này.
  - find_path_space_time: A* thuần trên (x, y, hướng), bỏ qua đặt chỗ, vẫn tôn
    trọng blocked_cells (ô xe khác đang đứng) như mode thực.
(Port từ HETHONG/Toàn.)"""
import heapq
from itertools import count

from algorithms.coop_astar import CooperativePlanner


class AStarPlanner(CooperativePlanner):
    def reserve_path(self, robot_name, path_states, start_time, start_pos=None):
        pass

    def find_path_space_time(self, start_pose, target_xy, current_time, robot_name,
                             max_depth=200, blocked_cells=None):
        start = tuple(start_pose)
        target_xy = tuple(target_xy)
        if start[:2] == target_xy:
            return [], []
        if self.get_heuristic(start, target_xy) >= 9999:
            return None, None
        blocked = set(blocked_cells or ()) - {start[:2]}
        directions = {'N': (0, 1), 'E': (1, 0), 'S': (0, -1), 'W': (-1, 0)}
        left = {'N': 'W', 'W': 'S', 'S': 'E', 'E': 'N'}
        right = {value: key for key, value in left.items()}
        sequence = count()
        heap = [(self.get_heuristic(start, target_xy), 0, next(sequence), start)]
        costs = {start: 0}
        parents = {}
        while heap:
            _, cost, _, pose = heapq.heappop(heap)
            if cost != costs[pose]:
                continue
            x, y, heading = pose
            if (x, y) == target_xy:
                commands, states = [], []
                while pose != start:
                    previous, command = parents[pose]
                    commands.append(command)
                    states.append((*pose, current_time + costs[pose] * self.action_ticks))
                    pose = previous
                return commands[::-1], states[::-1]
            if cost >= max_depth:
                continue
            successors = [('L', (x, y, left[heading])), ('R', (x, y, right[heading]))]
            dx, dy = directions[heading]
            dest = (x + dx, y + dy)
            allowed, _ = self.traffic_mgr.is_valid_move((x, y), dest)
            if allowed and dest not in blocked:
                successors.insert(0, ('F', (*dest, heading)))
            for command, successor in successors:
                new_cost = cost + 1
                if new_cost < costs.get(successor, float('inf')):
                    costs[successor] = new_cost
                    parents[successor] = pose, command
                    heuristic = self.get_heuristic(successor, target_xy)
                    heapq.heappush(heap, (new_cost + heuristic, new_cost, next(sequence), successor))
        return None, None
