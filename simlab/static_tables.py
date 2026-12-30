# ============================================================
# SIMLAB | Bảng chỉ phụ thuộc BẢN ĐỒ — tính một lần, lúc chạy chỉ tra
# ============================================================
"""Cùng kết quả với code mode REAL tới từng bit, chạy nhanh hơn trên map lớn.
algorithms/ (mode REAL) GIỮ NGUYÊN; bảng được gắn vào planner của phiên mô phỏng
khi bật PSO tăng tốc (simlab.algorithms.make_algorithm(fast=True)).

Đo 19/10 trước khi có bảng: map 32x32/40 xe tick đầu 2.7s; map 89x89/120 xe tick
đầu > 3 phút. Nguyên nhân: các phép chỉ phụ thuộc bản đồ bị tính lại liên tục.

  S1  (trạm, địa chỉ) -> ô trả gần nhất + khoảng cách
      = PSO_TaskAllocator._best_delivery_node; gốc tính lại cho TỪNG cặp (xe, trạm).
  S2  quỹ đạo dự phóng trạm -> ô trả đó (chặng 2 trong Col / Traffic_Penalty)
      = get_shortest_path_cells((trạm, 'N'), ô trả); một lượt BFS phủ cả map mỗi trạm.
  S3  khoảng cách trạm -> mọi ô trả (FleetManager.resolve_best_delivery_node khi xe
      đứng tại trạm lúc bốc hàng); dùng chung số liệu của S1.
  S5  bảng "mọi ô -> một đích" của get_heuristic: gốc giữ tối đa 256 đích (LRU) nên
      trên map lớn bị đẩy ra rồi tính lại liên tục. Ở đây: bảng của trạm nhận tính
      sẵn, bảng của đích khác tính khi cần và KHÔNG bao giờ bỏ (mảng 2 byte/ô).
  S6  quỹ đạo dự phóng xe -> trạm (chặng 1): MỘT lượt BFS từ (ô, hướng) của xe ra
      đường tới MỌI trạm, nhớ theo (ô, hướng) xuất phát (xe rảnh hay đứng ở ô trả).
  A6  bảng chuyển trạng thái (ô, hướng) -> bước kế, lập một lần: BFS quỹ đạo đọc bảng
      thay vì gọi TrafficManager.is_valid_move hàng triệu lần (đáp án chỉ phụ thuộc map).
  (A5 — điểm ùn tắc theo sổ "ô -> xe đang trả hàng" — nằm ở simlab.fast_pso.)

Vì sao trùng kết quả:
  - Khoảng cách: BFS xuôi từ trạm và BFS ngược từ đích đều là số bước ngắn nhất
    trên cùng đồ thị có hướng (get_valid_neighbors); không tới được -> 9999.
  - Quỹ đạo: BFS cùng thứ tự mở rộng (F, rồi L, rồi R) như get_shortest_path_cells;
    bản gốc dừng khi LẤY RA trạng thái đầu tiên ở ô đích — BFS phủ hết map vẫn lấy
    ra trạng thái đó đúng lúc ấy với cùng cha, nên đường lần ngược y hệt.
  - Chọn ô trả: cùng danh sách ứng viên, cùng thứ tự, cùng phép so '<'."""
from array import array
from collections import OrderedDict, deque

import config.settings as settings

_UNREACHED = 0xFFFF
_DIR = {'N': (0, 1), 'E': (1, 0), 'S': (0, -1), 'W': (-1, 0)}
_LEFT = {'N': 'W', 'W': 'S', 'S': 'E', 'E': 'N'}
_RIGHT = {'N': 'E', 'E': 'S', 'S': 'W', 'W': 'N'}
START_TREE_CACHE = 4096        # số (ô, hướng) xuất phát nhớ đường tới mọi trạm (S6)


class StaticTables:
    # Bật/tắt từng phần (đo tác dụng riêng từng bước; mặc định bật hết).
    PINNED_HEURISTIC = True        # S5
    START_TREES = True             # S6

    def __init__(self, planner):
        from algorithms.coop_astar import CooperativePlanner
        self.planner = planner
        self.traffic = planner.traffic_mgr
        self.n = settings.GRID_N
        self.pickups = [tuple(p) for p in settings.PICKUP_NODES]
        self._pickup_set = set(self.pickups)
        self.deliveries = {tuple(d) for cells in settings.CONFIG_DELIVERY_LOCATIONS.values() for d in cells}
        # Chỉ thay các hàm GỐC của CooperativePlanner (lớp con tự viết lại thì giữ nguyên).
        cls = type(planner)
        self._own_heuristic = cls.get_heuristic is CooperativePlanner.get_heuristic \
            and planner._reverse_neighbors is not None          # chế độ lười (map > 400 ô)
        self._own_paths = cls.get_shortest_path_cells is CooperativePlanner.get_shortest_path_cells
        self._original_paths = planner.get_shortest_path_cells
        self._target_rows = {}
        self._start_trees = OrderedDict()

        # A6: bảng chuyển trạng thái (ô, hướng) -> bước kế, đúng thứ tự của
        # get_shortest_path_cells (đi thẳng nếu luật cho phép, rồi quay trái, quay phải).
        self._next = {}
        valid = self.traffic.is_valid_move
        for x in range(self.n):
            for y in range(self.n):
                for h, (dx, dy) in _DIR.items():
                    steps = []
                    if valid((x, y), (x + dx, y + dy))[0]:
                        steps.append((x + dx, y + dy, h))
                    steps.append((x, y, _LEFT[h]))
                    steps.append((x, y, _RIGHT[h]))
                    self._next[(x, y, h)] = tuple(steps)

        # S1 + S3: khoảng cách xuôi trạm -> mọi ô trả.
        self.pickup_to_delivery = {p: self._forward_distances(p) for p in self.pickups}
        # S1: (trạm, địa chỉ) -> (ô trả, khoảng cách), đúng luật chọn của bản gốc.
        self.best_delivery = {}
        for p in self.pickups:
            row = self.pickup_to_delivery[p]
            for code, candidates in settings.CONFIG_DELIVERY_LOCATIONS.items():
                best_node, best_dist = None, 9999
                for d in candidates:
                    dist = row.get(tuple(d), 9999)
                    if dist < best_dist:
                        best_dist, best_node = dist, d
                self.best_delivery[(p, code)] = (best_node, best_dist) if candidates else (None, 9999)
        # S2: chặng 2 trạm -> ô trả đã chọn, nạp thẳng vào bộ nhớ quỹ đạo của planner.
        if self._own_paths:
            for p in self.pickups:
                goals = {node for (pp, _code), (node, _d) in self.best_delivery.items()
                         if pp == p and node is not None}
                paths = self._paths_from((p[0], p[1], 'N'), goals)
                for goal in goals:
                    planner._path_cells_cache[(p[0], p[1], 'N', tuple(goal))] = paths.get(tuple(goal))
        # S5: bảng "mọi ô -> trạm" tính sẵn.
        self.pinned = self._own_heuristic and self.PINNED_HEURISTIC
        if self.pinned:
            for p in self.pickups:
                self._target_row(p)
            planner.get_heuristic = self.heuristic
        # S6: chặng 1 xe -> trạm.
        if self._own_paths and self.START_TREES:
            planner.get_shortest_path_cells = self.shortest_path_cells
        planner.static_tables = self

    # ------------------------------------------------------------------
    # Khoảng cách
    # ------------------------------------------------------------------
    def _forward_distances(self, source):
        """BFS xuôi trên lưới ô: {ô trả: số bước} (chỉ giữ ô trả cho gọn)."""
        seen, pending = {source: 0}, deque([source])
        while pending:
            node = pending.popleft()
            for neighbor, _ in self.traffic.get_valid_neighbors(*node):
                if neighbor not in seen:
                    seen[neighbor] = seen[node] + 1
                    pending.append(neighbor)
        return {cell: dist for cell, dist in seen.items() if cell in self.deliveries}

    def _target_row(self, target):
        row = self._target_rows.get(target)
        if row is None:
            n = self.n
            row = array('H', [_UNREACHED]) * (n * n)
            row[target[0] * n + target[1]] = 0
            reverse = self.planner._reverse_neighbors
            pending = deque([target])
            while pending:
                node = pending.popleft()
                step = row[node[0] * n + node[1]] + 1
                for previous in reverse.get(node, ()):
                    index = previous[0] * n + previous[1]
                    if row[index] == _UNREACHED:
                        row[index] = step
                        pending.append(previous)
            self._target_rows[target] = row
        return row

    def heuristic(self, start_pose, target_xy):
        """= CooperativePlanner.get_heuristic (chế độ lười), không bao giờ bỏ bảng."""
        sx, sy = start_pose[0], start_pose[1]
        target = tuple(target_xy)
        n = self.n
        if not (0 <= target[0] < n and 0 <= target[1] < n):
            return 9999 if (sx, sy) != target else 0
        if not (0 <= sx < n and 0 <= sy < n):
            return 9999
        value = self._target_row(target)[sx * n + sy]
        return 9999 if value == _UNREACHED else value

    # ------------------------------------------------------------------
    # Quỹ đạo dự phóng (bỏ qua đặt chỗ) — cùng thứ tự BFS với get_shortest_path_cells
    # ------------------------------------------------------------------
    def _paths_from(self, start, goals):
        """BFS trên (x, y, hướng) từ `start` phủ cả map; {ô đích: danh sách ô} cho mọi
        ô trong `goals` tới được (đích không tới được: không có khoá -> None)."""
        sx, sy, _sh = start
        goals = {tuple(g) for g in goals}
        found = {}
        if (sx, sy) in goals:
            found[(sx, sy)] = start
        queue = deque([start])
        came_from = {start: None}
        transitions = self._next
        while queue and len(found) < len(goals):
            state = queue.popleft()
            cell = (state[0], state[1])
            if cell in goals and cell not in found:
                found[cell] = state
            steps = transitions.get(state)
            if steps is None:                       # ngoài bảng (không xảy ra trong map)
                steps = self._steps_of(state)
            for nstate in steps:
                if nstate not in came_from:
                    came_from[nstate] = state
                    queue.append(nstate)
        paths = {}
        for goal, state in found.items():
            if goal == (sx, sy):
                paths[goal] = [(sx, sy)]
                continue
            states = []
            while state is not None:
                states.append(state)
                state = came_from[state]
            states.reverse()
            paths[goal] = [(x, y) for (x, y, _h) in states]
        return paths

    def _steps_of(self, state):
        x, y, h = state
        dx, dy = _DIR[h]
        steps = []
        if self.traffic.is_valid_move((x, y), (x + dx, y + dy))[0]:
            steps.append((x + dx, y + dy, h))
        steps.append((x, y, _LEFT[h]))
        steps.append((x, y, _RIGHT[h]))
        return tuple(steps)

    def shortest_path_cells(self, start_pose, goal_xy):
        """= CooperativePlanner.get_shortest_path_cells. Đích là trạm nhận: một BFS từ
        (ô, hướng) xuất phát ra đường tới MỌI trạm, nhớ theo (ô, hướng)."""
        goal = tuple(goal_xy)
        if goal not in self._pickup_set:
            return self._original_paths(start_pose, goal_xy)
        sh = start_pose[2] if len(start_pose) > 2 else 'N'
        start = (start_pose[0], start_pose[1], sh)
        tree = self._start_trees.get(start)
        if tree is None:
            tree = self._start_trees[start] = self._paths_from(start, self._pickup_set)
            if len(self._start_trees) > START_TREE_CACHE:
                self._start_trees.popitem(last=False)
        else:
            self._start_trees.move_to_end(start)
        return tree.get(goal)
