# ============================================================
# COOPERATIVE A* | CooperativePlanner
# ============================================================
import heapq
from collections import deque, OrderedDict

from config.settings import CA_FOLLOW_GAP_CELLS, CA_MAX_DEPTH

# Map lớn hơn ngưỡng này (số ô) KHÔNG tiền tính BFS mọi cặp ô — bảng đó là O(N²):
# 50x50 = 2500 ô → 6,25 triệu mục, vừa chậm khởi động vừa ngốn RAM. Thay vào đó
# tính lười BFS NGƯỢC từ từng đích khi cần và giữ trong cache LRU. Map ≤ 20x20
# (400 ô — gồm map chuẩn 11x11) đi đúng đường cũ, kết quả không đổi.
_LAZY_HEURISTIC_NODES = 400
_LAZY_HEURISTIC_CACHE = 256


class CooperativePlanner:
    def __init__(self, grid_n, traffic_mgr):
        self.grid_n = grid_n
        self.traffic_mgr = traffic_mgr
        # Số tick mà 1 hành động chiếm trên trục thời gian đặt chỗ.
        # =1: mô hình cũ (1 hành động = 1 tick) — dùng cho SIMULATION, giữ nguyên.
        # =REAL_ACTION_TICKS: MODE REAL đặt lại để bảng đặt chỗ khớp thời gian vật lý.
        self.action_ticks = 1
        # Reservation Table: Key=(x, y, t), Value=RobotName
        self.reservations = {}
        # ADG (Action Dependency Graph) — THỨ TỰ dự kiến robot vào từng ô theo kế hoạch.
        self.cell_seq = {}
        # Cache BFS: Key=(start_tuple, end_tuple), Value=Distance
        self.bfs_cache = {}
        # Cache quỹ đạo dự phóng (không xét reservation) cho fitness function
        self._path_cells_cache = {}
        self.all_nodes = [(x, y) for x in range(grid_n) for y in range(grid_n)]
        # Pre-compute BFS cho toàn map (vì map nhỏ 11x11)
        self.precompute_all_pairs()

    def precompute_all_pairs(self):
        # Tính khoảng cách thực tế từ mọi ô đến mọi ô dựa trên luật giao thông dùng tính heuristic
        self._target_distances = OrderedDict()
        self._reverse_neighbors = None
        if len(self.all_nodes) > _LAZY_HEURISTIC_NODES:
            self._reverse_neighbors = {node: [] for node in self.all_nodes}
            for node in self.all_nodes:
                for target, _ in self.traffic_mgr.get_valid_neighbors(*node):
                    self._reverse_neighbors.setdefault(target, []).append(node)
            return
        for start_node in self.all_nodes:
            self._bfs_from_source(start_node)

    def _bfs_from_source(self, start_node):
        q = deque([(start_node, 0)])
        visited = {start_node: 0}
        while q:
            (cx, cy), dist = q.popleft()
            self.bfs_cache[(start_node, (cx, cy))] = dist
            # Lấy hàng xóm hợp lệ theo luật giao thông
            neighbors = self.traffic_mgr.get_valid_neighbors(cx, cy)
            for (nx, ny), _ in neighbors:
                if (nx, ny) not in visited:
                    visited[(nx, ny)] = dist + 1
                    q.append(((nx, ny), dist + 1))
        # Fill các điểm không đến được bằng vô cực
        for target in self.all_nodes:
            if (start_node, target) not in self.bfs_cache:
                self.bfs_cache[(start_node, target)] = 9999

    def get_heuristic(self, start_pose, target_xy):
        # start_pose có thể là (x,y,h) hoặc (x,y)
        sx, sy = start_pose[0], start_pose[1]
        if self._reverse_neighbors is not None:
            target_xy = tuple(target_xy)
            distances = self._target_distances.get(target_xy)
            if distances is None:
                # BFS NGƯỢC từ đích = khoảng cách mọi ô TỚI đích theo luật một chiều.
                distances = {target_xy: 0}
                pending = deque([target_xy])
                while pending:
                    node = pending.popleft()
                    for previous in self._reverse_neighbors.get(node, ()):
                        if previous not in distances:
                            distances[previous] = distances[node] + 1
                            pending.append(previous)
                self._target_distances[target_xy] = distances
                if len(self._target_distances) > _LAZY_HEURISTIC_CACHE:
                    self._target_distances.popitem(last=False)
            self._target_distances.move_to_end(target_xy)
            return distances.get((sx, sy), 9999)
        return self.bfs_cache.get(((sx, sy), target_xy), abs(sx - target_xy[0]) + abs(sy - target_xy[1]))

    def clear_reservation(self, robot_name, keep_current_time=None, keep_pos=None):
        self.cell_seq.pop(robot_name, None)
        keys_to_remove = [k for k, v in self.reservations.items() if v == robot_name]
        for k in keys_to_remove:
            if keep_current_time is not None and keep_pos is not None:
                # Giữ lại reservation cho vị trí hiện tại và các tick kế tiếp
                if k[0] == keep_pos[0] and k[1] == keep_pos[1] and k[2] >= keep_current_time:
                    continue
            del self.reservations[k]

    def clear_old_reservations(self, current_time, robot_positions=None):
        """Xóa đặt chỗ HOÀN TOÀN theo TIẾN ĐỘ VẬT LÝ — KHÔNG còn điều kiện tick."""
        if robot_positions is None:
            keys_to_remove = [k for k in self.reservations if k[2] < current_time]
        else:
            purge_before = {}
            for owner, seq in self.cell_seq.items():
                pos = robot_positions.get(owner)
                if not seq or pos is None:
                    continue
                t_cur = seq.get(pos)
                if t_cur is None:
                    continue
                earlier = [t for t in seq.values() if t < t_cur]
                purge_before[owner] = max(earlier) if earlier else None

            keys_to_remove = []
            for k, owner in self.reservations.items():
                thr = purge_before.get(owner)
                if thr is None:
                    continue
                seq = self.cell_seq.get(owner)
                t_cell = seq.get((k[0], k[1])) if seq else None
                if t_cell is None:
                    continue
                if t_cell < thr:
                    keys_to_remove.append(k)
        for k in keys_to_remove:
            del self.reservations[k]

    def shift_reservations(self, robot_name, delta, current_pos):
        """DỜI LỊCH sau khi phanh: robot bị phanh `delta` tick rồi được !K nên
        nó TRỄ `delta` tick so với kế hoạch."""
        if delta <= 0:
            return
        seq = self.cell_seq.get(robot_name)
        if not seq:
            return
        t_cur = seq.get(current_pos)
        if t_cur is None:
            return
        items = [(k, v) for k, v in self.reservations.items() if v == robot_name]
        for (x, y, t), v in items:
            tc = seq.get((x, y))
            if tc is not None and tc < t_cur:
                continue
            del self.reservations[(x, y, t)]
            key2 = (x, y, t + delta)
            if self.reservations.get(key2) in (None, robot_name):
                self.reservations[key2] = v
        for c, tc in list(seq.items()):
            if tc >= t_cur:
                seq[c] = tc + delta

    def reserve_path(self, robot_name, path_states, start_time, start_pos=None):
        A = max(1, self.action_ticks)
        prev_t = None
        if start_pos:
            sx, sy, sh, st = start_pos
            self.reservations[(sx, sy, st)] = robot_name
            prev_t = st
        for (x, y, h, t) in path_states:
            lo = (prev_t + 1) if prev_t is not None else t
            for tt in range(lo, t + 1):
                self.reservations[(x, y, tt)] = robot_name
            prev_t = t
        if path_states:
            last_x, last_y, _, last_t = path_states[-1]
            STEPS_WAIT = max(2, A)
            for i in range(1, STEPS_WAIT + 1):
                self.reservations[(last_x, last_y, last_t + i)] = robot_name

        seq = {}
        if start_pos:
            sx, sy, _sh, st = start_pos
            seq[(sx, sy)] = st
        for (x, y, _h, t) in path_states:
            if (x, y) not in seq or t < seq[(x, y)]:
                seq[(x, y)] = t
        self.cell_seq[robot_name] = seq

    def find_path_space_time(self, start_pose, target_xy, current_time, robot_name,
                             max_depth=CA_MAX_DEPTH, blocked_cells=None):
        if blocked_cells is None:
            blocked_cells = set()
        sx, sy, sh = start_pose
        # Đích đang bị xe khác ĐỨNG chiếm: bước MOVE không bao giờ được vào ô đó
        # nên kết quả chắc chắn là không tìm thấy — trả ngay thay vì vét cạn tới
        # max_depth (lần tìm thất bại là loại đắt nhất). Kết quả y hệt cũ.
        if tuple(target_xy) in blocked_cells and (sx, sy) != tuple(target_xy):
            return None, None
        if self.get_heuristic((sx, sy), target_xy) >= 9999:
            return None, None
        queue = [(0, 0, sx, sy, sh, current_time, [], [])]
        visited = {}
        DIR = {'N': (0, 1), 'E': (1, 0), 'S': (0, -1), 'W': (-1, 0)}
        LEFT = {'N': 'W', 'W': 'S', 'S': 'E', 'E': 'N'}
        RIGHT = {'N': 'E', 'E': 'S', 'S': 'W', 'W': 'N'}
        A = max(1, self.action_ticks)
        G = max(1, CA_FOLLOW_GAP_CELLS)

        def busy(key):
            owner = self.reservations.get(key)
            return owner is not None and owner != robot_name
            
        while queue:
            f, g, cx, cy, ch, ct, path, states = heapq.heappop(queue)
            if g > max_depth:
                continue
            if (cx, cy) == target_xy:
                is_safe = True
                for i in range(1, max(5, A + 2)):
                    if busy((cx, cy, ct + i)):
                        is_safe = False; break
                if is_safe:
                    return path, states
            state_key = (cx, cy, ch, ct)
            if state_key in visited and visited[state_key] <= g:
                continue
            visited[state_key] = g
            
            # --- OPTION 1: DI CHUYỂN (MOVE) ---
            dx, dy = DIR[ch]
            nx, ny = cx + dx, cy + dy
            allowed, penalty = self.traffic_mgr.is_valid_move((cx, cy), (nx, ny))
            if allowed and (nx, ny) not in blocked_cells:
                t_arr = ct + A
                lo = ct + 1 - (G - 1) * A
                dest_free = all(
                    not busy((nx, ny, tt))
                    for tt in range(lo, t_arr + 1)
                )
                if dest_free:
                    new_g = g + penalty
                    h = self.get_heuristic((nx, ny), target_xy)
                    new_f = new_g + h
                    new_cmds = path + ['F']
                    new_states = states + [(nx, ny, ch, t_arr)]
                    heapq.heappush(queue, (new_f, new_g, nx, ny, ch, t_arr, new_cmds, new_states))
                    
            # --- OPTION 2: XOAY (TURN) ---
            if not (path and path[-1] in ('L', 'R')):
                for turn_cmd, next_h in [('L', LEFT[ch]), ('R', RIGHT[ch])]:
                    t_arr = ct + A
                    if all(not busy((cx, cy, tt))
                           for tt in range(ct + 1, t_arr + 1)):
                        new_g = g + 1
                        h = self.get_heuristic((cx, cy), target_xy)
                        new_f = new_g + h
                        new_cmds = path + [turn_cmd]
                        new_states = states + [(cx, cy, next_h, t_arr)]
                        heapq.heappush(queue, (new_f, new_g, cx, cy, next_h, t_arr, new_cmds, new_states))
                        
        return None, None

    # ============================================================
    # DỰ PHÓNG QUỸ ĐẠO (không xét reservation) — dùng cho Fitness Col/Traffic_Penalty
    # ============================================================
    def get_shortest_path_cells(self, start_pose, goal_xy):
        sx, sy = start_pose[0], start_pose[1]
        sh = start_pose[2] if len(start_pose) > 2 else 'N'
        key = (sx, sy, sh, goal_xy)
        if key in self._path_cells_cache:
            return self._path_cells_cache[key]

        if (sx, sy) == goal_xy:
            self._path_cells_cache[key] = [(sx, sy)]
            return self._path_cells_cache[key]

        DIR = {'N': (0, 1), 'E': (1, 0), 'S': (0, -1), 'W': (-1, 0)}
        LEFT = {'N': 'W', 'W': 'S', 'S': 'E', 'E': 'N'}
        RIGHT = {'N': 'E', 'E': 'S', 'S': 'W', 'W': 'N'}

        start_state = (sx, sy, sh)
        queue = deque([start_state])
        came_from = {start_state: None}
        found = None
        while queue:
            cx, cy, ch = queue.popleft()
            if (cx, cy) == goal_xy:
                found = (cx, cy, ch)
                break
            dx, dy = DIR[ch]
            nx, ny = cx + dx, cy + dy
            allowed, _ = self.traffic_mgr.is_valid_move((cx, cy), (nx, ny))
            if allowed:
                nstate = (nx, ny, ch)
                if nstate not in came_from:
                    came_from[nstate] = (cx, cy, ch)
                    queue.append(nstate)
            for next_h in (LEFT[ch], RIGHT[ch]):
                nstate = (cx, cy, next_h)
                if nstate not in came_from:
                    came_from[nstate] = (cx, cy, ch)
                    queue.append(nstate)

        if found is None:
            self._path_cells_cache[key] = None
            return None

        states = []
        cur = found
        while cur is not None:
            states.append(cur)
            cur = came_from[cur]
        states.reverse()
        cells = [(x, y) for (x, y, h) in states]
        self._path_cells_cache[key] = cells
        return cells
