# ============================================================
# IEEE T-ASE 2021 — Liu et al. | Khung thuật toán đối chuẩn cho TN2 (chỉ mô phỏng)
# ============================================================
"""Z. Liu et al., "Prediction, Planning, and Coordination of Thousand-Warehousing-
Robot Networks With Motion and Communication Uncertainties", IEEE T-ASE 18(4), 2021.

Cài làm đối chuẩn (baseline) cho TN2 trên nền tảng simlab. KHÔNG dùng logic của nhóm
(PSO, CA* an toàn, tránh va chạm cục bộ, thoát kẹt, watchdog) và mode REAL không gọi tới
file này. Đặc tả: D:/Multi_robot_system/tich_hop_khung_thuat_toan_ieee2021_liuzhe2021tase.txt.
Theo chốt của Trường, các phần sau làm theo BÀI BÁO thay cho đặc tả: chia sector, hệ đặt
chỗ lối vào, tầm dự báo H, mất kết nối K-step, lập đường mức ô (cục bộ trong sector, lập
lại mỗi bước). Bộ điều phối từng bước nằm ở simlab/ieee2021_fleet.py.

Tầng phân nhiệm — IEEETaskAllocator (mục II, VI; đặc tả phần 1):
  C3  trạm nhận / ô giao chỉ phục vụ 1 xe: không gán trạm đang có xe bốc/dỡ hoặc đã có xe
      khác đặt mục tiêu tới.
  C4  đơn vi phạm C3 nằm lại danh sách chờ — không huỷ, không gán bừa.
  Gán cho xe rảnh GẦN NHẤT (khoảng cách đường đi ngắn nhất trên lưới có hướng).

Tầng sector (mục III-A, IV) — SectorTopology + IEEE2021Planner:
  Chia sector theo C6–C8. Map của nhóm là lưới làn đều chu kỳ 3: mỗi khối 3x3 có đúng MỘT
  giao lộ (cụm 2x2 ô tạo vòng một chiều) và giữa hai khối kề có đúng 1 lối vào + 1 lối ra
  một chiều mỗi hướng -> C6, C7 thoả. C8 không thoả hoàn toàn: trạm nhận và ô giao nằm
  ngay trên làn (ở bài báo trạm nằm trên nhánh rẽ riêng).
  Dự báo lưu lượng (1)-(4), độ nóng (5), trọng số cạnh (6) + FIFO (7), FTEN A* (Algorithm 1)
  với cận dưới d*_je của Proposition 2. ε = 0,5; H = 40; α = β = 0,3; K = 3 (mục VI).

Tầng ô (mục V-A): cooperative A* trên đồ thị không gian - thời gian CỤC BỘ của sector; mỗi
bước lập lại cho mọi xe, mỗi xe chỉ đi 1 bước (rolling). Ràng buộc mục II:
  (1) q_n(k) ≠ q_g(k)      (2) q_n(k+1) ≠ q_g(k)  — ràng buộc thứ hai chống bất định.
CBS trong bài báo chỉ để TĂNG TỐC hội tụ của cooperative A* ("không ảnh hưởng tính tối ưu"),
nên ở đây dùng thẳng cooperative A* theo thứ tự ưu tiên trên vùng nhỏ của sector.
KHÔNG thêm luật nào ngoài bài báo để thuật toán "chạy được" trên nền tảng của nhóm (Trường
chốt 20/10 — đánh giá công bằng). Hai điểm dưới đây chỉ là cách CÀI ĐÚNG bài báo:
  - Ràng buộc (2) đúng nghĩa cho mọi cặp xe: khi lập kế hoạch tuần tự, xe lập sau vừa không
    vào ô xe khác đứng ở k, vừa không đứng ở ô mà xe lập trước định vào ở k+1.
  - Xe của nhóm phải quay 90° tại chỗ (1 bước) mới đổi hướng được; xe của bài báo không quay.
    Khi chờ, xe của bài báo ĐỨNG YÊN -> heuristic tính cả hướng xe để A* chọn đứng chờ, chỉ
    quay khi cần quay để đi tiếp (không quay vòng tại chỗ).

Đơn vị thời gian: 1 bước = 1 slot = action_ticks tick logic (đủ 1 ô hoặc 1 lần quay 90°;
xe của nhóm phải quay tại chỗ, xe trong bài báo thì không)."""
import heapq
import math
from array import array
from collections import defaultdict, deque

import config.settings as settings
from algorithms.coop_astar import CooperativePlanner

# Tham số mục VI của bài báo.
EPSILON = 0.5
HORIZON = 40
ALPHA = 0.3
BETA = 0.3
K_STEP = 3
# Cửa sổ thời gian của cooperative A* cục bộ (bước). Trong sector 3x3 đường tới lối ra dài
# tối đa ~8 bước kể cả quay; cửa sổ dư để còn chỗ đứng chờ xe khác.
LOCAL_WINDOW = 14
LOCAL_EXPANSIONS = 3000

_DIR = {'N': (0, 1), 'E': (1, 0), 'S': (0, -1), 'W': (-1, 0)}
_LEFT = {'N': 'W', 'W': 'S', 'S': 'E', 'E': 'N'}
_RIGHT = {'N': 'E', 'E': 'S', 'S': 'W', 'W': 'N'}
_ORIGIN = object()


# ============================================================
# Phân vùng sector (mục III-A)
# ============================================================
class SectorTopology:
    """Sector = khối block x block ô; id = (x // block) * side + (y // block).
    entries[(i, j)] = (exit, entrance): làn duy nhất từ ô exit ∈ Si sang ô entrance ∈ Sj."""

    def __init__(self, grid_n, traffic, block=3):
        self.n = grid_n
        self.block = block
        self.side = (grid_n + block - 1) // block
        succ, pred = {}, defaultdict(list)
        for x in range(grid_n):
            for y in range(grid_n):
                targets = [tuple(v) for v, _cost in traffic.get_valid_neighbors(x, y)]
                if targets:
                    succ[(x, y)] = targets
                    for v in targets:
                        pred[v].append((x, y))
        self.succ = succ
        self.pred = dict(pred)
        movable = set(succ) | set(pred)
        cells = defaultdict(set)
        for c in movable:
            cells[self.sector_of(*c)].add(c)
        self.cells = {j: frozenset(c) for j, c in cells.items()}
        self.capacity = {j: len(c) for j, c in self.cells.items()}          # C_j = Φ_j·1
        self.entries = {}
        for u in sorted(movable):
            for v in succ.get(u, ()):
                i, j = self.sector_of(*u), self.sector_of(*v)
                if i != j and (i, j) not in self.entries:
                    self.entries[(i, j)] = (u, v)
        self.out_edges, self.in_edges = defaultdict(list), defaultdict(list)
        for (i, j) in sorted(self.entries):
            self.out_edges[i].append(j)
            self.in_edges[j].append(i)
        self.entrance_edge = {entrance: (i, j) for (i, j), (_exit, entrance) in self.entries.items()}
        # Bước tới theo hướng xe: (x, y, h) -> ô kế nếu làn cho phép, None nếu không.
        self.forward = {}
        for (x, y), targets in succ.items():
            for h, (dx, dy) in _DIR.items():
                nxt = (x + dx, y + dy)
                self.forward[(x, y, h)] = nxt if nxt in targets else None
        self.center = {}
        for j, c in self.cells.items():
            sx, sy = divmod(j, self.side)
            corner = (block * sx, block * sy)
            self.center[j] = corner if corner in c else min(c)
        # γ_ij: đường ngắn nhất từ tâm Si tới tâm Sj (mục IV-B).
        self.gamma = {(i, j): self._center_distance(i, j) for (i, j) in self.entries}
        # Vòng giao lộ của từng sector (các ô nằm trên một chu trình trong sector) — chỉ để
        # kiểm tra tiêu chí C6, không dùng khi lập kế hoạch.
        self.loop, self.loop_sector = {}, {}
        for j, region in self.cells.items():
            ring = frozenset(c for c in region if self._on_cycle(c, region))
            if len(ring) > 1:
                self.loop[j] = ring
                for c in ring:
                    self.loop_sector[c] = j
        self.count = self.side * self.side
        self._dstar = {}
        self._dist = {}
        self._paths = {}
        self._approach = {}

    def sector_of(self, x, y):
        return (x // self.block) * self.side + (y // self.block)

    # ---------------- đường đi trong vùng nhỏ ----------------
    def region(self, sector, extra=None):
        cells = self.cells[sector]
        return cells | {extra} if extra is not None else cells

    def local_distances(self, sector, goal, extra=None):
        """{ô: số bước tới `goal`} chỉ đi trong sector (+ ô `extra`) — heuristic CA* cục bộ."""
        key = (sector, extra, goal)
        table = self._dist.get(key)
        if table is None:
            allowed = self.region(sector, extra)
            table = {goal: 0}
            pending = deque([goal])
            while pending:
                node = pending.popleft()
                for prev in self.pred.get(node, ()):
                    if prev in allowed and prev not in table:
                        table[prev] = table[node] + 1
                        pending.append(prev)
            self._dist[key] = table
        return table

    def local_path(self, sector, start, goal, extra=None):
        """Danh sách ô ngắn nhất start -> goal trong sector (+ extra); None nếu không có."""
        key = (sector, extra, start, goal)
        if key in self._paths:
            return self._paths[key]
        dist = self.local_distances(sector, goal, extra)
        path = None
        if start in dist:
            path, node = [start], start
            while node != goal:
                node = min(v for v in self.succ.get(node, ()) if dist.get(v) == dist[node] - 1)
                path.append(node)
        self._paths[key] = path
        return path

    def _on_cycle(self, cell, region):
        seen, pending = set(), deque(v for v in self.succ.get(cell, ()) if v in region)
        while pending:
            node = pending.popleft()
            if node == cell:
                return True
            if node in seen:
                continue
            seen.add(node)
            pending.extend(v for v in self.succ.get(node, ()) if v in region)
        return False

    def _center_distance(self, i, j):
        allowed = self.cells[i] | self.cells[j]
        start, goal = self.center[i], self.center[j]
        seen, pending = {start: 0}, deque([start])
        while pending:
            node = pending.popleft()
            if node == goal:
                return seen[node]
            for v in self.succ.get(node, ()):
                if v in allowed and v not in seen:
                    seen[v] = seen[node] + 1
                    pending.append(v)
        return 3 * self.block                       # không đi được trong 2 sector: ước lượng

    def approach(self, goal):
        """(sector cuối của đường sector, cạnh lối vào cuối hoặc None). Ô đích nằm ngay trên
        ô lối vào của sector (map của nhóm: ô nối của làn đi vào) chỉ tới được từ sector kề
        qua đúng lối vào đó -> đường sector dừng ở sector kề, bước cuối là xin quyền lối vào."""
        found = self._approach.get(goal)
        if found is None:
            own = self.sector_of(*goal)
            if any(self.sector_of(*u) == own for u in self.pred.get(goal, ())):
                found = (own, None)
            elif goal in self.entrance_edge:
                edge = self.entrance_edge[goal]
                found = (edge[0], edge)
            else:
                found = (own, None)
            self._approach[goal] = found
        return found

    def dstar(self, e):
        """d*_je (Proposition 2): chi phí nhỏ nhất từ Sj tới Se trên đồ thị tĩnh G's
        (trọng số γ) — cận dưới cho A* trên FTEN. Dijkstra ngược từ e, nhớ theo e."""
        table = self._dstar.get(e)
        if table is None:
            table = array('d', [math.inf]) * self.count
            table[e] = 0.0
            heap = [(0.0, e)]
            while heap:
                d, j = heapq.heappop(heap)
                if d > table[j]:
                    continue
                for i in self.in_edges[j]:
                    nd = d + self.gamma[(i, j)]
                    if nd < table[i]:
                        table[i] = nd
                        heapq.heappush(heap, (nd, i))
            self._dstar[e] = table
        return table


# ============================================================
# Planner
# ============================================================
class IEEE2021Planner(CooperativePlanner):
    """Planner của Liu et al. 2021. Kế thừa CooperativePlanner CHỈ để dùng chung hạ tầng của
    nền tảng (bảng khoảng cách tĩnh, giao diện bộ thống kê); thuật toán là của bài báo.

    Bảng đặt chỗ của tầng ô (slot_table) đánh theo BƯỚC k = 0..window của slot hiện tại:
    {(x, y, k): xe}. Bộ điều phối dựng lại nó mỗi slot (rolling)."""

    def __init__(self, grid_n, traffic_mgr, sector_block_size=3, prediction_horizon=HORIZON,
                 epsilon=EPSILON, alpha=ALPHA, beta=BETA, k_step=K_STEP, window=LOCAL_WINDOW):
        super().__init__(grid_n, traffic_mgr)
        # Khối 3 = đúng chu kỳ làn của map (một giao lộ / sector, C6-C7). Đặc tả đề xuất
        # max(4, round(N/8)) nhưng khối đó cắt ngang giao lộ — Trường chốt chia theo bài báo.
        self.sectors = SectorTopology(grid_n, traffic_mgr, sector_block_size)
        self.H = prediction_horizon
        self.epsilon = epsilon
        self.alpha = alpha
        self.beta = beta
        self.k_step = k_step
        self.window = window
        self.slot_table = {}
        # Biến thể L+ (Trường chốt 20/10): ràng buộc VẬT LÝ của nền tảng, áp cho mọi thuật toán —
        # thân xe quay tại chỗ quét bán kính ~7,8 cm, hai tâm ô cách 15 cm, nên hai xe ở hai ô
        # kề nhau không được quay cùng một bước. Hệ của nhóm xử lý việc này ở tầng tránh va chạm
        # (vòng quay trong simlab/deadlock_break.py); Liu không có tầng đó nên đặt vào CA*.
        # False = Liu gốc (L).
        self.body_turn_guard = False
        self.turn_table = {}                # (x, y, k) -> xe QUAY tại ô đó trong bước [k, k+1]
        self._local = None
        self._prediction = None             # (slot, M) — bộ đệm cấp bước (đặc tả mục 4.2)
        self._wcache = {}                   # (i, j) -> [w_ij(k)] của lần dự báo hiện tại
        self.stats = defaultdict(int)

    # ---------------- khoảng cách tĩnh (đặc tả mục 4.4) ----------------
    def get_heuristic(self, start_pose, target_xy):
        tables = getattr(self, 'static_tables', None)
        if tables is not None:
            row = tables.pickup_to_delivery.get((start_pose[0], start_pose[1]))
            if row is not None and tuple(target_xy) in row:
                return row[tuple(target_xy)]            # trạm nhận -> ô giao: tra bảng O(1)
            if self._reverse_neighbors is not None:
                return tables.heuristic(start_pose, target_xy)   # bảng BFS giữ vĩnh viễn
        return super().get_heuristic(start_pose, target_xy)

    def distance(self, a, b):
        return self.get_heuristic((a[0], a[1], 'N'), b)

    def get_shortest_path_cells(self, start_pose, goal_xy):
        """Khung Liu không dùng (đường mức ô dự kiến ghép theo đường sector). Khai báo lại để
        StaticTables không tính sẵn quỹ đạo trạm -> ô giao dành cho PSO (vô ích, tốn thời gian)."""
        return super().get_shortest_path_cells(start_pose, goal_xy)

    # ---------------- (1)-(4) dự báo lưu lượng ----------------
    def predict_traffic_flow(self, trajectories, slot=None):
        """trajectories: {xe: [ô của đường mức ô dự kiến, bắt đầu từ ô hiện tại]} của các xe
        đang có nhiệm vụ. Trả M = [None, M(1), ..., M(H)], M(k) = {sector: số xe dự báo}.
        Duyệt theo xe O(H²·Nr) (đặc tả mục 4.1); một lần mỗi slot (mục 4.2)."""
        if slot is not None and self._prediction is not None and self._prediction[0] == slot:
            return self._prediction[1]
        self.stats["prediction"] += 1
        sector_of, capacity = self.sectors.sector_of, self.sectors.capacity
        H, eps = self.H, self.epsilon
        paths = [p[:H] for p in trajectories.values() if p]
        secs = [[sector_of(x, y) for x, y in p] for p in paths]
        M = [None] * (H + 1)
        first = defaultdict(int)
        for s in secs:
            first[s[0]] += 1                     # P = 1 > ε tại ô hiện tại
        M[1] = dict(first)
        probs = [[1.0] for _ in paths]
        for k in range(2, H + 1):
            rho = {s: m / capacity[s] for s, m in M[k - 1].items()}     # (4)
            occupancy = defaultdict(float)
            for n, path in enumerate(paths):
                old, sec = probs[n], secs[n]
                last = len(path) - 1
                size = min(k, last + 1)
                known = len(old)
                new = [0.0] * size
                for i in range(size):
                    r = rho.get(sec[i], 0.0)
                    p = 0.0
                    if i < known:
                        p = old[i] * (1.0 if i == last else r)   # ô cuối đường: xe dừng lại
                    if 0 < i <= known:
                        p += old[i - 1] * (1.0 - r)               # (1)
                    new[i] = p
                    if p > 0.0:
                        occupancy[path[i]] += p                   # (2)
                probs[n] = new
            counts = defaultdict(int)
            for (x, y), p in occupancy.items():
                if p > eps:                                       # O_l(k) = 1 khi P_x,l(k) > ε
                    counts[sector_of(x, y)] += 1                  # (3): M(k) = Φ·O(k)
            M[k] = dict(counts)
        self._prediction = (slot, M)
        self._wcache = {}
        return M

    def heat(self, M, j, k):
        """(5): h_j(k) = M_j(k) / (C_j − M_j(k)); mẫu số chặn dưới 1 khi sector đầy."""
        c = self.sectors.capacity[j]
        m = M[min(k, self.H)].get(j, 0)
        return m / max(1.0, c - m)

    # ---------------- (6)-(7) + Algorithm 1: FTEN A* ----------------
    def _weights(self, M, i, j):
        """w_ij(k), k = 1..H theo (6), ép FIFO (7): w(k+1) >= w(k) − 1."""
        row = self._wcache.get((i, j))
        if row is None:
            gamma = self.sectors.gamma[(i, j)]
            row = [0.0] * (self.H + 1)
            for k in range(1, self.H + 1):
                row[k] = gamma * (1.0 + self.heat(M, j, k))
                if k > 1 and row[k] < row[k - 1] - 1.0:
                    row[k] = row[k - 1] - 1.0
            self._wcache[(i, j)] = row
        return row

    def sector_path(self, start, dest, M, first_hops=None):
        """Algorithm 1: A* trên FTEN với trọng số động w_ij(k) và cận dưới d*_je.
        first_hops: các sector kề xe ĐI ĐƯỢC ngay từ ô hiện tại (xe đứng ở ô nối chỉ có một
        lối ra); khi đặt, đường phải rời sector xuất phát kể cả khi dest == start."""
        self.stats["sector_path"] += 1
        dstar = self.sectors.dstar(dest)
        out_edges, H, inf = self.sectors.out_edges, self.H, math.inf
        K, parent, heap = {}, {}, []
        if first_hops is None:
            if start == dest:
                return [start]
            if dstar[start] == inf:
                return None
            K[start], parent[start] = 1.0, _ORIGIN
            heap.append((dstar[start] + 1.0, 1.0, start))
        else:
            for j in first_hops:
                if dstar[j] == inf:
                    continue
                arrive = 1.0 + self._weights(M, start, j)[1]
                if arrive < K.get(j, inf):
                    K[j], parent[j] = arrive, _ORIGIN
                    heapq.heappush(heap, (arrive + dstar[j], arrive, j))
        closed = set()
        while heap:
            f, kv, i = heapq.heappop(heap)
            if i in closed or kv > K.get(i, inf):
                continue
            if i == dest:
                break
            closed.add(i)
            k = min(H, max(1, int(kv)))
            for j in out_edges[i]:
                if j in closed or dstar[j] == inf:
                    continue
                arrive = kv + self._weights(M, i, j)[k]
                if arrive < K.get(j, inf):
                    K[j], parent[j] = arrive, i
                    heapq.heappush(heap, (arrive + dstar[j], arrive, j))
        if dest not in K:
            return None
        path = [dest]
        while parent[path[-1]] is not _ORIGIN:
            path.append(parent[path[-1]])
        if first_hops is not None:
            path.append(start)
        path.reverse()
        return path

    # ---------------- bảng đặt chỗ của slot ----------------
    def begin_slot(self):
        self.slot_table = {}
        self.turn_table = {}

    def hold(self, robot_name, cell, k_from=0, k_to=None):
        """Giữ `cell` cho xe trong các bước k_from..k_to (mặc định tới hết cửa sổ)."""
        x, y = cell
        table = self.slot_table
        for k in range(k_from, (self.window if k_to is None else k_to) + 1):
            table[(x, y, k)] = robot_name

    def hold_turn(self, robot_name, cell, k_from=0, k_to=0):
        """Xe quay (hoặc có thể quay) tại `cell` trong các bước k_from..k_to."""
        x, y = cell
        for k in range(k_from, k_to + 1):
            self.turn_table[(x, y, k)] = robot_name

    def turn_free(self, x, y, k, robot_name):
        """Ràng buộc thân xe (chỉ L+): không xe nào ở 4 ô kề quay trong bước [k, k+1]."""
        if not self.body_turn_guard:
            return True
        get = self.turn_table.get
        for nx, ny in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)):
            owner = get((nx, ny, k))
            if owner is not None and owner != robot_name:
                return False
        return True

    def reserve_path(self, robot_name, path_states, start_time=0, start_pos=None):
        """Đặt chỗ đường cục bộ (x, y, h, k); ô cuối được GIỮ tới hết cửa sổ (terminal hold:
        xe dừng ở lối ra / ô đích). Không đè chỗ xe lập trước đã giữ. Ghi các bước quay."""
        table = self.slot_table
        last = None
        if start_pos is not None:
            table[(start_pos[0], start_pos[1], 0)] = robot_name
            last = (start_pos[0], start_pos[1], start_pos[2], 0)
        for x, y, h, k in path_states:
            table[(x, y, k)] = robot_name
            if last is not None and (last[0], last[1]) == (x, y) and last[2] != h:
                self.turn_table[(x, y, k - 1)] = robot_name
            last = (x, y, h, k)
        if last is not None:
            x, y, _h, k = last
            for kk in range(k + 1, self.window + 1):
                table.setdefault((x, y, kk), robot_name)

    def clear_reservation(self, robot_name, keep_current_time=None, keep_pos=None):
        for book in (self.slot_table, self.turn_table):
            for key in [k for k, v in book.items() if v == robot_name]:
                del book[key]

    # ---------------- cooperative A* cục bộ (mục V-A) ----------------
    def set_local_context(self, allowed, goal_distances):
        """Vùng được đi (sector hiện tại [+ lối vào đã được cấp quyền]) và bảng khoảng cách tới
        đích cục bộ — bộ điều phối đặt trước mỗi lần tìm."""
        self._local = (allowed, goal_distances)

    def find_path_space_time(self, start_pose, target_xy, current_time, robot_name,
                             max_depth=None, blocked_cells=None):
        """Cooperative A* trên (x, y, hướng, k), k <= window, hành động F/L/R/WAIT mỗi cái 1
        bước. F vào ô n lúc k+1 cần n trống ở k+1 (ràng buộc 1) VÀ ở k (ràng buộc 2). Tới đích
        phải giữ được ô đích tới hết cửa sổ. Không tới được -> đường tới trạng thái gần đích
        nhất (rolling: chỉ bước đầu được thực hiện). Trả (hành động, [(x, y, h, k)])."""
        self.stats["local_search"] += 1
        allowed, dist = self._local
        goal = tuple(target_xy)
        window = self.window
        get = self.slot_table.get
        forward = self.sectors.forward
        sx, sy, sh = start_pose
        if (sx, sy) not in dist:
            return [], []

        def free(x, y, k):
            owner = get((x, y, k))
            return owner is None or owner == robot_name

        def holds_goal(x, y, k):
            for kk in range(k + 1, window + 1):
                owner = get((x, y, kk))
                if owner is not None and owner != robot_name:
                    return False
            return True

        def estimate(x, y, h):
            """Số ô còn lại + 1 nếu bước tới theo hướng hiện tại không nằm trên đường ngắn
            nhất (phải quay hoặc đi vòng) — chặn dưới, nên A* vẫn tối ưu theo thời gian."""
            d = dist.get((x, y))
            if d is None or d == 0:
                return d
            nxt = forward.get((x, y, h))
            return d if nxt is not None and dist.get(nxt) == d - 1 else d + 1

        h0 = estimate(sx, sy, sh)
        start = (sx, sy, sh, 0)
        parent = {start: None}
        best = (h0, 0, start)
        heap = [(h0, 0, 0, start)]
        counter = expansions = 0
        while heap:
            _f, negk, _c, state = heapq.heappop(heap)
            x, y, h, k = state
            if (x, y) == goal and holds_goal(x, y, k):
                best = (0, k, state)
                break
            expansions += 1
            if expansions > LOCAL_EXPANSIONS or k >= window:
                continue
            nk = k + 1
            nxt = forward.get((x, y, h))
            moves = []
            # Ràng buộc (2) theo cả hai chiều: không vào ô xe khác vừa đứng ở k, và không rời
            # ô mà xe khác (đã lập trước) định vào ở k+1.
            if nxt is not None and nxt in allowed and free(nxt[0], nxt[1], nk) \
                    and free(nxt[0], nxt[1], k) and free(x, y, nk):
                moves.append(('F', (nxt[0], nxt[1], h, nk)))
            if free(x, y, nk):
                moves.append(('WAIT', (x, y, h, nk)))
                if self.turn_free(x, y, k, robot_name):
                    moves.append(('L', (x, y, _LEFT[h], nk)))
                    moves.append(('R', (x, y, _RIGHT[h], nk)))
            for action, nstate in moves:
                if nstate in parent:
                    continue
                hn = estimate(nstate[0], nstate[1], nstate[2])
                if hn is None:
                    continue
                parent[nstate] = (state, action)
                if (hn, nk) < best[:2]:
                    best = (hn, nk, nstate)
                counter += 1
                heapq.heappush(heap, (nk + hn, -nk, counter, nstate))
        self.stats["expansions"] += expansions
        state = best[2]
        actions, states = [], []
        while parent[state] is not None:
            prev, action = parent[state]
            actions.append(action)
            states.append(state)
            state = prev
        actions.reverse()
        states.reverse()
        return actions, states


# ============================================================
# Phân nhiệm (mục II: C3, C4; mục VI: xe rảnh gần nhất)
# ============================================================
class IEEETaskAllocator:
    """Gán đơn cho xe rảnh gần nhất, tuân thủ C3/C4. Bộ điều phối gọi mỗi tick."""

    def __init__(self, fleet):
        self.fleet = fleet
        self.planner = fleet.coop_manager

    def _busy_pickups(self):
        """C3: trạm có xe đang bốc hàng, đã có xe nhận đơn hướng tới, hoặc có xe mất liên lạc
        đứng đó (không biết bao giờ đi)."""
        busy = set()
        for r in self.fleet.robots.values():
            if r.state in ('TO_PICKUP', 'PICKING') and r.current_job_pickup is not None:
                busy.add(tuple(r.current_job_pickup))
            if r.state == 'PICKING' or getattr(r, 'hung', False) or not getattr(r, 'comm_ok', True):
                busy.add((r.x, r.y))
        return busy

    def _address_room(self):
        """C3 cho ô giao ở mức đơn: số đơn đang chạy cùng địa chỉ phải ít hơn số ô giao."""
        running = defaultdict(int)
        for r in self.fleet.robots.values():
            if r.future_delivery_logical_id is not None:
                running[r.future_delivery_logical_id] += 1
        return lambda code: running[code] < len(settings.CONFIG_DELIVERY_LOCATIONS.get(code, ()))

    def run(self, idle_robots):
        """-> {tên xe: {'pickup': ô, 'logical_id': địa chỉ}}. Cặp (xe rảnh, trạm hợp lệ) gần
        nhất được gán trước. Đơn vi phạm C3 ở lại danh sách chờ (C4)."""
        if not idle_robots:
            return {}
        busy = self._busy_pickups()
        room = self._address_room()
        distance = self.planner.distance
        pairs = []
        for pickup in settings.PICKUP_NODES:
            pickup = tuple(pickup)
            code = self.fleet.pickup_orders.get(pickup)
            if code is None or pickup in busy or not room(code):
                continue
            for r in idle_robots:
                d = distance((r.x, r.y), pickup)
                if d < 9999:
                    pairs.append((d, r.name, pickup, code))
        pairs.sort()
        assignments, used = {}, set()
        for _d, name, pickup, code in pairs:
            if name in assignments or pickup in used:
                continue
            assignments[name] = {'pickup': pickup, 'logical_id': code}
            used.add(pickup)
        return assignments

    def choose_delivery(self, robot):
        """C3 cho ô giao: ô của địa chỉ không có xe đứng, không phải đích của xe khác; gần
        trạm nhận nhất. Không còn ô nào -> None (C4: chờ)."""
        candidates = settings.CONFIG_DELIVERY_LOCATIONS.get(robot.future_delivery_logical_id) or []
        taken = set()
        for r in self.fleet.robots.values():
            if r is robot:
                continue
            taken.add((r.x, r.y))
            if r.state in ('TO_DELIVERY', 'DROPPING') and r.target_node is not None:
                taken.add(tuple(r.target_node))
        best, best_d = None, 9999
        for cell in candidates:
            cell = tuple(cell)
            if cell in taken:
                continue
            d = self.planner.distance((robot.x, robot.y), cell)
            if d < best_d:
                best, best_d = cell, d
        return best
