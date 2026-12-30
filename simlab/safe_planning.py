# ============================================================
# SIMLAB | Lập kế hoạch AN TOÀN — CHỈ dùng trong mô phỏng
# ============================================================
"""Bản sửa an toàn CA* ngày 17/10/2026 (hướng (b) của TN1), tách khỏi code mode REAL.

Mode REAL (algorithms/coop_astar.py, core/fleet_manager.py, comms/serial_gateway.py,
config/settings.py) GIỮ NGUYÊN. Mô phỏng dùng hai lớp con dưới đây khi bật
`safe_planning` (mặc định bật), cùng nhịp gửi lệnh theo slot ở simlab.system_ours.

Các phương thức được CHÉP NGUYÊN VĂN từ bản sửa (chỉ đổi tên hằng khoảng cách bám
đuôi thành SAFE_FOLLOW_GAP_CELLS); simlab.tests.test_planning_safety kiểm chứng.

Ba nguyên nhân va chạm khi KHÔNG nhiễu và cách sửa tương ứng:
  1. Xe chạy nhanh hơn lịch CA*  -> gateway mô phỏng gửi từng hành động, hành động
     kế chỉ được gửi khi đã hết slot action_ticks (dispatch_not_before), và
     FleetManager không xử lý xe trước thời điểm đó.
  2. Bám góc vuông vào ô vừa rời -> SAFE_FOLLOW_GAP_CELLS = 2; CA* giữ cả ô xuất
     phát suốt thời gian di chuyển (source_free + reserve_path); giữ ô đích cuối
     đường (terminal_holds) tới khi xe được lập kế hoạch mới.
  3. _attempt_escape đặt chỗ 1 tick/lệnh -> dùng chính find_path_space_time +
     reserve_path; không huỷ đường đã cam kết; chỉ thoát kẹt khi không còn lệnh.
  Thêm: dọn đặt chỗ thuần theo thời gian để không xoá lượt quay lại một ô trong
  tương lai.

19/10 — ĐỨNG CHỜ trong CA* (chỉ mô phỏng; CA* mode REAL đã bỏ OPTION 3 WAIT):
  khi ô kế bị đặt chỗ đúng lúc xe tới, CA* được lập kế hoạch "đứng tại chỗ k bước
  rồi đi" thay vì trả "không có đường" rồi tìm lại mỗi tick. Mỗi bước chờ dài
  wait_ticks; xe đang chạy phải phanh trước (+f_stop); sau khi chờ tăng tốc lại
  (f_start). Một đoạn chờ liền nhau thành MỘT mã WaitToken mang tick được đi tiếp
  (until); SafeFleetManager giữ xe tới đúng tick đó, gateway mới gửi phần sau.
"""
import heapq
import random
import time
from collections import Counter

import config.settings as settings
import core.fleet_manager as _fleet_module
from algorithms.coop_astar import CooperativePlanner
from algorithms.pso_allocator import PSO_TaskAllocator
from config.settings import CA_MAX_DEPTH, BENCHMARK_TICKS_LIMIT
from core.fleet_manager import (FleetManager, RESERVATION_KEEP_ACTIONS,
                                WAIT_TIMER_DROP, WAIT_TIMER_PICK)

SAFE_FOLLOW_GAP_CELLS = 2   # mode REAL: CA_FOLLOW_GAP_CELLS = 1 (config/settings.py)
MAX_WAIT_STEPS = 6          # tối đa số bước chờ trong một kế hoạch (chờ lâu hơn -> tìm lại sau)


class WaitToken(str):
    """Mã 'WAIT' trong path_queue (== 'WAIT') kèm tick được đi tiếp theo lịch CA*."""

    def __new__(cls, until):
        token = str.__new__(cls, 'WAIT')
        token.until = until
        return token


def set_work_times(pick_ticks, drop_ticks):
    """Thời gian bốc/trả hàng (tick) cho CẢ module gốc (handle_rfid_scan) lẫn
    module này (update_tick chép sang) — hai nơi đọc hằng số module."""
    global WAIT_TIMER_PICK, WAIT_TIMER_DROP
    WAIT_TIMER_PICK = _fleet_module.WAIT_TIMER_PICK = pick_ticks
    WAIT_TIMER_DROP = _fleet_module.WAIT_TIMER_DROP = drop_ticks


def kinematic_timing(params, margin=2):
    """Thời lượng (tick) từng loại hành động, ĐO trực tiếp trên mô hình robot (simlab.robot)
    khi nhận trọn một đường đi — để lịch CA* khớp xe chạy liên tục như mode REAL.

      f_start  tới ô ĐẦU của một đoạn thẳng (tăng tốc từ đứng yên)
      f_next   tới mỗi ô NỐI TIẾP trong cùng đoạn (đang chạy đều)
      f_stop   chậm thêm ở ô CUỐI đoạn (phanh về 0) — cộng vào hành động quay kế tiếp
      turn     quay 90° (bắt đầu sau khi đã dừng hẳn)
      margin   nới mỗi khoảng đặt chỗ ở hai đầu: xe khởi hành ngay tick lập kế hoạch nên
               thời điểm thật lệch tối đa ±1 tick so với lịch."""
    from simlab.robot import Robot

    def arrivals(commands):
        robot = Robot("timing", 0, 0, 'N', params)
        robot.accept_batch(list(commands))
        out = []
        for tick in range(1, 100000):
            for event in robot.tick():
                if event[0] in ('STEP', 'TURN'):
                    out.append(tick)
                if event[0] == 'BATCH_DONE':
                    return out
        raise RuntimeError("robot không hoàn thành lệnh khi đo thời gian")

    chain = arrivals('F' * 12)
    steps = [b - a for a, b in zip(chain, chain[1:-1])]
    f_start, f_next = chain[0], max(steps)
    f_stop = max(arrivals('F' * n)[-1] - (f_start + (n - 1) * f_next) for n in range(1, 13))
    return {"f_start": f_start, "f_next": f_next, "f_stop": max(0, f_stop),
            "turn": arrivals('L')[0], "margin": margin}


class SafeCooperativePlanner(CooperativePlanner):
    def __init__(self, grid_n, traffic_mgr):
        super().__init__(grid_n, traffic_mgr)
        # Ô đích cuối đường của mỗi xe: (x, y, tick tới) — giữ tới khi lập kế hoạch mới.
        self.terminal_holds = {}
        # None: mọi hành động = action_ticks (gửi từng hành động theo slot — bản sửa 17/10).
        # dict từ kinematic_timing(): thời lượng thật của xe khi gửi TRỌN đường đi (18/10).
        self.timing = None
        # Bước ĐỨNG CHỜ: None -> nửa bước thời gian (action_ticks // 2). 0 = tắt đứng chờ.
        self.wait_ticks = None
        # Đầu vào của đồ thị chờ (waiting_on), SafeFleetManager cập nhật mỗi tick:
        # {xe: (x, y)} vị trí server biết; {xe đang phanh: xe nó nhường}.
        self.robot_positions = None
        self.brake_edges = None
        self.max_wait_steps = MAX_WAIT_STEPS
        # Trần số nút mở mỗi lần tìm (0 = không giới hạn) + số liệu đo. Đo 19/10 (40 xe,
        # 32x32): tìm thành công p50=54, p99~1000, max 2516 nút; có đứng chờ thì lần tìm
        # thất bại hiếm hoi có thể vét tổ hợp chờ tới hàng chục nghìn nút (một tick treo
        # hàng chục giây) -> trần 5000 = 2x ca thành công lớn nhất.
        self.max_expansions = 5000
        self.search_stats = {"capped": 0, "ok_expansions": []}
        # A8: is_valid_move chỉ phụ thuộc bản đồ (không đổi trong phiên) -> nhớ theo cặp ô.
        self._move_memo = {}
        # LUẬT GIAO THÔNG CỦA MAP cho TN2 (Trường chốt 20/10, áp cho MỌI thuật toán khi bật):
        # vòng giao lộ chứa tối đa (số ô − 1) xe. False (mặc định) = không có luật, y hệt cũ.
        self.intersection_cap = False
        self._rings = None

    def _ring_of(self, cell):
        """Vòng giao lộ chứa `cell` (các ô trên một chu trình trong khối 3x3), None nếu không."""
        if self._rings is None:
            succ = {}
            for x in range(self.grid_n):
                for y in range(self.grid_n):
                    succ[(x, y)] = [tuple(v) for v, _c in self.traffic_mgr.get_valid_neighbors(x, y)]
            blocks = {}
            for cell_ in succ:
                blocks.setdefault((cell_[0] // 3, cell_[1] // 3), set()).add(cell_)
            self._rings = {}
            for region in blocks.values():
                ring = []
                for start in region:
                    seen, stack = set(), [v for v in succ[start] if v in region]
                    while stack:
                        node = stack.pop()
                        if node == start:
                            ring.append(start)
                            break
                        if node not in seen:
                            seen.add(node)
                            stack.extend(v for v in succ[node] if v in region)
                if len(ring) > 1:
                    ring = frozenset(ring)
                    for c in ring:
                        self._rings[c] = ring
        return self._rings.get(cell)

    def _ring_admits(self, cx, cy, nx, ny, t, robot_name, blocked_cells):
        """Luật giao lộ: được vào vòng từ ngoài vòng lúc t nếu vòng còn < (số ô − 1) xe — đếm
        xe đã đặt chỗ trong vòng lúc t và xe đang đứng trong vòng."""
        ring = self._ring_of((nx, ny))
        if ring is None or (cx, cy) in ring:
            return True
        owners = set()
        get = self.reservations.get
        for x, y in ring:
            owner = get((x, y, t))
            if owner is not None and owner != robot_name:
                owners.add(owner)
            elif (x, y) in blocked_cells:
                owners.add((x, y))
        return len(owners) < len(ring) - 1

    def _valid_move(self, cx, cy, nx, ny):
        key = (cx, cy, nx, ny)
        answer = self._move_memo.get(key)
        if answer is None:
            answer = self._move_memo[key] = self.traffic_mgr.is_valid_move((cx, cy), (nx, ny))
        return answer

    def _wait_step(self):
        if self.wait_ticks is not None:
            return self.wait_ticks
        return max(1, self.action_ticks // 2)

    def _durations(self, path, command):
        """Số tick của `command` nối sau `path` (danh sách lệnh đã có của kế hoạch)."""
        after_forward = bool(path) and path[-1] == 'F'
        if command == 'WAIT':
            stop = self.timing["f_stop"] if (self.timing and after_forward) else 0
            return self._wait_step() + stop
        if self.timing is None:
            return max(1, self.action_ticks)
        T = self.timing
        if command == 'F':
            return T["f_next"] if after_forward else T["f_start"]
        return T["turn"] + (T["f_stop"] if after_forward else 0)

    @staticmethod
    def _finalize(path, states):
        """Gộp các bước chờ liền nhau thành MỘT WaitToken (until = tick kết thúc chờ);
        bỏ chờ ở cuối đường (ô đích đã được giữ sau khi tới)."""
        while path and path[-1] == 'WAIT':
            path, states = path[:-1], states[:-1]
        out = []
        for command, state in zip(path, states):
            if command == 'WAIT':
                if out and out[-1] == 'WAIT':
                    out[-1] = WaitToken(state[3])
                else:
                    out.append(WaitToken(state[3]))
            else:
                out.append(command)
        return out, states

    def clear_reservation(self, robot_name, keep_current_time=None, keep_pos=None):
        self.terminal_holds.pop(robot_name, None)
        self.cell_seq.pop(robot_name, None)
        keys_to_remove = [k for k, v in self.reservations.items() if v == robot_name]
        for k in keys_to_remove:
            if keep_current_time is not None and keep_pos is not None:
                # Giữ lại reservation cho vị trí hiện tại và các tick kế tiếp
                if k[0] == keep_pos[0] and k[1] == keep_pos[1] and k[2] >= keep_current_time:
                    continue
            del self.reservations[k]

    def clear_old_reservations(self, current_time, robot_positions=None):
        """Purge expired slots while preserving future visits to repeated cells."""
        # A route can revisit a cell. Its first visit cannot be used to purge
        # reservations belonging to a later visit; retain every future slot.
        keys_to_remove = [k for k in self.reservations if k[2] < current_time]
        for k in keys_to_remove:
            del self.reservations[k]

    def reserve_path(self, robot_name, path_states, start_time, start_pos=None):
        A = max(1, self.action_ticks)
        prev_t = None
        prev_xy = None
        if start_pos:
            sx, sy, sh, st = start_pos
            self.reservations[(sx, sy, st)] = robot_name
            prev_t = st
            prev_xy = (sx, sy)
        M = self.timing["margin"] if self.timing else 0
        for (x, y, h, t) in path_states:
            lo = (prev_t + 1) if prev_t is not None else t
            for tt in range(lo - M, t + 1 + M):
                self.reservations[(x, y, tt)] = robot_name
            # The body still occupies its departure cell during a move.
            if prev_xy is not None:
                for tt in range(lo - M, t + 1 + M):
                    self.reservations[(*prev_xy, tt)] = robot_name
            prev_xy = (x, y)
            prev_t = t
        if path_states:
            last_x, last_y, _, last_t = path_states[-1]
            self.terminal_holds[robot_name] = (last_x, last_y, last_t)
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

    # ------------------------------------------------------------------
    # ĐỒ THỊ CHỜ CHUNG HAI TẦNG (19/10)
    # ------------------------------------------------------------------
    def waiting_on(self, name):
        """Các xe đang chờ — trực tiếp hay qua nhiều bước — chính xe `name`. Cạnh O -> X:
          PHANH  tầng tránh va chạm giữ O để nhường X (brake_edges: O -> β(O)).
          ĐƯỜNG  đường đã đặt của O còn phải đi qua ô X đang đứng.
        Mọi xe trong tập này không thể tới đích trước khi `name` nhúc nhích."""
        positions = getattr(self, 'robot_positions', None) or {}
        at = {}
        for n, cell in positions.items():
            at.setdefault(cell, []).append(n)
        rev = {}
        for o, b in (getattr(self, 'brake_edges', None) or {}).items():
            rev.setdefault(b, set()).add(o)
        for o, seq in self.cell_seq.items():
            where = positions.get(o)
            t0 = seq.get(where) if where is not None else None
            if t0 is None:
                continue
            for cell, t in seq.items():
                if t > t0 and cell != where:
                    for x in at.get(cell, ()):
                        if x != o:
                            rev.setdefault(x, set()).add(o)
        found, stack = set(), [name]
        while stack:
            for o in rev.get(stack.pop(), ()):
                if o != name and o not in found:
                    found.add(o)
                    stack.append(o)
        return found

    def find_path_space_time(self, start_pose, target_xy, current_time, robot_name,
                             max_depth=CA_MAX_DEPTH, blocked_cells=None):
        """CA* (simlab). Không tìm được đường -> tìm lại, BỎ QUA ô giữ cuối đường của
        các xe đang chờ chính xe này (waiting_on): chúng không thể tới đích trước khi xe
        này đi, nên ô giữ đó chỉ là vòng chờ khép kín qua hai tầng. Gặp trong simlab
        32x32/40 xe (19/10):
          - trạm cụt góc (0,0): xe đứng ở ô có lối ra duy nhất là đích của xe xếp hàng
            phía sau, đường xe đó đi qua ô này (cạnh ĐƯỜNG) — 16-25 xe kẹt theo;
          - hàng trên cùng: xe chỉ có một lối ra là đích của xe đang bị PHANH để nhường
            nó (cạnh PHANH) — kẹt 100-400 s.
        Các đặt chỗ khác của những xe đó vẫn được tôn trọng."""
        self._hold_hits = set()
        path, states = self._search(start_pose, target_xy, current_time, robot_name,
                                    max_depth, blocked_cells)
        hits = self._hold_hits
        if path is None and hits:
            owners = {o for o, (hx, hy, _t) in self.terminal_holds.items()
                      if o != robot_name and (hx, hy) in hits}
            waiting = self.waiting_on(robot_name) & owners if owners else set()
            if waiting:
                path, states = self._search(start_pose, target_xy, current_time, robot_name,
                                            max_depth, blocked_cells, frozenset(waiting))
                if path is not None:
                    self.hold_bypasses = getattr(self, 'hold_bypasses', 0) + 1
        return path, states

    def _search(self, start_pose, target_xy, current_time, robot_name,
                max_depth=CA_MAX_DEPTH, blocked_cells=None, ignore_holds=frozenset()):
        if blocked_cells is None:
            blocked_cells = set()
        sx, sy, sh = start_pose
        # Another route ends here and holds the cell until it is replanned.
        if any(owner != robot_name and (hx, hy) == tuple(target_xy)
               for owner, (hx, hy, _ht) in self.terminal_holds.items()):
            return None, None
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
        G = max(1, SAFE_FOLLOW_GAP_CELLS)
        M = self.timing["margin"] if self.timing else 0

        # Ô giữ cuối đường của xe khác -> tick sớm nhất bắt đầu giữ (tra O(1) trong busy).
        holds = {}
        for owner, (hx, hy, ht) in self.terminal_holds.items():
            if owner == robot_name or owner in ignore_holds:
                continue
            if ht < holds.get((hx, hy), float('inf')):
                holds[(hx, hy)] = ht
        reservations = self.reservations
        get_owner = reservations.get
        # Ô giữ cuối đường đã chặn lần tìm này — find_path_space_time chỉ tìm lại khi
        # có ô như vậy của xe đang chờ xe này (tránh tìm hai lần vô ích).
        hold_hits = self._hold_hits = set()

        def busy(key):
            x, y, t = key
            ht = holds.get((x, y))
            if ht is not None and t >= ht:
                hold_hits.add((x, y))
                return True
            owner = get_owner(key)
            return owner is not None and owner != robot_name

        def free(x, y, first, stop):
            """A8: = all(not busy((x, y, t)) for t in range(first, stop)), viết vòng thường;
            ô giữ cuối đường chỉ cần so tick CUỐI của khoảng."""
            if first >= stop:
                return True
            ht = holds.get((x, y))
            if ht is not None and stop - 1 >= ht:
                hold_hits.add((x, y))
                return False
            for t in range(first, stop):
                owner = get_owner((x, y, t))
                if owner is not None and owner != robot_name:
                    return False
            return True

        valid_move = self._valid_move
        target_tuple = tuple(target_xy)
        # Thời điểm MUỘN NHẤT ô đích bị xe khác đặt chỗ (bảng không đổi trong lần tìm) —
        # A8: chỉ quét bảng khi lần tìm thật sự chạm đích (lần tìm thất bại không cần).
        target_last_other = _NOT_COMPUTED = object()
        expansions = 0
        while queue:
            f, g, cx, cy, ch, ct, path, states = heapq.heappop(queue)
            if g > max_depth:
                continue
            expansions += 1
            if self.max_expansions and expansions > self.max_expansions:
                self.search_stats["capped"] += 1
                return None, None
            if (cx, cy) == target_xy:
                # Như quét toàn bảng đặt chỗ ở bản gốc, nhưng mốc tính 1 lần/lần tìm.
                if target_last_other is _NOT_COMPUTED:
                    target_times = [rt for (rx, ry, rt), owner in reservations.items()
                                    if (rx, ry) == target_tuple and owner != robot_name]
                    target_last_other = max(target_times) if target_times else None
                is_safe = target_last_other is None or target_last_other < ct
                for i in range(1, max(5, A + 2)):
                    if busy((cx, cy, ct + i)):
                        is_safe = False; break
                if is_safe:
                    self.search_stats["ok_expansions"].append(expansions)
                    return self._finalize(path, states)
            # Thời lượng F kế tiếp phụ thuộc xe đang chạy (lệnh trước là F) hay đứng yên.
            state_key = (cx, cy, ch, ct, bool(path) and path[-1] == 'F')
            if state_key in visited and visited[state_key] <= g:
                continue
            visited[state_key] = g
            
            # --- OPTION 1: DI CHUYỂN (MOVE) ---
            dx, dy = DIR[ch]
            nx, ny = cx + dx, cy + dy
            allowed, penalty = valid_move(cx, cy, nx, ny)
            move_contested = False          # đi tới hợp lệ nhưng ô bị xe khác đặt chỗ lúc đó
            if allowed and (nx, ny) not in blocked_cells:
                t_arr = ct + self._durations(path, 'F')
                lo = ct + 1 - (G - 1) * A
                # A8: ô đến đã bận thì kết quả chắc chắn "không đi" — bỏ kiểm ô xuất phát.
                if free(nx, ny, lo - M, t_arr + 1 + M) and free(cx, cy, ct + 1 - M, t_arr + 1 + M) \
                        and (not self.intersection_cap
                             or self._ring_admits(cx, cy, nx, ny, t_arr, robot_name, blocked_cells)):
                    new_g = g + penalty
                    h = self.get_heuristic((nx, ny), target_xy)
                    new_f = new_g + h
                    new_cmds = path + ['F']
                    new_states = states + [(nx, ny, ch, t_arr)]
                    heapq.heappush(queue, (new_f, new_g, nx, ny, ch, t_arr, new_cmds, new_states))
                else:
                    move_contested = True

            # --- OPTION 2: XOAY (TURN) ---
            if not (path and path[-1] in ('L', 'R')):
                # Lệnh di chuyển gần nhất (bỏ qua chờ): cấm quay NGƯỢC lại ngay sau đoạn chờ.
                after_wait = bool(path) and path[-1] == 'WAIT'
                last_move = next((c for c in reversed(path) if c != 'WAIT'), None) if after_wait else None
                for turn_cmd, next_h in [('L', LEFT[ch]), ('R', RIGHT[ch])]:
                    if after_wait and last_move in ('L', 'R') and last_move != turn_cmd:
                        continue
                    t_arr = ct + self._durations(path, turn_cmd)
                    if free(cx, cy, ct + 1 - M, t_arr + 1 + M):
                        new_g = g + 1
                        h = self.get_heuristic((cx, cy), target_xy)
                        new_f = new_g + h
                        new_cmds = path + [turn_cmd]
                        new_states = states + [(cx, cy, next_h, t_arr)]
                        heapq.heappush(queue, (new_f, new_g, cx, cy, next_h, t_arr, new_cmds, new_states))

            # --- OPTION 3: ĐỨNG CHỜ (WAIT) — giữ ô hiện tại thêm một bước chờ ---
            # Chỉ khi bước đi tới ô kế HỢP LỆ nhưng đang bị xe khác đặt chỗ (hai xe cùng
            # vào một nút -> một xe chờ). Chờ ở mọi nút sẽ làm lần tìm THẤT BẠI phải vét
            # mọi tổ hợp chờ — rất đắt. "Quay - chờ - quay ngược" (xoay tại chỗ để câu
            # giờ) bị chặn ở OPTION 2.
            if move_contested and self._wait_step() > 0 and path.count('WAIT') < self.max_wait_steps:
                t_arr = ct + self._durations(path, 'WAIT')
                if free(cx, cy, ct + 1 - M, t_arr + 1 + M):
                    new_g = g + 1
                    h = self.get_heuristic((cx, cy), target_xy)
                    heapq.heappush(queue, (new_g + h, new_g, cx, cy, ch, t_arr, path + ['WAIT'],
                                           states + [(cx, cy, ch, t_arr)]))

        self.search_stats.setdefault("fail_expansions", []).append(expansions)
        return None, None

class SafeFleetManager(FleetManager):
    """FleetManager mode REAL + bản sửa thoát kẹt và nhịp theo slot (chỉ mô phỏng)."""

    def avoid_for(self, name, cells, ticks):
        """Phá vòng chờ bằng !R (simlab.deadlock_break): trong `ticks` tick tới, CA* lập
        đường cho `name` phải TRÁNH `cells` — ô các xe khác trong vòng đang chiếm / sắp vào.
        Thiếu nó, CA* lập lại đúng tuyến cũ và vòng khép lại ngay: !R lặp hàng trăm lần
        (TN1 89x89/120 xe mức 6: seed 1 = 1 220 lần, seed 2 = 655 lần)."""
        if not hasattr(self, '_avoid'):
            self._avoid = {}
        self._avoid[name] = (frozenset(cells), self.tick_counter + ticks)

    def _occupied_rest_cells(self, exclude_name):
        cells = super()._occupied_rest_cells(exclude_name)
        entry = getattr(self, '_avoid', {}).get(exclude_name)
        if entry is None:
            return cells
        avoid, until = entry
        if self.tick_counter > until:
            del self._avoid[exclude_name]
            return cells
        return set(cells) | avoid

    def resolve_best_delivery_node(self, logical_id, robot_instance):
        """S3 (simlab.static_tables): xe đứng tại trạm nhận lúc bốc hàng -> khoảng cách
        trạm -> ô trả tra bảng tính sẵn. Cùng ứng viên, cùng loại ô đang bị chiếm, cùng
        thứ tự và phép so như FleetManager.resolve_best_delivery_node."""
        tables = getattr(self.coop_manager, 'static_tables', None)
        row = tables.pickup_to_delivery.get((robot_instance.x, robot_instance.y)) if tables else None
        if row is None:
            return super().resolve_best_delivery_node(logical_id, robot_instance)
        candidates = settings.CONFIG_DELIVERY_LOCATIONS.get(logical_id, [])
        if not candidates: return None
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
        for pos in available:
            cost = row.get(tuple(pos), 9999)
            if cost < min_cost:
                min_cost = cost
                best_node = pos
        return best_node if best_node else candidates[0]

    def _attempt_escape(self, r, robot_name):
        moves = [(0, 1), (0, -1), (1, 0), (-1, 0)]
        random.shuffle(moves)
        for dx, dy in moves:
            nx, ny = r.x + dx, r.y + dy
            allowed, _ = self.traffic_mgr.is_valid_move((r.x, r.y), (nx, ny))
            if allowed:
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

                # Escape must obey the same time scale and clearance as normal paths.
                path, states = self.coop_manager.find_path_space_time(
                    (r.x, r.y, r.heading), (nx, ny), self.tick_counter,
                    robot_name, max_depth=3,
                    blocked_cells=self._occupied_rest_cells(robot_name))
                if not path or path != cmds:
                    continue
                self.coop_manager.clear_reservation(robot_name)
                self.coop_manager.reserve_path(
                    robot_name, states, self.tick_counter,
                    start_pos=(r.x, r.y, r.heading, self.tick_counter))
                r.path_queue = path

                r.stuck_counter = 0
                return True
        return False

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
        self.coop_manager.robot_positions = robot_positions
        braked = getattr(getattr(self.proxy, 'gateway', None), '_braked', None) or {}
        self.coop_manager.brake_edges = {n: info.get('blocker') for n, info in braked.items()
                                         if info.get('kind') != 'static'}

        # Xử lý assignment hàng loạt ban đầu (PSO Batch — 1 lần/tick cho cả đàn IDLE)
        # Lưu ý: gate theo CHÍNH allocator_class (không theo chuỗi algorithm_mode) để
        # batch dispatch luôn kích hoạt đúng khi allocator là PSO_TaskAllocator, bất kể
        # planner đi kèm là CA* hay A* (fix lỗi kế thừa từ bản Simulation cũ: benchmark
        # "A* + PSO Extended" dùng mode="a_pso" không khớp danh sách ["pso","ca_pso"] cũ
        # nên chưa bao giờ thực sự chạy PSO batch).
        batch_assignments = {}
        # issubclass thay vì `is`: các allocator so sánh của simlab (DistancePSO,
        # BatchHungarian) kế thừa PSO_TaskAllocator và cũng phân nhiệm theo lô.
        # Không allocator nào khác của hệ kế thừa nó → với mode REAL/Ảo y hệt cũ.
        is_batch_allocator = (self.allocator_class is not None
                              and isinstance(self.allocator_class, type)
                              and issubclass(self.allocator_class, PSO_TaskAllocator))
        if is_batch_allocator and not self.is_paused:
            idle_robots = [r for n, r in self.robots.items()
                           if r.state == "IDLE" and (not self.hardware_mode
                                                     or (r.alive and not self._comm_blocked(r)))]
            if idle_robots:
                batch_assignments = self._run_algorithm(
                    lambda: self.allocator_class(self).run(idle_robots, self.tick_counter))

        # Robot nào bị kẹt lâu nhất được xử lý trước — phá vỡ deadlock do thứ tự tĩnh
        sorted_robots = sorted(self.robots.items(), key=lambda item: item[1].stuck_counter, reverse=True)

        for name, r in sorted_robots:
            # Lưu ý: step_backlog là bộ đếm HOẠT ẢNH (chỉ dùng bởi _anim_tick của UI
            # để nội suy sprite trượt giữa 2 ô) — KHÔNG gate logic điều phối theo nó,
            # nếu không state machine sẽ đứng hình khi chạy headless (không có UI
            # animation loop nào decrement giá trị này).
            if r.paused:
                continue

            r.dispatch_tick = self.tick_counter
            if self.hardware_mode and self.tick_counter < getattr(r, 'dispatch_not_before', 0):
                continue

            # === HARDWARE: Robot chưa online → KHÔNG xử lý ===
            # Tránh tính path từ vị trí START_POSE khi robot thật ở vị trí khác
            if self.hardware_mode and not r.alive:
                continue

            # === TREO / MẤT LIÊN LẠC (core/comm_watchdog.py) — như FleetManager ===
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

            # A committed hardware route must not be cancelled by stuck recovery.
            if self.hardware_mode and r.path_queue and r.path_queue[0] in ('F', 'L', 'R'):
                continue

            # Đoạn ĐỨNG CHỜ đã lập trong CA*: giữ xe tới đúng tick `until` (gate
            # dispatch_not_before ở đầu vòng + SimGateway.pump_queues), rồi gửi tiếp.
            if self.hardware_mode and r.path_queue and r.path_queue[0] == 'WAIT':
                token = r.path_queue.pop(0)
                until = getattr(token, 'until', self.tick_counter + 1)
                r.total_wait_ticks += max(0, until - self.tick_counter)
                r.dispatch_not_before = max(getattr(r, 'dispatch_not_before', 0), until)
                continue

            # Stuck detection
            current_pos = (r.x, r.y)
            if r.last_position == current_pos:
                r.stuck_counter += 1
            else:
                r.stuck_counter = 0
                r.last_position = current_pos

            # Tier 2.5: Physical Escape (Breaking Cyclical Deadlocks)
            if not r.path_queue and r.stuck_counter >= 15 and r.stuck_counter % 3 == 0:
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
                        if o_name != name and o_r.x == nx and o_r.y == ny and o_r.stuck_counter < 15 and not o_r.wait_robot and not o_r.path_queue:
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
                pickup = best_scenario['pickup']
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
                    if path is not None:
                        r.path_queue = path
                        start_pos = (r.x, r.y, r.heading, self.tick_counter)
                        self.coop_manager.reserve_path(name, states, 0, start_pos)
                    else:
                        found_alternative = False
                        l_id = r.future_delivery_logical_id
                        if l_id and l_id in settings.CONFIG_DELIVERY_LOCATIONS:
                            for alt_delivery in settings.CONFIG_DELIVERY_LOCATIONS[l_id]:
                                if alt_delivery == r.target_node: continue
                                alt_path, alt_states = self.coop_manager.find_path_space_time(
                                    (r.x, r.y, r.heading), alt_delivery, self.tick_counter, name, blocked_cells=blocked)
                                if alt_path is not None:
                                    r.path_queue = alt_path
                                    r.target_node = alt_delivery
                                    start_pos = (r.x, r.y, r.heading, self.tick_counter)
                                    self.coop_manager.reserve_path(name, alt_states, 0, start_pos)
                                    found_alternative = True
                                    break
                        # KHÔNG thử địa chỉ khác (như core/fleet_manager.py): một nhiệm vụ
                        # chỉ có MỘT địa chỉ giao — đổi địa chỉ là giao sai đơn.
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
