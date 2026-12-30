"""Kiểm thử hồi quy bản sửa an toàn CA* (simlab.safe_planning — CHỈ mô phỏng).

Chạy: python -m simlab.tests.test_planning_safety   (cwd = software_v2)."""
import sys
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from simlab.safe_planning import SafeCooperativePlanner, SafeFleetManager   # noqa: E402

class Lane:
    def get_valid_neighbors(self, x, y):
        return [((x + 1, y), 1)] if x < 2 else []
    def is_valid_move(self, source, target):
        return (target == (source[0] + 1, source[1]) and target[0] < 3, 1)

def planner():
    p = SafeCooperativePlanner(3, Lane())
    p.action_ticks = 20
    return p

def test_departure_body_is_reserved():
    p = planner()
    p.reserve_path('A', [(1, 0, 'E', 20)], 0, (0, 0, 'E', 0))
    assert all(p.reservations[(0, 0, t)] == 'A' for t in range(21))
    assert all(p.reservations[(1, 0, t)] == 'A' for t in range(1, 21))

def test_following_cannot_enter_just_vacated_cell():
    p = planner()
    p.reservations[(1, 0, 0)] = 'A'
    assert p.find_path_space_time((0, 0, 'E'), (1, 0), 0, 'B', max_depth=1)[0] is None

def test_terminal_hold_and_future_arrival_are_respected():
    p = planner()
    p.reserve_path('A', [(1, 0, 'E', 20)], 0, (0, 0, 'E', 0))
    assert p.find_path_space_time((0, 0, 'E'), (1, 0), 100, 'B', max_depth=1)[0] is None
    p.clear_reservation('A')
    p.reservations[(1, 0, 200)] = 'A'
    assert p.find_path_space_time((0, 0, 'E'), (1, 0), 0, 'B', max_depth=1)[0] is None

def test_hold_of_robot_waiting_on_planner_does_not_block():
    """Đồ thị chờ hai tầng (simlab 19/10): ô giữ (2,0) của A không chặn B khi A đang chờ B.
    - cạnh ĐƯỜNG: đường của A còn phải đi qua ô B đứng (trạm cụt góc (0,0));
    - cạnh PHANH: A đang bị phanh để nhường B (hàng trên cùng, L0 s1 / L6 s2).
    A không chờ B (đã ở phía trước, không bị phanh) -> ô giữ vẫn chặn như cũ."""
    class Lane4(Lane):
        def get_valid_neighbors(self, x, y):
            return [((x + 1, y), 1)] if x < 3 else []
        def is_valid_move(self, source, target):
            return (target == (source[0] + 1, source[1]) and target[0] < 4, 1)
    p = SafeCooperativePlanner(4, Lane4())
    p.action_ticks = 20
    p.reserve_path('A', [(1, 0, 'E', 20), (2, 0, 'E', 40)], 0, (0, 0, 'E', 0))
    p.robot_positions = {'A': (0, 0), 'B': (1, 0)}
    assert p.find_path_space_time((1, 0, 'E'), (3, 0), 100, 'B', max_depth=3)[0] == ['F', 'F']
    assert p.waiting_on('B') == {'A'}
    p.robot_positions = {'A': (2, 0), 'B': (1, 0)}
    assert p.find_path_space_time((1, 0, 'E'), (3, 0), 100, 'B', max_depth=3)[0] is None
    # Cạnh PHANH: A (đường không qua ô của B) bị phanh nhường B; C chờ A -> cũng chờ B.
    p.robot_positions = {'A': (0, 5), 'B': (1, 0), 'C': (0, 6)}
    p.cell_seq['A'] = {(0, 5): 0, (2, 0): 40}
    p.brake_edges = {'A': 'B', 'C': 'A'}
    assert p.waiting_on('B') == {'A', 'C'}
    assert p.find_path_space_time((1, 0, 'E'), (3, 0), 100, 'B', max_depth=3)[0] == ['F', 'F']
    p.brake_edges = {}
    assert p.find_path_space_time((1, 0, 'E'), (3, 0), 100, 'B', max_depth=3)[0] is None

def test_avoid_after_abort_blocks_cycle_cells_then_expires():
    """Sau !R phá vòng chờ, CA* lập đường cho xe đó phải tránh ô các xe khác trong vòng
    (TN1 89x89 mức 6: thiếu nó !R lặp 1 220 lần vì CA* lập lại đúng tuyến cũ)."""
    fleet = SafeFleetManager.__new__(SafeFleetManager)
    fleet.tick_counter = 100
    fleet.hardware_mode = False                 # bản gốc trả rỗng khi không phải phần cứng
    fleet.static_obstacles = {}
    fleet.avoid_for('A', {(3, 4), (4, 4)}, 200)
    assert fleet._occupied_rest_cells('A') == {(3, 4), (4, 4)}
    assert not fleet._occupied_rest_cells('B')  # chỉ áp cho đúng xe nhận !R
    fleet.tick_counter = 301
    assert not fleet._occupied_rest_cells('A') and 'A' not in fleet._avoid

def test_escape_uses_full_action_duration_and_checks_conflicts():
    p = planner()
    r = SimpleNamespace(x=0, y=0, heading='E', path_queue=[], stuck_counter=18, alive=True, wait_robot=False)
    fleet = SimpleNamespace(traffic_mgr=Lane(), robots={'A': r}, hardware_mode=True,
                            coop_manager=p, tick_counter=10,
                            _occupied_rest_cells=lambda name: set())
    p.reservations[(1, 0, 25)] = 'B'
    assert not SafeFleetManager._attempt_escape(fleet, r, 'A')
    p.reservations.clear()
    assert SafeFleetManager._attempt_escape(fleet, r, 'A')
    assert r.path_queue == ['F']
    assert p.reservations[(1, 0, 30)] == 'A'
    assert p.cell_seq['A'][(1, 0)] == 30

def test_planned_wait_instead_of_no_path():
    """Ô kế bị xe khác đặt chỗ tới tick 25: CA* (simlab) lập kế hoạch ĐỨNG CHỜ rồi đi,
    thay vì trả 'không có đường'; tắt đứng chờ -> như cũ."""
    p = planner()
    for t in range(0, 26):
        p.reservations[(1, 0, t)] = 'A'
    path, states = p.find_path_space_time((0, 0, 'E'), (2, 0), 0, 'B')
    assert path is not None and path[0] == 'WAIT' and path[1:] == ['F', 'F'], path
    until = path[0].until
    assert until >= 25 and all(p.reservations.get((1, 0, t)) == 'A' for t in range(until - 20, 26) if t >= 0)
    p.reserve_path('B', states, 0, (0, 0, 'E', 0))
    assert all(p.reservations[(0, 0, t)] == 'B' for t in range(1, until + 1))   # giữ ô lúc chờ
    off = planner()
    off.wait_ticks = 0
    off.reservations.update({k: v for k, v in p.reservations.items() if v == 'A'})
    assert off.find_path_space_time((0, 0, 'E'), (2, 0), 0, 'B', max_depth=4)[0] is None

def _reference_find(self, start_pose, target_xy, current_time, robot_name, max_depth=60, blocked_cells=None,
                    ignore_holds=frozenset()):
    """CA* (simlab) TRƯỚC tối ưu A8 — giữ làm bản tham chiếu cho test_a8_matches_reference."""
    import heapq
    from simlab.safe_planning import SAFE_FOLLOW_GAP_CELLS
    if blocked_cells is None:
        blocked_cells = set()
    sx, sy, sh = start_pose
    if any(owner != robot_name and (hx, hy) == tuple(target_xy)
           for owner, (hx, hy, _ht) in self.terminal_holds.items()):
        return None, None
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
    holds = {}
    for owner, (hx, hy, ht) in self.terminal_holds.items():
        if owner == robot_name or owner in ignore_holds:
            continue
        if ht < holds.get((hx, hy), float('inf')):
            holds[(hx, hy)] = ht
    reservations = self.reservations

    def busy(key):
        x, y, t = key
        ht = holds.get((x, y))
        if ht is not None and t >= ht:
            return True
        owner = reservations.get(key)
        return owner is not None and owner != robot_name

    target_times = [rt for (rx, ry, rt), owner in self.reservations.items()
                    if (rx, ry) == tuple(target_xy) and owner != robot_name]
    target_last_other = max(target_times) if target_times else None
    expansions = 0
    while queue:
        f, g, cx, cy, ch, ct, path, states = heapq.heappop(queue)
        if g > max_depth:
            continue
        expansions += 1
        if self.max_expansions and expansions > self.max_expansions:
            return None, None
        if (cx, cy) == target_xy:
            is_safe = target_last_other is None or target_last_other < ct
            for i in range(1, max(5, A + 2)):
                if busy((cx, cy, ct + i)):
                    is_safe = False; break
            if is_safe:
                return self._finalize(path, states)
        state_key = (cx, cy, ch, ct, bool(path) and path[-1] == 'F')
        if state_key in visited and visited[state_key] <= g:
            continue
        visited[state_key] = g
        dx, dy = DIR[ch]
        nx, ny = cx + dx, cy + dy
        allowed, penalty = self.traffic_mgr.is_valid_move((cx, cy), (nx, ny))
        move_contested = False
        if allowed and (nx, ny) not in blocked_cells:
            t_arr = ct + self._durations(path, 'F')
            lo = ct + 1 - (G - 1) * A
            dest_free = all(not busy((nx, ny, tt)) for tt in range(lo - M, t_arr + 1 + M))
            source_free = all(not busy((cx, cy, tt)) for tt in range(ct + 1 - M, t_arr + 1 + M))
            if dest_free and source_free:
                new_g = g + penalty
                heapq.heappush(queue, (new_g + self.get_heuristic((nx, ny), target_xy), new_g, nx, ny, ch,
                                       t_arr, path + ['F'], states + [(nx, ny, ch, t_arr)]))
            else:
                move_contested = True
        if not (path and path[-1] in ('L', 'R')):
            last_move = next((c for c in reversed(path) if c != 'WAIT'), None)
            for turn_cmd, next_h in [('L', LEFT[ch]), ('R', RIGHT[ch])]:
                if path and path[-1] == 'WAIT' and last_move in ('L', 'R') and last_move != turn_cmd:
                    continue
                t_arr = ct + self._durations(path, turn_cmd)
                if all(not busy((cx, cy, tt)) for tt in range(ct + 1 - M, t_arr + 1 + M)):
                    new_g = g + 1
                    heapq.heappush(queue, (new_g + self.get_heuristic((cx, cy), target_xy), new_g, cx, cy,
                                           next_h, t_arr, path + [turn_cmd], states + [(cx, cy, next_h, t_arr)]))
        if move_contested and self._wait_step() > 0 and path.count('WAIT') < self.max_wait_steps:
            t_arr = ct + self._durations(path, 'WAIT')
            if all(not busy((cx, cy, tt)) for tt in range(ct + 1 - M, t_arr + 1 + M)):
                new_g = g + 1
                heapq.heappush(queue, (new_g + self.get_heuristic((cx, cy), target_xy), new_g, cx, cy, ch,
                                       t_arr, path + ['WAIT'], states + [(cx, cy, ch, t_arr)]))
    return None, None

def test_a8_matches_reference():
    """Tối ưu A8 (kiểm khoảng tick, nhớ is_valid_move, quét đích muộn...) cho đúng cùng
    kết quả với bản trước A8 trên MỌI lần tìm của một phiên 32x32 có nhiễu."""
    import contextlib, io, tempfile
    from simlab.mapgen import generate_map
    from simlab.params import SimParams
    from simlab.storage import write_json
    from simlab.worker import prepare_spec
    directory = Path(tempfile.mkdtemp())
    write_json(directory / "map.json", generate_map(32))
    spec = {"map": {"kind": "generated", "n": 32}, "robot_count": 40, "algorithm": "ca_pso",
            "local_avoidance": True, "safe_planning": True, "seed": 3,
            "params": SimParams.with_noise_level(3).to_dict(), "log_level": "off"}
    with contextlib.redirect_stdout(io.StringIO()):
        spec = prepare_spec(directory, spec)
    from simlab.runner import Simulation
    sim = Simulation(spec)
    planner = sim.system.planner
    fast = planner._search
    checked = []

    def both(*args, **kwargs):
        expected = _reference_find(planner, *args, **kwargs)
        got = fast(*args, **kwargs)
        assert got[0] == expected[0] and got[1] == expected[1], (args, got[0], expected[0])
        if got[0]:
            assert [getattr(c, 'until', None) for c in got[0]] == [getattr(c, 'until', None) for c in expected[0]]
        checked.append(1)
        return got

    planner._search = both
    for _ in range(1200):
        if sim.step():
            break
    assert len(checked) > 100, len(checked)

def test_cleanup_preserves_future_revisit():
    p = planner()
    p.cell_seq['A'] = {(0, 0): 0, (1, 0): 20, (2, 0): 40}
    p.reservations[(0, 0, 100)] = 'A'
    p.reservations[(0, 0, 0)] = 'A'
    p.clear_old_reservations(10, {'A': (2, 0)})
    assert p.reservations[(0, 0, 100)] == 'A'
    assert (0, 0, 0) not in p.reservations

def test_real_mode_planner_is_untouched():
    """Mode REAL giữ nguyên: CA* gốc vẫn cho bám vào ô vừa rời (CA_FOLLOW_GAP_CELLS = 1)."""
    from algorithms.coop_astar import CooperativePlanner
    from config import settings
    assert settings.CA_FOLLOW_GAP_CELLS == 1
    p = CooperativePlanner(3, Lane())
    p.action_ticks = 20
    assert not hasattr(p, 'terminal_holds')
    p.reservations[(1, 0, 0)] = 'A'
    assert p.find_path_space_time((0, 0, 'E'), (1, 0), 0, 'B', max_depth=1)[0] == ['F']


def test_gateway_sends_one_action_per_planned_slot():
    from simlab.system_ours import SimGateway
    sent = []
    channel = SimpleNamespace(send_down=lambda name, msg: sent.append(msg))
    gw = SimGateway(None, channel, None, None)
    gw.coop = planner()
    r = SimpleNamespace(wait_robot=False, alive=True, path_queue=['F', 'F'],
                        dispatch_tick=10, x=0, y=0, heading='E')
    gw.robots = {'A': r}
    gw.pump_queues()
    assert sent == [('BATCH', ['F'])]
    assert r.dispatch_not_before == 30
    r.wait_robot = False  # early physical completion does not advance the slot
    r.dispatch_tick = 25
    gw.pump_queues()
    assert len(sent) == 1
    r.dispatch_tick = 30
    gw.pump_queues()
    assert sent == [('BATCH', ['F']), ('BATCH', ['F'])]

if __name__ == '__main__':
    tests = [v for k, v in list(globals().items()) if k.startswith('test_')]
    for test in tests:
        test()
        print('OK', test.__name__)
