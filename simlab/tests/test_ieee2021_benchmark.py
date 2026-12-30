# -*- coding: utf-8 -*-
"""Hệ đối chuẩn Liu et al. 2021 (TN2): algorithms/ieee2021_framework.py + simlab/ieee2021_fleet.py.

1. Phân nhiệm C3/C4: trạm đang có xe nhận đơn hướng tới / đang bốc hàng không được gán, đơn ở
   lại danh sách chờ; cặp (xe rảnh, trạm) gần nhất được gán trước; ô giao đang bận không chọn.
2. Phân vùng sector C6-C7 trên map lưới làn của nhóm + đồ thị FTEN (γ, d*, Algorithm 1).
3. Dự báo lưu lượng (1)-(4), độ nóng (5), trọng số (6) + FIFO (7).
4. Cooperative A* cục bộ: ràng buộc (1) đỉnh, (2) bám đuôi theo cả hai chiều, giữ ô đích tới
   hết cửa sổ, xe chờ thì đứng yên.
5. K-step: xe mất kết nối tự chạy tối đa K bước của kế hoạch đã nhận, trong vùng server đã
   đóng (xe khác không vào; xe đang ở trong bị dừng); liên lạc lại -> mở vùng, chạy tiếp.
6. Phiên headless 89x89 / 120 xe, mức nhiễu 6: chạy và giao hàng; thông số mô phỏng và nền
   tảng y hệt hệ của nhóm (chỉ khác thuật toán).
Không test "0 va chạm": khung Liu được cài đúng bài báo, va chạm (nếu có) là kết quả TN2.

Chạy: python -m simlab.tests.test_ieee2021_benchmark   (cwd = software_v2)."""
import contextlib
import io
import sys
import tempfile
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from config import settings                                   # noqa: E402
from simlab.mapgen import apply_map, generate_map             # noqa: E402
from simlab.params import SimParams                           # noqa: E402
from simlab.storage import write_json                         # noqa: E402

_MAPS = {}


def _planner(n):
    """Nạp map sinh N x N vào settings, trả IEEE2021Planner của map đó."""
    from algorithms.ieee2021_framework import IEEE2021Planner
    from algorithms.traffic import TrafficManager
    if n not in _MAPS:
        directory = Path(tempfile.mkdtemp(prefix="liu_map_"))
        write_json(directory / "map.json", generate_map(n))
        _MAPS[n] = directory / "map.json"
    apply_map("generated", str(_MAPS[n]))
    return IEEE2021Planner(n, TrafficManager(n, settings.REMOVE_NODES))


def _robot(name, x, y, heading='N', state='IDLE'):
    from core.robot_state import RobotState
    r = RobotState(name, "#1D86FE")
    r.x, r.y, r.heading, r.state, r.alive = x, y, heading, state, True
    return r


def _simulation(n, robots, level=None, seed=1, params=None):
    from simlab.runner import Simulation
    from simlab.worker import prepare_spec
    directory = Path(tempfile.mkdtemp(prefix="liu_"))
    write_json(directory / "map.json", generate_map(n))
    p = params or SimParams.with_noise_level(level)
    spec = {"map": {"kind": "generated", "n": n}, "robot_count": robots, "algorithm": "ieee2021",
            "local_avoidance": False, "safe_planning": True, "slot_pacing": True, "seed": seed,
            "params": p.to_dict(), "log_level": "off"}
    with contextlib.redirect_stdout(io.StringIO()):
        spec = prepare_spec(directory, spec)
    return Simulation(spec)


# ------------------------------------------------------------------
# 1. Phân nhiệm C3 / C4
# ------------------------------------------------------------------
def test_c3_c4_allocation():
    from algorithms.ieee2021_framework import IEEETaskAllocator
    planner = _planner(14)
    pickups = [tuple(p) for p in settings.PICKUP_NODES]
    codes = sorted(c for c, cells in settings.CONFIG_DELIVERY_LOCATIONS.items() if cells)
    busy_target, busy_picking, full = pickups[0], pickups[1], pickups[2]
    robots = {
        "R1": _robot("R1", 7, 7, state="TO_PICKUP"),
        "R2": _robot("R2", *busy_picking, state="PICKING"),
        "R3": _robot("R3", busy_target[0], busy_target[1] + 1),       # sát trạm đang bận
        "R4": _robot("R4", 7, 4),
    }
    robots["R1"].current_job_pickup = robots["R1"].target_node = busy_target
    robots["R2"].current_job_pickup = busy_picking
    orders = {p: codes[0] for p in pickups}
    orders[full] = codes[1]
    # C3 mức đơn: địa chỉ codes[1] đã có đủ đơn đang chạy cho mọi ô giao của nó.
    for i, _cell in enumerate(settings.CONFIG_DELIVERY_LOCATIONS[codes[1]]):
        r = robots[f"D{i}"] = _robot(f"D{i}", 7, 10, state="TO_DELIVERY")
        r.future_delivery_logical_id = codes[1]
    fleet = SimpleNamespace(robots=robots, pickup_orders=dict(orders), coop_manager=planner)
    allocator = IEEETaskAllocator(fleet)
    jobs = allocator.run([robots["R3"], robots["R4"]])
    chosen = {job['pickup'] for job in jobs.values()}
    assert busy_target not in chosen and busy_picking not in chosen and full not in chosen, jobs
    assert set(jobs) == {"R3", "R4"} and len(chosen) == 2, jobs
    assert fleet.pickup_orders == orders                   # C4: đơn bị hoãn vẫn nằm chờ
    free = [p for p in pickups if p not in (busy_target, busy_picking, full)]
    pairs = sorted((planner.distance((r.x, r.y), p), name, p)
                   for name, r in (("R3", robots["R3"]), ("R4", robots["R4"])) for p in free)
    first = pairs[0]
    assert jobs[first[1]]['pickup'] == first[2], (jobs, first)  # cặp gần nhất được gán trước

    # Ô giao: bỏ ô đã là đích / có xe đứng; hết ô -> None (chờ).
    picker = _robot("P", *free[0], state="PICKING")
    picker.future_delivery_logical_id = codes[0]
    fleet.robots = {"P": picker}
    best = allocator.choose_delivery(picker)
    assert best in [tuple(c) for c in settings.CONFIG_DELIVERY_LOCATIONS[codes[0]]]
    other = _robot("Q", 7, 10, state="TO_DELIVERY")
    other.target_node = best
    fleet.robots["Q"] = other
    assert allocator.choose_delivery(picker) not in (None, best)
    for i, cell in enumerate(settings.CONFIG_DELIVERY_LOCATIONS[codes[0]]):
        fleet.robots[f"S{i}"] = _robot(f"S{i}", *cell)
    assert allocator.choose_delivery(picker) is None


# ------------------------------------------------------------------
# 2. Sector (C6, C7) + FTEN
# ------------------------------------------------------------------
def test_sector_partition_and_ften():
    planner = _planner(32)
    sec = planner.sectors
    side = sec.side
    for j, cells in sec.cells.items():
        sx, sy = divmod(j, side)
        if sx < side - 1 and sy < side - 1:
            assert sec.capacity[j] == 8, (j, sec.capacity[j])
            assert len(sec.loop[j]) == 4, (j, sec.loop.get(j))          # C6: đúng một giao lộ
    crossings = {}
    for u, targets in sec.succ.items():
        for v in targets:
            i, j = sec.sector_of(*u), sec.sector_of(*v)
            if i != j:
                crossings[(i, j)] = crossings.get((i, j), 0) + 1
    assert set(crossings) == set(sec.entries)
    for (i, j), count in crossings.items():
        a, b = divmod(i, side), divmod(j, side)
        assert abs(a[0] - b[0]) + abs(a[1] - b[1]) == 1 and count == 1, (i, j, count)   # C7
        assert (j, i) in sec.entries and sec.gamma[(i, j)] > 0
    # Không có lưu lượng dự báo: Algorithm 1 = đường ngắn nhất theo γ, chi phí = d* (Prop. 2).
    M = [None] + [{} for _ in range(planner.H)]
    for start, dest in ((0, side * side - 1), (side * 3 + 4, side * 7 + 1), (side * 9 + 9, 5)):
        path = planner.sector_path(start, dest, M)
        assert path[0] == start and path[-1] == dest
        assert all((a, b) in sec.entries for a, b in zip(path, path[1:]))
        cost = sum(sec.gamma[(a, b)] for a, b in zip(path, path[1:]))
        assert abs(cost - sec.dstar(dest)[start]) < 1e-9, (start, dest, cost, sec.dstar(dest)[start])


# ------------------------------------------------------------------
# 3. Dự báo + độ nóng + trọng số + FIFO
# ------------------------------------------------------------------
def test_prediction_heat_weights_fifo():
    planner = _planner(32)
    sec = planner.sectors
    j = sec.sector_of(3, 3)
    loop = [(3, 4), (3, 3), (4, 3), (4, 4)]                 # vòng giao lộ của sector j
    M = planner.predict_traffic_flow({"A": loop}, slot=1)
    assert M[1] == {j: 1}
    assert M[2] == {j: 1}                                   # P(ô 2) = 1 − 1/8 > ε
    assert planner.predict_traffic_flow({"B": loop}, slot=1) is M      # bộ đệm theo bước
    # Sector đầy: mẫu số chặn dưới 1.
    full = [None] + [{j: sec.capacity[j]}] * planner.H
    assert planner.heat(full, j, 1) == sec.capacity[j]
    # FIFO (7): xe dồn vào sector đích ở k = 1 rồi hết -> w(2) bị nâng lên w(1) − 1.
    i = next(a for (a, b) in sec.entries if b == j)
    surge = [None, {j: 7}] + [{} for _ in range(planner.H - 1)]
    planner._wcache = {}
    w = planner._weights(surge, i, j)
    gamma = sec.gamma[(i, j)]
    assert w[1] == gamma * (1 + 7 / 1) and w[2] == w[1] - 1
    assert all(w[k + 1] >= w[k] - 1 - 1e-9 and w[k] >= gamma for k in range(1, planner.H))


# ------------------------------------------------------------------
# 4. Cooperative A* cục bộ
# ------------------------------------------------------------------
def _local(planner, sector, goal, extra=None):
    sec = planner.sectors
    planner.set_local_context(sec.region(sector, extra), sec.local_distances(sector, goal, extra))


def test_local_cooperative_astar_constraints():
    planner = _planner(14)
    sec = planner.sectors
    s = sec.sector_of(3, 3)
    # Vòng giao lộ: (3,4)->(3,3)->(4,3)->(4,4)->(3,4); lối ra phải (5,3), lối ra trên (4,5).
    planner.begin_slot()
    planner.reserve_path("A", [(4, 4, 'N', 1), (4, 5, 'N', 2)], 0, (4, 3, 'N', 0))
    planner.slot_table[(3, 3, 0)] = "B"
    _local(planner, s, (5, 3))
    actions, states = planner.find_path_space_time((3, 3, 'E'), (5, 3), 0, "B")
    # (2): ô (4,3) A còn đứng ở k = 0 -> B không vào ở k = 1, vào ở k = 2.
    assert actions[0] == 'WAIT' and states[1][:2] == (4, 3) and states[1][3] == 2, (actions, states)
    assert all(planner.slot_table.get((x, y, k), "B") == "B" for x, y, _h, k in states)
    planner.reserve_path("B", states, 0, (3, 3, 'E', 0))
    assert planner.slot_table[(5, 3, planner.window)] == "B"      # giữ ô đích tới hết cửa sổ

    # Chiều ngược của (2): B (lập trước) định vào (3,4) ở k = 2 nên C đang đứng ở (3,4) phải
    # rời đi ở k = 1. D còn đứng ở (3,3) lúc k = 0 nên C không đi được ở k = 1 -> C KHÔNG được
    # lập "chờ rồi đi ở k = 2" (vào (3,3) đúng lúc B vào ô C vừa rời).
    def plan_c(with_b):
        planner.begin_slot()
        planner.reserve_path("D", [(4, 3, 'E', 1)], 0, (3, 3, 'E', 0))
        if with_b:
            planner.reserve_path("B", [(3, 5, 'S', 1), (3, 4, 'S', 2)], 0, (3, 5, 'S', 0))
        planner.slot_table[(3, 4, 0)] = "C"
        _local(planner, s, (3, 3))
        return planner.find_path_space_time((3, 4, 'S'), (3, 3), 0, "C")

    actions, states = plan_c(with_b=False)
    assert actions == ['WAIT', 'F'] and states[1] == (3, 3, 'S', 2), (actions, states)
    actions, states = plan_c(with_b=True)
    assert not any((x, y) == (3, 3) and k == 2 for x, y, _h, k in states), states

    # Xe chờ thì ĐỨNG YÊN như xe của bài báo, không quay vòng tại chỗ: ô trước mặt bị chặn.
    planner.begin_slot()
    planner.hold("D", (4, 4), 0, 4)
    planner.slot_table[(4, 3, 0)] = "B"
    _local(planner, s, (4, 5))
    actions, _ = planner.find_path_space_time((4, 3, 'N'), (4, 5), 0, "B")
    assert actions[:4] == ['WAIT'] * 4 and 'L' not in actions and 'R' not in actions, actions


def test_plus_variant_body_turn_guard():
    """L+: A quay tại (3,3) ở bước 0 -> B ở ô kề (4,3) không được quay cùng bước. L gốc: được."""
    planner = _planner(14)
    s = planner.sectors.sector_of(3, 3)
    for guard, expected in ((True, 'WAIT'), (False, 'L')):
        planner.body_turn_guard = guard
        planner.begin_slot()
        planner.hold("A", (3, 3))
        planner.hold_turn("A", (3, 3), 0, 0)
        planner.slot_table[(4, 3, 0)] = "B"
        _local(planner, s, (4, 5))
        actions, _ = planner.find_path_space_time((4, 3, 'E'), (4, 5), 0, "B")
        assert actions[0] == expected, (guard, actions)


# ------------------------------------------------------------------
# 5. K-step
# ------------------------------------------------------------------
def test_kstep_failed_robot_runs_inside_closed_area():
    params = SimParams(comm_fail_pct=0.0, comm_recover_pct=0.0,     # test tự cắt / nối kết nối
                       stop_on_collision=False)
    sim = _simulation(14, 10, params=params, seed=2)
    fleet, channel = sim.system.fleet, sim.channel
    slot = sim.step_ticks
    name = None
    for _ in range(4000):
        sim.step()
        tick = sim.system.tick_counter
        if tick % slot == 0:
            name = next((n for n, plan in fleet.buffer_sent.items() if len(plan) >= 2), None)
            if name:
                break
    assert name, "không có xe nào nhận kế hoạch K bước"
    channel.connected[name] = False                      # đứt ngay sau gói của bước này
    channel.lost_since[name] = sim.system.tick_counter
    robot, firmware = sim.robots[name], fleet.firmware[name]
    area = None
    for _ in range(12 * slot):
        sim.step()
        if name in fleet.lost:
            area = fleet.lost[name][1]
            assert (robot.x, robot.y) in area, ((robot.x, robot.y), area)
            # Chỉ những xe bị bắt dừng lúc đóng vùng (đang ở / đang chạy vào vùng) được ở trong.
            frozen = {other for other, causes in fleet.frozen_by.items() if name in causes}
            inside = {other for other, o in sim.robots.items() if other != name and (o.x, o.y) in area}
            assert inside <= frozen, (inside, frozen, area)
    assert area is not None and fleet.robots[name].comm_ok is False
    assert 1 <= firmware.moves <= fleet.coop_manager.k_step, firmware.moves
    channel._reconnect(name, sim.system.tick_counter)
    for _ in range(3 * slot):
        sim.step()
    assert name not in fleet.lost and fleet.robots[name].comm_ok
    assert not any(name in causes for causes in fleet.frozen_by.values())
    assert (fleet.robots[name].x, fleet.robots[name].y) == (robot.x, robot.y)   # báo cáo dồn đã về


# ------------------------------------------------------------------
# 6. Phiên tích hợp: cùng nền tảng với hệ của nhóm
# ------------------------------------------------------------------
def test_headless_89x89_120_robots_same_platform():
    from simlab.ieee2021_fleet import LiuFleetManager
    sim = _simulation(89, 120, level=6, seed=1)
    assert sim.params == SimParams.with_noise_level(6)            # đúng bộ thông số của TN1
    assert sim.params.comm_model == 'ack' and not sim.params.perfect_localization
    assert isinstance(sim.system.fleet, LiuFleetManager) and sim.system.gateway.avoidance is None
    for _ in range(60 * 20):
        if sim.step():
            break                                   # va chạm = kết quả đo, không phải lỗi cài đặt
    assert sim.system.delivered > 0, sim.system.delivered


def main():
    tests = [(name, fn) for name, fn in sorted(globals().items()) if name.startswith("test_")]
    failed = 0
    for name, fn in tests:
        try:
            fn()
            print(f"OK    {name}")
        except AssertionError as error:
            failed += 1
            print(f"FAIL  {name}: {error}")
    print(f"{len(tests) - failed}/{len(tests)} test đạt")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
