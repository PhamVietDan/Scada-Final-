# -*- coding: utf-8 -*-
"""PSO tăng tốc (simlab.fast_pso) phải cho KẾT QUẢ Y HỆT PSO gốc.

Chạy cùng một phiên hai lần — PSO gốc và PSO tăng tốc — rồi so: từng frame
replay, mọi phân nhiệm PSO trả về, và trạng thái random toàn cục sau phiên.

Chạy: python -m simlab.tests.test_fast_pso   (cwd = software_v2)."""
import functools
import gzip
import random
import sys
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

import simlab.algorithms as algorithms                        # noqa: E402
from simlab.mapgen import generate_map                        # noqa: E402
from simlab.params import SimParams                           # noqa: E402
from simlab.storage import write_json                         # noqa: E402
from simlab.worker import prepare_spec                        # noqa: E402

ORIGINAL = algorithms.make_algorithm


def _session(n_map, robots, seconds, seed, level, fast, algorithm="ca_pso"):
    from simlab.runner import Simulation
    algorithms.make_algorithm = functools.partial(ORIGINAL, fast=fast)
    try:
        directory = Path(tempfile.mkdtemp())
        if n_map == 11:
            spec = {"map": {"kind": "standard", "n": 11}}
        else:
            write_json(directory / "map.json", generate_map(n_map))
            spec = {"map": {"kind": "generated", "n": n_map}}
        spec.update(robot_count=robots, algorithm=algorithm, local_avoidance=True, seed=seed,
                    params=SimParams.with_noise_level(level).to_dict(), log_level="off")
        spec = prepare_spec(directory, spec)
        sim = Simulation(spec)
        decisions = []
        allocator = sim.system.fleet.allocator_class
        run = allocator.run

        def recording_run(self, idle, now):
            result = run(self, idle, now)
            decisions.append((now, sorted((k, v['pickup'], v['logical_id']) for k, v in result.items())))
            return result

        allocator.run = recording_run
        try:
            started = time.perf_counter()
            sim.run(seconds, directory / "m.gz")
            wall = time.perf_counter() - started
        finally:
            allocator.run = run
        frames = gzip.open(directory / "m.gz", "rb").read().strip().split(b"\n")[1:-1]
        return frames, decisions, random.getstate(), wall, sim.system.delivered
    finally:
        algorithms.make_algorithm = ORIGINAL


def check(n_map, robots, seconds, seed, level, algorithm="ca_pso"):
    a = _session(n_map, robots, seconds, seed, level, fast=False, algorithm=algorithm)
    b = _session(n_map, robots, seconds, seed, level, fast=True, algorithm=algorithm)
    assert a[1] == b[1], "phân nhiệm PSO khác nhau"
    assert a[0] == b[0], "frame replay khác nhau"
    assert a[2] == b[2], "trạng thái random khác nhau"
    print(f"OK    map {n_map}, {robots} xe, {seconds}s, seed {seed}, mức {level}, {algorithm}: "
          f"{len(a[1])} lượt PSO, {a[4]} đơn — gốc {a[3]:.1f}s, tăng tốc {b[3]:.1f}s "
          f"(x{a[3] / max(b[3], 1e-9):.1f})")


def check_tables(n_map=32, samples=3000, seed=7):
    """So TỪNG bảng của simlab.static_tables với hàm gốc trên các cặp ngẫu nhiên."""
    from collections import OrderedDict
    from algorithms.coop_astar import CooperativePlanner
    from algorithms.pso_allocator import PSO_TaskAllocator
    from algorithms.traffic import TrafficManager
    from config import settings
    from simlab.static_tables import StaticTables
    from simlab.statistics import SessionStatistics
    directory = Path(tempfile.mkdtemp())
    write_json(directory / "map.json", generate_map(n_map))
    prepare_spec(directory, {"map": {"kind": "generated", "n": n_map}, "robots": [["ESP1", 0, 0, 'N']]})
    n = settings.GRID_N
    plain = CooperativePlanner(n, TrafficManager(n, settings.REMOVE_NODES))
    fast = CooperativePlanner(n, TrafficManager(n, settings.REMOVE_NODES))
    tables = StaticTables(fast)
    rng = random.Random(seed)
    cells = [(x, y) for x in range(n) for y in range(n)]
    targets = list(settings.PICKUP_NODES) + sorted(tables.deliveries)
    for _ in range(samples):
        start = (*rng.choice(cells), rng.choice('NESW'))
        target = tuple(rng.choice(targets))
        assert fast.get_heuristic(start, target) == plain.get_heuristic(start, target), (start, target)
        assert fast.get_shortest_path_cells(start, target) == plain.get_shortest_path_cells(start, target), \
            (start, target)
    # S7: "tới được" của bộ thống kê = cách cũ (dựng đồ thị ngược).
    stats = SessionStatistics.__new__(SessionStatistics)
    stats.fleet = type("F", (), {"traffic_mgr": plain.traffic_mgr, "coop_manager": plain})()
    stats.distance_cache = OrderedDict()
    for _ in range(300):
        source, target = rng.choice(cells), tuple(rng.choice(targets))
        old = SessionStatistics._reachable(stats, source, target)
        assert (tables.heuristic(source, target) < 9999) == old, (source, target)
    # S1: ô trả chọn ra = _best_delivery_node gốc.
    allocator = PSO_TaskAllocator.__new__(PSO_TaskAllocator)
    allocator.coop = plain
    for (pickup, code), value in tables.best_delivery.items():
        assert PSO_TaskAllocator._best_delivery_node(allocator, pickup, code) == value, (pickup, code)
    print(f"OK    bảng tính sẵn map {n_map}: {samples} cặp khoảng cách + quỹ đạo, 300 cặp 'tới được', "
          f"{len(tables.best_delivery)} cặp (trạm, địa chỉ) trùng hàm gốc")


def main():
    check_tables()
    check(11, 8, 120, 1, 3)
    check(14, 20, 40, 2, 4)
    check(20, 24, 20, 3, 6)             # map 20x20 có 28 trạm nhận (xe xuất phát tại trạm)
    check(14, 16, 40, 4, 2, algorithm="ca_pso_distance")
    # Map > 400 ô: get_heuristic chế độ lười -> kiểm cả bảng khoảng cách giữ cố định (S5).
    check(32, 40, 20, 5, 3)
    print("PSO tăng tốc trùng khít PSO gốc")


if __name__ == "__main__":
    main()
