# -*- coding: utf-8 -*-
"""Kiểm chứng nền tảng mô phỏng.

1. Bản đồ sinh N=11 trùng khít map chuẩn của hệ thật.
2. Biên dạng vận tốc từ đứng yên trùng công thức HETHONG/Toàn (move_seconds_for).
3. Robot nhận batch: thời điểm từng STEP/TURN/BATCH_DONE trùng từng tick với
   VirtualRobotSim của Toàn (khi có thư mục Toàn/HETHONG cạnh software_v2).
4. Nối lệnh F khi đang chạy: không dừng ở cuối ô (nhanh hơn 2 lệnh rời).
5. Kênh: mất kết nối thì giữ gói, nối lại thì giao đúng thứ tự.
6. Tránh va chạm cục bộ: lọc cặp theo lưới == duyệt mọi cặp.
7. Sổ đơn: chuỗi đơn mỗi trạm không phụ thuộc RNG toàn cục.
8. Phát hiện va chạm: hai thân xe chồng nhau -> phiên dừng với thông tin va chạm.

Chạy: python -m simlab.tests.test_platform   (cwd = software_v2)."""
import importlib.util
import random
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from config import settings                                  # noqa: E402

settings.reset_to_default_map()

from algorithms.local_avoidance import LocalCollisionAvoidance   # noqa: E402
from algorithms.traffic import TrafficManager                # noqa: E402
from simlab import mapgen                                    # noqa: E402
from simlab.channel import Channel                           # noqa: E402
from simlab.orders import OrderBook                          # noqa: E402
from simlab.params import SimParams                          # noqa: E402
from simlab.robot import Robot                               # noqa: E402

TOAN = ROOT.parent / "Toàn" / "HETHONG"


def test_generated_11_equals_standard_map():
    traffic = TrafficManager(11, settings.REMOVE_NODES)
    standard = {((x, y), tuple(t)) for x in range(11) for y in range(11)
                for t, _ in traffic.get_valid_neighbors(x, y)}
    assert set(mapgen.lane_edges(11)) == standard
    assert mapgen.pickup_nodes(11, sides="tb") == list(settings.PICKUP_NODES)
    assert set(mapgen.delivery_cells(11)) == set(settings.DELIVERY_NODES)
    # Đánh số địa chỉ (phân vùng ngang, zíc-zắc) trùng khít bảng 12 địa chỉ của hệ thật.
    codes = mapgen.shelf_addresses(11)
    assert {code: sorted(cells) for code, cells in settings.CONFIG_DELIVERY_LOCATIONS.items()} == \
           {code: sorted(c for c, k in codes.items() if k == code) for code in range(1, 13)}


def test_generated_32_layout():
    """32x32: 44 trạm nhận trên 4 cạnh, 40 địa chỉ (10x4), 10 phân vùng, mỗi phân vùng đủ 40 địa chỉ."""
    data = mapgen.generate_map(32)
    pickups = [tuple(p) for p in data["pickup_nodes"]]
    assert len(pickups) == len(set(pickups)) == 44
    assert data["generator"]["addresses"] == 40 and data["generator"]["bands"] == 10
    drivable = {tuple(e["from"]) for e in data["directed_edges"]} | {tuple(e["to"]) for e in data["directed_edges"]}
    assert set(pickups) <= drivable
    codes = mapgen.shelf_addresses(32)
    for y in range(2, 30, 3):                              # từng phân vùng ngang
        band = {k for (cx, cy), k in codes.items() if y - 1 <= cy <= y + 1}
        assert band == set(range(1, 41)), y
    # Nạp qua đường của hệ thật rồi mở rộng địa chỉ (chỉ trong mô phỏng); xe xuất phát tại trạm.
    import tempfile
    from algorithms.coop_astar import CooperativePlanner
    from simlab.spawn import start_poses
    from simlab.storage import write_json
    path = Path(tempfile.mkdtemp()) / "map.json"
    write_json(path, data)
    try:
        mapgen.apply_map("generated", str(path))
        assert sorted(k for k, v in settings.CONFIG_DELIVERY_LOCATIONS.items() if v) == list(range(1, 41))
        assert len(settings.RFID_DELIVERY_MAP) == len(codes)
        planner = CooperativePlanner(32, TrafficManager(32, settings.REMOVE_NODES))
        poses = start_poses(planner, 40, standard_map=False)
        assert len({(x, y) for _, x, y, _ in poses}) == 40 and all((x, y) in pickups for _, x, y, _ in poses)
        for _, x, y, h in poses:
            assert h in [d for _, d in planner.traffic_mgr.get_valid_neighbors(x, y)]
    finally:
        settings.reset_to_default_map()


def _toan_move_seconds(p, cells):
    """config/simulation.py của Toàn, chép nguyên công thức."""
    import math
    t = min(p.speed_cm_s / p.acceleration_cm_s2, math.sqrt(p.cell_cm * cells / p.acceleration_cm_s2))
    peak = p.acceleration_cm_s2 * t
    return 2 * t + max(0.0, p.cell_cm * cells - peak * t) / peak


def test_profile_matches_toan_formula():
    for p in (SimParams(), SimParams(speed_cm_s=40, acceleration_cm_s2=60), SimParams(speed_cm_s=5)):
        for cells in range(1, 12):
            assert abs(p.move_seconds_for(cells) - _toan_move_seconds(p, cells)) < 1e-9


def _run_robot(commands, p=None):
    p = p or SimParams()
    robot = Robot("ESP1", 0, 0, 'N', p)
    robot.accept_batch(list(commands))
    log = []
    for tick in range(1, 5000):
        for event in robot.tick():
            log.append((tick, event[0]))
            if event[0] == 'BATCH_DONE':
                return log
    raise AssertionError("robot không xong batch")


def test_batch_timing_matches_toan_robot():
    if not (TOAN / "core" / "virtual_robot_sim.py").exists():
        print("  (bỏ qua: không thấy Toàn/HETHONG)")
        return
    saved = {k: v for k, v in sys.modules.items() if k == "config" or k.startswith("config.")}
    for k in saved:
        del sys.modules[k]
    sys.path.insert(0, str(TOAN))
    try:
        import config.simulation as toan_cfg
        spec = importlib.util.spec_from_file_location("toan_vrs", TOAN / "core" / "virtual_robot_sim.py")
        toan = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(toan)
        tp = toan_cfg.SimulationSettings()
        for commands in ("F", "FFFF", "LFFRF", "RFFFFFFFLLFFF", "FLFRFLFRF"):
            sim = toan.VirtualRobotSim("ESP1", 0, 0, "N", tp)
            sim.online, sim._startup_ticks_left = True, 0
            sim.accept_batch(list(commands))
            expected = []
            for tick in range(1, 5000):
                events = sim.tick()
                expected += [(tick, e[0]) for e in events]
                if any(e[0] == 'BATCH_DONE' for e in events):
                    break
            assert _run_robot(commands) == expected, commands
    finally:
        sys.path.remove(str(TOAN))
        for k in [k for k in sys.modules if k == "config" or k.startswith("config.")]:
            del sys.modules[k]
        sys.modules.update(saved)


def test_streaming_does_not_stop_between_cells():
    p = SimParams()
    robot = Robot("ESP1", 0, 0, 'N', p)
    robot.accept_batch(['F'])
    done = None
    for tick in range(1, 200):
        if tick == 5:
            robot.accept_batch(['F'])           # tới lúc xe còn đang chạy ô đầu
        if any(e[0] == 'BATCH_DONE' for e in robot.tick()):
            done = tick
            break
    separate = 2 * p.command_ticks('F')
    chained = p.ticks(p.move_seconds_for(2))
    assert done is not None and chained <= done < separate, (done, chained, separate)


def test_channel_holds_and_flushes_in_order():
    p = SimParams(comm_fail_pct=100.0, comm_recover_pct=100.0, comm_model='hold')   # mô hình cũ
    ch = Channel(["A"], p, random.Random(1), step_ticks=1)
    got_down, got_up = [], []
    ch.on_down = lambda n, m: got_down.append(m)
    ch.on_up = lambda n, e: got_up.append(e)
    ch.update(1)                                  # A mất kết nối
    assert not ch.is_connected("A")
    ch.send_down("A", "!B")
    ch.send_down("A", ("BATCH", ["F"]))
    ch.send_up("A", ("STEP", "N"))
    assert got_down == [] and got_up == []
    ch.update(2)                                  # nối lại (fc = 100%)
    assert ch.is_connected("A")
    assert got_down == ["!B", ("BATCH", ["F"])] and got_up == [("STEP", "N")]


def test_local_avoidance_spatial_index_equals_full_scan():
    dirs = {'N': (0, 1), 'E': (1, 0), 'S': (0, -1), 'W': (-1, 0)}
    for seed in range(15):
        histories = []
        for spatial in (False, True):
            rr = random.Random(seed)
            la = LocalCollisionAvoidance(spatial_index=spatial, rng=random.Random(seed + 1), deadlock_ticks=40)
            pos = {f"R{i}": (rr.uniform(0, 120), rr.uniform(0, 120)) for i in range(30)}
            hd = {k: rr.choice('NESW') for k in pos}
            history = []
            for _ in range(200):
                for k in list(pos):
                    if k in la.braked:
                        continue
                    x, y = pos[k]
                    dx, dy = dirs[hd[k]]
                    pos[k] = ((x + dx * 2.5) % 120, (y + dy * 2.5) % 120)
                    if rr.random() < 0.03:
                        hd[k] = rr.choice('NESW')
                history.append(tuple(la.step(pos, hd, {})))
            histories.append(history)
        assert histories[0] == histories[1], seed


def test_orders_independent_of_global_random():
    pickups = [(0, 0), (3, 0), (1, 10)]
    first = OrderBook(7, pickups, range(1, 13))
    a = [first.next(p) for p in pickups * 5]
    random.seed(123)
    random.random()
    second = OrderBook(7, pickups, range(1, 13))
    assert [second.next(p) for p in pickups * 5] == a


def test_collision_detected_and_stops_session():
    import tempfile
    from simlab.runner import Simulation
    spec = {"robots": [["ESP1", 0, 3, 'E'], ["ESP2", 1, 3, 'W']], "algorithm": "ca_pso",
            "local_avoidance": False, "seed": 1, "params": SimParams().to_dict(), "log_level": "off"}
    sim = Simulation(spec)
    sim.system.fleet.is_running = False           # không cho thuật toán chen vào
    sim.robots["ESP1"].accept_batch(['F'])         # lao thẳng vào xe đang đứng ở ô kế
    for _ in range(40):
        if sim.step():
            break
    assert sim.collision is not None and sim.collision["robots"] == ["ESP1", "ESP2"], sim.collision


def test_live_outage_and_replay():
    import tempfile
    from simlab.recording import TraceReader
    from simlab.runner import Simulation

    spec = {"robots": [["ESP1", 0, 3, "E"]], "demo_outage": True, "seed": 1}
    sim = Simulation(spec)
    messages = []
    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory) / "trace.gz"
        result = sim.run(32, path, progress=messages.append, record_every=10)
        trace = TraceReader(path)
        events = [event["k"] for index in range(len(trace)) for event in trace.frame(index).get("e", [])]
        assert events.count("COMM_LOST") == events.count("COMM_BACK") == 1
        assert 0 <= trace.frame(-1)["battery"][0] <= 100
    assert result["demo_outage"] and sim.channel.is_connected("ESP1")
    assert messages[-1]["phase"] == "live" and messages[-1]["missions"]
    assert "completion_pct" in result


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
