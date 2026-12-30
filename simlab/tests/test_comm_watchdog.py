# -*- coding: utf-8 -*-
"""Kiểm chứng watchdog liên lạc (core/comm_watchdog.py) + lệnh !R + định vị hoàn hảo.

1. !R: xe đang dở ô thì đi nốt ô đó rồi BATCH_DONE; chưa rời tâm ô thì đứng yên, BATCH_DONE.
2. Tầng phanh: vật cản tĩnh phía trước cùng làn -> phanh; khác làn -> không;
   xe mất liên lạc không bao giờ bị chọn nhường; không truyền gì -> y hệt cũ.
3. Mặc định mode REAL: ô vật cản = ô server biết + phần còn lại của batch đang chạy.
4. Tích hợp: một xe mất kết nối kéo dài -> mất liên lạc -> TREO (vật cản tĩnh) ->
   nối lại -> được phân lại đường đi; cả phiên không va chạm.

Chạy: python -m simlab.tests.test_comm_watchdog   (cwd = software_v2)."""
import sys
import tempfile
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from config import settings                                  # noqa: E402

settings.reset_to_default_map()

from algorithms.local_avoidance import LocalCollisionAvoidance   # noqa: E402
from core.comm_watchdog import CommWatchdog                  # noqa: E402
from simlab.params import SimParams                          # noqa: E402
from simlab.robot import Robot                               # noqa: E402


def _run_until_done(robot, limit=400):
    for _ in range(limit):
        if ('BATCH_DONE',) in robot.tick():
            return True
    return False


def test_abort_finishes_current_cell_only():
    robot = Robot("A", 0, 0, 'N', SimParams())
    robot.accept_batch(list("FFFF"))
    for _ in range(3):
        robot.tick()
    assert robot._dist > 0 and (robot.x, robot.y) == (0, 0)
    robot.abort()
    assert _run_until_done(robot)
    assert (robot.x, robot.y) == (0, 1) and robot.cmd is None and not robot.pending


def test_abort_before_moving_stays_and_reports_done():
    robot = Robot("A", 2, 2, 'E', SimParams())
    robot.set_locked(True)
    robot.accept_batch(list("FFL"))
    robot.tick()
    robot.abort()
    assert robot.tick() == [('BATCH_DONE',)]
    assert (robot.x, robot.y, robot.heading) == (2, 2, 'E') and not robot.locked
    idle = Robot("B", 0, 0, 'N', SimParams())
    idle.abort()                                    # đang rảnh: vẫn báo BATCH_DONE
    assert idle.tick() == [('BATCH_DONE',)]


def test_avoidance_static_obstacle_and_uncontrollable():
    av = LocalCollisionAvoidance(spatial_index=True)
    pos, hd = {"A": (0.0, 0.0)}, {"A": 'N'}
    actions = av.step(pos, hd, static={"Z": [(0.0, 20.0)]})
    assert [(a.robot, a.command, a.blocker) for a in actions] == [("A", '!B', "Z")]
    assert av.step(pos, hd, static={"Z": [(0.0, 20.0)]}) == []      # không tự nhả
    av = LocalCollisionAvoidance(spatial_index=True)
    assert av.step(pos, hd, static={"Z": [(15.0, 15.0)]}) == []     # khác làn
    # Đối đầu cùng làn: luật cũ chọn 1 xe nhường; xe đó mất liên lạc -> xe kia nhường.
    pos2, hd2 = {"A": (0.0, 0.0), "B": (0.0, 25.0)}, {"A": 'N', "B": 'S'}
    base = LocalCollisionAvoidance(rng=SimpleNamespace(choice=lambda s: s[0]))
    lower = base.step(pos2, hd2)[0].robot
    other = "B" if lower == "A" else "A"
    swapped = LocalCollisionAvoidance(rng=SimpleNamespace(choice=lambda s: s[0]))
    assert swapped.step(pos2, hd2, uncontrollable={lower})[0].robot == other
    both = LocalCollisionAvoidance(rng=SimpleNamespace(choice=lambda s: s[0]))
    assert both.step(pos2, hd2, uncontrollable={"A", "B"}) == []


def test_uncontrollable_rules_from_collision_46():
    """Va chạm 18/10 (phiên 46_18_10_2026, 98x98/132 xe, mức 6): ESP16 đã qua điểm xung
    đột bị bắt nhường ESP127 đang mất liên lạc -> dừng ngay trong giao lộ; ESP127 nối
    lại, !K phá deadlock bị giữ tới nơi, cặp bị coi là 'đã xử lý' -> đâm."""
    rng = SimpleNamespace(choice=lambda s: s[0])
    # CA 2: A (Đông) còn lao tới P, B (Nam) đã qua P 1.6cm. A mất liên lạc -> KHÔNG phanh B.
    pos = {"A": (0.0, 0.0), "B": (15.0, -1.6)}
    hd = {"A": 'E', "B": 'S'}
    assert LocalCollisionAvoidance(rng=rng).step(pos, hd)[0].robot == "A"       # luật thường
    av = LocalCollisionAvoidance(rng=rng)
    assert av.step(pos, hd, uncontrollable={"A"}) == [] and not av.braked
    # CA 1: cả hai cùng lao vào P; A mất liên lạc -> B nhường thay, đánh dấu 'swapped'.
    pos1 = {"A": (0.0, 0.0), "B": (20.0, 12.0)}
    av = LocalCollisionAvoidance(rng=rng)
    base = LocalCollisionAvoidance(rng=rng).step(pos1, hd)[0].robot
    assert base == "A"                                     # luật thường: A xa P hơn -> A nhường
    actions = av.step(pos1, hd, uncontrollable={"A"})
    assert [(x.robot, x.command) for x in actions] == [("B", '!B')] and av.braked["B"].get('swapped')
    # A liên lạc lại -> nhả B và xét lại ngay: A nhường theo luật thường, trong CÙNG lượt.
    actions = av.step(pos1, hd)
    assert [(x.robot, x.command) for x in actions] == [("B", '!K'), ("A", '!B')], actions
    # Không phá deadlock cho xe đang mất liên lạc.
    av = LocalCollisionAvoidance(deadlock_ticks=3, rng=rng)
    av.braked.update({"A": {'blocker': "B", 'point': (0, 0), 'kind': 'cross'},
                      "B": {'blocker': "A", 'point': (0, 0), 'kind': 'cross'}})
    far = {"A": (0.0, 0.0), "B": (0.0, 25.0)}
    hd2 = {"A": 'N', "B": 'E'}
    for _ in range(5):
        actions = av.step(far, hd2, uncontrollable={"A"})
        assert all(x.robot != "A" for x in actions), actions


def test_robot_interlock_stops_at_cell_center():
    """Báo cáo tại tâm ô không có ACK -> đứng ĐÚNG tâm ô đó, huỷ phần còn lại, chờ !R."""
    robot = Robot("A", 0, 0, 'N', SimParams())
    robot.accept_batch(list("FFFF"))
    for _ in range(400):
        events = robot.tick()
        if events:
            break
    assert events and events[0][0] == 'STEP'
    robot.interlock(events)                      # đang chạy nối tiếp qua tâm ô (0,1)
    assert robot.pose()[:2] == (0.0, 1.0) and robot.halted and not robot.pending
    for _ in range(100):
        assert robot.tick() == [] and robot.pose()[:2] == (0.0, 1.0)
    robot.set_locked(True)
    robot.set_locked(False)                      # !K cũ: không làm robot chạy lại
    assert robot.tick() == [] and not robot.moving
    assert robot.take_outbox() == events and robot.outbox == []
    robot.abort()                                # !R: gỡ chốt, báo xong, vẫn ở (0,1)
    assert robot.tick() == [('BATCH_DONE',)] and (robot.x, robot.y) == (0, 1) and not robot.halted


def test_channel_ack_mode_drops_and_reports_failure():
    from simlab.channel import Channel
    p = SimParams(comm_fail_pct=100.0, comm_recover_pct=100.0, comm_model='ack')
    ch = Channel(["A"], p, __import__("random").Random(1), step_ticks=1)
    got_down, got_up = [], []
    ch.on_down = lambda n, m: got_down.append(m)
    ch.on_up = lambda n, e: got_up.append(e)
    ch.update(1)
    assert not ch.is_connected("A")
    assert ch.send_down("A", ("BATCH", ["F"])) is False
    assert ch.send_up("A", ("STEP", "N")) is False
    ch.update(2)
    assert ch.is_connected("A") and got_down == [] and got_up == []     # mất hẳn, không giữ
    assert ch.send_up("A", ("STEP", "N")) is True and got_up == [("STEP", "N")]


def _pick(sim, moving):
    fleet = sim.system.fleet
    for _ in range(2400):
        assert not sim.step(), sim.collision
        if fleet.tick_counter < 200:
            continue
        for n, r in fleet.robots.items():
            truth = sim.robots[n]
            if moving and r.wait_robot and truth.moving and truth._dist % sim.params.cell_cm > 3:
                return n                         # đang lăn bánh giữa hai tâm ô
            if not moving and not r.wait_robot and not truth.moving and r.state == "TO_PICKUP" \
                    and not r.path_queue and r.wait_timer == 0:
                return n
    raise AssertionError("không tìm được xe phù hợp")


def _cut(sim, name):
    sim.channel.connected[name] = False
    sim.channel.lost_since[name] = sim.system.fleet.tick_counter


def _recover_and_check(sim, name, max_s=4.0):
    """Nối lại -> server xác nhận vị trí THẬT, gỡ phong toả, xe chạy tiếp; không va chạm."""
    fleet, robot = sim.system.fleet, sim.robots[name]
    sim.channel._reconnect(name, fleet.tick_counter)
    r = fleet.robots[name]
    for _ in range(int(max_s * 20)):
        assert not sim.step(), sim.collision
        if r.comm_ok and name not in fleet.static_obstacles and not robot.halted:
            break
    assert r.comm_ok and name not in fleet.static_obstacles and not robot.halted, \
        "chưa xác nhận vị trí sau khi nối lại"
    assert (r.x, r.y) == (robot.x, robot.y), ((r.x, r.y), (robot.x, robot.y))
    start = (robot.x, robot.y)
    for _ in range(60 * 20):
        assert not sim.step(), sim.collision
        if (robot.x, robot.y) != start:
            return
    raise AssertionError("xe không được lập kế hoạch mới sau khi xác nhận vị trí")


def test_uplink_loss_halts_at_B_and_locks_A_B():
    """Uplink rơi khi xe đang lăn bánh A->B: xe tới TÂM ô B, báo cáo không ACK -> đứng tại
    B. Server không thấy tiến độ -> COMM_LOST, khoá {A, B} (A = ô xác nhận cuối)."""
    sim = _session(seed=5)
    fleet = sim.system.fleet
    name = _pick(sim, moving=True)
    robot, r = sim.robots[name], fleet.robots[name]
    a = (r.x, r.y)
    _cut(sim, name)
    for _ in range(40):
        assert not sim.step(), sim.collision
        if robot.halted:
            break
    assert robot.halted
    x, y, _ = robot.pose()
    assert (x, y) == (float(robot.x), float(robot.y)), "phải đứng đúng tâm ô"
    b = (robot.x, robot.y)
    for _ in range(int(5 * 20)):
        assert not sim.step(), sim.collision
        assert robot.pose()[:2] == (x, y)
        if not r.comm_ok:
            break
    assert not r.comm_ok and fleet.static_obstacles[name] >= {a, b}, (a, b, fleet.static_obstacles.get(name))
    assert (r.x, r.y) == a                       # server chưa biết xe đã tới B
    _recover_and_check(sim, name)                # STEP gửi lại -> server biết đúng là B


def test_downlink_loss_keeps_robot_at_A():
    """Downlink rơi: batch không tới -> xe đứng yên ở A; server vẫn khoá {A, B}."""
    sim = _session(seed=4)
    fleet = sim.system.fleet
    name = _pick(sim, moving=False)
    robot, r = sim.robots[name], fleet.robots[name]
    _cut(sim, name)
    a = (robot.x, robot.y)
    for _ in range(int(20 * 20)):
        assert not sim.step(), sim.collision
        if not r.comm_ok:
            break
    assert not r.comm_ok and (robot.x, robot.y) == a and a in fleet.static_obstacles[name]
    assert sim.channel.dropped_down >= 1         # batch đã rơi
    _recover_and_check(sim, name)


def test_short_outage_self_heals():
    """Đứt rất ngắn: xe chốt tại tâm ô, kênh thông lại TRƯỚC khi server hết hạn chờ ->
    server tự phát hiện (không thấy tiến độ tiếp), !R, xác nhận vị trí, chạy tiếp."""
    sim = _session(seed=5)
    fleet = sim.system.fleet
    name = _pick(sim, moving=True)
    robot = sim.robots[name]
    _cut(sim, name)
    for _ in range(40):
        assert not sim.step(), sim.collision
        if robot.halted:
            break
    assert robot.halted
    _recover_and_check(sim, name, max_s=8.0)
    assert sim.system.counts().get("recovered", 0) >= 1


def test_short_outage_self_heals_perfect_localization():
    """Phiên 49 (19/10): định vị hoàn hảo -> không có POSE, đường duy nhất để server biết
    xe đã nối lại là HELLO_OK. Trả lời đồng bộ trong lúc watchdog gọi lại thì frame bị xoá
    ở cuối CommWatchdog.tick() -> xe nối lại bị coi là TREO sau 30s."""
    sim = _session(seed=5, perfect_localization=True)
    fleet = sim.system.fleet
    name = _pick(sim, moving=True)
    robot, r = sim.robots[name], fleet.robots[name]
    _cut(sim, name)
    for _ in range(40):
        assert not sim.step(), sim.collision
        if robot.halted:
            break
    assert robot.halted
    for _ in range(5 * 20):                    # server phát hiện COMM_LOST
        assert not sim.step(), sim.collision
    assert not r.comm_ok
    _recover_and_check(sim, name, max_s=8.0)
    assert not r.hung and sim.system.counts()["hung_events"] == 0


def test_default_cells_cover_remaining_inflight():
    r = SimpleNamespace(name="Z", x=2, y=3, heading='N', wait_robot=True)
    fleet = SimpleNamespace(robots={"Z": r})
    gw = SimpleNamespace(_inflight_path={"Z": [(2, 2), (2, 3), (2, 4), (3, 4)]})
    wd = CommWatchdog(fleet, gw, now=lambda: 0.0)
    assert wd.cells_of("Z", r) == {(2, 3), (2, 4), (3, 4)}


def _session(seed=3, robots=6, perfect_localization=False):
    from simlab.runner import Simulation
    from simlab.worker import prepare_spec
    # Không tự mất/nối kết nối (fc = 0): test tự cắt và tự nối.
    params = SimParams(comm_fail_pct=0.0, comm_recover_pct=0.0,
                       perfect_localization=perfect_localization).to_dict()
    spec = {"map": {"kind": "standard", "n": 11}, "robot_count": robots, "algorithm": "ca_pso",
            "local_avoidance": True, "safe_planning": True, "seed": seed, "params": params,
            "log_level": "off"}
    import contextlib
    import io
    with contextlib.redirect_stdout(io.StringIO()):
        spec = prepare_spec(Path(tempfile.mkdtemp(prefix="wd_")), spec)
    return Simulation(spec)


def test_hung_robot_becomes_obstacle_then_rejoins():
    sim = _session()
    fleet, channel = sim.system.fleet, sim.channel
    name = None
    for _ in range(2400):                      # tối đa 120s: chờ một xe đang chạy batch
        assert not sim.step(), sim.collision
        busy = [n for n, r in fleet.robots.items() if r.wait_robot and sim.robots[n].moving]
        if busy and fleet.tick_counter > 200:
            name = busy[0]
            break
    assert name is not None
    channel.connected[name] = False
    channel.lost_since[name] = fleet.tick_counter
    r = fleet.robots[name]
    seen_silent = False
    for _ in range(int(45 * 20)):              # 45s mô phỏng: > 30s ngưỡng treo
        assert not sim.step(), sim.collision
        seen_silent = seen_silent or not r.comm_ok
        if r.hung:
            break
    assert seen_silent and r.hung and not r.alive, (r.comm_ok, r.hung)
    cells = fleet.static_obstacles[name]
    assert (sim.robots[name].x, sim.robots[name].y) in cells
    assert cells <= set(fleet._occupied_rest_cells("__nobody__"))   # CA* không vạch đường vào
    state = r.state
    for _ in range(30 * 20):                   # 30s nữa vẫn treo, không ai đâm vào nó
        assert not sim.step(), sim.collision
    assert r.hung and r.state == state         # giữ nguyên nhiệm vụ
    _recover_and_check(sim, name)
    assert not r.hung and r.alive
    counts = sim.system.counts()
    assert counts["hung_events"] == 1 and counts["rejoins"] == 1 and counts["probes"] > 0, counts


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
