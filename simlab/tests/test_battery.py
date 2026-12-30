"""Kiểm thử pin và sạc của HMI mô phỏng (core/battery.py)."""
import random
import sys
from pathlib import Path

from algorithms.coop_astar import CooperativePlanner
from algorithms.traffic import TrafficManager
from config import settings
from core.battery import BatteryManager
from core.fleet_manager import FleetManager
from core.robot_proxy import SimulationProxy

ROOT = Path(__file__).resolve().parents[2]


def build(sample=True, count=3):
    settings.reset_to_default_map()
    if sample:
        assert settings.load_custom_map(str(ROOT / "ban_do_mau_vung_cam_tram_sac.json"))
    random.seed(1)
    traffic = TrafficManager(settings.GRID_N, settings.REMOVE_NODES)
    planner = CooperativePlanner(settings.GRID_N, traffic)
    planner.action_ticks = 1
    fleet = FleetManager(settings.GRID_N, traffic, planner, SimulationProxy())
    fleet.hardware_mode = True
    fleet.energy = BatteryManager(fleet)
    fleet.setup_robots(count)
    fleet.is_running = True
    return fleet


def test_enough_for_whole_trip_and_return():
    fleet = build()
    r, energy = fleet.robots["ESP01"], fleet.energy
    pickup, address = settings.PICKUP_NODES[0], 3
    need = energy.needed(r, pickup, address)
    r.battery_percent = need + settings.SIM_BATTERY_RESERVE
    assert energy.can_serve(r, pickup, address)
    r.battery_percent -= 0.5
    assert not energy.can_serve(r, pickup, address)


def test_low_robots_reserve_different_chargers():
    fleet = build(count=5)
    for r in fleet.robots.values():
        r.battery_percent = 12
    fleet.energy.update()
    going = [r.target_node for r in fleet.robots.values() if r.state == "TO_CHARGE"]
    waiting = [r for r in fleet.robots.values() if r.needs_charge]
    assert len(going) == len(set(going)) == 3 and set(going) == settings.CHARGING_NODES
    assert len(waiting) == 2 and all(r.state == "IDLE" for r in waiting)


def test_charge_then_back_to_work():
    fleet = build(count=2)
    r = fleet.robots["ESP01"]
    r.state, r.target_node, r.battery_percent = "CHARGING", (5, 5), 20
    r.x, r.y = 5, 5
    seconds = 0
    while r.state == "CHARGING" and seconds < 60:
        fleet.energy.charge(r)
        seconds += settings.LOGIC_INTERVAL_MS / 1000
    assert r.state == "IDLE" and r.battery_percent >= settings.SIM_CHARGE_TOPUP
    assert abs(seconds - 60 / settings.SIM_CHARGE_PERCENT_PER_SECOND) < 0.2, seconds


def test_empty_robot_becomes_obstacle_and_reset_clears():
    fleet = build(count=2)
    r = fleet.robots["ESP01"]
    r.battery_percent, r.state = 0, "TO_PICKUP"
    r.current_job_pickup = r.target_node = next(p for p in settings.PICKUP_NODES if p != (r.x, r.y))
    fleet.energy.update()
    assert r.name in fleet.energy.dead and r.state == "IDLE" and r.current_job_pickup is None
    assert (r.x, r.y) in fleet.obstacle_cells("ESP02")
    fleet.setup_robots(2)
    assert not fleet.energy.dead and not fleet.static_obstacles


def test_chargers_are_not_shortcuts():
    fleet = build(count=1)
    r = fleet.robots["ESP01"]
    assert fleet.energy.keep_out(r) == settings.CHARGING_NODES
    r.state, r.target_node = "TO_CHARGE", (5, 5)
    assert fleet.energy.keep_out(r) == settings.CHARGING_NODES - {(5, 5)}


def test_robot_leaving_charger_still_occupies_it():
    fleet = build(count=2)
    r, other = fleet.robots["ESP01"], fleet.robots["ESP02"]
    r.x, r.y = 4, 5
    assert fleet.energy._choose(r) == (5, 5)
    other.x, other.y, other.state = 5, 5, "IDLE"
    assert fleet.energy._choose(r) != (5, 5)


def test_switch_to_nearer_free_charger():
    fleet = build(count=1)
    r = fleet.robots["ESP01"]
    r.x, r.y, r.state, r.target_node = 1, 4, "TO_CHARGE", (8, 5)
    fleet.energy.update()
    assert r.state == "TO_CHARGE" and r.target_node == (2, 5)


def test_swap_saves_the_weaker_robot():
    fleet = build(count=2)
    a, b = fleet.robots["ESP01"], fleet.robots["ESP02"]
    a.x, a.y, a.battery_percent, a.state, a.target_node = 8, 4, 10, "TO_CHARGE", (5, 5)
    b.x, b.y, b.battery_percent, b.state, b.target_node = 6, 9, 17, "TO_CHARGE", (8, 5)
    b.wait_robot = True                    # đang chạy dở một ô vẫn đổi được
    fleet.energy._swap_chargers()
    assert (a.target_node, b.target_node) == ((8, 5), (5, 5))
    fleet.energy._swap_chargers()
    assert (a.target_node, b.target_node) == ((8, 5), (5, 5))


def test_waits_instead_of_long_detour_but_not_forever():
    fleet = build(count=1)
    r, energy = fleet.robots["ESP01"], fleet.energy
    r.x, r.y, r.state, r.target_node = 7, 3, "TO_CHARGE", (8, 5)
    shortest = energy._from((7, 3))[(8, 5)]
    assert not energy.should_wait(r, ["F"] * (shortest + settings.SIM_CHARGE_DETOUR))
    longer = ["F"] * (shortest + settings.SIM_CHARGE_DETOUR + 1)
    ticks = 0
    while energy.should_wait(r, longer):
        ticks += 1
        fleet.tick_counter += 1
        assert ticks < 10000
    assert ticks == settings.SIM_CHARGE_PATIENCE_S * 1000 // settings.LOGIC_INTERVAL_MS


def test_default_map_avoids_pickup_corners():
    settings.reset_to_default_map()
    assert settings.charging_stations() == {(10, 0), (0, 10)}


def with_buffer(count):
    """Bản đồ mẫu, trạm sạc (2, 5) chuyển tới (0, 3), ô đệm (0, 4) nằm ngay trước lối vào trạm đó."""
    fleet = build(count=count)
    settings.CHARGING_NODES, settings.WAITING_NODES = {(0, 3)}, {(0, 4)}
    moves = {(1, 4): {(0, 4), (1, 5)}, (0, 4): {(0, 3)}, (0, 3): {(1, 3)}, (1, 3): {(1, 4)}}
    fleet.traffic_mgr.get_valid_neighbors = lambda x, y: [(n, 1) for n in moves.get((x, y), ())]
    fleet.energy.reset()
    fleet.energy._enough = lambda robot, *_: robot.battery_percent >= 50
    for r in fleet.robots.values():
        r.x, r.y = 9, 9
    return fleet


def test_idle_robot_without_work_does_not_charge():
    fleet = build(count=1)
    r = fleet.robots["ESP01"]
    r.battery_percent = 40
    fleet.energy._open_pickups = lambda: []
    fleet.energy.update()
    assert r.state == "IDLE" and not r.needs_charge


def test_waits_in_buffer_when_chargers_full():
    fleet = with_buffer(2)
    a, b = fleet.robots["ESP01"], fleet.robots["ESP02"]
    a.x, a.y, a.state, a.target_node = 0, 3, "CHARGING", (0, 3)
    b.x, b.y, b.battery_percent = 1, 4, 12
    fleet.energy.update()
    assert b.state == "TO_CHARGE" and b.target_node == (0, 4)
    assert (0, 4) not in fleet.energy.keep_out(b) and (0, 4) in fleet.energy.keep_out(a) | {(0, 4)}
    b.x, b.y = 0, 4
    fleet.energy.park(b)
    fleet.energy.update()
    assert b.state == "IDLE" and b.needs_charge and not fleet.energy.may_wander(b)
    a.x, a.y, a.state, a.target_node = 1, 3, "IDLE", None          # trạm vừa trống
    a.battery_percent = 12                                         # xe ngoài vùng đệm không được chen
    b.battery_percent = 30
    fleet.energy.update()
    assert b.target_node == (0, 3) and a.state == "IDLE" and a.needs_charge
    b.x, b.y = 0, 3                                                # ô đệm trống: xe kế tiếp vào
    fleet.energy.update()
    assert a.target_node == (0, 4)


def test_parked_robot_takes_charger_it_would_block():
    fleet = with_buffer(2)
    far, parked = fleet.robots["ESP01"], fleet.robots["ESP02"]
    far.x, far.y, far.state, far.target_node = 1, 3, "TO_CHARGE", (0, 3)
    parked.x, parked.y, parked.battery_percent = 0, 4, 30
    fleet.energy.update()
    assert parked.target_node == (0, 3) and far.target_node == (0, 4)


def test_charger_behind_dead_robot_is_skipped():
    fleet = build(count=2)
    r, wreck = fleet.robots["ESP01"], fleet.robots["ESP02"]
    r.x, r.y = 6, 5
    wreck.x, wreck.y, wreck.battery_percent = 7, 5, 0               # nằm ngay lối vào duy nhất của (8, 5)
    fleet.energy.update()
    assert (8, 5) not in fleet.energy._from((6, 5)) and fleet.energy._choose(r) != (8, 5)


def test_buffer_is_not_a_shortcut():
    fleet = with_buffer(1)
    r = fleet.robots["ESP01"]
    assert settings.WAITING_NODES <= fleet.energy.keep_out(r)
    r.state, r.target_node = "TO_CHARGE", (0, 3)
    assert not settings.WAITING_NODES & fleet.energy.keep_out(r)


def lane(count=2):
    """Làn đệm (2, 4) -> (1, 4) chỉ thoát ra qua trạm sạc (0, 4) rồi (0, 3)."""
    fleet = build(count=count)
    settings.CHARGING_NODES, settings.WAITING_NODES = {(0, 4)}, {(1, 4), (2, 4)}
    moves = {(3, 4): {(2, 4), (3, 3)}, (2, 4): {(1, 4)}, (1, 4): {(0, 4)}, (0, 4): {(0, 3)}, (0, 3): {(1, 3)},
             (1, 3): {(2, 3)}, (2, 3): {(3, 3)}, (3, 3): {(3, 2)}, (3, 2): {(3, 1)}, (3, 1): {(3, 0)}, (3, 0): {(3, 4)}}
    fleet.traffic_mgr.get_valid_neighbors = lambda x, y: [(n, 1) for n in moves.get((x, y), ())]
    fleet.energy.reset()
    return fleet


def test_start_in_buffer_front_first():
    fleet = lane()
    assert fleet.energy.start_cells() == [(1, 4), (2, 4)]
    fleet.setup_robots(2)
    assert [(r.x, r.y) for r in fleet.robots.values()] == [(1, 4), (2, 4)]


def test_full_robot_leaves_buffer_through_free_charger():
    fleet = lane()
    front, back = fleet.robots.values()
    front.x, front.y, back.x, back.y = 1, 4, 2, 4
    energy = fleet.energy
    assert energy._from((1, 4), leave=True)[(3, 0)] == 8 and (3, 0) not in energy._from((1, 4))
    assert energy.keep_out(front) == {(2, 4)} and not energy.keep_out(back)
    assert not energy.boxed_in(front) and energy.boxed_in(back) and not energy.can_serve(back, (3, 0), 1)
    energy.update()
    assert not front.needs_charge and front.state == "IDLE"        # đủ pin: đứng nghỉ, không bị coi là chờ sạc
    front.state, front.x, front.y = "TO_PICKUP", 0, 3
    assert not energy.boxed_in(back)
    front.state, front.x, front.y = "CHARGING", 0, 4
    assert energy.boxed_in(back)


def test_stuck_empty_robot_uses_buffer():
    fleet = lane()
    r, other = fleet.robots.values()
    other.x, other.y = 9, 9
    r.x, r.y, r.state, r.target_node, r.current_job_pickup = 3, 4, "TO_PICKUP", (3, 0), (3, 0)
    ticks = int(settings.SIM_REFUGE_AFTER_S * 1000 / settings.LOGIC_INTERVAL_MS)
    for _ in range(ticks - 1):
        fleet.energy.update()
    assert r.state == "TO_PICKUP"
    fleet.energy.update()
    assert r.state == "TO_CHARGE" and r.target_node == (1, 4) and r.current_job_pickup is None
    r.x, r.y = 1, 4
    fleet.energy.park(r)
    fleet.energy.update()
    assert r.state == "IDLE" and not r.needs_charge                # còn đủ pin: sẵn sàng nhận việc lại
    r.x, r.y, r.state, r.target_node = 3, 4, "TO_DELIVERY", (3, 0)  # xe đang chở hàng không bỏ hàng đi tránh
    for _ in range(ticks * 2):
        fleet.energy.update()
    assert r.state == "TO_DELIVERY"


def main():
    tests = [(k, v) for k, v in globals().items() if k.startswith("test_")]
    failed = 0
    for name, fn in tests:
        try:
            fn()
            print(f"OK    {name}")
        except AssertionError as error:
            failed += 1
            print(f"FAIL  {name}: {error}")
    settings.reset_to_default_map()
    print(f"{len(tests) - failed}/{len(tests)} test đạt")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
