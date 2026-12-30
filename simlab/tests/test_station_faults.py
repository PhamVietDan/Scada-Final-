"""Kiểm thử lỗi trạm (core/station_faults.py) chạy trên HMI mô phỏng."""
import os
import sys
import tempfile
import time
import types
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PyQt6.QtWidgets import QApplication

app = QApplication.instance() or QApplication([])
from config import settings
import core.fleet_manager as fleet_module
import main as hmi
import ui.fleet_scada as scada_module
from core.station_faults import StationFaults

ROOT = Path(__file__).resolve().parents[2]
TEMP = Path(tempfile.mkdtemp())
scada_module.SUPPLY_HISTORY = TEMP / "kpi.csv"
scada_module.HISTORY = TEMP / "kpi_real.csv"
clock = [1e6]
fleet_module.time = types.SimpleNamespace(time=lambda: clock[0], perf_counter=time.perf_counter)


def start(robots=4, random_faults=False, seed=1, orders=6):
    assert settings.load_custom_map(str(ROOT / "ban_do_mau_vung_cam_tram_sac.json"))
    settings.SUPPLY_ORDERS = orders
    c = hmi.AppController()
    for t in (c.anim_timer, c.logic_timer, c.ui_timer, c.serial_timer, c.rfid_flash_timer):
        t.stop()
    d = c.dashboard
    d.robot_count = robots
    d.scada.seed.setValue(seed)
    d.scada.duration.setValue(3600)
    d.scada.strategy.setCurrentIndex(1)
    d.scada.station_random.setChecked(random_faults)
    if not c.gateway.is_connected():
        d.toggle_connection()
    d.scada.start_comparison()
    return c


def tick(c, until, limit=120):
    for _ in range(int(limit / 0.05)):
        clock[0] += 0.05
        c._logic_tick()
        q = c.dashboard.scada.stats
        total = sum(r["quantity"] for r in q.requests)
        assert total == sum(r["delivered"] for r in q.requests) + q.waiting_trips() + len(q.tasks), "mất/nhân đôi chuyến"
        found = until()
        if found:
            return found
    raise AssertionError("hết thời gian chờ")


def robot_in(c, state, far=3):
    return lambda: next((r for r in c.fleet.robots.values() if r.state == state and r.target_node
                         and abs(r.x - r.target_node[0]) + abs(r.y - r.target_node[1]) >= far), None)


def alarms(c):
    return " | ".join(c.dashboard.scada.active_alarms)


def test_pickup_fault_releases_empty_robot():
    c = start()
    r = tick(c, robot_in(c, "TO_PICKUP"))
    pickup, q = r.current_job_pickup, c.dashboard.scada.stats
    waiting, faults = len(q.pending[pickup]), c.fleet.station_faults
    born = [t["request"]["due"] for t in q.pending[pickup]]
    faults.fail(pickup)
    faults.update(q.elapsed_s)
    assert r.state == "IDLE" and not q.available(pickup)
    assert len(q.pending[pickup]) == waiting and [t["request"]["due"] for t in q.pending[pickup]] == born
    tick(c, lambda: "trạm lỗi" in alarms(c))
    for _ in range(200):                                       # trong lúc lỗi không xe nào nhắm tới kho đó
        tick(c, lambda: True)
        assert all(o.target_node != pickup or o.state != "TO_PICKUP" for o in c.fleet.robots.values())
    faults.recover(pickup)
    tick(c, lambda: any(o.current_job_pickup == pickup for o in c.fleet.robots.values()))
    assert "trạm lỗi" not in alarms(c)
    c.dashboard.scada.finish()


def test_loaded_robot_switches_cell_of_same_address():
    c = start()
    r = tick(c, robot_in(c, "TO_DELIVERY"))
    address, cell, faults = r.future_delivery_logical_id, r.target_node, c.fleet.station_faults
    faults.fail(cell)
    faults.update(c.dashboard.scada.stats.elapsed_s)
    assert r.state == "TO_DELIVERY" and r.target_node != cell
    assert r.target_node in settings.CONFIG_DELIVERY_LOCATIONS[address] and r.future_delivery_logical_id == address
    tick(c, lambda: r.state == "DROPPING")
    assert (r.x, r.y) != cell and (r.x, r.y) in settings.CONFIG_DELIVERY_LOCATIONS[address]
    trips = len(c.dashboard.scada.stats.trips)
    tick(c, lambda: len(c.dashboard.scada.stats.trips) > trips)
    assert c.dashboard.scada.stats.trips[-1]["delivered_correct"]
    c.dashboard.scada.finish()


def test_waits_when_every_cell_is_down():
    c = start(robots=2)
    r = tick(c, robot_in(c, "TO_DELIVERY"))
    q, faults, address = c.dashboard.scada.stats, c.fleet.station_faults, r.future_delivery_logical_id
    trip = q.tasks[r.name]["trip"]
    for cell in settings.CONFIG_DELIVERY_LOCATIONS[address]:
        faults.fail(cell)
    tick(c, lambda: (r.x, r.y) == r.target_node)
    began = q.elapsed_s
    tick(c, lambda: q.elapsed_s > began + 15)
    assert r.state == "TO_DELIVERY" and trip["status"] == "Đang thực hiện"
    assert "đều lỗi, đang chờ" in alarms(c) and f"{r.name}: kẹt tuyến" not in alarms(c)
    others = [t for t in q.tasks.values() if t["trip"] is not trip]
    assert all(t["trip"]["request"]["destination"] != address or t["trip"]["assigned"] <= began for t in others)
    faults.recover(r.target_node)
    tick(c, lambda: trip["status"] == "Hoàn thành")            # quét thẻ lúc trạm lỗi vẫn được chốt sau khi phục hồi
    c.dashboard.scada.finish()


def test_random_faults_repeat_with_seed():
    c = start(random_faults=True)
    tick(c, lambda: True)
    draws = []
    for seed in (5, 5, 6):
        f = StationFaults(c.fleet, seed, automatic=True)
        seen = []
        for second in range(600):
            before = set(f.down)
            f.update(second)
            seen += [(second, cell) for cell in set(f.down) - before]
        draws.append(seen)
        assert 9 <= f.count == len(seen) <= 10, (f.count, seen)
    assert draws[0] == draws[1] != draws[2]
    c.dashboard.scada.finish()
    assert c.fleet.station_faults is None


def test_manual_button_and_map():
    c = start()
    s = c.dashboard.scada
    tick(c, lambda: True)
    s.toggle_station()
    cell = s.station_choice.currentData()
    assert cell in c.fleet.station_faults.down and "Phục hồi" in s.station_button.text()
    c.dashboard.map_view.grab()
    s.toggle_station()
    assert not c.fleet.station_faults.down
    s.finish()
    assert not s.station_button.isEnabled()


def test_orders_ready_at_start():
    streams = []
    for initial in (4, 0):
        settings.SUPPLY_INITIAL_ORDERS = initial
        c = start(robots=8)
        tick(c, lambda: True)
        q = c.dashboard.scada.stats
        ready = [r for r in q.requests if r["born"] == 0]
        assert len(ready) == initial == len({r["pickup"] for r in ready}), len(ready)
        if initial:
            assert any(r.state == "TO_PICKUP" for r in c.fleet.robots.values())        # xe có việc ngay
        tick(c, lambda: q.elapsed_s > 65)
        streams.append([(r["born"], r["pickup"], r["destination"], r["quantity"]) for r in q.requests if r["born"] > 0])
        c.dashboard.scada.finish()
    settings.SUPPLY_INITIAL_ORDERS = 4
    assert streams[0] == streams[1] and len(streams[0]) >= 6                           # lệnh về sau không đổi


def test_alarm_levels():
    from ui.alarm_panel import INFO, SEVERE, WARNING
    c = start()
    s, d = c.dashboard.scada, c.dashboard
    panel, tab = s.alarm_panel, lambda: d.tab_widget.tabText(d.tab_widget.indexOf(s.alarm_page))
    assert not panel.audible                                   # kiểm thử không phát tiếng ra loa
    heard = types.SimpleNamespace(on=None)
    heard.set = lambda on: setattr(heard, "on", on)
    panel.siren, panel.audible = heard, True
    robot = tick(c, robot_in(c, "TO_PICKUP"))
    s.stats.last_conflicts[robot.name] = {(0, 0, "x")}
    s.stats.observe = lambda **_: None                         # giữ nguyên tình trạng xung đột vừa gán
    s.after_tick()
    assert s.active_alarms[f"{robot.name}: xung đột tuyến"] == INFO and tab() == "ALARM"
    assert "bình thường" in panel.banner.text()
    panel.refresh()
    assert panel.table.rowCount() == 0                         # mức thông tin không hiện mặc định
    panel.level.setCurrentIndex(2)
    assert panel.table.rowCount() >= 1
    robot.battery_percent = 15
    s.after_tick()
    assert s.active_alarms[f"{robot.name}: pin thấp"] == WARNING and tab() == "ALARM"
    assert heard.on is False                                   # cảnh báo không kêu còi
    cell = settings.PICKUP_NODES[0]
    c.fleet.station_faults.fail(cell)
    s.after_tick()
    assert "1 LỖI NẶNG" in panel.banner.text() and "ALARM (1)" in tab() and heard.on
    panel.sound.setChecked(False)
    assert not heard.on
    panel.sound.setChecked(True)
    assert heard.on
    looks = set()
    for _ in range(4):
        panel.flash()
        looks.add(panel.look[:2])
    assert len(looks) == 2                                     # chưa xác nhận: nháy
    panel.refresh()
    assert panel.table.item(0, 0).text() == "NẶNG"
    panel.table.setCurrentCell(0, 0)
    panel.refresh()                                            # bảng cập nhật liên tục vẫn giữ dòng đang chọn
    panel.acknowledge()
    assert [r["ack"] for r in s.alarm_records if r["level"] == SEVERE] == [True]
    assert not any(r["ack"] for r in s.alarm_records if r["level"] != SEVERE)
    panel.acknowledge_all()
    looks = {(panel.flash(), panel.look[:2])[1] for _ in range(4)}
    assert len(looks) == 1 and "đã xác nhận" in panel.banner.text() and not heard.on
    robot.alive = False                                        # lỗi nặng mới lại nháy
    s.after_tick()
    looks = {(panel.flash(), panel.look[:2])[1] for _ in range(4)}
    assert len(looks) == 2 and "2 LỖI NẶNG" in panel.banner.text() and heard.on
    robot.alive = True
    c.fleet.station_faults.recover(cell)
    s.after_tick()
    assert "LỖI NẶNG" not in panel.banner.text() and tab() == "ALARM" and not heard.on
    s.stats.wait_conditions[robot.name] = ("cycle", frozenset())
    s.after_tick()
    assert not any("deadlock" in m for m in s.active_alarms)   # thoáng qua: chưa báo
    s.stats.wait_conditions[robot.name] = None
    s.stats.elapsed_s += settings.ALARM_JAM_S
    s.after_tick()
    assert s.active_alarms[f"{robot.name}: deadlock, các xe chặn nhau thành vòng"] == SEVERE
    assert heard.on
    s.finish()
    assert not heard.on
    assert "đang dừng" in panel.banner.text() and tab() == "ALARM"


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
