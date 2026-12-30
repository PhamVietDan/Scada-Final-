"""Kiểm thử vùng cấm và trạm sạc của Map Editor (config/map_rules.py, map_editor.py)."""
import json
import os
import sys
import tempfile
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PyQt6.QtCore import QPoint, Qt                   # noqa: E402
from PyQt6.QtTest import QTest                        # noqa: E402
from PyQt6.QtWidgets import QApplication              # noqa: E402

from algorithms.traffic import TrafficManager         # noqa: E402
from config import settings                           # noqa: E402
from config.map_rules import usable_edges             # noqa: E402

APP = QApplication.instance() or QApplication([])
ROOT = Path(__file__).resolve().parents[2]


def editor():
    from map_editor import MapEditorWindow
    settings.reset_to_default_map()
    window = MapEditorWindow()
    window.resize(1100, 850)
    window.show()
    APP.processEvents()
    return window


def pixel(window, x, y):
    from ui.map_symbols import grid_geometry
    canvas = window.editor_view
    cell, left, top = grid_geometry(canvas.width(), canvas.height(), window.grid_width, window.grid_height, 0.07, 20)
    return QPoint(left + x * cell, top + (window.grid_height - 1 - y) * cell)


def drag(window, a, b):
    QTest.mousePress(window.editor_view, Qt.MouseButton.LeftButton, pos=pixel(window, *a))
    QTest.mouseRelease(window.editor_view, Qt.MouseButton.LeftButton, pos=pixel(window, *b))


def load(data):
    path = Path(tempfile.mkdtemp()) / "map.json"
    path.write_text(json.dumps(data), encoding="utf-8")
    assert settings.load_custom_map(str(path))


def test_editor_opens_current_map():
    w = editor()
    assert w.pickup_nodes == settings.PICKUP_NODES and len(w.delivery_nodes) == 36
    assert w.validate_map()[0], w.validate_map()[1]


def test_draw_zone_and_charger_with_mouse():
    w = editor()
    w.set_tool("forbidden")
    drag(w, (0, 4), (0, 5))
    assert set(w.forbidden_nodes) == {(0, 4), (0, 5)}
    drag(w, (0, 0), (0, 0))                                    # trạm nhận: không được cấm
    assert (0, 0) not in w.forbidden_nodes and w.lbl_hint.text()
    drag(w, (0, 4), (0, 5))                                    # kéo lại vùng đã cấm -> xóa
    assert not w.forbidden_nodes
    w.set_tool("charger")
    drag(w, (5, 5), (5, 5))
    assert w.charging_nodes == [(5, 5)]
    drag(w, (0, 0), (0, 0))
    assert w.charging_nodes == [(5, 5)]


def test_validation_messages():
    w = editor()
    w.charging_nodes = [(5, 5)]                                # chưa nối đường
    assert not w.validate_map()[0]
    w.directed_edges += [{"from": (4, 5), "to": (5, 5)}, {"from": (5, 5), "to": (6, 5)}]
    assert w.validate_map()[0], w.validate_map()[1]
    w.forbidden_nodes = [(4, 4)]                               # chặn lối lên cột 4 -> (4, 5) mất đường
    ok, message = w.validate_map()
    assert not ok and "vùng cấm" in message, message
    w.forbidden_nodes, w.charging_nodes = [], [(0, 3)]          # trạm sạc giữa đường chính duy nhất
    ok, message = w.validate_map()
    assert ok or "tuyến chính" in message, message


def test_charger_blocking_main_road_rejected():
    from config.map_rules import check_routes
    ring = [(0, 0), (1, 0), (2, 0), (2, 1), (1, 1), (0, 1)]
    edges = [{"from": a, "to": b} for a, b in zip(ring, ring[1:] + ring[:1])]
    args = ([(0, 0)], [((2, 1), 1)])
    assert check_routes(*args, [], [], edges, []) is None
    assert "tuyến chính" in check_routes(*args, [(1, 0)], [], edges, [])
    assert "vùng cấm" in check_routes(*args, [], [], edges, [(1, 0)])


def test_dead_ends_are_pruned():
    chain = [{"from": a, "to": b} for a, b in (((0, 0), (1, 0)), ((1, 0), (2, 0)), ((2, 0), (3, 0)),
                                              ((0, 0), (0, 1)), ((0, 1), (0, 0)), ((3, 0), (3, 1)))]
    left = {(e["from"], e["to"]) for e in usable_edges(chain, [(3, 0)])}
    assert left == {((0, 0), (0, 1)), ((0, 1), (0, 0))}, left
    assert usable_edges(chain, []) == chain


def test_save_load_and_traffic():
    w = editor()
    data = json.loads(json.dumps(w.layout_data()))
    load(data)                                                 # bản đồ mặc định qua Map Editor: đường y hệt
    custom = {(x, y): set(TrafficManager(11, settings.REMOVE_NODES).get_valid_neighbors(x, y))
              for x in range(11) for y in range(11)}
    settings.reset_to_default_map()
    assert custom == {(x, y): set(TrafficManager(11, set()).get_valid_neighbors(x, y))
                      for x in range(11) for y in range(11)}
    sample = json.loads((ROOT / "ban_do_mau_vung_cam_tram_sac.json").read_text(encoding="utf-8"))
    w.set_layout_data(sample)
    assert w.validate_map()[0], w.validate_map()[1]
    load(json.loads(json.dumps(w.layout_data())))
    traffic = TrafficManager(settings.GRID_N, settings.REMOVE_NODES)
    zone = settings.FORBIDDEN_NODES
    assert zone and zone <= settings.REMOVE_NODES
    assert not [1 for x in range(11) for y in range(11) for t, _ in traffic.get_valid_neighbors(x, y) if t in zone]
    assert settings.sim_charging_ports() == settings.CHARGING_NODES and len(settings.CHARGING_NODES) == 3
    from map_editor import MapEditorWindow
    assert set(MapEditorWindow().forbidden_nodes) == zone       # mở lại: thấy đúng bản đồ đang dùng
    settings.reset_to_default_map()
    assert not settings.FORBIDDEN_NODES and not settings.CHARGING_NODES


def test_waiting_area():
    from config.map_rules import check_routes
    sample = json.loads((ROOT / "ban_do_mau_vung_cam_tram_sac.json").read_text(encoding="utf-8"))
    w = editor()
    w.set_layout_data(sample)                                  # bản đồ cũ chưa có vùng đệm vẫn mở được
    assert w.waiting_nodes == [] and w.validate_map()[0]
    w.directed_edges += [{"from": (1, 2), "to": (2, 2)}, {"from": (2, 2), "to": (3, 2)}]
    w.set_tool("waiting")
    drag(w, (2, 2), (2, 2))
    drag(w, (0, 0), (0, 0))
    assert w.waiting_nodes == [(2, 2)] and w.lbl_hint.text()
    assert w.validate_map()[0], w.validate_map()[1]
    load(json.loads(json.dumps(w.layout_data())))
    assert settings.WAITING_NODES == {(2, 2)}
    settings.reset_to_default_map()
    assert not settings.WAITING_NODES
    # Vòng chính 4 ô; nhánh A -> đệm -> sạc, sạc chỉ ra được qua ô đệm hoặc có lối ra riêng
    a, b, c, d, wait, charge = (0, 0), (1, 0), (1, 1), (0, 1), (2, 0), (3, 0)
    ring = [(a, b), (b, c), (c, d), (d, a), (b, wait), (wait, charge)]
    edges = lambda extra: [{"from": f, "to": t} for f, t in ring + extra]
    args = ([a], [(c, 1)], [charge], [])
    out = (3, 1)
    assert check_routes(*args, edges([(charge, out), (out, (2, 1)), ((2, 1), c)]), [], [wait]) is None
    assert "lối ra riêng" in check_routes(*args, edges([(charge, wait), (wait, b)]), [], [wait])
    assert "chưa có trạm sạc" in check_routes([a], [(c, 1)], [], [], edges([(wait, b)]), [], [wait])
    assert "tuyến chính" in check_routes(*args, edges([(charge, out), (out, (2, 1)), ((2, 1), c)]), [], [d])


def ring(width, height):
    """Đường vòng một chiều quanh viền bản đồ."""
    right, top = width - 1, height - 1
    path = ([(x, 0) for x in range(right)] + [(right, y) for y in range(top)]
            + [(x, top) for x in range(right, 0, -1)] + [(0, y) for y in range(top, 0, -1)])
    return [{"from": a, "to": b} for a, b in zip(path, path[1:] + path[:1])]


def test_rectangular_map():
    for width, height in ((16, 7), (6, 14)):
        w = editor()
        w.reset_layout()
        w.spin_width.setValue(width)
        w.spin_height.setValue(height)
        right, top = width - 1, height - 1
        w.set_tool("pickup")
        drag(w, (right, 0), (right, 0))                        # nhấp trúng ô ở góc xa
        w.set_tool("delivery")
        drag(w, (0, top), (0, top))
        assert w.pickup_nodes == [(right, 0)] and w.delivery_nodes == [((0, top), 1)]
        w.directed_edges = ring(width, height)
        assert w.validate_map()[0], w.validate_map()[1]
        data = json.loads(json.dumps(w.layout_data()))
        assert (data["grid_width"], data["grid_height"]) == (width, height)
        load(data)
        assert (settings.GRID_W, settings.GRID_H, settings.GRID_N) == (width, height, max(width, height))
        outside = {(x, y) for x in range(settings.GRID_N) for y in range(settings.GRID_N) if x > right or y > top}
        assert outside and outside <= settings.REMOVE_NODES
        assert settings.sim_charging_ports() == {(0, 0), (right, 0), (0, top), (right, top)}
        from map_editor import MapEditorWindow
        again = MapEditorWindow()                              # mở lại đúng kích thước, không mất gì
        assert (again.spin_width.value(), again.spin_height.value()) == (width, height)
        assert again.pickup_nodes == [(right, 0)] and len(again.directed_edges) == len(w.directed_edges)
    settings.reset_to_default_map()
    assert (settings.GRID_W, settings.GRID_H, settings.GRID_N) == (11, 11, 11)


def test_resize_keeps_drawing():
    w = editor()
    edges, stations = len(w.directed_edges), len(w.delivery_nodes)
    w.spin_width.setValue(15)
    assert len(w.directed_edges) == edges and len(w.delivery_nodes) == stations and not w.lbl_hint.text()
    w.spin_height.setValue(8)
    assert all(y < 8 for _, y in w.pickup_nodes) and all(c[1] < 8 for c, _ in w.delivery_nodes) and w.lbl_hint.text()
    assert all(e["from"][1] < 8 and e["to"][1] < 8 for e in w.directed_edges)


def test_startup_map():
    settings.reset_to_default_map()
    settings.select_startup_map("simulation")
    assert (settings.GRID_W, settings.GRID_H) == (14, 11) and settings.custom_map_path == settings.SIM_DEFAULT_MAP
    settings.select_startup_map("real")                        # xe thật: trở về bản đồ gốc
    assert not settings.custom_map_loaded and settings.GRID_W == settings.GRID_H == 11
    mine = str(ROOT / "ban_do_mau_vung_cam_tram_sac.json")     # bản đồ người dùng tự áp dụng thì giữ nguyên
    for mode in ("simulation", "real"):
        settings.load_custom_map(mine)
        settings.select_startup_map(mode)
        assert settings.custom_map_path == mine
    settings.reset_to_default_map()
    keep, settings.SIM_DEFAULT_MAP = settings.SIM_DEFAULT_MAP, "khong-co.json"
    settings.select_startup_map("simulation")                  # thiếu file: vẫn mở được bằng bản đồ gốc
    assert not settings.custom_map_loaded and settings.GRID_W == 11
    settings.SIM_DEFAULT_MAP = keep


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
    print(f"{len(tests) - failed}/{len(tests)} test đạt")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
