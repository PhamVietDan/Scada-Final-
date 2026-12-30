"""Kiểm thử tab dòng vật tư (core/material_flow.py, ui/material_flow.py) trên HMI mô phỏng."""
import sys
from collections import Counter

from config import settings
from simlab.tests.test_station_faults import app, start, tick


def session(seconds=150):
    """Chạy một phiên, tự đếm độc lập mọi bước đi của xe có hàng."""
    c = start(robots=6)
    s, seen, before = c.dashboard.scada, [], {}

    def count():
        q = s.stats
        for name, r in c.fleet.robots.items():
            old, new = before.get(name), (r.x, r.y)
            if old and old != new and name in q.tasks:
                seen.append((q.elapsed_s, (old, new)))
            before[name] = new
        return q.elapsed_s >= seconds

    tick(c, count, limit=seconds + 5)
    return c, s.flow_page.flow, seen


def test_counts_and_rates():
    c, flow, seen = session()
    q = flow.queue
    recent = Counter(edge for when, edge in seen if when > q.elapsed_s - settings.FLOW_WINDOW_S)
    assert recent and flow.minutes == 2
    assert {e: round(sum(by.values()) * 2) for e, by in flow.segments().items()} == dict(recent)
    split = Counter()                                          # lọc từng vật tư rồi cộng lại = tất cả
    for name in flow.materials:
        for edge, by in flow.segments(name).items():
            assert set(by) == {name}
            split[edge] += sum(by.values())
    assert all(abs(split[e] - n / 2) < 1e-9 for e, n in recent.items())
    ordered = sum(r["quantity"] for r in q.requests)
    for rows, first in ((flow.by_material(), 2), (flow.by_station(), 1)):
        assert sum(sum(r[first:first + 3]) for r in rows) == ordered           # chờ + đang chở + đã giao = đã đặt
        assert sum(r[first + 2] for r in rows) == len([t for t in q.trips if t["delivered_correct"]])
    done = [t for t in q.trips if t["delivered_correct"] and t["finished_s"] > q.elapsed_s - settings.FLOW_WINDOW_S]
    assert abs(sum(r[5] for r in flow.by_material()) - len(done) / 2) < 1e-9
    assert abs(sum(r[4] for r in flow.by_station()) - len(done) / 2) < 1e-9
    c.dashboard.scada.finish()


def test_page_and_hover():
    c, flow, _ = session(60)
    page = c.dashboard.scada.flow_page
    assert c.workspace_tabs.tabText(c.workspace_tabs.indexOf(page)) == "DÒNG VẬT TƯ"
    page.resize(1400, 850)
    page.refresh()
    page.grab()
    edge = page.map.labelled()[0]
    assert sum(page.map.flows[edge].values()) == max(sum(by.values()) for by in page.map.flows.values())
    a, b = map(page.map._at, edge)
    assert page.map.segment_at((a + b) / 2) == edge and "kiện/phút" in page.map.describe(edge)
    page.material.setCurrentIndex(1)
    assert all(set(by) == {flow.materials[0]} for by in page.map.flows.values())
    c.dashboard.scada.finish()
    page.refresh()                                             # phiên kết thúc: vẫn xem được số liệu cuối
    assert "đã kết thúc" in page.summary.text() and page.materials.rowCount() == len(settings.PICKUP_NODES) + 1
    c._build("simulation")                                     # dựng lại: không nhân đôi tab
    names = [c.workspace_tabs.tabText(i) for i in range(c.workspace_tabs.count())]
    assert names == ["HỆ THỐNG AGV", "DÒNG VẬT TƯ", "SIMLAB"], names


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
