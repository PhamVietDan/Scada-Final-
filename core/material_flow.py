"""Dòng vật tư của phiên mô phỏng: xe CÓ HÀNG đi qua từng đoạn đường, và số kiện theo vật tư / trạm.

Chỉ quan sát (SupplyQueue + vị trí xe), không tác động tới điều phối. Mỗi xe chở 1 kiện nên một lượt
xe có hàng đi qua = 1 kiện. Lưu lượng tính trên FLOW_WINDOW_S giây gần nhất."""
from collections import Counter, deque

from config import settings


class MaterialFlow:
    def __init__(self, queue):
        self.queue = queue
        self.passes = deque()               # (giây, (ô đi, ô đến), vật tư)
        self.cells = {}
        self.materials = [settings.material_of(p) for p in queue.pickups]

    def observe(self):
        """Gọi mỗi tick, sau khi vị trí xe đã cập nhật."""
        now = self.queue.elapsed_s
        for name, r in self.queue.fleet.robots.items():
            cell, before = (r.x, r.y), self.cells.get(name)
            self.cells[name] = cell
            task = self.queue.tasks.get(name)
            if task and before and abs(cell[0] - before[0]) + abs(cell[1] - before[1]) == 1:
                self.passes.append((now, (before, cell), task["trip"]["request"]["material"]))
        while self.passes and self.passes[0][0] <= now - settings.FLOW_WINDOW_S:
            self.passes.popleft()

    @property
    def minutes(self):
        """Độ dài khoảng tính lưu lượng. Đầu phiên chưa đủ khoảng: tính trên thời gian đã chạy, ít nhất 30 giây."""
        return min(settings.FLOW_WINDOW_S, max(30, self.queue.elapsed_s)) / 60

    def segments(self, material=None):
        """-> {đoạn đường: Counter(vật tư -> kiện/phút)}."""
        found = {}
        for _, edge, name in self.passes:
            if material in (None, name):
                found.setdefault(edge, Counter())[name] += 1
        return {edge: Counter({m: n / self.minutes for m, n in by.items()}) for edge, by in found.items()}

    def _recent(self):
        """Các chuyến giao đúng trong khoảng gần nhất: [(vật tư, trạm sản xuất)]."""
        since, found = self.queue.elapsed_s - settings.FLOW_WINDOW_S, []
        for trip in reversed(self.queue.trips):
            if trip["finished_s"] <= since:
                break
            if trip["delivered_correct"]:
                found.append((settings.material_of(trip["pickup"]), trip["expected_code"]))
        return found

    def _count(self, chosen):
        """[chờ xe lấy, đang trên xe, đã giao] của các lệnh thỏa điều kiện; tổng = số kiện đã đặt."""
        q = self.queue
        waiting = sum(chosen(t["request"]) for trips in q.pending.values() for t in trips)
        moving = sum(chosen(t["trip"]["request"]) for t in q.tasks.values())
        return [waiting, moving, sum(r["delivered"] for r in q.requests if chosen(r))]

    def by_material(self):
        """[(vật tư, kho, chờ, đang chở, đã giao, kiện/phút, % lệnh đúng hạn hoặc None)]."""
        q, recent, rows = self.queue, Counter(m for m, _ in self._recent()), []
        for index, name in enumerate(self.materials, 1):
            due = [r for r in q.requests if r["material"] == name and r["due"] <= q.elapsed_s]
            good = sum(r["finished"] is not None and r["finished"] <= r["due"] for r in due)
            rows.append((name, index, *self._count(lambda r: r["material"] == name),
                         recent[name] / self.minutes, 100 * good / len(due) if due else None))
        return rows

    def by_station(self, material=None):
        """[(trạm sản xuất, chờ, đang đến, đã nhận, kiện/phút)]."""
        recent = Counter(d for m, d in self._recent() if material in (None, m))
        return [(address, *self._count(lambda r: r["destination"] == address and material in (None, r["material"])),
                 recent[address] / self.minutes)
                for address, cells in sorted(settings.CONFIG_DELIVERY_LOCATIONS.items()) if cells]
