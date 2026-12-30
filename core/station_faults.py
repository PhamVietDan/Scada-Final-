"""Lỗi trạm nhận / trạm trả của HMI mô phỏng (gắn vào FleetManager.station_faults; None = không có).

  Trạm nhận lỗi   xe chưa lấy hàng bỏ chuyến và được phân lại; lệnh nằm chờ tại kho, hạn vẫn chạy.
                  Xe đang lấy hàng dở thì lấy xong rồi đi.
  Ô trả lỗi       xe đang chở đổi sang ô khác CÙNG trạm sản xuất. Mọi ô của trạm đó đều lỗi: xe chờ
                  tới khi có ô phục hồi, và kho tạm không xuất thêm chuyến đi trạm đó.

Lỗi ngẫu nhiên gieo theo (seed, khoảng thời gian), không phụ thuộc cách điều phối, nên mọi chiến lược
gặp cùng một chuỗi lỗi. Lỗi gây bằng tay kéo dài tới khi bấm phục hồi."""
import random

from config import settings


class StationFaults:
    def __init__(self, fleet, seed, automatic=False):
        self.fleet, self.seed, self.automatic = fleet, seed, automatic
        self.down = {}              # ô -> giây tự phục hồi (None = chờ bấm phục hồi)
        self.count = 0              # số lần lỗi trong phiên
        self.window, self.upcoming = 0, []
        fleet.station_faults = self

    def _draw(self, window):
        rng = random.Random(f"loi-tram:{self.seed}:{window}")
        pickups = sorted(map(tuple, settings.PICKUP_NODES))
        drops = sorted(c for cells in settings.CONFIG_DELIVERY_LOCATIONS.values() for c in cells)
        return [((window + rng.random()) * settings.STATION_FAULT_WINDOW_S,
                 rng.choice(pickups if rng.random() < 0.5 else drops), rng.uniform(*settings.STATION_FAULT_S))
                for _ in range(settings.STATION_FAULTS)]

    def fail(self, cell, until=None):
        if cell not in self.down:
            self.down[cell] = until
            self.count += 1

    def recover(self, cell):
        self.down.pop(cell, None)

    def update(self, now):
        """Gọi mỗi tick, trước khi phân nhiệm."""
        while self.automatic and now >= self.window * settings.STATION_FAULT_WINDOW_S:
            self.upcoming += self._draw(self.window)
            self.upcoming.sort()
            self.window += 1
        while self.upcoming and self.upcoming[0][0] <= now:
            _, cell, seconds = self.upcoming.pop(0)
            self.fail(cell, now + seconds)
        for cell in [c for c, until in self.down.items() if until is not None and now >= until]:
            self.recover(cell)
        if self.down:
            self._reroute()

    def _reroute(self):
        for r in self.fleet.robots.values():
            if r.paused or r.manual_override or r.target_node not in self.down:
                continue
            if r.state == "TO_PICKUP":
                self.fleet.energy._release(r)
            elif r.state == "TO_DELIVERY" and not self.address_down(r.future_delivery_logical_id):
                r.target_node = self.fleet.resolve_best_delivery_node(r.future_delivery_logical_id, r)
                r.path_queue.clear()
                r.stuck_counter = 0

    def address_down(self, address):
        """Mọi ô trả của trạm sản xuất này đều lỗi?"""
        cells = settings.CONFIG_DELIVERY_LOCATIONS.get(address, ())
        return bool(cells) and all(c in self.down for c in cells)

    def is_waiting(self, robot):
        """Xe chở hàng nhưng không còn ô nào để trả."""
        return robot.state == "TO_DELIVERY" and self.address_down(robot.future_delivery_logical_id)

    @staticmethod
    def name(cell):
        if cell in settings.PICKUP_NODES:
            return f"Kho {settings.PICKUP_NODES.index(cell) + 1} {cell}"
        address = next((a for a, cells in settings.CONFIG_DELIVERY_LOCATIONS.items() if cell in cells), "?")
        return f"Trạm SX {address}, ô {cell}"
