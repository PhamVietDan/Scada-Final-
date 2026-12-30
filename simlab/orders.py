# ============================================================
# SIMLAB | Sổ đơn hàng dùng chung cho mọi thuật toán
# ============================================================
"""Mỗi trạm nhận luôn có đúng 1 đơn chờ (địa chỉ giao 1..12). Đơn thứ k của trạm
p được rút từ một dòng ngẫu nhiên RIÊNG của trạm đó, gieo từ seed phiên — nên
mọi thuật toán chạy cùng seed nhận CÙNG MỘT chuỗi đơn ở mỗi trạm, bất kể chúng
tiêu thụ RNG toàn cục khác nhau (PSO, phá hoà phanh...).

FleetManager v2 rút đơn bằng random toàn cục (_init_pickup_orders,
_reassign_pickup_order); install() thay đúng hai chỗ đó trên ĐỐI TƯỢNG fleet,
giữ nguyên thời điểm sinh đơn của hệ (đơn mới xuất hiện khi đơn trước của trạm
được GIAO xong) — không sửa core/fleet_manager.py."""
import random
import types


class OrderBook:
    def __init__(self, seed, pickups, addresses):
        self.addresses = sorted(addresses) or list(range(1, 13))
        self._streams = {tuple(p): random.Random(f"{seed}:{p[0]}:{p[1]}") for p in pickups}
        self.issued = {tuple(p): 0 for p in pickups}

    def next(self, pickup):
        pickup = tuple(pickup)
        self.issued[pickup] += 1
        return self._streams[pickup].choice(self.addresses)

    def initial(self):
        return {p: self.next(p) for p in self._streams}

    def install(self, fleet):
        from config import settings
        book = self
        fleet.pickup_orders = self.initial()

        def _reassign_pickup_order(self, pickup):
            if not pickup or pickup not in settings.PICKUP_NODES:
                return
            self.pickup_orders[pickup] = book.next(pickup)
            if self.statistics and self.statistics.active:
                self.statistics.offer_order(pickup)

        fleet._reassign_pickup_order = types.MethodType(_reassign_pickup_order, fleet)
        return fleet
