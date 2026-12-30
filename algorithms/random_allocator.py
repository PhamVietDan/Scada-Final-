# ============================================================
# Random Task Allocator — Phân nhiệm ngẫu nhiên
# Dùng cho tổ hợp: BFS + Random Assignment
# ============================================================
import random

from config.settings import PICKUP_NODES, CONFIG_DELIVERY_LOCATIONS


class RandomTaskAllocator:
    def __init__(self, current_pos, current_heading, app_instance, caller_name=None):
        self.app = app_instance
        self.start_pos = current_pos
        self.caller_name = caller_name
        self.pickup_options = list(PICKUP_NODES)

    def run(self):
        available = []
        for p in self.pickup_options:
            occupied = False
            for rname, r in self.app.robots.items():
                if rname == self.caller_name:
                    continue
                if (r.x, r.y) == p:
                    occupied = True
                    break
                if r.target_node == p and r.state in ["TO_PICKUP", "PICKING"]:
                    occupied = True
                    break
            if not occupied:
                available.append(p)

        if not available:
            available = list(self.pickup_options)

        pickup = random.choice(available)
        logical_id = self.app.pickup_orders.get(pickup, 1)
        return {'pickup': pickup, 'logical_id': logical_id}
