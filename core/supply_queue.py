"""Lệnh cấp vật tư của HMI mô phỏng.

LỆNH   "trạm sản xuất D cần N vật tư M trong SUPPLY_DEADLINE_S giây tới".
CHUYẾN một xe chở 1 vật tư từ kho tới trạm sản xuất. Lệnh N vật tư = N chuyến cùng hạn;
       lệnh xong khi chuyến cuối giao xong. PSO/Greedy chỉ thấy chuyến, không thấy lệnh.

Mỗi trạm nhận là kho của đúng một loại vật tư. Thời hạn tính từ lúc lệnh XUẤT HIỆN (gồm cả
thời gian chờ xe). Lệnh quá hạn vẫn được giao, ghi nhận "Hoàn thành trễ".

Chế độ xe thật vẫn dùng core.mission_queue.MissionQueue."""
import random
from collections import deque

from config import settings
from simlab.statistics import SessionStatistics


class SupplyQueue(SessionStatistics):
    def __init__(self, fleet, gateway, seed, use_urgency=True, surge=False):
        super().__init__(fleet, gateway)
        self.pickups = [tuple(p) for p in settings.PICKUP_NODES]
        self.pending = {p: deque() for p in self.pickups}
        self.seed = seed
        self.surge = surge          # kịch bản tăng lượng lệnh
        self.window = 0             # khoảng SUPPLY_WINDOW_S kế tiếp cần rút lệnh
        self.upcoming = []          # lệnh của khoảng hiện tại chưa tới giờ xuất hiện
        self.use_urgency = use_urgency
        self.requests = []
        self.offered_orders = 0
        self.births.clear()
        fleet.order_queue = self
        for order in self._draw_initial():
            self._release(*order)
        self.advance()

    # ------------------------------------------------------------------
    # Phát lệnh
    # ------------------------------------------------------------------
    def _load(self, window):
        """Hệ số lượng lệnh của một khoảng, xét theo mốc bắt đầu của khoảng đó."""
        start, end = settings.SURGE_WINDOW_S
        return settings.SURGE_LOAD if self.surge and start <= window * settings.SUPPLY_WINDOW_S < end else 1

    def advance(self):
        """Phát các lệnh đã tới giờ."""
        while self.elapsed_s >= self.window * settings.SUPPLY_WINDOW_S - 1e-6:
            self.upcoming += self._draw_window(self.window, self._load(self.window))
            self.upcoming.sort(key=lambda order: order[0])
            self.window += 1
        while self.upcoming and self.upcoming[0][0] <= self.elapsed_s:
            self._release(*self.upcoming.pop(0)[1:])
        self.publish()

    def _draw_initial(self):
        """Lệnh đã có sẵn khi bắt đầu phiên. RNG riêng nên dòng lệnh về sau không đổi."""
        rng = random.Random(f"{self.seed}:san-co")
        stations = sorted(k for k, nodes in settings.CONFIG_DELIVERY_LOCATIONS.items() if nodes)
        count = min(settings.SUPPLY_INITIAL_ORDERS, len(self.pickups))
        return [(pickup, rng.choice(stations), rng.choice(settings.SUPPLY_QUANTITIES))
                for pickup in rng.sample(self.pickups, count)]

    def _draw_window(self, window, load):
        """Lệnh của cả hệ thống trong một khoảng: không báo trước, không chia đều cho các kho.

        RNG gieo theo (seed, khoảng) nên mọi chiến lược nhận cùng dòng lệnh; tăng lượng lệnh
        là GIỮ NGUYÊN các lệnh của mức bình thường rồi thêm lệnh mới."""
        rng = random.Random(f"{self.seed}:{window}")
        stations = sorted(k for k, nodes in settings.CONFIG_DELIVERY_LOCATIONS.items() if nodes)
        return [((window + rng.random()) * settings.SUPPLY_WINDOW_S, rng.choice(self.pickups),
                 rng.choice(stations), rng.choice(settings.SUPPLY_QUANTITIES))
                for _ in range(round(settings.SUPPLY_ORDERS * load))]

    def _release(self, pickup, destination, quantity):
        request = dict(id=f"L{len(self.requests) + 1:04}", material=settings.material_of(pickup),
                       pickup=pickup, destination=destination, quantity=quantity, delivered=0, trips=[],
                       born=self.elapsed_s, due=self.elapsed_s + settings.SUPPLY_DEADLINE_S, finished=None)
        for index in range(1, request["quantity"] + 1):
            trip = dict(id=f"{request['id']}-{index}", request=request, robot=None, assigned=None, status="Chờ xe")
            request["trips"].append(trip)
            self.pending[pickup].append(trip)
            self.offered_orders += 1
        self.requests.append(request)

    # ------------------------------------------------------------------
    # Giao diện cho FleetManager và bộ phân nhiệm
    # ------------------------------------------------------------------
    def _inbound(self, pickup):
        return [r for r in self.fleet.robots.values()
                if r.state == "TO_PICKUP" and r.current_job_pickup == pickup]

    def available(self, pickup):
        """Kho còn chuyến CHƯA có xe nào đang tới lấy?"""
        return self._servable(pickup) > len(self._inbound(pickup))

    def _servable(self, pickup):
        """Số chuyến kho xuất được lúc này: trừ khi kho lỗi, hoặc mọi ô trả của trạm sản xuất lỗi."""
        trips, faults = self.pending.get(pickup, ()), self.fleet.station_faults
        if faults is None or not faults.down:
            return len(trips)
        if pickup in faults.down:
            return 0
        return sum(not faults.address_down(t["request"]["destination"]) for t in trips)

    def has_goods(self, pickup):
        """Xe vừa tới kho: có chuyến để lấy không?"""
        return self._servable(pickup) > 0

    def limit_assignments(self, assignments):
        """Nhiều xe được phân tới một kho hơn số chuyến còn lại: giữ các xe GẦN NHẤT, xe thừa
        nhận None (đứng chờ, phân lại ở tick sau)."""
        by_pickup = {}
        for name, scenario in assignments.items():
            if scenario:
                by_pickup.setdefault(scenario["pickup"], []).append(name)
        for pickup, names in by_pickup.items():
            free = max(0, self._servable(pickup) - len(self._inbound(pickup)))
            robots = self.fleet.robots
            names.sort(key=lambda n: (self.fleet.get_path_cost(
                (robots[n].x, robots[n].y, robots[n].heading), pickup), n))
            for name in names[free:]:
                assignments[name] = None
        return assignments

    def _next_trip(self, pickup):
        """Chuyến mà xe được phân tiếp theo sẽ lấy (sau các xe đang tới)."""
        trips, index = self.pending[pickup], len(self._inbound(pickup))
        return trips[index] if index < len(trips) else None

    def urgency(self, pickup):
        """0 = lệnh vừa xuất hiện, 1 = đã tới hạn (quá hạn vẫn là 1)."""
        trip = self._next_trip(pickup) if self.use_urgency else None
        if trip is None:
            return 0.0
        return min(1.0, max(0.0, (self.elapsed_s - trip["request"]["born"]) / settings.SUPPLY_DEADLINE_S))

    def publish(self):
        faults = self.fleet.station_faults
        if faults is not None:                 # chuyến chưa giao được nhường chỗ cho chuyến giao được
            for p, trips in self.pending.items():
                self.pending[p] = deque(sorted(trips, key=lambda t: (
                    faults.address_down(t["request"]["destination"]), t["request"]["born"], t["id"])))
        upcoming = {p: self._next_trip(p) or (q[-1] if q else None) for p, q in self.pending.items()}
        self.fleet.pickup_orders = {p: t["request"]["destination"] for p, t in upcoming.items() if t}
        self.births = {p: q[0]["request"]["born"] for p, q in self.pending.items() if q}

    def order_taken(self, robot):
        p = robot.current_job_pickup
        if not self.has_goods(p):
            return
        trip = self.pending[p].popleft()
        request = trip["request"]
        # Xe tới trước lấy chuyến đầu hàng đợi, có thể khác chuyến lúc phân nhiệm.
        robot.future_delivery_logical_id = request["destination"]
        offered = self.offered_orders
        self.births[p] = request["born"]
        super().order_taken(robot)
        self.offered_orders = offered
        assigned = trip["assigned"] if trip["assigned"] is not None else self.elapsed_s
        trip.update(robot=robot.name, assigned=assigned, status="Đang thực hiện")
        self.tasks[robot.name].update(trip=trip, born=request["born"], assigned=assigned)
        self.publish()

    # ------------------------------------------------------------------
    # Theo dõi
    # ------------------------------------------------------------------
    def observe(self, positions=None, gateway=None):
        for p, trips in self.pending.items():
            inbound = self._inbound(p)
            for index, trip in enumerate(trips):
                if index < len(inbound):
                    if trip["assigned"] is None:
                        trip["assigned"] = self.elapsed_s
                    trip.update(robot=inbound[index].name, status="Xe đang đến")
                elif trip["robot"] is not None:
                    trip.update(robot=None, assigned=None, status="Chờ xe")
        super().observe(positions, gateway)
        self.publish()

    def _requeue(self, trip):
        """Vật tư chưa tới nơi: chuyến quay lại đầu hàng đợi, thời hạn của lệnh giữ nguyên."""
        trip.update(robot=None, assigned=None, status="Chờ xe")
        self.pending[trip["request"]["pickup"]].appendleft(trip)
        self.publish()

    def complete(self, robot, coord):
        task = self.tasks.get(robot.name)
        super().complete(robot, coord)
        if not task or "trip" not in task:
            return
        trip, request = task["trip"], task["trip"]["request"]
        self.trips[-1]["order_id"] = trip["id"]
        if not self.trips[-1]["delivered_correct"]:
            self._requeue(trip)
            return
        trip["status"] = "Hoàn thành"
        request["delivered"] += 1
        if request["delivered"] == request["quantity"]:
            request["finished"] = self.elapsed_s

    def cancel(self, name, reason='cancelled'):
        task = self.tasks.get(name)
        super().cancel(name, reason)
        if task and "trip" in task:
            self._requeue(task["trip"])

    def finish(self):
        self.fleet.order_queue = None
        self.fleet.station_faults = None
        return super().finish()

    # ------------------------------------------------------------------
    # KPI
    # ------------------------------------------------------------------
    def waiting_trips(self):
        return sum(map(len, self.pending.values()))

    def on_time(self, since=0.0):
        """-> (số lệnh đúng hạn, số lệnh đã đến hạn), tính các lệnh xuất hiện từ `since`.

        Mẫu số là MỌI lệnh đã đến hạn, kể cả lệnh chưa giao. Lệnh chưa đến hạn không tính,
        dù đã giao xong — nếu tính, lệnh nhanh vào trước còn lệnh chậm bị bỏ sót."""
        due = [r for r in self.requests if r["born"] >= since and r["due"] <= self.elapsed_s]
        return sum(r["finished"] is not None and r["finished"] <= r["due"] for r in due), len(due)

    def request_status(self, request):
        if request["finished"] is not None:
            late = request["finished"] - request["due"]
            return "Hoàn thành" if late <= 0 else f"Hoàn thành trễ {late:.0f}s"
        started = request["delivered"] or any(t["status"] != "Chờ xe" for t in request["trips"])
        text = "Đang thực hiện" if started else "Chờ xe"
        late = self.elapsed_s - request["due"]
        return text if late <= 0 else f"{text} · quá hạn {late:.0f}s"
