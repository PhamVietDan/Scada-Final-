"""Quản lý pin và sạc của HMI mô phỏng (gắn vào FleetManager.energy; None = không có pin).

  Nhận lệnh   chỉ khi đủ pin cho CẢ CHUYẾN: tới kho + tới ô trả xa nhất của trạm sản xuất
              + về trạm sạc gần NHÌ của ô đó (trạm gần nhất hay bận), cộng SIM_BATTERY_RESERVE.
  Đi sạc      chỉ khi xe rảnh không đủ pin cho chuyến nào đang chờ. Xe giữ chỗ một trạm sạc
              trống; CA* tìm đường như mọi chuyến khác. PSO không tham gia: sạc là bắt buộc,
              không phải lựa chọn theo chi phí.
  Vùng đệm    dùng cho ba việc: chỗ xuất phát (bản đồ không đặt sẵn vị trí xe), chỗ tránh cho xe
              trống bị kẹt hoặc đứng chắn đường, và chỗ chờ sạc. Làn đệm có thể chỉ thoát ra qua
              trạm sạc: xe đủ pin trong đệm được đi xuyên trạm trống để ra nhận việc.
  Chờ sạc     hết trạm trống thì xe vào vùng đệm xếp hàng (bản đồ không có, hoặc đệm đầy: đứng
              chờ tại chỗ). Trạm vừa trống dành cho xe trong vùng đệm trước, xe gần trạm nhất
              trước. Xe khác không được đi xuyên qua vùng đệm.
  Dọc đường   Lối vào trạm bị
              chắn tạm thời thì xe chờ thay vì vòng cả khối đường; trạm khác gần hơn vừa trống
              thì đổi sang trạm đó, và hai xe đổi trạm cho nhau nếu cứu được xe ít pin hơn.
  Rời trạm    khi có việc hoặc có xe khác chờ và pin đã đạt SIM_CHARGE_TOPUP, hoặc pin đầy.
              Xe về IDLE rồi được PSO phân lệnh từ vị trí trạm sạc.
  Hết pin     xe đứng tại chỗ, thành vật cản tĩnh để xe khác đi vòng."""
from collections import deque

from config import settings


class BatteryManager:
    def __init__(self, fleet):
        self.fleet = fleet
        self.dead = set()
        self.charges = 0                    # số lượt đã bắt đầu sạc
        self.refuges = 0                    # số lần vào vùng đệm tránh kẹt
        self._waited = {}                   # tên xe -> (ô, số tick đã chờ, tick gần nhất)
        self._still = {}                    # tên xe -> (ô, số tick có việc mà không đi được)
        self._distances, self._closed, self._enclosed = {}, None, set()

    def reset(self):
        """Đội xe mới: mọi xe đầy pin, không còn xe chết pin chắn đường."""
        for name in self.dead:
            self.fleet.clear_obstacle(name)
        self.dead.clear()
        self._waited.clear()
        self._still.clear()
        self._closed = None                 # bản đồ có thể đã đổi: tính lại quãng đường
        self.charges = self.refuges = 0

    # ------------------------------------------------------------------
    # Quãng đường và pin cần
    # ------------------------------------------------------------------
    def _refresh_map(self):
        """Tính lại khi đường đi thay đổi: đóng tuyến hoặc có xe hết pin."""
        traffic = self.fleet.traffic_mgr
        wrecks = {(r.x, r.y) for r in self.fleet.robots.values() if r.name in self.dead}
        closed = (frozenset(traffic.closed_edges), frozenset(wrecks))     # xe hết pin chắn ô: coi như mất đường
        if closed != self._closed:
            self._distances, self._closed = {}, closed
            # Ô thường nhưng chỉ thoát ra được qua trạm sạc / vùng đệm: thuộc luôn khu vực đó.
            special, into = settings.CHARGING_NODES | settings.WAITING_NODES, {}
            nodes = [(x, y) for x in range(settings.GRID_W) for y in range(settings.GRID_H)]
            for node in nodes:
                for neighbour, _ in traffic.get_valid_neighbors(*node):
                    into.setdefault(neighbour, []).append(node)
            reach, queue = set(settings.PICKUP_NODES), deque(settings.PICKUP_NODES)
            while queue:
                for node in into.get(queue.popleft(), ()):
                    if node not in reach and node not in special:
                        reach.add(node)
                        queue.append(node)
            self._enclosed = {n for nodes_ in into.values() for n in nodes_} - reach - special if special else set()
        return traffic, wrecks

    def _exit(self, start, taken=()):
        """Các ô xe đứng ở start phải đi qua để ra khỏi khu đệm; ô `taken` có xe đứng chắn.
        -> (tập ô trong khu, có ra được không). Xe ngoài khu: (rỗng, True)."""
        traffic, _ = self._refresh_map()
        if start not in settings.WAITING_NODES and start not in self._enclosed:
            return set(), True
        zone = settings.WAITING_NODES | settings.CHARGING_NODES | self._enclosed
        seen, queue, out = {start}, deque([start]), False
        while queue:
            for node, _ in traffic.get_valid_neighbors(*queue.popleft()):
                if node not in zone:
                    out = True
                elif node not in seen and node not in taken:
                    seen.add(node)
                    queue.append(node)
        return seen, out

    @staticmethod
    def _resting(robot):
        """Xe rảnh, đủ pin, đang nghỉ trong vùng đệm (xuất phát hoặc vừa tránh kẹt)."""
        return (robot.state == "IDLE" and not robot.needs_charge and (robot.x, robot.y) in settings.WAITING_NODES
                and robot.battery_percent >= settings.SIM_CHARGE_TOPUP)

    def boxed_in(self, robot):
        """Đang trong khu đệm và mọi lối ra có xe đứng chắn: chưa giao việc cho xe này."""
        if (robot.x, robot.y) not in settings.WAITING_NODES | self._enclosed:
            return False
        taken = {(o.x, o.y) for o in self.fleet.robots.values() if o is not robot and o.state in ("IDLE", "CHARGING")}
        return not self._exit((robot.x, robot.y), taken)[1]

    def _from(self, start, leave=False, free=False):
        """Số ô ngắn nhất từ start tới mọi ô, theo chiều đường, không xuyên qua trạm sạc riêng và
        vùng đệm (từ ô đệm chỉ đi tiếp vào ô đệm khác hoặc trạm sạc). leave=True: được đi xuyên
        khu đệm để ra ngoài. free=True: tránh các làn đệm đang có xe đủ pin nghỉ chắn lối."""
        traffic, wrecks = self._refresh_map()
        rests = frozenset((r.x, r.y) for r in self.fleet.robots.values() if self._resting(r)) if free else frozenset()
        key = start, leave, rests
        if key not in self._distances:
            through = self._exit(start)[0] if leave else ()
            found, queue = {start: 0}, deque([start])
            while queue:
                node = queue.popleft()
                if node != start and node in settings.CHARGING_NODES and node not in through:
                    continue
                inside = node != start and node in settings.WAITING_NODES and node not in through
                for neighbour, _ in traffic.get_valid_neighbors(*node):
                    if inside and neighbour not in settings.WAITING_NODES | settings.CHARGING_NODES:
                        continue
                    if neighbour not in found and neighbour not in wrecks and neighbour not in rests:
                        found[neighbour] = found[node] + 1
                        queue.append(neighbour)
            self._distances[key] = found
        return self._distances[key]

    def _to_charger(self, node):
        found = self._from(node)
        steps = sorted(found[c] for c in settings.charging_stations() if c in found)
        return steps[min(1, len(steps) - 1)] if steps else None

    def needed(self, robot, pickup, address):
        """% pin cho cả chuyến rồi về trạm sạc (chưa gồm dự phòng); None nếu không có đường."""
        first = self._from((robot.x, robot.y), leave=True).get(pickup)
        legs = []
        for cell in settings.CONFIG_DELIVERY_LOCATIONS.get(address, []):
            out, back = self._from(pickup).get(cell), self._to_charger(cell)
            if out is not None and back is not None:
                legs.append(out + back)
        if first is None or not legs:
            return None
        return (first + max(legs)) * settings.SIM_BATTERY_USE_PER_CELL

    def can_serve(self, robot, pickup, address, reserve=None):
        return not self.boxed_in(robot) and self._enough(robot, pickup, address, reserve)

    def _enough(self, robot, pickup, address, reserve=None):
        # Pin gần đầy luôn được nhận: bản đồ quá rộng thì sạc thêm cũng không đủ hơn.
        if robot.battery_percent >= 95:
            return True
        need = self.needed(robot, pickup, address)
        reserve = settings.SIM_BATTERY_RESERVE if reserve is None else reserve
        return need is None or need + reserve <= robot.battery_percent    # hết đường: không phải lỗi pin

    # ------------------------------------------------------------------
    # Mỗi tick, trước khi phân nhiệm
    # ------------------------------------------------------------------
    def _open_pickups(self):
        queue = self.fleet.order_queue
        return [p for p in settings.PICKUP_NODES if queue is None or queue.available(p)]

    def _choose(self, robot):
        """Trạm sạc trống (chưa xe nào giữ chỗ) gần nhất."""
        others = [r for r in self.fleet.robots.values() if r is not robot]
        taken = {r.target_node for r in others if r.state in ("TO_CHARGE", "CHARGING")}
        taken |= {(r.x, r.y) for r in others}       # xe vừa sạc xong chưa rời trạm
        found = self._from((robot.x, robot.y), free=True)
        free = [c for c in settings.charging_stations() if c not in taken and c in found]
        return min(free, key=lambda c: (found[c], c), default=None)

    def _choose_buffer(self, robot, leaving=None):
        """Ô đệm trống nào cho tổng đường tới trạm sạc ngắn nhất, ưu tiên ô sát trạm. Ô của xe
        `leaving` (sắp rời đi) coi như trống."""
        others = [r for r in self.fleet.robots.values() if r is not robot and r is not leaving]
        taken = {r.target_node for r in others if r.state == "TO_CHARGE"} | {(r.x, r.y) for r in others}
        found, best = self._from((robot.x, robot.y), free=True), []
        for cell in settings.WAITING_NODES - taken:
            ahead = [self._from(cell)[c] for c in settings.charging_stations() if c in self._from(cell)]
            if cell in found and ahead:
                best.append((found[cell] + min(ahead), min(ahead), cell))
        return min(best)[2] if best else None

    def _take_over(self, robot):
        """Xe trong vùng đệm lấy trạm sạc của xe còn ở xa hơn ngoài vùng đệm (xe đó vào vùng đệm thay).
        Không làm vậy thì xe chờ có thể chắn đúng lối vào trạm mà xe kia đang tới."""
        found = self._from((robot.x, robot.y))
        for o in sorted(self.fleet.robots.values(), key=lambda o: found.get(o.target_node, 9999)):
            if (o.state == "TO_CHARGE" and o.target_node in settings.charging_stations() and o.name not in self.dead
                    and not (o.paused or o.manual_override) and (o.x, o.y) not in settings.WAITING_NODES
                    and found.get(o.target_node, 9999) < self._from((o.x, o.y)).get(o.target_node, 9999)):
                place = self._choose_buffer(o, leaving=robot)
                if place is not None:
                    station, o.target_node = o.target_node, place
                    o.path_queue.clear()
                    return station
        return None

    def park(self, robot):
        """Xe vừa tới ô đệm: đứng chờ trạm sạc trống."""
        self._release(robot)
        robot.needs_charge = True

    def _release(self, robot):
        fleet = self.fleet
        robot.path_queue.clear()
        robot.state = "IDLE"
        robot.target_node = robot.future_delivery_logical_id = robot.current_job_pickup = None
        robot.stuck_counter = 0
        fleet.coop_manager.clear_reservation(robot.name, fleet.tick_counter, (robot.x, robot.y))
        self._hold(robot)

    def _hold(self, robot):
        reservations, tick = self.fleet.coop_manager.reservations, self.fleet.tick_counter
        reservations[(robot.x, robot.y, tick)] = robot.name
        reservations[(robot.x, robot.y, tick + 1)] = robot.name

    def update(self):
        fleet = self.fleet
        def turn(r):
            if (r.x, r.y) in settings.WAITING_NODES:
                found = self._from((r.x, r.y))
                return 0, min((found[c] for c in settings.charging_stations() if c in found), default=9999), r.name
            return 1, r.battery_percent, r.name

        robots = sorted(fleet.robots.values(), key=turn)
        for r in robots:
            if not r.alive or r.paused or r.wait_robot or r.manual_override:
                continue
            if r.battery_percent <= 0 and (r.x, r.y) != r.target_node:
                if r.name not in self.dead:
                    self.dead.add(r.name)
                    if r.state in ("TO_PICKUP", "TO_CHARGE"):
                        self._release(r)           # trả chuyến / trạm sạc cho xe khác
                    r.path_queue.clear()
                    fleet.set_obstacle(r.name, {(r.x, r.y)})
                continue
            self._note_still(r)
            if r.state == "TO_PICKUP" and not self._enough(
                    r, r.current_job_pickup, r.future_delivery_logical_id, settings.SIM_BATTERY_RESERVE / 2):
                self._release(r)                   # đi vòng quá nhiều: bỏ chuyến khi chưa lấy hàng
            if r.state == "TO_CHARGE":
                station, found = self._choose(r), self._from((r.x, r.y))
                refuge = r.target_node in settings.WAITING_NODES
                if station is not None and (refuge and r.battery_percent < settings.SIM_CHARGE_TOPUP or not refuge
                                            and found[station] + 1 < found.get(r.target_node, 9999)):
                    r.path_queue.clear()
                    r.target_node = station
            if self._seek_refuge(r):
                continue
            if r.state != "IDLE":
                r.needs_charge = False
                continue
            pickups = self._open_pickups()
            parked = (r.x, r.y) in settings.WAITING_NODES
            # Vơi pin mà đã ở trong đệm thì sạc luôn: trạm nằm ngay trên lối ra.
            r.needs_charge = parked and r.battery_percent < settings.SIM_CHARGE_TOPUP or (bool(pickups) and not any(
                self._enough(r, p, fleet.pickup_orders.get(p)) for p in pickups))
            if r.needs_charge:
                station = self._choose(r)
                if station is None:
                    station = self._take_over(r) if parked else self._choose_buffer(r)
                if station is not None:
                    r.needs_charge = False
                    r.state, r.target_node = "TO_CHARGE", station
                    r.stuck_counter = 0
        self._swap_chargers()

    def _note_still(self, robot):
        cell = (robot.x, robot.y)
        where, ticks = self._still.get(robot.name, (None, 0))
        busy = robot.state in ("TO_PICKUP", "TO_DELIVERY", "TO_CHARGE")
        self._still[robot.name] = cell, (ticks if where == cell else 0) + busy

    def _stood(self, robot):
        """Số giây xe có việc mà đứng kẹt tại ô hiện tại."""
        where, ticks = self._still.get(robot.name, (None, 0))
        return ticks * settings.LOGIC_INTERVAL_MS / 1000 if where == (robot.x, robot.y) else 0

    def _seek_refuge(self, robot):
        """Xe trống bị kẹt, hoặc xe rảnh đứng chắn xe khác đang kẹt: vào ô đệm trống gần đó cho
        thông đường. Chuyến chưa lấy hàng được trả lại để phân cho xe khác."""
        if not settings.WAITING_NODES:
            return False
        zone = settings.WAITING_NODES | settings.charging_stations() | self._enclosed
        if (robot.x, robot.y) in zone:
            return False
        if robot.state == "IDLE":
            if not any(o.state in ("TO_PICKUP", "TO_DELIVERY", "TO_CHARGE") and abs(o.x - robot.x) + abs(o.y - robot.y) == 1
                       and self._stood(o) >= settings.SIM_REFUGE_AFTER_S for o in self.fleet.robots.values()):
                return False
        elif robot.state != "TO_PICKUP" or self._stood(robot) < settings.SIM_REFUGE_AFTER_S:
            return False
        cell = self._choose_buffer(robot)
        steps = self._from((robot.x, robot.y)).get(cell)
        if cell is None or steps > settings.SIM_REFUGE_CELLS or robot.battery_percent < (
                steps * settings.SIM_BATTERY_USE_PER_CELL + settings.SIM_BATTERY_RESERVE):
            return False
        self._release(robot)
        robot.needs_charge = False
        robot.state, robot.target_node = "TO_CHARGE", cell
        self.refuges += 1
        return True

    def start_cells(self):
        """Ô xuất phát trong vùng đệm: ô sát lối ra trước, để xe không chắn nhau."""
        ranked = []
        for cell in settings.WAITING_NODES:
            ahead = [d for c, d in self._from(cell).items() if c in settings.charging_stations()]
            ranked.append((min(ahead, default=9999), cell))
        return [cell for _, cell in sorted(ranked)]

    def trapped_cells(self):
        """Ô chỉ thoát ra được qua trạm sạc: không đặt xe xuất phát ngẫu nhiên ở đây."""
        self._refresh_map()
        return set(self._enclosed)

    def _swap_chargers(self):
        """Hai xe đang đi sạc đổi trạm cho nhau nếu xe nguy cấp hơn nhờ vậy dư pin hơn khi tới nơi."""
        going = [r for r in self.fleet.robots.values() if r.state == "TO_CHARGE" and r.name not in self.dead
                 and r.target_node not in settings.WAITING_NODES
                 and (r.x, r.y) != r.target_node and not (r.paused or r.manual_override)]    # bước đang chạy đã gửi, chỉ đổi các bước sau

        def left(robot, station):
            steps = self._from((robot.x, robot.y)).get(station, 9999)
            return robot.battery_percent - steps * settings.SIM_BATTERY_USE_PER_CELL

        for i, a in enumerate(going):
            for b in going[i + 1:]:
                now = min(left(a, a.target_node), left(b, b.target_node))
                if min(left(a, b.target_node), left(b, a.target_node)) >= now + 2:    # +2: không đổi qua lại
                    a.target_node, b.target_node = b.target_node, a.target_node
                    a.path_queue.clear()
                    b.path_queue.clear()

    def should_wait(self, robot, path, patience=None):
        """Đường tới đích vòng quá xa vì bị chắn: đứng chờ một lúc, đỡ tốn pin hơn."""
        cell = (robot.x, robot.y)
        shortest = self._from(cell).get(robot.target_node)
        if shortest is None or path.count("F") <= shortest + settings.SIM_CHARGE_DETOUR:
            return False
        where, ticks, last = self._waited.get(robot.name, (None, 0, None))
        now = self.fleet.tick_counter
        ticks = ticks + (last != now) if where == cell else 1      # xét nhiều đích trong một tick chỉ tính một lần
        self._waited[robot.name] = (cell, ticks, now)
        patience = settings.SIM_CHARGE_PATIENCE_S if patience is None else patience
        if ticks * settings.LOGIC_INTERVAL_MS > patience * 1000:
            return False
        robot.stuck_counter = 0
        return True

    def charge(self, robot):
        """Một tick sạc."""
        gain = settings.SIM_CHARGE_PERCENT_PER_SECOND * settings.LOGIC_INTERVAL_MS / 1000
        robot.battery_percent = min(100.0, robot.battery_percent + gain)
        self._hold(robot)
        robot.stuck_counter = 0
        if robot.battery_percent >= settings.SIM_CHARGE_TOPUP and (
                self._open_pickups() or any(r.needs_charge for r in self.fleet.robots.values())):
            self._release(robot)

    # ------------------------------------------------------------------
    # Giúp FleetManager
    # ------------------------------------------------------------------
    def filter(self, assignments):
        """Bỏ các cặp xe–chuyến không đủ pin mà bộ phân nhiệm vẫn chọn."""
        return {n: s if s and self.can_serve(self.fleet.robots[n], s["pickup"], s["logical_id"]) else None
                for n, s in assignments.items()}

    def keep_out(self, robot):
        """Trạm sạc riêng và vùng đệm không phải đường đi: chỉ xe đang đi sạc / vào đệm, hoặc xe
        đang từ trong đệm đi ra."""
        if robot.state == "TO_CHARGE":
            return settings.CHARGING_NODES - {robot.target_node}
        return (settings.CHARGING_NODES | settings.WAITING_NODES) - self._exit((robot.x, robot.y))[0]

    def may_wander(self, robot):
        """Xe rảnh chỉ né khi đang chiếm trạm sạc hoặc có xe bận ở gần, để không tốn pin vô ích."""
        if (robot.x, robot.y) in settings.WAITING_NODES and robot.state == "IDLE":
            return False
        if robot.state != "IDLE" or (robot.x, robot.y) in settings.charging_stations():
            return True
        return any(o is not robot and o.state not in ("IDLE", "CHARGING")
                   and abs(o.x - robot.x) + abs(o.y - robot.y) <= 2 for o in self.fleet.robots.values())
