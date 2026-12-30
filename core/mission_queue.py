"""FIFO vật tư, dùng chung bộ điều phối HMI; RNG đơn độc lập RNG phân nhiệm."""
import random
from collections import deque
from config import settings
from simlab.statistics import SessionStatistics


class MissionQueue(SessionStatistics):
    def __init__(self, fleet, gateway, seed):
        super().__init__(fleet, gateway)
        self.pending = {p: deque() for p in settings.PICKUP_NODES}
        self.rng = random.Random(seed)
        self.sequence = 0
        self.records = []
        self.offered_orders = 0
        self.births.clear()
        fleet.order_queue = self
        self.release(3)

    def available(self, pickup):
        return bool(self.pending.get(pickup))

    def release(self, count=1):
        destinations = sorted(k for k, nodes in settings.CONFIG_DELIVERY_LOCATIONS.items() if nodes)
        for p in self.pending:
            for _ in range(count):
                self.sequence += 1
                order = dict(id=f"L{self.sequence:06}", pickup=p, destination=self.rng.choice(destinations),
                             born=self.elapsed_s, assigned=None, robot=None, status="Chờ xe")
                self.pending[p].append(order)
                self.records.append(order)
                self.offered_orders += 1
        self.publish()

    def publish(self):
        self.fleet.pickup_orders = {p: q[0]["destination"] for p, q in self.pending.items() if q}
        self.births = {p: q[0]["born"] for p, q in self.pending.items() if q}

    def order_taken(self, robot):
        p = robot.current_job_pickup
        if not self.available(p):
            return
        order = self.pending[p].popleft()
        offered = self.offered_orders
        self.births[p] = order["born"]
        super().order_taken(robot)
        self.offered_orders = offered
        task = self.tasks[robot.name]
        task["order"] = order
        task["born"] = order["born"]
        task["assigned"] = order["assigned"] if order["assigned"] is not None else self.elapsed_s
        order.update(robot=robot.name, status="Đang thực hiện")
        self.publish()

    def observe(self, positions=None, gateway=None):
        for robot in self.fleet.robots.values():
            p = robot.current_job_pickup
            if robot.state == "TO_PICKUP" and self.available(p):
                order = self.pending[p][0]
                if order["assigned"] is None:
                    order.update(assigned=self.elapsed_s, robot=robot.name, status="Xe đang đến")
        super().observe(positions, gateway)
        for task in self.tasks.values():
            order = task.get("order")
            if order:
                order["status"] = task["fault"] or self.fleet.robots[order["robot"]].state

    def complete(self, robot, coord):
        task = self.tasks.get(robot.name)
        super().complete(robot, coord)
        if task and "order" in task:
            order = task["order"]
            trip = self.trips[-1]
            trip["order_id"] = order["id"]
            order.update(status="Hoàn thành" if trip["success"] else trip["fault"])
            order["finished"] = self.elapsed_s

    def cancel(self, name, reason='cancelled'):
        task = self.tasks.get(name)
        super().cancel(name, reason)
        if task and "order" in task:
            task["order"].update(status=f"Lỗi: {reason}", finished=self.elapsed_s)

    def finish(self):
        self.fleet.order_queue = None
        return super().finish()
