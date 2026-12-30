# ============================================================
# SIMLAB | Động cơ mô phỏng thực nghiệm (nền tảng HETHONG/Toàn)
# ============================================================
"""Một phiên = một hệ thuật toán + một đội robot ảo + một kênh truyền + nhiễu,
chạy theo TICK 50ms (nhịp logic của server), không cần giao diện.

Thứ tự mỗi tick (như MinimalSimulation của Toàn):
  1. server: FleetManager.update_tick -> pump_queues -> tránh va chạm cục bộ
  2. kênh:   tung xác suất mất / nối lại kết nối ở biên mỗi bước thời gian
  3. robot:  tiến 1 tick (có thể bị motion delay); phản hồi STEP/TURN/BATCH_DONE/
             RFID đi lên qua kênh (tới ngay nếu còn kết nối — server xử lý trong
             tick, BATCH_DONE có thể bơm batch mới xuống ngay như hệ thật)
  4. telemetry tư thế (định vị kiểu Toàn) — chỉ tới server khi còn kết nối
  5. phát hiện va chạm: thân xe (hình chữ nhật xoay quanh điểm định vị) chồng
     lên nhau -> VA CHẠM; mặc định kết thúc phiên ngay (đã chốt)
  6. thống kê + ghi frame replay

Ba nguồn ngẫu nhiên tách biệt (cùng seed -> lặp lại được tuyệt đối):
  random toàn cục   thuật toán (PSO, phá hoà phanh) — như hệ thật
  orders            sổ đơn theo từng trạm (giống nhau giữa các thuật toán)
  nhiễu             mỗi xe một dòng motion delay; một dòng cho lịch mất kết nối"""
import math
import random
import time
from collections import deque

from simlab import clock as simclock
from simlab.algorithms import label as algorithm_label
from simlab.channel import Channel
from simlab.mapgen import describe_current_map
from simlab.noise import MotionNoise
from simlab.orders import OrderBook
from simlab.params import TICK_MS, SimParams
from simlab.recording import (FLAG_BRAKED, FLAG_CARGO, FLAG_COLLIDED, FLAG_COMM_LOST, FLAG_DELAYED,
                              STATE_INDEX, STATES, TraceWriter)
from simlab.robot import Robot
from config.settings import ABORT_COMMAND, PROBE_COMMAND

LOG_LEVELS = ("off", "events", "full")


def _overlap(poly_a, poly_b):
    """Định lý trục phân tách cho 2 tứ giác lồi."""
    for poly in (poly_a, poly_b):
        for i in range(4):
            x1, y1 = poly[i]
            x2, y2 = poly[(i + 1) % 4]
            nx, ny = y2 - y1, x1 - x2
            a = [nx * x + ny * y for x, y in poly_a]
            b = [nx * x + ny * y for x, y in poly_b]
            if max(a) <= min(b) or max(b) <= min(a):
                return False
    return True


class Simulation:
    def __init__(self, spec, log_stream=None):
        import core.fleet_manager  # noqa: F401  (đồng hồ mô phỏng vá module này)
        from config import settings
        from simlab.system_ours import OurSystem

        self.spec = spec
        self.settings = settings
        self.params = params = SimParams.from_dict(spec.get("params"))
        self.algorithm = spec.get("algorithm", "ca_pso")
        self.local_avoidance = bool(spec.get("local_avoidance", True))
        # Bản sửa an toàn CA* (simlab.safe_planning) — chỉ mô phỏng; False = logic mode REAL.
        self.safe_planning = bool(spec.get("safe_planning", True))
        # Gửi lệnh: False = trọn đường đi như mode REAL (mặc định); True = từng hành động theo slot.
        self.slot_pacing = bool(spec.get("slot_pacing", False))
        self.seed = int(spec.get("seed", 1))
        self.log_level = spec.get("log_level", "events")
        self._log_stream = log_stream
        random.seed(self.seed)

        self.clock = simclock.SimClock()
        simclock.install(self.clock)

        self.start = [list(r) for r in spec["robots"]]
        names = [r[0] for r in self.start]
        self.step_ticks = params.action_ticks
        self.channel = Channel(names, params, random.Random(f"{self.seed}:comm"), self.step_ticks)
        self.noise = MotionNoise(params, self.seed, self.step_ticks)
        self.robots = {name: Robot(name, x, y, h, params, self.noise) for name, x, y, h in self.start}
        self.battery = dict.fromkeys(names, 100.0)
        self.charging_ports = settings.sim_charging_ports()
        addresses = [code for code, nodes in settings.CONFIG_DELIVERY_LOCATIONS.items() if nodes]
        self.orders = OrderBook(self.seed, settings.PICKUP_NODES, addresses)
        self._rfid_at = {tuple(info["coord"]): uid for uid, info in settings.RFID_DELIVERY_MAP.items()}

        self.events = []
        self.alarm_history = deque(maxlen=50)
        self.false_comm_lost = 0
        self._answer = {}                  # {xe: có HELLO_OK} — phản hồi chờ lượt robot
        self.collision = None
        self.min_distance_cm = None
        self._desync_sum = 0.0
        self._desync_n = 0
        self.desync_max_cm = 0.0
        self._delivered_seen = 0

        self.system = OurSystem(self, self.algorithm, self.local_avoidance, self.safe_planning,
                                self.slot_pacing)
        self.channel.on_down = self._deliver_down
        self.channel.on_up = self.system.on_up
        self.channel.on_link = self._on_link
        self.map_info = describe_current_map(self.system.planner.traffic_mgr)
        self.label = algorithm_label(self.algorithm, self.local_avoidance, self.safe_planning)

    # ------------------------------------------------------------------
    # Log + sự kiện replay
    # ------------------------------------------------------------------
    def log(self, message):
        if self._log_stream is None or self.log_level == "off":
            return
        if self.log_level == "events" and message.startswith((">>> SENT BATCH", ">>> ESP")):
            return
        self._log_stream.write(f"[{self.clock.ms / 1000:10.2f}s] {message}\n")

    def event(self, kind, robot, **data):
        if kind == "COMM_SILENT" and self.channel.is_connected(robot):
            # Server tưởng mất kết nối nhưng kênh vẫn thông (thường do motion delay) —
            # để chỉnh comm_timeout_margin_s.
            self.false_comm_lost += 1
        self.events.append(dict(k=kind, r=robot, **data))
        labels = {"LOW_BATTERY": "Pin thấp", "COMM_LOST": "Mất liên lạc", "COMM_BACK": "Đã nối lại",
                  "BRAKE": "Xung đột tuyến: phanh nhường", "RELEASE": "Đã nhả phanh",
                  "DEADLOCK": "Kẹt tuyến", "COLLISION": "Va chạm", "ORDER_FAULT": "Lỗi lệnh"}
        if kind in labels:
            detail = data.get("reason", data.get("b", ""))
            self.alarm_history.append(f"{self.clock.ms / 1000:.1f}s · {robot} · {labels[kind]} {detail}")

    def _on_link(self, name, connected):
        # Chỉ GHI NHẬN sự kiện của kênh (sự thật của mô phỏng, cho replay/thống kê).
        # Robot và server KHÔNG được biết ở đây — mỗi bên tự phát hiện (ACK / timeout).
        self.event("COMM_BACK" if connected else "COMM_LOST", name)
        self.log(f"[KÊNH] {name} {'NỐI LẠI' if connected else 'MẤT KẾT NỐI'}")

    def _deliver_down(self, name, message):
        robot = self.robots[name]
        if robot.outbox:
            # Nhận được gói từ server = liên kết đã thông: robot gửi lại báo cáo chưa ACK
            # ở lượt của nó (_answer), trước mọi báo cáo mới.
            self._answer.setdefault(name, False)
        if message == '!B':
            robot.set_locked(True)
        elif message == '!K':
            robot.set_locked(False)
        elif message == ABORT_COMMAND:
            robot.abort()
        elif message == PROBE_COMMAND:
            self._answer[name] = True
        else:
            robot.accept_batch(message[1])

    def _flush_answers(self):
        """Phản hồi của robot cho gói vừa nhận (gửi lại outbox, HELLO_OK) đi ở lượt của
        robot, SAU lượt server — như radio thật, không lồng vào giữa tick của server.
        Trả lời đồng bộ ngay trong lúc watchdog đang gọi lại thì frame rơi vào giữa
        CommWatchdog.tick() và bị xoá ở cuối tick: với định vị hoàn hảo (không có POSE)
        xe nối lại không bao giờ được nhận ra -> bị coi là TREO sau 30s (phiên 49)."""
        answers, self._answer = self._answer, {}
        for name, hello in answers.items():
            robot = self.robots[name]
            pending, robot.outbox = robot.outbox, []
            for index, event in enumerate(pending):
                if not self.channel.send_up(name, event):
                    robot.outbox = pending[index:] + robot.outbox
                    break
            if hello:
                self.channel.send_up(name, ('HELLO_OK',))

    # ------------------------------------------------------------------
    # Một tick
    # ------------------------------------------------------------------
    def step(self):
        self.clock.ms += TICK_MS
        self.system.tick()
        tick = self.system.tick_counter
        self.channel.update(tick)
        if self.spec.get("demo_outage"):
            name = self.start[0][0]
            if tick == round(10000 / TICK_MS):
                self.channel.force_outage(name, tick)
            elif tick == round(30000 / TICK_MS):
                self.channel.end_outage(name, tick)
        send_up = self.channel.send_up
        interlock = self.channel.mode == 'ack'
        self._flush_answers()
        for name, robot in self.robots.items():
            reports = []
            before = robot.odometer_cm
            for event in robot.tick():
                reports.append(event)
                if event[0] in ('STEP', 'BATCH_DONE'):
                    uid = self._rfid_at.get((robot.x, robot.y))
                    if uid is not None:
                        reports.append(('RFID', uid))
            distance = robot.odometer_cm - before
            previous = self.battery[name]
            level = previous - distance / self.params.cell_cm * self.settings.SIM_BATTERY_USE_PER_CELL
            if not distance and (robot.x, robot.y) in self.charging_ports and self.system.robot_state(name) == "IDLE":
                level += self.settings.SIM_CHARGE_PERCENT_PER_SECOND * TICK_MS / 1000
            self.battery[name] = min(100.0, max(0.0, level))
            if level <= self.settings.SIM_BATTERY_LOW_PERCENT < previous:
                self.event("LOW_BATTERY", name, percent=round(level, 1))
            for index, event in enumerate(reports):
                if not send_up(name, event) and interlock:
                    # Báo cáo tại tâm ô không có ACK -> chốt an toàn cục bộ: đứng tại tâm
                    # ô này, huỷ phần batch còn lại, giữ báo cáo chưa gửi được.
                    robot.interlock(reports[index:])
                    self.event("INTERLOCK", name, at=[robot.x, robot.y])
                    self.log(f"[CHỐT AN TOÀN] {name} gửi {event[0]} thất bại -> đứng tại "
                             f"({robot.x},{robot.y}), huỷ phần batch còn lại, chờ !R")
                    break
        if self.params.perfect_localization:
            # Định vị toàn cục, độc lập với kênh lệnh: server luôn có tư thế thật.
            self.system.gateway.sync_truth()
        else:
            cell = self.params.cell_cm
            for name, robot in self.robots.items():
                if self.channel.is_connected(name):
                    x, y, _ = robot.pose()
                    send_up(name, ('POSE', (x * cell, y * cell)))
        self.noise.observe(self.robots.values(), tick)
        delivered = self.system.delivered
        if delivered > self._delivered_seen:
            log = self.system.fleet.rfid_delivery_log
            for record in log[len(log) - (delivered - self._delivered_seen):]:
                self.event("DELIVER", record["robot"], c=record["cell"])
            self._delivered_seen = delivered
        return self._check_collisions(tick)

    def _check_collisions(self, tick):
        p = self.params
        reach = p.vehicle_length_cm * 2
        poses = {name: robot.pose() for name, robot in self.robots.items()}
        buckets = {}
        for name, (x, y, _) in poses.items():
            buckets.setdefault((int(x * p.cell_cm // reach), int(y * p.cell_cm // reach)), []).append(name)
        found = None
        for (bx, by), names in buckets.items():
            for ox in (-1, 0, 1):
                for oy in (-1, 0, 1):
                    for a in names:
                        for b in buckets.get((bx + ox, by + oy), ()):
                            if a >= b:
                                continue
                            xa, ya, aa = poses[a]
                            xb, yb, ab = poses[b]
                            d = math.hypot(xa - xb, ya - yb) * p.cell_cm
                            if self.min_distance_cm is None or d < self.min_distance_cm:
                                self.min_distance_cm = d
                            if found is None and d < reach and _overlap(
                                    p.body_corners_cm(xa * p.cell_cm, ya * p.cell_cm, aa),
                                    p.body_corners_cm(xb * p.cell_cm, yb * p.cell_cm, ab)):
                                found = (a, b, d)
        if found is None or self.collision is not None:
            return False
        a, b, d = found
        xa, ya, _ = poses[a]
        braked = self.system.braked()
        self.collision = {
            "time_s": round(tick * TICK_MS / 1000, 2), "tick": tick, "robots": [a, b],
            "at": [round(xa, 2), round(ya, 2)], "center_distance_cm": round(d, 2),
            "states": [self.system.robot_state(a), self.system.robot_state(b)],
            "braked": [a in braked, b in braked],
            "comm_lost": [not self.channel.is_connected(a), not self.channel.is_connected(b)],
            # Server đã biết xe mất liên lạc (watchdog) / đã coi là xe treo hay chưa.
            "server_silent": [not self.system.fleet.robots[a].comm_ok, not self.system.fleet.robots[b].comm_ok],
            "hung": [self.system.fleet.robots[a].hung, self.system.fleet.robots[b].hung],
            "delayed": [self.robots[a].hold > 0, self.robots[b].hold > 0],
            "halted": [self.robots[a].halted, self.robots[b].halted],
            "headings": [self.robots[a].heading, self.robots[b].heading],
        }
        self.event("COLLISION", a, b=b, at=self.collision["at"])
        self.log(f"!!! VA CHẠM: {a} và {b} tại ({xa:.2f}, {ya:.2f}), tâm cách {d:.1f}cm — "
                 f"trạng thái {self.collision['states']}, phanh {self.collision['braked']}, "
                 f"mất kết nối {self.collision['comm_lost']}, đang trễ {self.collision['delayed']}")
        return self.params.stop_on_collision

    def _measure_desync(self):
        """Lệch giữa tư thế server biết và tư thế thật (chỉ khác 0 khi mất kết nối)."""
        cell = self.params.cell_cm
        poses = self.system.gateway.poses_cm
        for name, robot in self.robots.items():
            x, y, _ = robot.pose()
            sx, sy = poses[name]
            err = math.hypot(sx - x * cell, sy - y * cell)
            self._desync_sum += err
            self._desync_n += 1
            self.desync_max_cm = max(self.desync_max_cm, err)

    # ------------------------------------------------------------------
    def _frame(self, consume_events=True):
        braked = self.system.braked()
        collided = set(self.collision["robots"]) if self.collision else set()
        robots = []
        for name, robot in self.robots.items():
            state = self.system.robot_state(name)
            flags = 0
            if name in braked:
                flags |= FLAG_BRAKED
            if state in ('PICKING', 'TO_DELIVERY', 'DROPPING'):
                flags |= FLAG_CARGO
            if not self.channel.is_connected(name):
                flags |= FLAG_COMM_LOST
            if robot.hold > 0:
                flags |= FLAG_DELAYED
            if name in collided:
                flags |= FLAG_COLLIDED
            x, y, angle = robot.pose()
            robots.append([round(x, 3), round(y, 3), round(angle, 1), STATE_INDEX.get(state, 0), flags])
        frame = {"t": self.system.tick_counter, "d": self.system.delivered, "r": robots}
        frame["battery"] = [round(value, 2) for value in self.battery.values()]
        if consume_events and self.events:
            frame["e"] = self.events
            self.events = []
        return frame

    # ------------------------------------------------------------------
    def run(self, duration_s, trace_path, commands=lambda: (), progress=lambda value: None,
            target_orders=0, record_every=1):
        from simlab.statistics import SessionStatistics
        params = self.params
        fleet = self.system.fleet
        header = {"version": 2, "names": list(self.robots), "frame_ms": TICK_MS * record_every,
                  "tick_ms": TICK_MS, "map": self.map_info, "states": STATES,
                  "algorithm": self.algorithm, "local_avoidance": self.local_avoidance,
                  "safe_planning": self.safe_planning, "slot_pacing": self.slot_pacing, "algorithm_label": self.label, "params": params.to_dict(),
                  "noise_label": params.noise_label(), "seed": self.seed,
                  "vehicle": {"length_cm": params.vehicle_length_cm, "width_cm": params.vehicle_width_cm,
                              "from_rear_cm": params.localization_from_rear_cm}}
        trace = TraceWriter(trace_path, header)
        progress({"phase": "map", "header": header})
        self.statistics = stats = SessionStatistics(fleet, self.system.gateway, tick_s=TICK_MS / 1000.0)
        stats.cell_cm = params.cell_cm
        stats.on_fault = lambda name, reason: self.event("ORDER_FAULT", name, reason=reason)

        limit = max(1, int(round(duration_s * 1000 / TICK_MS)))
        paused = stopped = False
        wall0 = time.perf_counter()
        last_report = 0.0
        reason = "duration"
        makespan_s = None
        trace.frame(self._frame())
        try:
            while self.system.tick_counter < limit:
                for command in commands():
                    if command == "pause":
                        paused = True
                    elif command == "resume":
                        paused = False
                    elif command == "stop":
                        stopped = True
                    progress({"phase": "paused" if paused else "compute", "ack": command})
                if stopped:
                    reason = "stopped"
                    break
                if paused:
                    time.sleep(0.05)
                    continue
                halt = self.step()
                tick = self.system.tick_counter
                positions = {name: robot.pose()[:2] for name, robot in self.robots.items()}
                stats.observe(positions, self.system.gateway)
                self._measure_desync()
                if tick % record_every == 0 or halt:
                    trace.frame(self._frame())
                if halt:
                    reason = "collision"
                    break
                if target_orders and self.system.delivered >= target_orders:
                    reason = "target_orders"
                    makespan_s = tick * TICK_MS / 1000
                    break
                now = time.perf_counter()
                if now - last_report >= 0.25:
                    last_report = now
                    wall = now - wall0
                    sim_s = tick * TICK_MS / 1000
                    progress({"phase": "compute", "tick": tick, "limit": limit, "sim_s": sim_s,
                              "frame": self._frame(False), "missions": self._mission_rows(stats), "alarms": list(self.alarm_history),
                              "delivered": self.system.delivered, "k": sim_s / wall if wall > 0 else 0.0,
                              "brakes": self.system.counts()["brake_decisions"],
                              "collisions": int(self.collision is not None),
                              "comm_lost": self.channel.lost_count()})
            progress({"phase": "live", "frame": self._frame(False), "missions": self._mission_rows(stats),
                      "alarms": list(self.alarm_history)})
            if self.events:
                trace.frame(self._frame())
        except BaseException:
            trace.close()
            raise
        stats.makespan_s = makespan_s
        statistics = stats.finish()
        result = self._result(reason, time.perf_counter() - wall0, statistics, makespan_s, target_orders)
        trace.close(summary={k: v for k, v in result.items() if k not in ("statistics", "robots_final")})
        return result

    def _mission_rows(self, stats):
        rows = []
        fleet = self.system.fleet
        assigned = {robot.current_job_pickup: name for name, robot in fleet.robots.items()
                    if robot.state == "TO_PICKUP"}
        for pickup, born in stats.births.items():
            name = assigned.get(pickup)
            rows.append((pickup, stats.station_taken[pickup] + 1, fleet.pickup_orders.get(pickup),
                         name or "—", "Xe đang đến" if name else "Chờ xe", born))
        for name, task in stats.tasks.items():
            pickup = task["pickup"]
            rows.append((pickup, task["order_number"], task["expected_code"], name,
                         task["fault"] or self.system.robot_state(name), task["born"]))
        return [[f"{p[0]}:{p[1]}-{index}", str(p), str(dest), name, state,
                 f"{max(0, stats.elapsed_s-born):.1f}"] for p, index, dest, name, state, born in rows]

    def _result(self, reason, wall_s, statistics, makespan_s, target_orders):
        tick = self.system.tick_counter
        sim_s = tick * TICK_MS / 1000.0
        delivered = self.system.delivered
        metrics = {m["key"]: m["value"] for m in statistics["metrics"]}
        context = statistics["calculation_context"]
        trips = [t for t in statistics["trips"] if t["delivered_correct"]]
        counts = self.system.counts()
        total_cm = sum(r.odometer_cm for r in self.robots.values())
        n = len(self.robots)
        return {
            "reason": reason, "ticks": tick, "tick_ms": TICK_MS, "sim_s": sim_s,
            "wall_s": wall_s, "acceleration": sim_s / wall_s if wall_s > 0 else None,
            "system": "ours", "algorithm": self.algorithm, "local_avoidance": self.local_avoidance,
            "safe_planning": self.safe_planning, "slot_pacing": self.slot_pacing,
            "perfect_localization": self.params.perfect_localization,
            "hung_timeout_s": self.params.hung_timeout_s,
            "comm_model": self.params.comm_model,
            "deadlock_policy": self.params.deadlock_policy,
            "comm_timeout_margin_s": self.params.comm_timeout_margin_s,
            "progress_timeout_s": getattr(self.system, "progress_timeout_s", None),
            "false_comm_lost": self.false_comm_lost,
            "algorithm_label": self.label, "seed": self.seed, "robots": n,
            "demo_outage": bool(self.spec.get("demo_outage")),
            "grid_n": self.settings.GRID_N, "grid_w": self.settings.GRID_W, "grid_h": self.settings.GRID_H,
            "noise_label": self.params.noise_label(),
            "motion_delay_pct": self.params.motion_delay_pct, "comm_fail_pct": self.params.comm_fail_pct,
            "comm_recover_pct": self.params.comm_recover_pct, "step_ticks": self.step_ticks,
            "delivered": delivered,
            "throughput_per_h": delivered * 3600 / sim_s if sim_s else 0.0,
            "dispatch_wait_s": metrics.get("dispatch_wait"), "execution_s": metrics.get("execution"),
            "completion_pct": metrics.get("completion_offered"),
            "target_orders": target_orders, "makespan_s": makespan_s,
            # Table II của Liu et al.: AveTaskWaitT (đơn xuất hiện -> lấy hàng),
            # AveTaskAccomT (đơn xuất hiện -> giao xong), tính trên đơn đã giao đúng.
            "ave_task_wait_s": (sum(t["wait_s"] for t in trips) / len(trips)) if trips else None,
            "ave_task_accom_s": (sum(t["response_s"] for t in trips) / len(trips)) if trips else None,
            "collision": self.collision, "collided": self.collision is not None,
            "time_to_collision_s": self.collision["time_s"] if self.collision else None,
            "min_center_distance_cm": self.min_distance_cm,
            "compute_ms_per_tick": metrics.get("compute"),
            "replans": metrics.get("replans"),
            "total_distance_m": total_cm / 100.0,
            "avg_distance_per_robot_m": total_cm / 100.0 / n if n else 0.0,
            **counts,
            **self.noise.stats(),
            **self.channel.stats(tick),
            "desync_max_cm": self.desync_max_cm,
            "desync_mean_cm": self._desync_sum / self._desync_n if self._desync_n else 0.0,
            "deadlock_episodes": context.get("deadlock_episodes"),
            "robots_final": [{"name": name, "x": round(r.pose()[0], 3), "y": round(r.pose()[1], 3),
                              "heading": r.heading, "odometer_m": r.odometer_cm / 100.0,
                              "server_state": self.system.robot_state(name),
                              "delivered": getattr(self.system.fleet.robots.get(name), "delivered_count", None)}
                             for name, r in self.robots.items()],
            "statistics": statistics,
        }
