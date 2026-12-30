"""Giám sát phiên vận hành trực tiếp trên HMI chính."""
import csv
import hashlib
import json
import random
from datetime import datetime
from pathlib import Path

from PyQt6.QtWidgets import (QCheckBox, QComboBox, QFileDialog, QHBoxLayout, QLabel, QPlainTextEdit, QPushButton, QTableWidget,
                             QTableWidgetItem, QVBoxLayout, QWidget, QSpinBox)

from config import settings
from core.material_flow import MaterialFlow
from core.station_faults import StationFaults
from ui.alarm_panel import INFO, SEVERE, WARNING, NAMES, AlarmPanel
from ui.material_flow import FlowPage
from ui.style import COMBO, FAULT_BUTTON
from simlab.statistics import SessionStatistics


HISTORY = Path(__file__).resolve().parents[1] / "logs" / "main_logistics_scenarios.csv"
HEADERS = ["Phiên", "Chế độ", "Xe", "Phân lệnh", "Mất xe thử", "Giây", "Đơn phát",
           "Đã xong", "Chờ (s)", "Thực hiện (s)", "Hoàn thành (%)", "Đơn/giờ"]
HEADERS += ["Seed", "Kịch bản", "Thời lượng đặt", "Bản đồ", "Tuyến thử"]
# Chế độ mô phỏng: KPI chính là tỷ lệ lệnh giao đủ đúng hạn (core/supply_queue.py).
SUPPLY_HISTORY = HISTORY.with_name("main_logistics_on_time.csv")
SUPPLY_HEADERS = ["Phiên", "Xe", "Phân lệnh", "Kịch bản", "Mất xe thử", "Giây", "Đúng hạn (%)", "Lệnh đúng hạn",
                  "Lệnh đến hạn", "Lệnh đã phát", "Lệnh giao đủ", "Chuyến còn chờ", "Hạn (s)", "Seed",
                  "Thời lượng đặt", "Bản đồ", "Tuyến thử", "Số lần lỗi trạm"]


def table(headers):
    widget = QTableWidget(0, len(headers))
    widget.setHorizontalHeaderLabels(headers)
    widget.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
    widget.setStyleSheet("QHeaderView, QHeaderView::section, QTableCornerButton::section "
                         "{ background-color: #F1F5F9; color: #1A1A1A; }")
    return widget


def fill(widget, rows):
    widget.setRowCount(len(rows))
    for i, row in enumerate(rows):
        for j, value in enumerate(row):
            widget.setItem(i, j, QTableWidgetItem(str(value)))


class FleetScada(QWidget):
    def __init__(self, dashboard):
        super().__init__()
        self.hmi = dashboard
        self.fleet = dashboard.fleet
        self.gateway = dashboard.gateway
        self.virtual = dashboard.mode != "real"
        self.default_allocator = self.fleet.allocator_class
        self.stats = None
        self.saved_at = None
        self.closed_trips = []
        self.active_alarms = {}             # nội dung -> mức
        self.outage_robot = None
        self.alarm_records = []
        self.comparison_run = False
        self.flow_page = FlowPage(self.fleet) if self.virtual else None      # tab riêng, main.py gắn vào cửa sổ
        layout = QVBoxLayout(self)
        self.kpi_page = QWidget()
        kpi_layout = QVBoxLayout(self.kpi_page)
        self.alarm_page = QWidget()
        alarm_layout = QVBoxLayout(self.alarm_page)
        self.alarm_panel = AlarmPanel(self.alarm_page)
        alarm_layout.addWidget(self.alarm_panel, 1)
        self.strategy = QComboBox()
        self.strategy.addItems(["PSO gốc", "PSO + thời hạn", "Greedy"])
        self.headers = SUPPLY_HEADERS if self.virtual else HEADERS
        self.history_path = SUPPLY_HISTORY if self.virtual else HISTORY
        self.outage = QCheckBox("Mô phỏng mất một xe từ giây 10 đến 30")
        self.seed = QSpinBox()
        self.seed.setRange(1, 1000000)
        self.seed.setPrefix("Seed: ")
        self.duration = QSpinBox()
        self.duration.setRange(40, 3600)
        self.duration.setValue(300)
        self.duration.setPrefix("Thời lượng (s): ")
        self.duration.setToolTip("Chỉ tự dừng khi dùng nút Chạy phiên so sánh mới. Khởi động thường chạy liên tục.")
        self.scenario = QComboBox()
        self.scenario.addItems(["Bình thường", "Tăng lượng lệnh ×{} giây {}–{}".format(settings.SURGE_LOAD, *settings.SURGE_WINDOW_S),
                                "Chặn tuyến giây 10–30"])
        self.edge_choice = QComboBox()
        for x in range(settings.GRID_N):
            for y in range(settings.GRID_N):
                for target, _ in self.fleet.traffic_mgr.get_valid_neighbors(x, y):
                    self.edge_choice.addItem(f"({x},{y}) → {target}", ((x, y), target))
        self.station_random = QCheckBox("Lỗi trạm ngẫu nhiên theo seed ({} lần mỗi {} giây, kéo dài {}–{} giây)".format(
            settings.STATION_FAULTS, settings.STATION_FAULT_WINDOW_S, *settings.STATION_FAULT_S))
        if self.virtual:
            kpi_layout.addWidget(self.strategy)
            kpi_layout.addWidget(self.outage)
            kpi_layout.addWidget(self.station_random)
            for control in (self.seed, self.duration, self.scenario, self.edge_choice):
                kpi_layout.addWidget(control)
            fresh = QPushButton("Chạy phiên so sánh mới (reset xe)")
            fresh.clicked.connect(self.start_comparison)
            kpi_layout.addWidget(fresh)
            self.fresh_button = fresh
            self.station_choice = QComboBox()
            for cell in settings.PICKUP_NODES + sorted(settings.DELIVERY_NODES, key=lambda c: next(
                    (a for a, cells in settings.CONFIG_DELIVERY_LOCATIONS.items() if c in cells), 0)):
                self.station_choice.addItem(StationFaults.name(cell), cell)
            self.station_choice.currentIndexChanged.connect(self.refresh_station_button)
            fault_row = QHBoxLayout()
            fault_row.addWidget(self.station_choice, 1)
            self.station_button = QPushButton()
            self.station_button.setStyleSheet(FAULT_BUTTON)
            self.station_button.clicked.connect(self.toggle_station)
            fault_row.addWidget(self.station_button)
            alarm_layout.addLayout(fault_row)
            self.refresh_station_button()
        for combo in (self.strategy, self.scenario, self.edge_choice) + ((self.station_choice,) if self.virtual else ()):
            combo.setStyleSheet(COMBO)
        self.kpi = QLabel("Chưa có phiên vận hành")
        self.kpi.setWordWrap(True)
        if self.virtual:
            self.kpi.setStyleSheet("font-size: 18px; font-weight: bold; padding: 6px;")
        kpi_layout.addWidget(self.kpi)
        self.orders = table(["Mã lệnh", "Vật tư", "Kho", "Trạm sản xuất", "Đã giao / cần", "Xe", "Trạng thái",
                             "Còn lại (s)"] if self.virtual else
                            ["Mã lệnh", "Trạm nhận", "Mã đích", "Xe", "Trạng thái", "Thời gian (s)"])
        layout.addWidget(self.orders)
        export = QPushButton("Xuất lịch sử lệnh (CSV)")
        export.clicked.connect(self.export_orders)
        layout.addWidget(export)
        self.events = QPlainTextEdit()
        self.events.setReadOnly(True)
        self.events.setMaximumBlockCount(500)
        self.events.setMaximumHeight(90)
        alarm_layout.addWidget(self.events)
        self.history = table(self.headers)
        kpi_layout.addWidget(QLabel("So sánh phiên vận hành"))
        kpi_layout.addWidget(self.history)
        self.reload_history()

    def reload_history(self):
        if self.history_path.exists():
            with self.history_path.open(encoding="utf-8-sig", newline="") as stream:
                fill(self.history, list(csv.reader(stream))[1:][::-1])

    def alarm(self, message):
        self.events.appendPlainText(f"{self.stats.elapsed_s:.1f}s · {message}")

    def refresh_alarms(self):
        self.alarm_panel.refresh()

    def start_comparison(self):
        random.seed(self.seed.value())
        self.hmi.setup_robots_ui()
        self.comparison_run = True
        self.hmi.toggle_system_start()

    def refresh_station_button(self):
        faults = self.fleet.station_faults
        self.station_button.setEnabled(faults is not None)
        down = faults is not None and self.station_choice.currentData() in faults.down
        self.station_button.setText("Khởi động hệ thống để thử lỗi trạm" if faults is None else
                                    "Phục hồi trạm đang chọn" if down else "Gây lỗi trạm đang chọn")

    def toggle_station(self):
        faults, cell = self.fleet.station_faults, self.station_choice.currentData()
        if faults is None or cell is None:
            return
        if cell in faults.down:
            faults.recover(cell)
        else:
            faults.fail(cell)
        self.refresh_station_button()
        self.hmi.map_view.update()

    def export_orders(self):
        trips = self.export_rows() if self.stats else self.closed_trips
        path, _ = QFileDialog.getSaveFileName(self, "Xuất lịch sử lệnh", "lich_su_lenh.csv", "CSV (*.csv)")
        if not path:
            return
        fields = ["order_id", "robot", "pickup", "destination", "expected_code", "created_s",
                  "assigned_s", "finished_s", "queue_s", "execution_s", "success", "fault"]
        if self.virtual:
            fields = ["order_id", "material", "warehouse", "destination", "quantity", "delivered",
                      "created_s", "due_s", "finished_s", "status"]
        try:
            with open(path, "w", encoding="utf-8-sig", newline="") as stream:
                writer = csv.DictWriter(stream, fields, extrasaction="ignore")
                writer.writeheader()
                writer.writerows(trips)
        except OSError as error:
            self.hmi.append_log(f"Không xuất được lịch sử lệnh: {error}")

    def export_rows(self):
        """Dòng xuất CSV: mỗi lệnh một dòng (mô phỏng) hoặc mỗi chuyến một dòng (xe thật)."""
        s = self.stats
        if not self.virtual:
            return list(s.trips)
        return [dict(order_id=r["id"], material=r["material"], warehouse=r["pickup"], destination=r["destination"],
                     quantity=r["quantity"], delivered=r["delivered"], created_s=round(r["born"], 2),
                     due_s=round(r["due"], 2),
                     finished_s="" if r["finished"] is None else round(r["finished"], 2),
                     status=s.request_status(r)) for r in s.requests]

    def before_tick(self):
        if self.stats is None:
            if self.virtual:
                self.fleet.allocator_class = self.default_allocator if self.strategy.currentIndex() < 2 else None
            random.seed(self.seed.value())
            if self.virtual:
                from core.supply_queue import SupplyQueue
                self.stats = SupplyQueue(self.fleet, self.gateway, self.seed.value(),
                                         use_urgency=self.strategy.currentIndex() == 1,
                                         surge=self.scenario.currentIndex() == 1)
                StationFaults(self.fleet, self.seed.value(), automatic=self.station_random.isChecked())
                self.flow_page.flow = MaterialFlow(self.stats)
                self.refresh_station_button()
            else:
                from core.mission_queue import MissionQueue
                self.stats = MissionQueue(self.fleet, self.gateway, self.seed.value())
                self.next_release = 10
            self.alarm_records.clear()
            self.still = {}
            self.jammed = {}                # tên xe -> (ô, giây bắt đầu, nội dung) kẹt chưa thoát
            self.closed_edge = self.edge_choice.currentData()
            self.map_signature = hashlib.sha256(json.dumps(
                [(x, y, self.fleet.traffic_mgr.get_valid_neighbors(x, y)) for x in range(settings.GRID_N)
                 for y in range(settings.GRID_N)], sort_keys=True).encode()).hexdigest()[:12]
            self.stats.on_fault = lambda name, why: self.alarm(f"{name}: lỗi nhiệm vụ/trạm ({why})")
            self.started = datetime.now().isoformat(timespec="seconds")
            self.saved_at = None
            self.events.clear()
            self.strategy.setEnabled(False)
            self.outage.setEnabled(False)
            self.station_random.setEnabled(False)
            for control in (self.seed, self.duration, self.scenario, self.edge_choice):
                control.setEnabled(False)
        if self.virtual:
            self.fleet.station_faults.update(self.stats.elapsed_s)
            self.stats.advance()
        elif self.stats.elapsed_s >= self.next_release:
            self.stats.release(1)
            self.next_release += 10
        if self.virtual and self.scenario.currentIndex() == 2 and self.closed_edge:
            edges = self.fleet.traffic_mgr.closed_edges
            if 10 <= self.stats.elapsed_s < 30:
                edges.add(self.closed_edge)
            else:
                edges.discard(self.closed_edge)
        if self.virtual and self.outage.isChecked() and self.fleet.robots:
            if 10 <= self.stats.elapsed_s < 30 and not self.outage_robot:
                name = next(iter(self.fleet.robots))
                if self.fleet.robots[name].alive:
                    self.outage_robot = name
                    self.gateway.offline_demo = name
                    self.fleet.robots[name].alive = False
            elif self.stats.elapsed_s >= 30:
                self.restore_link()

    def restore_link(self):
        if self.outage_robot:
            self.gateway.offline_demo = None
            robot = self.fleet.robots.get(self.outage_robot)
            if robot:
                robot.alive = True
            self.outage_robot = None

    def after_tick(self):
        s = self.stats
        s.observe(gateway=self.gateway)
        alarms = {}
        if self.virtual:
            self.flow_page.flow.observe()
            overload = "Quá tải: vật tư chờ chở vượt năng lực đội xe"
            limit = settings.OVERLOAD_TRIPS_PER_ROBOT * len(self.fleet.robots)
            # Đã báo thì chỉ hết khi tồn giảm còn một nửa ngưỡng, tránh báo/hết liên tục.
            if s.waiting_trips() > (limit / 2 if overload in self.active_alarms else limit):
                alarms[overload] = WARNING
            faults = self.fleet.station_faults
            alarms |= {f"{faults.name(cell)}: trạm lỗi": SEVERE for cell in faults.down}
            alarms |= {f"{r.name}: mọi ô trả của Trạm SX {r.future_delivery_logical_id} đều lỗi, đang chờ": SEVERE
                       for r in self.fleet.robots.values() if faults.is_waiting(r)}
        if self.fleet.traffic_mgr.closed_edges:
            alarms[f"Tuyến {self.closed_edge}: đang khóa thử nghiệm"] = WARNING
        for name, robot in self.fleet.robots.items():
            if not robot.alive or not robot.comm_ok:
                alarms[f"{name}: mất liên lạc"] = SEVERE
            if self.fleet.energy is not None and name in self.fleet.energy.dead:
                alarms[f"{name}: hết pin, đứng chắn tại {(robot.x, robot.y)}"] = SEVERE
            elif self.virtual and robot.battery_percent <= settings.SIM_BATTERY_LOW_PERCENT:
                alarms[f"{name}: pin thấp"] = WARNING
            if (robot.x, robot.y) in settings.FORBIDDEN_NODES:
                alarms[f"{name}: đi vào vùng cấm"] = SEVERE
            condition = s.wait_conditions.get(name)
            position = (robot.x, robot.y)
            previous, since = self.still.get(name, (position, s.elapsed_s))
            if previous != position or robot.state not in ("TO_PICKUP", "TO_DELIVERY", "TO_CHARGE") or (
                    self.virtual and self.fleet.station_faults.is_waiting(robot)):
                since = s.elapsed_s
            self.still[name] = (position, since)
            if s.elapsed_s - since >= 10:
                alarms[f"{name}: kẹt tuyến, đứng yên quá 10 giây"] = SEVERE
            # Điều kiện kẹt chớp tắt theo từng lần tìm đường: đã xuất hiện mà xe chưa rời ô thì vẫn tính.
            if name in self.jammed and (self.jammed[name][0] != position
                                        or robot.state not in ("TO_PICKUP", "TO_DELIVERY")):
                del self.jammed[name]
            if name not in self.jammed and condition and condition[0] in ("cycle", "unreachable"):
                self.jammed[name] = position, s.elapsed_s, (
                    "deadlock, các xe chặn nhau thành vòng" if condition[0] == "cycle" else "kẹt tuyến, không còn đường tới đích")
            if name in self.jammed and s.elapsed_s - self.jammed[name][1] >= settings.ALARM_JAM_S:
                alarms[f"{name}: {self.jammed[name][2]}"] = SEVERE
            if s.last_conflicts.get(name) or (condition and condition[0] == "waiting_for"):
                alarms[f"{name}: xung đột tuyến"] = INFO
        for message in sorted(alarms.keys() - self.active_alarms.keys()):
            if alarms[message] > INFO:
                self.alarm(f"[{NAMES[alarms[message]]}] {message}")
            self.alarm_records.append(dict(start=round(s.elapsed_s, 2), level=alarms[message], message=message,
                                           end=None, ack=False))
        for message in sorted(self.active_alarms.keys() - alarms.keys()):
            if self.active_alarms[message] > INFO:
                self.alarm("Phục hồi · " + message)
            for record in self.alarm_records:
                if record["message"] == message and record["end"] is None:
                    record["end"] = round(s.elapsed_s, 2)
        self.active_alarms = alarms
        self.alarm_panel.update_records(self.alarm_records, True)
        if self.virtual and self.comparison_run and s.elapsed_s >= self.duration.value():
            self.comparison_run = False
            self.hmi.toggle_system_start()

    def metrics(self):
        s = self.stats
        done = sum(row["completed"] for row in s.rows.values())
        trips = [t for t in s.trips if t["success"]]
        def average(key):
            return f"{sum(t[key] for t in trips)/len(trips):.1f}" if trips else "—"
        return [round(s.elapsed_s, 1), s.offered_orders, done, average("queue_s"), average("execution_s"),
                round(100 * done / s.offered_orders, 1) if s.offered_orders else "—",
                round(3600 * done / s.elapsed_s, 1) if s.elapsed_s else "—"]

    def refresh(self):
        s = self.stats
        if not s:
            return
        if self.virtual:
            self.refresh_supply()
            return
        seconds, offered, done, wait, execution, rate, throughput = self.metrics()
        self.kpi.setText(f"{seconds}s · Hoàn thành {done}/{offered} ({rate}%) · Chờ {wait}s · "
                         f"Thực hiện {execution}s · {throughput} đơn/giờ")
        inbound = {r.current_job_pickup: r.name for r in self.fleet.robots.values() if r.state == "TO_PICKUP"}
        rows = []
        for p, born in s.births.items():
            rows.append([f"{p[0]}:{p[1]}-{s.station_taken[p]+1}", p, self.fleet.pickup_orders.get(p),
                         inbound.get(p, "—"), "Xe đang đến" if p in inbound else "Chờ xe", round(s.elapsed_s-born, 1)])
        for name, task in s.tasks.items():
            p = task["pickup"]
            rows.append([f"{p[0]}:{p[1]}-{task['order_number']}", p, task["expected_code"], name,
                         task["fault"] or self.fleet.robots[name].state, round(s.elapsed_s-task["born"], 1)])
        for trip in reversed(s.trips[-20:]):
            rows.append([trip["order_id"], trip["pickup"], trip["expected_code"], trip["robot"],
                         "Hoàn thành" if trip["success"] else trip["fault"], round(trip["response_s"], 1)])
        fill(self.orders, rows)
        if hasattr(s, "records"):
            fill(self.orders, [[r["id"], r["pickup"], r["destination"], r["robot"] or "—",
                               r["status"], round(r.get("finished", s.elapsed_s)-r["born"], 1)] for r in s.records])
        self.refresh_alarms()

    def refresh_supply(self):
        s = self.stats
        ok, due = s.on_time()
        self.kpi.setText(f"Giao đủ đúng hạn: {100 * ok / due:.1f}%  ({ok}/{due} lệnh đã đến hạn)" if due else
                         f"Giao đủ đúng hạn: — (chưa lệnh nào đến hạn {settings.SUPPLY_DEADLINE_S} giây)")
        active = sorted((r for r in s.requests if r["finished"] is None), key=lambda r: r["due"])
        finished = sorted((r for r in s.requests if r["finished"] is not None), key=lambda r: -r["finished"])
        rows = []
        for r in active + finished[:30]:
            robots = [t["robot"] for t in r["trips"] if t["robot"] and t["status"] != "Hoàn thành"]
            rows.append([r["id"], r["material"], f"Kho {s.pickups.index(r['pickup']) + 1}",
                         f"Trạm SX {r['destination']}", f"{r['delivered']} / {r['quantity']}",
                         ", ".join(robots) or "—", s.request_status(r),
                         "—" if r["finished"] is not None else round(r["due"] - s.elapsed_s)])
        fill(self.orders, rows)
        self.refresh_alarms()
        self.refresh_station_button()

    def supply_row(self):
        s = self.stats
        ok, due = s.on_time()
        return [self.started, len(self.fleet.robots), self.strategy.currentText(), self.scenario.currentText(),
                "Có" if self.outage.isChecked() else "Không", round(s.elapsed_s, 1),
                round(100 * ok / due, 1) if due else "—", ok, due, len(s.requests),
                sum(r["finished"] is not None for r in s.requests), s.waiting_trips(), settings.SUPPLY_DEADLINE_S,
                self.seed.value(), self.duration.value(), self.map_signature, str(self.closed_edge),
                self.fleet.station_faults.count]

    def checkpoint(self):
        if not self.stats or self.saved_at == self.stats.elapsed_s:
            return
        self.refresh()
        if self.virtual:
            row = self.supply_row()
        else:
            row = [self.started, self.hmi.mode, len(self.fleet.robots), self.fleet.algorithm_mode, "Không",
                   *self.metrics(), self.seed.value(), self.scenario.currentText(), self.duration.value(),
                   self.map_signature, str(self.closed_edge)]
        try:
            self.history_path.parent.mkdir(exist_ok=True)
            # Mỗi phiên chỉ một dòng: dừng tạm rồi chạy tiếp thì ghi đè dòng cũ của phiên
            # (khóa = thời điểm bắt đầu), không thêm dòng trùng.
            kept = []
            if self.history_path.exists():
                with self.history_path.open(encoding="utf-8-sig", newline="") as stream:
                    kept = [r for r in list(csv.reader(stream))[1:] if r and r[0] != self.started]
            with self.history_path.open("w", encoding="utf-8-sig", newline="") as stream:
                writer = csv.writer(stream)
                writer.writerow(self.headers)
                writer.writerows(kept + [row])
            self.saved_at = self.stats.elapsed_s
            alarm_path = HISTORY.parent / ("alarms_" + self.started.replace(":", "-") + ".csv")
            with alarm_path.open("w", encoding="utf-8-sig", newline="") as stream:
                writer = csv.DictWriter(stream, ["start", "level", "message", "end", "ack"])
                writer.writeheader()
                writer.writerows(dict(r, level=NAMES[r["level"]]) for r in self.alarm_records)
            self.reload_history()
        except OSError as error:
            self.hmi.append_log(f"Không lưu được KPI: {error}")

    def finish(self):
        self.comparison_run = False
        if self.stats:
            self.checkpoint()
            self.closed_trips = self.export_rows()
            self.stats.finish()
            self.stats = None
        if self.virtual:
            self.refresh_station_button()
        self.restore_link()
        self.fleet.traffic_mgr.closed_edges.clear()
        self.active_alarms = {}
        self.alarm_panel.running = False
        self.alarm_panel.refresh()
        self.strategy.setEnabled(True)
        self.outage.setEnabled(True)
        self.station_random.setEnabled(True)
        for control in (self.seed, self.duration, self.scenario, self.edge_choice):
            control.setEnabled(True)
