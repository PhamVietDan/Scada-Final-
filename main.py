# ============================================================
# PyQt6 Unified App Entry Point | SOFTWARE V2
# Hợp nhất giao diện HMI PyQt6 (từ Prototype2) và Lõi Điều Phối Phần Cứng/Mô Phỏng Ổn Định (từ Software).
# ============================================================
import os
import sys
import time
import queue

# Cấu hình UTF-8 cho stdout/stderr để tránh UnicodeEncodeError trên Windows
if hasattr(sys.stdout, 'reconfigure'):
    try:
        sys.stdout.reconfigure(encoding='utf-8')
        sys.stderr.reconfigure(encoding='utf-8')
    except Exception:
        pass

# Thêm đường dẫn thư mục hiện tại vào sys.path
CUR_DIR = os.path.dirname(os.path.abspath(__file__))
if CUR_DIR not in sys.path:
    sys.path.insert(0, CUR_DIR)

def log_exception(exctype, value, tb):
    import traceback
    crash_log_path = os.path.join(CUR_DIR, "crash_log.txt")
    try:
        with open(crash_log_path, "w", encoding="utf-8") as f:
            f.write("CRASH DETECTED:\n")
            traceback.print_exception(exctype, value, tb, file=f)
    except Exception:
        pass
    sys.__excepthook__(exctype, value, tb)

sys.excepthook = log_exception

from PyQt6.QtWidgets import QApplication, QMainWindow, QMessageBox, QTableWidgetItem, QTabWidget
from PyQt6.QtCore import QTimer

# Import modules từ config, algorithms, comms, core
import config.settings as settings
from config.settings import (
    GRID_N, SUB, DEFAULT_ROBOT_COUNT,
    GATEWAY_STATIONS, REAL_ACTION_TICKS, DISCONNECT_TIMEOUT_S,
    LOGIC_INTERVAL_MS, ANIM_MS, UI_REFRESH_MS
)
from config.run_mode import get_mode, set_mode
from algorithms.traffic import TrafficManager
from algorithms.coop_astar import CooperativePlanner
from algorithms.pso_allocator import PSO_TaskAllocator
from core.robot_proxy import SimulationProxy
from core.fleet_manager import FleetManager
from ui.pyqt_dashboard import ModernDashboard
from ui.style import WORKSPACE_TABS
from map_editor import MapEditorWindow


class SystemWindow(QMainWindow):
    def closeEvent(self, event):
        if self.controller.simlab_window.close():
            super().closeEvent(event)
        else:
            event.ignore()


class AppController:
    """Điều phối toàn bộ vòng đời ứng dụng HMI PyQt6."""
    
    def __init__(self):
        self.win = SystemWindow()
        self.win.controller = self
        self.win.setStyleSheet("""
            QMainWindow {
                background-color: #EBF1F6;
            }
            QMessageBox {
                background-color: #EBF1F6;
            }
            QMessageBox QLabel {
                color: #1A1A1A;
                font-size: 12px;
            }
            QMessageBox QPushButton {
                background-color: #FFFFFF;
                border: 1px solid #D4D4D8;
                border-radius: 6px;
                padding: 5px 15px;
                font-weight: bold;
                color: #1A1A1A;
                min-width: 60px;
            }
            QMessageBox QPushButton:hover {
                background-color: #F4F4F5;
                border-color: #A1A1AA;
            }
        """)
        self.dashboard = None
        self.gateway = None
        self.fleet = None
        self.watchdog = None
        self.editor_win = None
        from simlab.ui import SimLabWindow
        self.simlab_window = SimLabWindow()
        self.workspace_tabs = QTabWidget()
        self.workspace_tabs.tabBar().setStyleSheet(WORKSPACE_TABS)
        self.win.setCentralWidget(self.workspace_tabs)
        self.workspace_tabs.addTab(self.simlab_window, "SIMLAB")
        self._visual_tick_at = time.monotonic()
        
        # Khởi tạo các bộ định thời (QTimer)
        self.anim_timer = QTimer()
        self.anim_timer.timeout.connect(self._anim_tick)
        
        self.logic_timer = QTimer()
        self.logic_timer.timeout.connect(self._logic_tick)
        
        self.ui_timer = QTimer()
        self.ui_timer.timeout.connect(self._refresh_status_tick)
        
        self.serial_timer = QTimer()
        self.serial_timer.timeout.connect(self._ui_pump)
        
        self.rfid_flash_timer = QTimer()
        self.rfid_flash_timer.timeout.connect(self._rfid_flash_tick)
        
        # Dựng hệ thống theo mode trong config/run_mode.json
        self._build(get_mode())

    def _build(self, mode):
        self.mode = mode
        if self.dashboard is not None:
            self.dashboard.shutdown()
            page = self.dashboard.scada.flow_page
            if page is not None:
                self.workspace_tabs.removeTab(self.workspace_tabs.indexOf(page))
                page.deleteLater()
            index = self.workspace_tabs.indexOf(self.dashboard)
            self.workspace_tabs.removeTab(index)
            self.dashboard.deleteLater()
            
        self.anim_timer.stop()
        self.logic_timer.stop()
        self.ui_timer.stop()
        self.serial_timer.stop()
        self.rfid_flash_timer.stop()

        grid_n = settings.GRID_N
        sub = settings.SUB
        remove_nodes = settings.REMOVE_NODES

        # 1. Khởi tạo core logic và thuật toán
        traffic_mgr = TrafficManager(grid_n, remove_nodes)
        sim_proxy = SimulationProxy()
        # Mode REAL có thể dùng CHUNG bộ thuật toán với simlab (TN3) — xem
        # settings.REAL_USE_SIMLAB_ALGORITHMS và simlab/real_stack.py.
        aligned = mode == "real" and getattr(settings, "REAL_USE_SIMLAB_ALGORITHMS", False)
        avoidance = None
        if aligned:
            from simlab.real_stack import build_real_stack
            coop_planner, self.fleet, avoidance = build_real_stack(grid_n, traffic_mgr, sim_proxy, sub)
        else:
            coop_planner = CooperativePlanner(grid_n, traffic_mgr)
            self.fleet = FleetManager(grid_n, traffic_mgr, coop_planner, sim_proxy, sub=sub,
                                      algorithm_mode="ca_pso", allocator_class=PSO_TaskAllocator)
        # QUAN TRỌNG: hardware_mode=True cho CẢ 2 MODE (Thực và Ảo).
        # Mode Thực: nhận phản hồi qua UART từ robot vật lý.
        # Mode Ảo: nhận phản hồi qua VirtualGateway + VirtualRobotSim theo động học ảo tick.
        self.fleet.hardware_mode = True
        self.fleet.is_running = False

        # 2. Khởi tạo Gateway truyền thông
        if mode == "real":
            from comms.multi_gateway import MultiGateway
            if not aligned:
                coop_planner.action_ticks = REAL_ACTION_TICKS
            self.gateway = MultiGateway(GATEWAY_STATIONS)
            if avoidance is not None:
                self.gateway.use_local_avoidance(avoidance)
            self.gateway.coop = coop_planner
            self.gateway.dispatch_allow = self._dispatch_allow
        else:
            from comms.virtual_gateway import VirtualGateway
            coop_planner.action_ticks = 1
            from core.battery import BatteryManager
            self.fleet.energy = BatteryManager(self.fleet)
            self.gateway = VirtualGateway()
            self.gateway.dispatch_allow = self._dispatch_allow

        sim_proxy.gateway = self.gateway

        # 3. Tạo Dashboard PyQt6
        self.dashboard = ModernDashboard(self.fleet, self.gateway, mode=mode)
        self.dashboard.main_controller = self
        self.dashboard.request_mode_switch = self.switch_mode
        self.workspace_tabs.insertTab(0, self.dashboard, "HỆ THỐNG AGV")
        if self.dashboard.scada.flow_page is not None:
            self.workspace_tabs.insertTab(1, self.dashboard.scada.flow_page, "DÒNG VẬT TƯ")
        self.workspace_tabs.setCurrentIndex(0)

        # 4. Gắn callback dữ liệu từ Gateway
        if mode == "real":
            self.gateway._on_pos_update = self._on_hw_pos_update
            self.gateway._on_turn = self._on_hw_turn
            self.gateway._on_step = self._on_hw_step
            self.gateway._on_rfid = self._on_hw_rfid
            # Watchdog liên lạc: xe mất kết nối quá DISCONNECT_TIMEOUT_S thành VẬT CẢN
            # TĨNH (không còn bị xoá khỏi phiên), được gọi lại và phân lại khi nối lại.
            from core.comm_watchdog import CommWatchdog
            self.watchdog = CommWatchdog(self.fleet, self.gateway, log=self.dashboard.append_log)
            self.gateway.watchdog = self.watchdog
            self.dashboard.append_log(
                "Thuật toán: bộ dùng chung với simlab (CA* an toàn, phá deadlock theo vòng chờ)"
                if aligned else "Thuật toán: bộ gốc mode REAL")
        else:
            self.watchdog = None
            self.gateway.set_robots(self.fleet.robots)
            self.gateway._on_pos_update = self._on_virtual_pos_update
            self.gateway._on_turn = self._on_virtual_turn
            self.gateway._on_step = self._on_virtual_step
            self.gateway._on_rfid = self._on_virtual_rfid
            
        self.gateway._on_batch_done = lambda t: None

        # 5. Khởi tạo robots trên UI
        self.dashboard.setup_robots_ui()

        # 6. Khởi chạy Timers
        self.anim_timer.start(ANIM_MS)
        self.logic_timer.start(LOGIC_INTERVAL_MS)
        self.ui_timer.start(UI_REFRESH_MS)
        self.serial_timer.start(20)
        self.rfid_flash_timer.start(400)

    def _dispatch_allow(self, robot_state):
        if not self.fleet or not self.fleet.is_running or self.fleet.is_paused:
            return False
        if getattr(robot_state, 'paused', False):
            return False
        if self.fleet.energy is not None and robot_state.battery_percent <= 0:
            return False
        if self.mode != "real" and not robot_state.wait_robot and robot_state.path_queue:
            from comms.dispatch import StepDispatcher
            _, target = StepDispatcher.cut_segment(robot_state.path_queue, robot_state.x,
                                                   robot_state.y, robot_state.heading)
            if target is not None and ((robot_state.x, robot_state.y), target) in self.fleet.traffic_mgr.closed_edges:
                robot_state.path_queue.clear()
                return False
        return True

    def switch_mode(self, new_mode):
        label = "THỰC TẾ" if new_mode == "real" else "MÔ PHỎNG"
        reply = QMessageBox.question(
            self.win, "Đổi chế độ",
            f"Chuyển sang chế độ {label}?\n"
            "Hệ thống sẽ dừng, ngắt kết nối hiện tại và dựng lại giao diện mới.",
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No
        )
        if reply == QMessageBox.StandardButton.Yes:
            set_mode(new_mode)
            settings.select_startup_map(new_mode)
            self._build(new_mode)
        else:
            self.dashboard._refresh_mode_toggle()

    def apply_custom_map(self, map_path):
        """Nạp bản đồ tùy chỉnh từ Map Editor."""
        if not os.path.exists(map_path):
            QMessageBox.warning(self.win, "Lỗi nạp bản đồ", f"Không tìm thấy file: {map_path}")
            return
            
        success = settings.load_custom_map(map_path)
        if not success:
            QMessageBox.critical(self.win, "Lỗi nạp bản đồ", "Không thể nạp file bản đồ tùy chỉnh!")
            return
            
        # Tái khởi tạo giao diện và thuật toán với bản đồ mới
        self._build(get_mode())
        self.dashboard.append_log(f"[Bản đồ] Đã nạp thành công bản đồ tùy chỉnh từ: {os.path.basename(map_path)}")
        QMessageBox.information(self.win, "Nạp bản đồ thành công", f"Đã áp dụng bản đồ tùy chỉnh: {os.path.basename(map_path)}")

    # ============================================================
    # VÒNG LẶP TIMER ĐỒNG BỘ
    # ============================================================
    def _anim_tick(self):
        if not self.dashboard or self.dashboard._stopped:
            return
        # Trong chế độ THỰC TẾ: toạ độ sub-pixel sx, sy do frame STEP của robot thật cập nhật trực tiếp
        if self.mode == "real":
            return
            
        # Vẽ từ đoạn chuyển động thật của xe ảo; không đuổi tọa độ server.
        any_change = False
        for name, r in self.fleet.robots.items():
            sim = self.gateway._sims.get(name)
            if sim is None:
                continue
            if not self.fleet.is_running or self.fleet.is_paused or not self.gateway.is_connected():
                continue
            fraction = min(1.0, (time.monotonic() - self._visual_tick_at) * 1000 / LOGIC_INTERVAL_MS)
            if name == self.gateway.offline_demo:
                fraction = 0
            x, y = sim.visual_pose(fraction)
            if (r.sx, r.sy) != (x * r.SUB, y * r.SUB):
                r.sx, r.sy = x * r.SUB, y * r.SUB
                any_change = True
        if any_change:
            self.dashboard.map_view.update()

    def _logic_tick(self):
        if not self.dashboard or self.dashboard._stopped:
            return
            
        # 1. Luôn rút và áp dụng sự kiện UART trước mọi xử lý (ngay cả khi chưa khởi động để nhận diện POSACK/Online)
        if self.mode == "real" and hasattr(self.gateway, "drain_events"):
            try:
                self.gateway.drain_events()
            except Exception:
                pass

        if not self.fleet.is_running:
            return

        self.dashboard.scada.before_tick()
        elapsed = time.time() - self.fleet.start_time
        if self.fleet.is_benchmark_mode:
            self.dashboard.lbl_timer.setText(f"Đang test... {int(elapsed)}s (tick {self.fleet.tick_counter})")
        else:
            hours = int(elapsed // 3600)
            minutes = int((elapsed % 3600) // 60)
            seconds = int(elapsed % 60)
            self.dashboard.lbl_timer.setText(f"Thời gian: {hours:02d}:{minutes:02d}:{seconds:02d}")

        # XỬ LÝ THEO CHẾ ĐỘ
        if self.mode == "real":
            # === CHẾ ĐỘ THỰC TẾ ===
            try:
                result = self.fleet.update_tick()
                
                if self.gateway.is_connected():
                    # 2. Xử lý timeout ACK và phát batch
                    self.gateway.check_pending_acks()
                    self.gateway.pump_queues()
                    # 3. Tầng phanh an toàn chống va chạm runtime
                    self.gateway.check_collisions_and_brake()
                    # 4. Watchdog kiểm tra rớt kết nối
                    self._check_hw_disconnections()
                    self.gateway.tick(self.fleet.tick_counter)
            except Exception as e:
                import traceback
                self.gateway._log(f"!!! LỖI TRONG LOGIC TICK (REAL): {e}\n{traceback.format_exc()}")
                result = None
        else:
            # === CHẾ ĐỘ MÔ PHỎNG ===
            if self.fleet.is_paused:
                return
            result = self.fleet.update_tick()
            if self.gateway.is_connected():
                self.gateway.pump_queues()
                self.gateway.tick(self.fleet.tick_counter)
                self._visual_tick_at = time.monotonic()
                if any(robot.state == "CHARGING" for robot in self.fleet.robots.values()):
                    self.dashboard.map_view.update()

        if not self.fleet.is_paused:
            self.dashboard.scada.after_tick()
        # Kiểm tra kết thúc benchmark
        if result and result.get('event') == 'benchmark_done':
            self.dashboard.scada.finish()
            btn_start = self.dashboard.btn_start
            btn_start.setText("Khởi động")
            btn_start.setStyleSheet("background-color: #3AA867; color: white; border-radius: 6px; padding: 8px; font-weight: bold; font-size: 11px;")
            self.dashboard.lbl_timer.setText("KẾT THÚC TEST!")
            QMessageBox.information(
                self.win, "KẾT QUẢ TEST tối ưu",
                f"Benchmark đã kết thúc thành công!\nTỔNG HÀNG ĐÃ GIAO: {result['total']}"
            )

    def _check_hw_disconnections(self):
        """Watchdog liên lạc (core/comm_watchdog.py): gọi lại xe im lặng; xe mất kết
        nối > DISCONNECT_TIMEOUT_S thành VẬT CẢN TĨNH thay vì bị xoá khỏi phiên; xe
        treo nối lại được phân lại đường đi."""
        if self.watchdog is None:
            return
        hung_before = sum(1 for r in self.fleet.robots.values() if getattr(r, "hung", False))
        self.watchdog.tick()
        hung_after = sum(1 for r in self.fleet.robots.values() if getattr(r, "hung", False))
        if hung_after != hung_before:
            self.dashboard.map_view.update()

    def _refresh_status_tick(self):
        if not self.dashboard or self.dashboard._stopped:
            return
            
        if self.workspace_tabs.currentWidget() is self.dashboard.scada.flow_page:
            self.dashboard.scada.flow_page.refresh()
        if self.dashboard.tab_widget.currentWidget() in (
                self.dashboard.scada, self.dashboard.scada.kpi_page, self.dashboard.scada.alarm_page):
            self.dashboard.scada.refresh()
        self.dashboard.table_robots.setRowCount(0)
        
        STATE_MAP = {
            "IDLE": "Chờ lệnh", "TO_PICKUP": "Đi lấy hàng",
            "PICKING": "Đang bốc...", "TO_DELIVERY": "Đi giao hàng",
            "DROPPING": "Đang trả...", "MANUAL_MOVE": "Thủ công",
            "TO_CHARGE": "Đi sạc", "CHARGING": "Đang sạc"
        }
        
        total_delivered = 0
        busy_count = 0
        idle_count = 0
        connected_count = 0
        
        for name in sorted(self.fleet.robots.keys()):
            r = self.fleet.robots[name]
            st = STATE_MAP.get(r.state, r.state)
            
            if r.alive:
                connected_count += 1
                
            if r.state == "IDLE":
                idle_count += 1
            else:
                busy_count += 1
                
            if getattr(r, "hung", False):
                st = "TREO — vật cản (đang gọi lại)"
            elif not r.alive:
                st = "Đang kết nối..."
            elif not getattr(r, "comm_ok", True):
                st += " (mất liên lạc)"
            elif r.paused:
                st = "TẠM DỪNG"
            elif self.fleet.energy is not None and name in self.fleet.energy.dead:
                st = "HẾT PIN — đứng tại chỗ"
            elif r.needs_charge:
                st = "Chờ trong vùng đệm" if (r.x, r.y) in settings.WAITING_NODES else "Chờ trạm sạc trống"
            elif r.state == "TO_CHARGE" and r.target_node in settings.WAITING_NODES:
                st = "Đi vùng đệm"
            elif self.fleet.station_faults is not None and self.fleet.station_faults.is_waiting(r):
                st = "Chờ trạm trả phục hồi"
            elif r.wait_timer > 0:
                st += f" ({r.wait_timer})"
                
            total_delivered += r.delivered_count
            
            row_idx = self.dashboard.table_robots.rowCount()
            self.dashboard.table_robots.insertRow(row_idx)
            
            self.dashboard.table_robots.setItem(row_idx, 0, QTableWidgetItem(name))
            dot = "🟢 " if r.alive else "⚪ "
            self.dashboard.table_robots.setItem(row_idx, 1, QTableWidgetItem(f"{dot}{st}"))
            self.dashboard.table_robots.setItem(row_idx, 2, QTableWidgetItem(f"({r.x},{r.y})"))
            tgt = f"({r.target_node[0]},{r.target_node[1]})" if r.target_node else "--"
            self.dashboard.table_robots.setItem(row_idx, 3, QTableWidgetItem(tgt))
            self.dashboard.table_robots.setItem(row_idx, 4, QTableWidgetItem(str(r.delivered_count)))
            if self.mode != "real":
                battery = QTableWidgetItem(f"{r.battery_percent:.1f}%")
                if r.battery_percent <= settings.SIM_BATTERY_LOW_PERCENT:
                    from PyQt6.QtGui import QColor
                    battery.setForeground(QColor("#B42318"))
                    battery.setToolTip("Cảnh báo pin thấp")
                self.dashboard.table_robots.setItem(row_idx, 5, battery)
            
        self.dashboard.lbl_delivered_count.setText(str(total_delivered))
        self.dashboard.lbl_total_agv.setText(f"● Tổng AGV: {len(self.fleet.robots)}")
        self.dashboard.lbl_connected_agv.setText(f"● Đang kết nối: {connected_count}")
        self.dashboard.lbl_busy_agv.setText(f"● Bận: {busy_count}")
        self.dashboard.lbl_idle_agv.setText(f"● Rảnh: {idle_count}")
        
        # Cập nhật bảng Pickup Info (Giám sát trạm)
        self.dashboard.table_station.setRowCount(0)
        pickup_map = {}
        for name, r in self.fleet.robots.items():
            if r.current_job_pickup:
                pickup_map[r.current_job_pickup] = {
                    'robot': name,
                    'zone': f"Điểm trả {r.future_delivery_logical_id}" if r.future_delivery_logical_id else "?",
                    'delivery': str(r.target_node) if r.state in ["TO_DELIVERY", "DROPPING"] else "--"
                }
        for i, node in enumerate(settings.PICKUP_NODES):
            data = pickup_map.get(node)
            row_idx = self.dashboard.table_station.rowCount()
            self.dashboard.table_station.insertRow(row_idx)
            self.dashboard.table_station.setItem(row_idx, 0, QTableWidgetItem(f"Trạm {i+1}"))
            self.dashboard.table_station.setItem(row_idx, 1, QTableWidgetItem(str(node)))
            self.dashboard.table_station.setItem(row_idx, 2, QTableWidgetItem(data['zone'] if data else "Đợi hàng"))
            self.dashboard.table_station.setItem(row_idx, 3, QTableWidgetItem(data['delivery'] if data else "--"))
            self.dashboard.table_station.setItem(row_idx, 4, QTableWidgetItem(data['robot'] if data else "Trống"))
            
        # Cập nhật bảng RFID
        self._refresh_rfid_table()

    def _refresh_rfid_table(self):
        from PyQt6.QtWidgets import QTableWidgetItem
        self.dashboard.table_rfid.setRowCount(0)
        for uid, info in settings.RFID_DELIVERY_MAP.items():
            cell_id = info["cell"]
            coord = info["coord"]
            count = self.fleet.rfid_cell_count.get(cell_id, 0)
            last_robot = "--"
            for record in reversed(self.fleet.rfid_delivery_log):
                if record["cell"] == cell_id:
                    last_robot = record["robot"]
                    break
            status = "✅ ĐÃ GIAO" if count > 0 else "⏳ Chờ giao"
            
            row_idx = self.dashboard.table_rfid.rowCount()
            self.dashboard.table_rfid.insertRow(row_idx)
            self.dashboard.table_rfid.setItem(row_idx, 0, QTableWidgetItem(info["name"]))
            self.dashboard.table_rfid.setItem(row_idx, 1, QTableWidgetItem(f"({coord[0]},{coord[1]})"))
            self.dashboard.table_rfid.setItem(row_idx, 2, QTableWidgetItem(uid))
            self.dashboard.table_rfid.setItem(row_idx, 3, QTableWidgetItem(status))
            self.dashboard.table_rfid.setItem(row_idx, 4, QTableWidgetItem(str(count)))
            self.dashboard.table_rfid.setItem(row_idx, 5, QTableWidgetItem(last_robot))
            
        self.dashboard.lbl_rfid_total.setText(f"Tổng giao RFID: {self.fleet.rfid_total_delivered}")

    def _ui_pump(self):
        if not self.dashboard or self.dashboard._stopped:
            return
        if hasattr(self.gateway, "drain_events"):
            try:
                self.gateway.drain_events()
            except Exception:
                pass
        try:
            while True:
                msg = self.gateway.ui_q.get_nowait()
                self.dashboard.append_log(msg)
        except queue.Empty:
            pass

    def _rfid_flash_tick(self):
        if not self.dashboard or self.dashboard._stopped:
            return
        self.dashboard.map_view.rfid_flash_on = not self.dashboard.map_view.rfid_flash_on
        need_redraw = False
        expired = []
        for cell_id, info in self.dashboard.rfid_delivered_cells.items():
            if info["flash"]:
                need_redraw = True
                if cell_id in self.dashboard.rfid_flash_count:
                    self.dashboard.rfid_flash_count[cell_id] -= 1
                    if self.dashboard.rfid_flash_count[cell_id] <= 0:
                        expired.append(cell_id)
        for cell_id in expired:
            del self.dashboard.rfid_delivered_cells[cell_id]
            del self.dashboard.rfid_flash_count[cell_id]
        if need_redraw:
            self.dashboard.map_view.update()

    # Callbacks cho Hardware
    def _on_hw_pos_update(self, target, x, y, heading):
        if target not in self.fleet.robots:
            return
        if hasattr(self.dashboard, "_posack_names"):
            self.dashboard._posack_names.add(target)
            self.dashboard._maybe_finish_setmap()
        r = self.fleet.robots[target]
        r.x, r.y, r.heading = x, y, heading
        r.visual_heading = heading
        r.sync_sub_from_grid()
        r.step_backlog = 0
        r.step_cnt = 0
        r.alive = True
        r.last_seen = time.time()
        self.dashboard.map_view.update()

    def _on_hw_step(self, target, heading, count):
        if target not in self.fleet.robots:
            return
        r = self.fleet.robots[target]
        old_x, old_y = r.x, r.y
        old_cnt = r.step_cnt
        HW_SUB = 6

        # FIX #1 — Đổi hướng giữa ô: snap về ô hiện tại tránh cộng dồn sub-step cũ
        if heading != r.heading and r.step_cnt != 0:
            r.step_cnt = 0
            r.sync_sub_from_grid()
            old_cnt = 0

        r.heading = heading
        r.visual_heading = heading
        dx, dy = {'N': (0, 1), 'E': (1, 0), 'S': (0, -1), 'W': (-1, 0)}[heading]
        r.sx += dx * count * (r.SUB / HW_SUB)
        r.sy += dy * count * (r.SUB / HW_SUB)
        r.step_cnt += count
        moved = False
        off_map = False
        while r.step_cnt >= HW_SUB:
            r.step_cnt -= HW_SUB
            nx, ny = r.x + dx, r.y + dy
            # FIX #2 — Kẹp biên: phát hiện cờ đỏ desync
            if not (0 <= nx < settings.GRID_W and 0 <= ny < settings.GRID_H):
                off_map = True
                r.step_cnt = 0
                break
            r.x, r.y = nx, ny
            moved = True

        if (moved and r.step_cnt == 0) or off_map:
            r.sync_sub_from_grid()

        r.alive = True
        r.last_seen = time.time()

        # Log cấu trúc lệnh [HW_STEP] chuẩn xác từ software
        self.gateway._log(
            f"[HW_STEP] {target} h={heading} cnt={count} "
            f"step_cnt:{old_cnt}->{r.step_cnt} "
            f"pos:({old_x},{old_y})->({r.x},{r.y}) "
            f"{'MOVED!' if moved else ''}"
            f"{' [!!! CHAN BIEN - DESYNC]' if off_map else ''}"
        )
        self.dashboard.map_view.update()

    def _on_hw_turn(self, target, direction):
        if target in self.fleet.robots:
            r = self.fleet.robots[target]
            r.visual_heading = r.heading
            r.alive = True
            r.last_seen = time.time()
        self.dashboard.map_view.update()

    def _on_hw_rfid(self, target, uid):
        record = self.fleet.handle_rfid_scan(target, uid)
        if record:
            cell_id = record["cell"]
            coord = record["coord"]
            self.dashboard.rfid_delivered_cells[cell_id] = {"coord": coord, "flash": True}
            self.dashboard.rfid_flash_count[cell_id] = 4
            if record.get("is_delivery"):
                self.gateway._log(f">>> ĐÃ GIAO HÀNG! {target} tại {record['name']} {coord} (lần {record['count']})")
            else:
                self.gateway._log(f">>> ĐÃ QUÉT RFID: {target} -> {record['name']} {coord} [UID: {uid}]")
        self.dashboard.map_view.update()

    # Callbacks cho Virtual (Mô phỏng Ảo)
    def _on_virtual_pos_update(self, target, x, y, heading):
        if target in self.fleet.robots:
            r = self.fleet.robots[target]
            r.x, r.y, r.heading = x, y, heading
            r.visual_heading = heading
            r.sync_sub_from_grid()
            r.alive = True
            self.dashboard.map_view.update()

    def _on_virtual_step(self, target, heading, count):
        if target in self.fleet.robots:
            r = self.fleet.robots[target]
            previous = r.battery_percent
            r.battery_percent = max(0.0, round(previous - count * settings.SIM_BATTERY_USE_PER_CELL, 4))
            if r.battery_percent <= settings.SIM_BATTERY_LOW_PERCENT < previous:
                self.dashboard.append_log(f"[CẢNH BÁO] {target}: pin thấp ({r.battery_percent:.1f}%).")
            old_x, old_y = r.x, r.y
            dx, dy = {'N': (0, 1), 'E': (1, 0), 'S': (0, -1), 'W': (-1, 0)}[heading]
            r.x += dx * count
            r.y += dy * count
            r.heading = heading
            r.visual_heading = heading
            r.step_backlog += count
            r.alive = True
            self.gateway._log(
                f"[VIRTUAL_STEP] {target} h={heading} cnt={count} pos:({old_x},{old_y})->({r.x},{r.y}) MOVED!"
            )

    def _on_virtual_turn(self, target, direction):
        if target in self.fleet.robots:
            r = self.fleet.robots[target]
            r.visual_heading = r.heading
            self.dashboard.map_view.update()

    def _on_virtual_rfid(self, target, uid):
        record = self.fleet.handle_rfid_scan(target, uid)
        if record:
            cell_id = record["cell"]
            coord = record["coord"]
            self.dashboard.rfid_delivered_cells[cell_id] = {"coord": coord, "flash": True}
            self.dashboard.rfid_flash_count[cell_id] = 4
            if record.get("is_delivery"):
                self.gateway._log(f">>> ĐÃ GIAO HÀNG (ẢO)! {target} tại {record['name']} {coord} (lần {record['count']})")
            else:
                self.gateway._log(f">>> ĐÃ QUÉT RFID (ẢO): {target} -> {record['name']} {coord} [UID: {uid}]")
        self.dashboard.map_view.update()


def main():
    app = QApplication(sys.argv)
    settings.select_startup_map(get_mode())
    controller = AppController()
    app.aboutToQuit.connect(lambda: controller.dashboard.scada.finish())
    controller.win.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
