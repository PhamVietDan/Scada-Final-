# ============================================================
# PyQt6 HMI Dashboard | Giao diện điều khiển HMI thống nhất
# Bám sát thiết kế và bố cục mẫu (43% Trái : 57% Phải)
# ============================================================
import os
import sys
import time
import queue

from PyQt6.QtWidgets import (
    QWidget, QFrame, QLabel, QPushButton, QLineEdit, QTableWidget,
    QTableWidgetItem, QHeaderView, QTabWidget, QHBoxLayout, QVBoxLayout,
    QGridLayout, QGraphicsDropShadowEffect, QTextEdit, QSizePolicy, QSplitter,
    QFileDialog, QMessageBox, QSpinBox, QScrollArea
)
from PyQt6.QtGui import QPainter, QColor, QPen, QBrush, QFont, QPolygon, QPolygonF
from PyQt6.QtCore import Qt, QPoint, QPointF, QRect, QRectF, QTimer
import re
import random
from datetime import datetime

import config.settings as settings
from config.settings import (
    SUB, DEFAULT_ROBOT_COUNT
)

class AGVMapView(QWidget):
    """Widget vẽ bản đồ AGV thời gian thực, giữ nguyên phong cách vẽ bản cũ."""
    def __init__(self, parent, fleet, dashboard):
        super().__init__(parent)
        self.fleet = fleet
        self.dashboard = dashboard
        
        # Sẽ được tính toán động dựa trên kích thước widget thực tế
        self.cell = 38
        
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self.setMinimumSize(250, 250)

        # Cấu hình nhảy nhấp nháy cho RFID
        self.rfid_flash_on = True
        
        # Palette màu cho các robot
        self.COLOR_POOL = {
            "ESP01": QColor("green"),
            "ESP02": QColor("red"),
            "ESP03": QColor("orange"),
            "ESP04": QColor("purple"),
            "ESP05": QColor("cyan"),
            "ESP06": QColor("magenta"),
            "ESP07": QColor("brown"),
            "ESP08": QColor("darkgreen")
        }

    @property
    def cols(self):
        return settings.GRID_W

    @property
    def rows(self):
        return settings.GRID_H

    def get_robot_color(self, name):
        if name in self.COLOR_POOL:
            return self.COLOR_POOL[name]
        try:
            num = int(name.replace("ESP", ""))
            fmt1 = f"ESP{num}"
            fmt2 = f"ESP{num:02d}"
            if fmt1 in self.COLOR_POOL: return self.COLOR_POOL[fmt1]
            if fmt2 in self.COLOR_POOL: return self.COLOR_POOL[fmt2]
        except ValueError:
            pass
        colors = ["#2563EB", "#DC2626", "#D97706", "#7C3AED", "#059669", "#DB2777", "#4F46E5", "#0891B2"]
        try:
            idx = (int(name.replace("ESP", "")) - 1) % len(colors)
            return QColor(colors[idx])
        except ValueError:
            return QColor("#1D86FE")

    def resizeEvent(self, event):
        # Yêu cầu vẽ lại khi kích thước thay đổi
        self.update()
        super().resizeEvent(event)

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        
        # Vẽ nền trắng tinh khôi cho bản đồ
        painter.fillRect(self.rect(), QColor("white"))
        
        # Tính toán động tỉ lệ và vị trí căn giữa bản đồ
        from ui.map_symbols import draw_charger, draw_fault, draw_forbidden, draw_waiting, grid_geometry
        self.cell, off_x, off_y = grid_geometry(self.width(), self.height(), self.cols, self.rows, 0.06, 15)
        grid_w = (self.cols - 1) * self.cell
        grid_h = (self.rows - 1) * self.cell
        for x, y in settings.FORBIDDEN_NODES:
            draw_forbidden(painter, off_x + x * self.cell, off_y + (self.rows - 1 - y) * self.cell, self.cell)
        painter.setPen(QPen(QColor("#DC2626"), 5))
        for source, target in self.fleet.traffic_mgr.closed_edges:
            painter.drawLine(QPointF(off_x + source[0] * self.cell, off_y + (self.rows - 1 - source[1]) * self.cell),
                             QPointF(off_x + target[0] * self.cell, off_y + (self.rows - 1 - target[1]) * self.cell))
        if self.dashboard.mode != "real":
            painter.save()
            painter.setPen(QColor("#116044"))
            painter.setBrush(QColor("#D9F5DD"))
            for x, y in settings.charging_stations():
                px = off_x + x * self.cell
                py = off_y + (self.rows - 1 - y) * self.cell
                if settings.CHARGING_NODES:
                    continue            # trạm sạc riêng: vẽ sau đường đi, xem bước 4
                dock = QRect(px - 12, py + 4 if y == 0 else py - 20, 24, 16)
                painter.drawRoundedRect(dock, 3, 3)
                painter.drawText(dock, Qt.AlignmentFlag.AlignCenter, "⚡")
            painter.restore()
        
        # Tính bán kính & size động dựa trên cell
        rr = max(4, int(self.cell * 0.13))
        size = max(8, int(self.cell * 0.28))
        cargo_sz = max(5, int(self.cell * 0.18))
        
        font_size_arrow = max(7, int(self.cell * 0.22))
        font_size_normal = max(6, int(self.cell * 0.17))
        font_size_bold = max(6, int(self.cell * 0.18))
        font_size_robot = max(6, int(self.cell * 0.2))
        
        # 1. Vẽ các đường kẻ lưới di chuyển (Grid lines & Edges)
        pen_grid = QPen(QColor("#E0E0E0"), 2, Qt.PenStyle.SolidLine)
        painter.setPen(pen_grid)

        if settings.custom_map_loaded and settings.DIRECTED_EDGES is not None:
            # Vẽ các đường nối của bản đồ custom bằng nét xám liền chuẩn
            for edge in settings.DIRECTED_EDGES:
                fx, fy = edge["from"]
                tx, ty = edge["to"]
                px1 = off_x + fx * self.cell
                py1 = off_y + (self.rows - 1 - fy) * self.cell
                px2 = off_x + tx * self.cell
                py2 = off_y + (self.rows - 1 - ty) * self.cell
                painter.drawLine(int(px1), int(py1), int(px2), int(py2))
        else:
            # Vẽ cột dọc
            for x in range(self.cols):
                if x not in settings.SKIP_COLS:
                    cx = off_x + x * self.cell
                    painter.drawLine(cx, off_y, cx, off_y + grid_h)
                    
            # Vẽ hàng ngang
            for y in range(self.rows):
                if y not in settings.SKIP_ROWS:
                    cy = off_y + (self.rows - 1 - y) * self.cell
                    painter.drawLine(off_x, cy, off_x + grid_w, cy)

        # 2. Vẽ hướng mũi tên di chuyển ở viền lưới (Outer Border Arrows)
        painter.setPen(QPen(QColor("gray")))
        font_arrow = QFont("Segoe UI", font_size_arrow, QFont.Weight.Bold)
        painter.setFont(font_arrow)

        cols_up, cols_down = set(), set()
        rows_left, rows_right = set(), set()

        if settings.custom_map_loaded and settings.DIRECTED_EDGES is not None:
            for edge in settings.DIRECTED_EDGES:
                fx, fy = edge["from"]
                tx, ty = edge["to"]
                if fx == tx:
                    if ty > fy: cols_up.add(fx)
                    elif ty < fy: cols_down.add(fx)
                elif fy == ty:
                    if tx > fx: rows_right.add(fy)
                    elif tx < fx: rows_left.add(fy)
        else:
            cols_up = getattr(self.fleet.traffic_mgr, 'COLS_UP', set())
            cols_down = getattr(self.fleet.traffic_mgr, 'COLS_DOWN', set())
            rows_left = getattr(self.fleet.traffic_mgr, 'ROWS_LEFT', set())
            rows_right = getattr(self.fleet.traffic_mgr, 'ROWS_RIGHT', set())

        for x in range(self.cols):
            if x not in settings.SKIP_COLS:
                cx = off_x + x * self.cell
                if x in cols_down:
                    painter.drawText(QRect(cx - 10, off_y - font_size_arrow - 4, 20, 20), Qt.AlignmentFlag.AlignCenter, "↓")
                elif x in cols_up:
                    painter.drawText(QRect(cx - 10, off_y + grid_h + 2, 20, 20), Qt.AlignmentFlag.AlignCenter, "↑")
                    
        for y in range(self.rows):
            if y not in settings.SKIP_ROWS:
                cy = off_y + (self.rows - 1 - y) * self.cell
                if y in rows_left:
                    painter.drawText(QRect(off_x + grid_w + 2, cy - 10, 20, 20), Qt.AlignmentFlag.AlignCenter, "←")
                elif y in rows_right:
                    painter.drawText(QRect(off_x - 20, cy - 10, 20, 20), Qt.AlignmentFlag.AlignCenter, "→")

        # 3. Vẽ ô giao hàng (Delivery nodes)
        rfid_flash_coords = set()
        rfid_delivered_coords = set()
        for cell_id, info in self.dashboard.rfid_delivered_cells.items():
            if info["flash"]:
                rfid_flash_coords.add(info["coord"])
            else:
                rfid_delivered_coords.add(info["coord"])
                
        coord_to_cell = {info["coord"]: info["cell"] for uid, info in settings.RFID_DELIVERY_MAP.items()}
        
        for l_id, coords in settings.CONFIG_DELIVERY_LOCATIONS.items():
            for (dx_c, dy_c) in coords:
                cx = off_x + dx_c * self.cell
                cy = off_y + (self.rows - 1 - dy_c) * self.cell
                cell_num = coord_to_cell.get((dx_c, dy_c), l_id)
                
                # Check flash status
                if (dx_c, dy_c) in rfid_flash_coords:
                    if self.rfid_flash_on:
                        bg_color = QColor("#FF1744")
                        border_color = QColor("#D50000")
                        txt_color = QColor("white")
                    else:
                        bg_color = QColor("white")
                        border_color = QColor("#FF1744")
                        txt_color = QColor("#FF1744")
                    
                    painter.setPen(QPen(border_color, 2))
                    painter.setBrush(QBrush(bg_color))
                    painter.drawRect(cx - cargo_sz, cy - cargo_sz, cargo_sz * 2, cargo_sz * 2)
                    
                    painter.setPen(QPen(txt_color))
                    painter.setFont(QFont("Segoe UI", font_size_bold, QFont.Weight.Bold))
                    painter.drawText(QRect(cx - cargo_sz, cy - cargo_sz, cargo_sz * 2, cargo_sz * 2), Qt.AlignmentFlag.AlignCenter, str(cell_num))
                    
                elif (dx_c, dy_c) in rfid_delivered_coords:
                    painter.setPen(QPen(QColor("#D50000"), 2))
                    painter.setBrush(QBrush(QColor("#FF1744")))
                    painter.drawRect(cx - cargo_sz, cy - cargo_sz, cargo_sz * 2, cargo_sz * 2)
                    
                    painter.setPen(QPen(QColor("white")))
                    painter.setFont(QFont("Segoe UI", font_size_bold, QFont.Weight.Bold))
                    painter.drawText(QRect(cx - cargo_sz, cy - cargo_sz, cargo_sz * 2, cargo_sz * 2), Qt.AlignmentFlag.AlignCenter, "✓")
                else:
                    # Trạng thái tĩnh bình thường
                    painter.setPen(QPen(QColor("green"), 1))
                    painter.setBrush(QBrush(QColor("#AAF4B7")))
                    # Vẽ hộp tĩnh nhỏ hơn tí
                    hs = max(4, int(cargo_sz * 0.8))
                    painter.drawRect(cx - hs, cy - hs, hs * 2, hs * 2)
                    
                    painter.setPen(QPen(QColor("black")))
                    painter.setFont(QFont("Segoe UI", font_size_normal))
                    painter.drawText(QRect(cx - hs, cy - hs, hs * 2, hs * 2), Qt.AlignmentFlag.AlignCenter, str(cell_num))

        # 4. Vẽ các nút giao và trạm nhận hàng
        for x in range(self.cols):
            for y in range(self.rows):
                cx = off_x + x * self.cell
                cy = off_y + (self.rows - 1 - y) * self.cell
                
                if (x, y) in settings.CHARGING_NODES:
                    draw_charger(painter, cx, cy, max(8, int(self.cell * 0.3)))
                elif (x, y) in settings.WAITING_NODES:
                    draw_waiting(painter, cx, cy, max(8, int(self.cell * 0.3)))
                elif (x, y) in settings.BLUE_NODES:
                    # Trạm nhận hàng o-val màu xanh dương
                    painter.setPen(QPen(QColor("blue"), 1))
                    painter.setBrush(QBrush(QColor("#4287f5")))
                    painter.drawEllipse(cx - rr, cy - rr, rr * 2, rr * 2)
                    
                    try:
                        idx = settings.PICKUP_NODES.index((x, y)) + 1
                        painter.setPen(QPen(QColor("white")))
                        painter.setFont(QFont("Segoe UI", font_size_bold, QFont.Weight.Bold))
                        painter.drawText(QRect(cx - rr, cy - rr, rr * 2, rr * 2), Qt.AlignmentFlag.AlignCenter, str(idx))
                    except:
                        pass
                elif (x, y) not in settings.DELIVERY_NODES and (x, y) not in settings.REMOVE_NODES:
                    # Nút giao thông bình thường (chấm đen tròn nét)
                    painter.setPen(Qt.PenStyle.NoPen)
                    painter.setBrush(QBrush(QColor("black")))
                    bp = max(2, int(self.cell * 0.06))
                    painter.drawEllipse(cx - bp, cy - bp, bp * 2, bp * 2)

        if self.fleet.station_faults is not None:
            for x, y in self.fleet.station_faults.down:
                draw_fault(painter, off_x + x * self.cell, off_y + (self.rows - 1 - y) * self.cell,
                           max(8, int(self.cell * 0.3)))

        # 5. Vẽ robot (AGV)
        for name, r in self.fleet.robots.items():
            rx = max(0.0, min(float(self.cols - 1), float(r.sx) / r.SUB))
            ry = max(0.0, min(float(self.rows - 1), float(r.sy) / r.SUB))
            cx = float(off_x) + rx * float(self.cell)
            cy = float(off_y) + (float(self.rows - 1) - ry) * float(self.cell)
            
            outline_w = 0
            outline_color = QColor("black")
            
            # Opacity cho trạng thái online/offline/pause
            opacity = 1.0
            if not r.alive:
                opacity = 0.4
            elif r.paused:
                opacity = 0.6
                
            if r.state in ["PICKING", "DROPPING"]:
                outline_color = QColor("#41CEC4")
                outline_w = 2
            elif r.state == "CHARGING":
                outline_color = QColor("#22C55E")
                outline_w = 4
            elif r.paused:
                outline_color = QColor("black")
                outline_w = 2
                
            # Tạo cọ vẽ
            robot_color = self.get_robot_color(name)
            brush_color = QColor(robot_color)
            brush_color.setAlphaF(opacity)
            
            painter.setPen(QPen(outline_color, outline_w) if outline_w > 0 else Qt.PenStyle.NoPen)
            painter.setBrush(QBrush(brush_color))
            # Vẽ thân xe hình chữ nhật bằng QRectF cho toạ độ thực siêu mượt
            painter.drawRect(QRectF(cx - size, cy - size, size * 2, size * 2))
            
            # Nếu robot đang mang hàng, vẽ thùng hàng cam đè ở giữa
            if r.state in ["TO_DELIVERY", "DROPPING"]:
                painter.setPen(QPen(QColor("black"), 1))
                painter.setBrush(QBrush(QColor("#E1720A")))
                painter.drawRect(QRectF(cx - cargo_sz, cy - cargo_sz, cargo_sz * 2, cargo_sz * 2))
                
            # Số hiệu robot ở giữa (như 01, 02)
            short_name = name.replace("ESP", "")
            painter.setPen(QPen(QColor("white")))
            painter.setFont(QFont("Segoe UI", font_size_robot, QFont.Weight.Bold))
            painter.drawText(QRectF(cx - size, cy - size, size * 2, size * 2), Qt.AlignmentFlag.AlignCenter, short_name)
            
            # Vẽ đa giác mũi tên hướng chuyển động ở ngoài
            painter.setPen(QPen(QColor("blue"), 1))
            painter.setBrush(QBrush(QColor("blue")))
            
            offset_arrow = max(4.0, float(self.cell) * 0.13)
            arrow_w = max(3.0, float(self.cell) * 0.08)
            
            if r.heading == 'N':
                arrow_poly = QPolygonF([
                    QPointF(cx, cy - size - offset_arrow),
                    QPointF(cx - arrow_w, cy - size),
                    QPointF(cx + arrow_w, cy - size)
                ])
            elif r.heading == 'E':
                arrow_poly = QPolygonF([
                    QPointF(cx + size + offset_arrow, cy),
                    QPointF(cx + size, cy - arrow_w),
                    QPointF(cx + size, cy + arrow_w)
                ])
            elif r.heading == 'S':
                arrow_poly = QPolygonF([
                    QPointF(cx, cy + size + offset_arrow),
                    QPointF(cx - arrow_w, cy + size),
                    QPointF(cx + arrow_w, cy + size)
                ])
            elif r.heading == 'W':
                arrow_poly = QPolygonF([
                    QPointF(cx - size - offset_arrow, cy),
                    QPointF(cx - size, cy - arrow_w),
                    QPointF(cx - size, cy + arrow_w)
                ])
            else:
                arrow_poly = QPolygonF()
            painter.drawPolygon(arrow_poly)

            if self.dashboard.mode != "real":
                width = size * 2
                height = max(4, size // 3)
                gap = offset_arrow + 2
                top = cy - size - gap - height
                if top < 1:
                    top = cy + size + gap
                bar = QRectF(cx - size, top, width, height)
                painter.fillRect(bar, QColor("#334155"))
                track = bar.adjusted(1, 1, -1, -1)
                painter.fillRect(track, QColor("#E2E8F0"))
                level = min(100.0, max(0.0, r.battery_percent))
                track.setWidth(track.width() * level / 100)
                color = "#DC2626" if level <= settings.SIM_BATTERY_LOW_PERCENT else "#15803D"
                painter.fillRect(track, QColor(color))


class ModernDashboard(QWidget):
    """Lớp giao diện PyQt6 chính cho HMI thống nhất (Ảo & Thực)."""
    def __init__(self, fleet, gateway, mode="simulation"):
        super().__init__()
        self.fleet = fleet
        self.gateway = gateway
        self.mode = mode
        self._stopped = False
        self.request_mode_switch = None
        self.rfid_delivered_cells = {}
        self.rfid_flash_on = True
        self.rfid_flash_count = {}
        self.log_list = []
        self._serial_buffer = []
        self.is_emergency_stopped = False
        
        # State quản lý SET MAP & POSACK Pruning (chuẩn như bản software gốc)
        self._posack_names = set()
        self._map_reset_done = True
        self._map_set_done = False
        self._setmap_running = False
        self._setmap_attempt = 0
        self._setmap_timer = None
        self.SETMAP_ATTEMPTS = 3
        self.SETMAP_BOOT_DELAY_MS = 2500
        
        self.init_ui()

    def init_ui(self):
        self.setAttribute(Qt.WidgetAttribute.WA_StyledBackground, True)
        self.setWindowTitle("TRUNG TÂM ĐIỀU PHỐI KHO HÀNG THÔNG MINH | UET NCKH2026")
        self.resize(1366, 768)
        self.showMaximized()
        
        # Áp dụng màu nền cửa sổ
        self.setStyleSheet("""
            QWidget {
                background-color: #EBF1F6;
                font-family: "Segoe UI";
                color: #1A1A1A;
            }
            QFrame#card {
                background-color: #FFFFFF;
                border: 1px solid #E4E4E7;
                border-radius: 16px;
            }
            QLabel {
                background-color: transparent;
            }
        """)

        # Bố cục chính chia làm 2 cột: Cột Trái (43%) và Cột Phải (57%)
        main_layout = QHBoxLayout(self)
        main_layout.setContentsMargins(15, 15, 15, 15)
        main_layout.setSpacing(15)
        
        # Thiết lập widget Cột Trái
        left_widget = QWidget(self)
        left_widget.setStyleSheet("background-color: transparent;")
        left_layout = QVBoxLayout(left_widget)
        left_layout.setContentsMargins(0, 0, 0, 0)
        left_layout.setSpacing(15)
        
        # Tạo QSplitter đứng chia đôi Cột Trái thành: Phần Bản đồ (trên) và Bảng Giám sát (dưới)
        self.left_splitter = QSplitter(Qt.Orientation.Vertical, self)
        self.left_splitter.setHandleWidth(6)
        self.left_splitter.setStyleSheet("""
            QSplitter::handle {
                background-color: #E4E4E7;
                border-radius: 3px;
            }
            QSplitter::handle:hover {
                background-color: #0A4B8F;
            }
        """)

        # 1. Thẻ chứa Bản đồ lưới (Card Map)
        card_map = QFrame(self)
        card_map.setObjectName("card")
        card_map_layout = QVBoxLayout(card_map)
        card_map_layout.setContentsMargins(10, 10, 10, 10)
        card_map_layout.setAlignment(Qt.AlignmentFlag.AlignCenter)
        
        # Nhãn tiêu đề map phụ
        lbl_map_title = QLabel("BẢN ĐỒ", self)
        lbl_map_title.setFont(QFont("Segoe UI", 10, QFont.Weight.Bold))
        lbl_map_title.setStyleSheet("color: #0A4B8F;")
        card_map_layout.addWidget(lbl_map_title, 0, Qt.AlignmentFlag.AlignLeft)
        
        # Vẽ Map
        self.map_view = AGVMapView(card_map, self.fleet, self)
        card_map_layout.addWidget(self.map_view, 1)
        
        self.left_splitter.addWidget(card_map)
        
        # 2. Container chứa Bảng Giám sát Trạm (Tổng quan)
        self.station_container = QFrame(self)
        self.station_container.setStyleSheet(".QFrame { background-color: #FFFFFF; border: 1px solid #E4E4E7; border-radius: 12px; }")
        station_container_layout = QVBoxLayout(self.station_container)
        station_container_layout.setContentsMargins(10, 10, 10, 10)
        station_container_layout.setSpacing(8)
        
        lbl_station_title = QLabel("GIÁM SÁT TRẠM (TỔNG QUAN)", self.station_container)
        lbl_station_title.setFont(QFont("Segoe UI", 9, QFont.Weight.Bold))
        lbl_station_title.setStyleSheet("color: #666666;")
        station_container_layout.addWidget(lbl_station_title)
        
        self.table_station = QTableWidget(self.station_container)
        self.table_station.setColumnCount(5)
        self.table_station.setHorizontalHeaderLabels(["ID Trạm", "Tọa độ", "Đơn hàng", "Tọa độ trả", "Robot"])
        self.table_station.verticalHeader().setVisible(False)
        self.table_station.setStyleSheet("""
            QTableWidget {
                background-color: #FFFFFF;
                border: none;
                gridline-color: #F1F1F1;
            }
            QHeaderView::section {
                background-color: #F8F9FA;
                padding: 6px;
                border: none;
                border-bottom: 1px solid #E4E4E7;
                font-weight: bold;
                color: #555555;
            }
        """)
        self.table_station.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.table_station.setFont(QFont("Segoe UI", 9))
        self.table_station.setMinimumHeight(150)
        station_container_layout.addWidget(self.table_station)
        
        self.left_splitter.addWidget(self.station_container)
        
        # Thiết lập kích cỡ chia tách ban đầu
        self.left_splitter.setSizes([460, 220])
        
        left_layout.addWidget(self.left_splitter)

        # Thiết lập widget Cột Phải
        right_widget = QWidget(self)
        right_widget.setStyleSheet("background-color: transparent;")
        right_layout = QVBoxLayout(right_widget)
        right_layout.setContentsMargins(0, 0, 0, 0)
        right_layout.setSpacing(15)
        
        # ============================================================
        # 1. THANH TOP BAR
        # ============================================================
        top_bar = QWidget(self)
        top_bar_layout = QHBoxLayout(top_bar)
        top_bar_layout.setContentsMargins(0, 0, 0, 0)
        
        # Nút chuyển chế độ dạng Switch/Toggle
        self.mode_toggle_frame = QFrame(self)
        self.mode_toggle_frame.setStyleSheet("""
            QFrame {
                background-color: #FFFFFF;
                border: 1px solid #E4E4E7;
                border-radius: 18px;
            }
        """)
        self.mode_toggle_frame.setFixedSize(140, 36)
        toggle_layout = QHBoxLayout(self.mode_toggle_frame)
        toggle_layout.setContentsMargins(2, 2, 2, 2)
        toggle_layout.setSpacing(0)
        
        self.btn_virtual = QPushButton("Ảo", self.mode_toggle_frame)
        self.btn_virtual.setCheckable(True)
        self.btn_virtual.setFixedSize(68, 32)
        self.btn_real = QPushButton("Thực", self.mode_toggle_frame)
        self.btn_real.setCheckable(True)
        self.btn_real.setFixedSize(68, 32)
        
        toggle_layout.addWidget(self.btn_virtual)
        toggle_layout.addWidget(self.btn_real)
        
        self.btn_virtual.clicked.connect(self._on_switch_virtual)
        self.btn_real.clicked.connect(self._on_switch_real)
        
        top_bar_layout.addWidget(self.mode_toggle_frame, 0, Qt.AlignmentFlag.AlignLeft)
        
        # Nhãn thời gian bên phải
        top_right = QWidget(self)
        top_right_layout = QHBoxLayout(top_right)
        top_right_layout.setContentsMargins(0, 0, 0, 0)
        top_right_layout.setSpacing(15)
        
        # Clock
        self.lbl_timer = QLabel("Thời gian: 00:00:00", self)
        self.lbl_timer.setFont(QFont("Segoe UI", 11, QFont.Weight.Bold))
        self.lbl_timer.setStyleSheet("color: #1A1A1A;")
        
        top_right_layout.addWidget(self.lbl_timer)
        top_bar_layout.addWidget(top_right, 0, Qt.AlignmentFlag.AlignRight)
        right_layout.addWidget(top_bar)

        # ============================================================
        # 2. KHUNG TAB ĐIỀU KHIỂN THÔNG MINH
        # ============================================================
        self.tab_widget = QTabWidget(self)
        self.tab_widget.setStyleSheet("""
            QTabWidget::pane {
                border: 1px solid #E4E4E7;
                background-color: #FFFFFF;
                border-radius: 16px;
                border-top-left-radius: 0px;
                top: -1px;
            }
            QTabBar::tab {
                background-color: #E4E4E7;
                border: 1px solid #D4D4D8;
                border-bottom: none;
                border-top-left-radius: 10px;
                border-top-right-radius: 10px;
                padding: 10px 24px;
                font-weight: bold;
                color: #52525B;
                margin-right: 4px;
            }
            QTabBar::tab:selected {
                background-color: #0A4B8F;
                color: #FFFFFF;
                border-color: #0A4B8F;
            }
        """)
        
        # --- TAB TỔNG QUAN ---
        self.tab_overview = QWidget()
        tab_overview_layout = QHBoxLayout(self.tab_overview)
        tab_overview_layout.setContentsMargins(15, 15, 15, 15)
        tab_overview_layout.setSpacing(15)
        
        # Tab Tổng quan - Cột Trái: Cấu hình nhanh
        overview_left = QWidget(self.tab_overview)
        overview_left_layout = QVBoxLayout(overview_left)
        overview_left_layout.setContentsMargins(0, 0, 0, 0)
        overview_left_layout.setSpacing(10)
        
        # Thẻ Hàng đã giao
        self.card_delivered = QFrame(self.tab_overview)
        self.card_delivered.setStyleSheet(".QFrame { background-color: #F8F9FA; border: 1px solid #E4E4E7; border-radius: 12px; }")
        delivered_layout = QHBoxLayout(self.card_delivered)
        delivered_info = QVBoxLayout()
        lbl_del_title = QLabel("HÀNG ĐÃ GIAO", self.card_delivered)
        lbl_del_title.setFont(QFont("Segoe UI", 9, QFont.Weight.Bold))
        lbl_del_title.setStyleSheet("color: #666666;")
        self.lbl_delivered_count = QLabel("0", self.card_delivered)
        self.lbl_delivered_count.setFont(QFont("Segoe UI", 36, QFont.Weight.Bold))
        self.lbl_delivered_count.setStyleSheet("color: #1A1A1A;")
        delivered_info.addWidget(lbl_del_title)
        delivered_info.addWidget(self.lbl_delivered_count)
        
        delivered_layout.addLayout(delivered_info, 1)
        overview_left_layout.addWidget(self.card_delivered)
        
        # Thẻ UART Gateway / Station Connection
        self.card_uart = QFrame(self.tab_overview)
        self.card_uart.setStyleSheet(".QFrame { background-color: #F8F9FA; border: 1px solid #E4E4E7; border-radius: 12px; }")
        self.uart_layout = QVBoxLayout(self.card_uart)
        self.uart_layout.setContentsMargins(10, 10, 10, 10)
        self.uart_layout.setSpacing(6)
        
        self.lbl_uart_title = QLabel("Cổng kết nối Gateway", self.card_uart)
        self.lbl_uart_title.setFont(QFont("Segoe UI", 9, QFont.Weight.Bold))
        self.lbl_uart_title.setStyleSheet("color: #666666;")
        self.uart_layout.addWidget(self.lbl_uart_title)
        
        # Container cho các trạm phần cứng (Real Mode)
        self.frame_hw_stations = QWidget(self.card_uart)
        self.hw_stations_layout = QVBoxLayout(self.frame_hw_stations)
        self.hw_stations_layout.setContentsMargins(0, 0, 0, 0)
        self.hw_stations_layout.setSpacing(4)
        
        self.station_entries = []
        self.station_buttons = []
        from config.settings import GATEWAY_STATIONS
        for i, st in enumerate(GATEWAY_STATIONS):
            s_row = QHBoxLayout()
            rb_span = f"{st['robots'][0]}-{st['robots'][-1]}" if st.get('robots') else "?"
            lbl_st = QLabel(f"{st['name']} ({rb_span})", self.frame_hw_stations)
            lbl_st.setFont(QFont("Segoe UI", 8, QFont.Weight.Bold))
            lbl_st.setStyleSheet("color: #333333;")
            
            txt_port = QLineEdit(self.frame_hw_stations)
            txt_port.setText(st.get("port", f"COM{8+i}"))
            txt_port.setPlaceholderText("Cổng COM")
            txt_port.setStyleSheet("""
                QLineEdit {
                    background-color: #FFFFFF;
                    border: 1px solid #D4D4D8;
                    border-radius: 6px;
                    padding: 4px;
                    font-size: 11px;
                }
            """)
            
            btn_st = QPushButton("Kết nối", self.frame_hw_stations)
            btn_st.setStyleSheet("""
                QPushButton {
                    background-color: #3AA867;
                    color: white;
                    border-radius: 6px;
                    padding: 4px 10px;
                    font-weight: bold;
                    font-size: 10px;
                }
            """)
            btn_st.clicked.connect(lambda _, idx=i: self._toggle_station(idx))
            
            s_row.addWidget(lbl_st, 3)
            s_row.addWidget(txt_port, 2)
            s_row.addWidget(btn_st, 2)
            self.hw_stations_layout.addLayout(s_row)
            
            self.station_entries.append(txt_port)
            self.station_buttons.append(btn_st)
            
        self.uart_layout.addWidget(self.frame_hw_stations)
        
        # Container cho kết nối ảo (Simulation Mode)
        self.frame_sim_conn = QWidget(self.card_uart)
        sim_conn_layout = QHBoxLayout(self.frame_sim_conn)
        sim_conn_layout.setContentsMargins(0, 0, 0, 0)
        
        self.lbl_sim_desc = QLabel("Virtual Gateway (Mô phỏng)", self.frame_sim_conn)
        self.lbl_sim_desc.setFont(QFont("Segoe UI", 9))
        self.lbl_sim_desc.setStyleSheet("color: #555;")
        
        self.btn_virtual_conn = QPushButton("Kết nối ảo", self.frame_sim_conn)
        self.btn_virtual_conn.setStyleSheet("""
            QPushButton {
                background-color: #2563EB;
                color: white;
                border-radius: 6px;
                padding: 5px 12px;
                font-weight: bold;
                font-size: 11px;
            }
        """)
        self.btn_virtual_conn.clicked.connect(self.toggle_connection)
        sim_conn_layout.addWidget(self.lbl_sim_desc, 2)
        sim_conn_layout.addWidget(self.btn_virtual_conn, 1)
        self.uart_layout.addWidget(self.frame_sim_conn)
        
        # Hàng nút chức năng bản đồ: Set Map, Reset Map, Gọi về
        uart_btns_row = QHBoxLayout()
        self.btn_set_map = QPushButton("Set Map", self.card_uart)
        self.btn_reset_map = QPushButton("Reset Map", self.card_uart)
        self.btn_call_home = QPushButton("GỌI VỀ", self.card_uart)
        for btn in [self.btn_set_map, self.btn_reset_map]:
            btn.setStyleSheet("""
                QPushButton {
                    background-color: #E4E4E7;
                    border: 1px solid #D4D4D8;
                    border-radius: 6px;
                    padding: 5px;
                    font-size: 11px;
                    font-weight: bold;
                }
            """)
        self.btn_call_home.setStyleSheet("""
            QPushButton {
                background-color: #9C27B0;
                color: white;
                border-radius: 6px;
                padding: 5px;
                font-size: 11px;
                font-weight: bold;
            }
        """)
        self.btn_set_map.clicked.connect(self.setup_robots_ui)
        self.btn_reset_map.clicked.connect(self.reset_map_ui)
        self.btn_call_home.clicked.connect(self._call_esp_home)
        uart_btns_row.addWidget(self.btn_set_map)
        uart_btns_row.addWidget(self.btn_reset_map)
        uart_btns_row.addWidget(self.btn_call_home)
        self.uart_layout.addLayout(uart_btns_row)
        
        # Hàng cấu hình số lượng robot
        robot_count_row = QHBoxLayout()
        self.lbl_count_title = QLabel("Số lượng Robot:", self.card_uart)
        self.lbl_count_title.setFont(QFont("Segoe UI", 9, QFont.Weight.Bold))
        self.lbl_count_title.setStyleSheet("color: #444;")
        
        self.spin_count = QSpinBox(self.card_uart)
        self.spin_count.setRange(1, 72)
        self.spin_count.setValue(DEFAULT_ROBOT_COUNT)
        self.spin_count.setStyleSheet("""
            QSpinBox {
                background-color: #FFFFFF;
                border: 1px solid #D4D4D8;
                border-radius: 6px;
                padding: 4px;
                font-size: 11px;
                font-weight: bold;
            }
        """)
        
        self.btn_apply_count = QPushButton("Áp dụng", self.card_uart)
        self.btn_apply_count.setStyleSheet("""
            QPushButton {
                background-color: #0A4B8F;
                color: white;
                border-radius: 6px;
                padding: 5px 10px;
                font-weight: bold;
                font-size: 11px;
            }
        """)
        self.btn_apply_count.clicked.connect(self._on_apply_robot_count)
        
        robot_count_row.addWidget(self.lbl_count_title, 2)
        robot_count_row.addWidget(self.spin_count, 1)
        robot_count_row.addWidget(self.btn_apply_count, 1)
        self.uart_layout.addLayout(robot_count_row)
        
        overview_left_layout.addWidget(self.card_uart)
        
        # Thẻ Hoạt động Hệ thống
        self.card_actions = QFrame(self.tab_overview)
        self.card_actions.setStyleSheet(".QFrame { background-color: #F8F9FA; border: 1px solid #E4E4E7; border-radius: 12px; }")
        actions_layout = QVBoxLayout(self.card_actions)
        actions_layout.setContentsMargins(10, 10, 10, 10)
        
        lbl_act_title = QLabel("Hoạt động Hệ thống", self.card_actions)
        lbl_act_title.setFont(QFont("Segoe UI", 9, QFont.Weight.Bold))
        lbl_act_title.setStyleSheet("color: #666666;")
        
        act_row1 = QHBoxLayout()
        self.btn_start = QPushButton("Khởi động", self.card_actions)
        self.btn_start.setStyleSheet("""
            QPushButton {
                background-color: #3AA867;
                color: white;
                border-radius: 6px;
                padding: 8px;
                font-weight: bold;
                font-size: 11px;
            }
        """)
        self.btn_start.clicked.connect(self.toggle_system_start)
        
        self.btn_test = QPushButton("Chạy Test", self.card_actions)
        self.btn_test.setStyleSheet("""
            QPushButton {
                background-color: #E59232;
                color: white;
                border-radius: 6px;
                padding: 8px;
                font-weight: bold;
                font-size: 11px;
            }
        """)
        self.btn_test.clicked.connect(self.start_benchmark)
        
        act_row1.addWidget(self.btn_start)
        act_row1.addWidget(self.btn_test)
        
        self.btn_stop = QPushButton("Dừng Khẩn Cấp", self.card_actions)
        self.btn_stop.setStyleSheet("""
            QPushButton {
                background-color: #D34545;
                color: white;
                border-radius: 6px;
                padding: 10px;
                font-weight: bold;
                font-size: 12px;
            }
        """)
        self.btn_stop.clicked.connect(self.emergency_stop)
        
        self.btn_map_editor = QPushButton(" Thiết kế bản đồ", self.card_actions)
        self.btn_map_editor.setStyleSheet("""
            QPushButton {
                background-color: #0A4B8F;
                color: white;
                border-radius: 6px;
                padding: 8px;
                font-weight: bold;
                font-size: 11px;
            }
            QPushButton:hover {
                background-color: #0c3e72;
            }
        """)
        self.btn_map_editor.clicked.connect(self.open_map_editor_ui)
        
        actions_layout.addWidget(lbl_act_title)
        actions_layout.addLayout(act_row1)
        actions_layout.addWidget(self.btn_stop)
        actions_layout.addWidget(self.btn_map_editor)
        overview_left_layout.addWidget(self.card_actions)
        
        tab_overview_layout.addWidget(overview_left, 3)
        
        # Tab Tổng quan - Cột Phải: Trạng thái Realtime
        overview_right = QWidget(self.tab_overview)
        overview_right_layout = QVBoxLayout(overview_right)
        overview_right_layout.setContentsMargins(0, 0, 0, 0)
        overview_right_layout.setSpacing(10)
        
        # Thẻ Trạng thái hệ thống tóm tắt
        self.card_summary = QFrame(self.tab_overview)
        self.card_summary.setStyleSheet(".QFrame { background-color: #FFFFFF; border: 1px solid #E4E4E7; border-radius: 12px; }")
        summary_layout = QVBoxLayout(self.card_summary)
        summary_layout.setContentsMargins(10, 10, 10, 10)
        
        lbl_sum_title = QLabel("TRẠNG THÁI HỆ THỐNG TỔNG QUAN", self.card_summary)
        lbl_sum_title.setFont(QFont("Segoe UI", 9, QFont.Weight.Bold))
        lbl_sum_title.setStyleSheet("color: #666666;")
        summary_layout.addWidget(lbl_sum_title)
        
        summary_grid = QGridLayout()
        summary_grid.setHorizontalSpacing(15)
        summary_grid.setVerticalSpacing(5)
        
        self.lbl_total_agv = QLabel("● Tổng AGV: 0", self.card_summary)
        self.lbl_total_agv.setFont(QFont("Segoe UI", 9, QFont.Weight.Bold))
        self.lbl_total_agv.setStyleSheet("color: #2563EB;")  # Chấm xanh dương
        
        self.lbl_connected_agv = QLabel("● Đang kết nối: 0", self.card_summary)
        self.lbl_connected_agv.setFont(QFont("Segoe UI", 9, QFont.Weight.Bold))
        self.lbl_connected_agv.setStyleSheet("color: #2563EB;")  # Chấm xanh dương
        
        self.lbl_busy_agv = QLabel("● Bận: 0", self.card_summary)
        self.lbl_busy_agv.setFont(QFont("Segoe UI", 9, QFont.Weight.Bold))
        self.lbl_busy_agv.setStyleSheet("color: #D97706;")  # Chấm cam
        
        self.lbl_idle_agv = QLabel("● Rảnh: 0", self.card_summary)
        self.lbl_idle_agv.setFont(QFont("Segoe UI", 9, QFont.Weight.Bold))
        self.lbl_idle_agv.setStyleSheet("color: #16A34A;")  # Chấm xanh lá
        
        summary_grid.addWidget(self.lbl_total_agv, 0, 0)
        summary_grid.addWidget(self.lbl_connected_agv, 1, 0)
        summary_grid.addWidget(self.lbl_busy_agv, 0, 1)
        summary_grid.addWidget(self.lbl_idle_agv, 1, 1)
        
        summary_layout.addLayout(summary_grid)
        overview_right_layout.addWidget(self.card_summary, 1)
        
        # Thẻ Danh sách Robot (Table Monitor)
        self.card_robots = QFrame(self.tab_overview)
        self.card_robots.setStyleSheet(".QFrame { background-color: #FFFFFF; border: 1px solid #E4E4E7; border-radius: 12px; }")
        robots_layout = QVBoxLayout(self.card_robots)
        robots_layout.setContentsMargins(10, 10, 10, 10)
        
        lbl_rbt_title = QLabel("DANH SÁCH ROBOT", self.card_robots)
        lbl_rbt_title.setFont(QFont("Segoe UI", 9, QFont.Weight.Bold))
        lbl_rbt_title.setStyleSheet("color: #666666;")
        robots_layout.addWidget(lbl_rbt_title)
        
        self.table_robots = QTableWidget(self.card_robots)
        columns = ["Robot", "Trạng thái", "Vị trí", "Điểm đến", "Đã giao"]
        if self.mode != "real":
            columns.append("Pin")
        self.table_robots.setColumnCount(len(columns))
        self.table_robots.setHorizontalHeaderLabels(columns)
        self.table_robots.verticalHeader().setVisible(False)
        self.table_robots.setStyleSheet("""
            QTableWidget {
                background-color: #FFFFFF;
                border: none;
                gridline-color: #F1F1F1;
            }
            QHeaderView::section {
                background-color: #F8F9FA;
                padding: 4px;
                border: none;
                border-bottom: 1px solid #E4E4E7;
                font-weight: bold;
                color: #555555;
            }
        """)
        self.table_robots.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.table_robots.setFont(QFont("Consolas", 9))
        robots_layout.addWidget(self.table_robots, 4)
        
        overview_right_layout.addWidget(self.card_robots, 4)
        
        tab_overview_layout.addWidget(overview_right, 7)
        
        # --- TAB ĐIỀU KHIỂN ---
        self.tab_control = QWidget()
        tab_ctrl_layout = QVBoxLayout(self.tab_control)
        tab_ctrl_layout.setContentsMargins(15, 15, 15, 15)
        tab_ctrl_layout.setSpacing(10)
        
        # Tiêu đề điều khiển thủ công
        lbl_ctrl_title = QLabel("ĐIỀU KHIỂN ROBOT THỦ CÔNG", self.tab_control)
        lbl_ctrl_title.setFont(QFont("Segoe UI", 11, QFont.Weight.Bold))
        lbl_ctrl_title.setStyleSheet("color: #0A4B8F;")
        tab_ctrl_layout.addWidget(lbl_ctrl_title)
        
        # Scroll area cho danh sách robot điều khiển thủ công
        self.scroll_control = QScrollArea(self.tab_control)
        self.scroll_control.setWidgetResizable(True)
        self.scroll_control.setStyleSheet("""
            QScrollArea {
                border: 1px solid #E4E4E7;
                border-radius: 12px;
                background-color: #F8F9FA;
            }
        """)
        
        self.goto_frame = QWidget()
        self.goto_frame.setStyleSheet("background-color: transparent;")
        self.goto_layout = QGridLayout(self.goto_frame)
        self.goto_layout.setContentsMargins(10, 10, 10, 10)
        self.goto_layout.setSpacing(10)
        self.scroll_control.setWidget(self.goto_frame)
        
        self.goto_entries = {}
        tab_ctrl_layout.addWidget(self.scroll_control, 1)
        
        # --- TAB TRẠNG THÁI AGV ---
        self.tab_agv_status = QWidget()
        tab_agv_layout = QVBoxLayout(self.tab_agv_status)
        tab_agv_layout.setContentsMargins(15, 15, 15, 15)
        
        # Thẻ hiển thị RFID
        self.card_rfid = QFrame(self.tab_agv_status)
        self.card_rfid.setStyleSheet(".QFrame { background-color: #FFFFFF; border: 1px solid #E4E4E7; border-radius: 12px; }")
        rfid_layout = QVBoxLayout(self.card_rfid)
        rfid_layout.setContentsMargins(10, 10, 10, 10)
        
        self.lbl_rfid_title = QLabel("RFID — TRẠNG THÁI Ô GIAO HÀNG", self.card_rfid)
        self.lbl_rfid_title.setFont(QFont("Segoe UI", 9, QFont.Weight.Bold))
        self.lbl_rfid_title.setStyleSheet("color: #666666;")
        rfid_layout.addWidget(self.lbl_rfid_title)
        
        self.table_rfid = QTableWidget(self.card_rfid)
        self.table_rfid.setColumnCount(6)
        self.table_rfid.setHorizontalHeaderLabels(["Ô", "Tọa độ", "RFID UID", "Trạng thái", "Số lần giao", "Robot gần nhất"])
        self.table_rfid.verticalHeader().setVisible(False)
        self.table_rfid.setStyleSheet("""
            QTableWidget {
                background-color: #FFFFFF;
                border: none;
                gridline-color: #F1F1F1;
            }
            QHeaderView::section {
                background-color: #F8F9FA;
                padding: 4px;
                border: none;
                border-bottom: 1px solid #E4E4E7;
                font-weight: bold;
                color: #555555;
            }
        """)
        self.table_rfid.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.table_rfid.setFont(QFont("Segoe UI", 9))
        rfid_layout.addWidget(self.table_rfid, 1)
        
        self.lbl_rfid_total = QLabel("Tổng giao RFID: 0", self.card_rfid)
        self.lbl_rfid_total.setFont(QFont("Segoe UI", 10, QFont.Weight.Bold))
        self.lbl_rfid_total.setStyleSheet("color: #D32F2F;")
        rfid_layout.addWidget(self.lbl_rfid_total)
        
        tab_agv_layout.addWidget(self.card_rfid)

        # --- TAB LOG HỆ THỐNG ---
        self.tab_sys_log = QWidget()
        tab_log_layout = QVBoxLayout(self.tab_sys_log)
        tab_log_layout.setContentsMargins(15, 15, 15, 15)
        
        tab_log_header = QHBoxLayout()
        lbl_log_full_title = QLabel("NHẬT KÝ HOẠT ĐỘNG TOÀN HỆ THỐNG", self.tab_sys_log)
        lbl_log_full_title.setFont(QFont("Segoe UI", 10, QFont.Weight.Bold))
        lbl_log_full_title.setStyleSheet("color: #1A1A1A;")
        
        self.btn_export_excel = QPushButton(" Xuất file Excel", self.tab_sys_log)
        self.btn_export_excel.setFixedSize(140, 28)
        self.btn_export_excel.setStyleSheet("""
            QPushButton {
                background-color: #107C41; /* Microsoft Excel green color */
                color: white;
                border: none;
                border-radius: 6px;
                font-weight: bold;
                font-size: 11px;
            }
            QPushButton:hover {
                background-color: #0A5F30;
            }
        """)
        self.btn_export_excel.clicked.connect(self._export_log_to_excel)
        
        tab_log_header.addWidget(lbl_log_full_title)
        tab_log_header.addWidget(self.btn_export_excel, 0, Qt.AlignmentFlag.AlignRight)
        tab_log_layout.addLayout(tab_log_header)
        
        self.txt_log_full = QTextEdit(self.tab_sys_log)
        self.txt_log_full.setReadOnly(True)
        self.txt_log_full.setStyleSheet("QTextEdit { background-color: #FFFFFF; border: 1px solid #E4E4E7; border-radius: 8px; font-family: 'Consolas'; color: #0A4B8F; }")
        tab_log_layout.addWidget(self.txt_log_full)
        
        # Thêm các tab vào QTabWidget
        self.tab_widget.addTab(self.tab_overview, "TỔNG QUAN")
        self.tab_widget.addTab(self.tab_control, "ĐIỀU KHIỂN")
        self.tab_widget.addTab(self.tab_agv_status, "TRẠNG THÁI ROBOT")
        self.tab_widget.addTab(self.tab_sys_log, "NHẬT KÝ HỆ THỐNG")
        from ui.fleet_scada import FleetScada
        self.scada = FleetScada(self)
        self.tab_widget.addTab(self.scada, "NHIỆM VỤ")
        self.tab_widget.addTab(self.scada.kpi_page, "KPI")
        self.tab_widget.addTab(self.scada.alarm_page, "ALARM")
        self.scada.alarm_panel.title_changed.connect(
            lambda text: self.tab_widget.setTabText(self.tab_widget.indexOf(self.scada.alarm_page), text))
        
        right_layout.addWidget(self.tab_widget, 4)
        
        # ============================================================
        # 3. KHUNG SYSTEM LOG (DƯỚI CÙNG CỘT PHẢI, NỀN TRẮNG CHỮ XANH DƯƠNG)
        # ============================================================
        self.frame_system_log = QFrame(self)
        self.frame_system_log.setObjectName("card")
        
        # Ghi đè stylesheet riêng để có viền mỏng và nền trắng
        self.frame_system_log.setStyleSheet("""
            QFrame#card {
                background-color: #FFFFFF;
                border: 1px solid #E4E4E7;
                border-radius: 16px;
            }
        """)
        
        log_header_layout = QHBoxLayout()
        lbl_log_title = QLabel("Lịch sử hoạt động", self.frame_system_log)
        lbl_log_title.setFont(QFont("Segoe UI", 10, QFont.Weight.Bold))
        lbl_log_title.setStyleSheet("color: #0A4B8F;")
        
        btn_export_txt = QPushButton("📄 Xuất Log .txt", self.frame_system_log)
        btn_export_txt.setStyleSheet("""
            QPushButton {
                background-color: #2563EB;
                color: white;
                border: none;
                border-radius: 4px;
                padding: 3px 8px;
                font-size: 10px;
                font-weight: bold;
            }
            QPushButton:hover {
                background-color: #1D4ED8;
            }
        """)
        btn_export_txt.clicked.connect(self._export_all_logs)
        
        btn_close_log = QPushButton("✕", self.frame_system_log)
        btn_close_log.setFixedSize(20, 20)
        btn_close_log.setStyleSheet("""
            QPushButton {
                background-color: transparent;
                border: none;
                font-weight: bold;
                color: #888888;
                font-size: 11px;
            }
            QPushButton:hover {
                color: #D34545;
            }
        """)
        btn_close_log.clicked.connect(self._toggle_log_visibility)
        
        log_header_layout.addWidget(lbl_log_title)
        log_header_layout.addStretch()
        log_header_layout.addWidget(btn_export_txt)
        log_header_layout.addWidget(btn_close_log)
        
        self.serial_text = QTextEdit(self.frame_system_log)
        self.serial_text.setReadOnly(True)
        # Sửa đổi: Nền trắng, Chữ xanh dương (Blue) theo đúng góp ý
        self.serial_text.setStyleSheet("""
            QTextEdit {
                background-color: #FAF9F6;
                border: 1px solid #E4E4E7;
                border-radius: 8px;
                font-family: "Consolas";
                font-size: 12px;
                color: #0A4B8F;
                padding: 5px;
            }
        """)
        
        log_container_layout = QVBoxLayout(self.frame_system_log)
        log_container_layout.setContentsMargins(12, 10, 12, 12)
        log_container_layout.setSpacing(5)
        log_container_layout.addLayout(log_header_layout)
        log_container_layout.addWidget(self.serial_text)
        
        right_layout.addWidget(self.frame_system_log, 2)
        
        # Thêm 2 cột chính vào layout lớn
        main_layout.addWidget(left_widget, 43)
        main_layout.addWidget(right_widget, 57)
        
        # Kết nối sự kiện đổi Tab để ẩn/hiển thị động các thành phần theo ngữ cảnh
        self.tab_widget.currentChanged.connect(self._on_tab_changed)

        # Áp dụng đổ bóng tinh tế kiểu bento cho các card con riêng biệt
        self.apply_shadow(card_map, blur=15, opacity=12, dx=0, dy=4)
        self.apply_shadow(self.frame_system_log, blur=15, opacity=8, dx=0, dy=4)
        self.apply_shadow(self.card_delivered, blur=10, opacity=8, dx=0, dy=2)
        self.apply_shadow(self.card_uart, blur=10, opacity=8, dx=0, dy=2)
        self.apply_shadow(self.card_actions, blur=10, opacity=8, dx=0, dy=2)
        self.apply_shadow(self.card_summary, blur=10, opacity=8, dx=0, dy=2)
        self.apply_shadow(self.card_robots, blur=10, opacity=8, dx=0, dy=2)
        self.apply_shadow(self.card_rfid, blur=10, opacity=8, dx=0, dy=2)
        self.apply_shadow(self.station_container, blur=10, opacity=8, dx=0, dy=2)
        self.apply_shadow(self.scroll_control, blur=10, opacity=8, dx=0, dy=2)

        # Cài đặt trạng thái ban đầu của bộ nút toggle & bảng điều khiển
        self.rebuild_control_panel()
        self._refresh_mode_toggle()

    def apply_shadow(self, widget, blur=12, opacity=12, dx=0, dy=3):
        """Helper để áp dụng đổ bóng mờ Bento tinh tế cho thẻ QFrame/QWidget mà không gây crash."""
        shadow = QGraphicsDropShadowEffect(widget)
        shadow.setBlurRadius(blur)
        shadow.setColor(QColor(0, 0, 0, opacity))
        shadow.setOffset(dx, dy)
        widget.setGraphicsEffect(shadow)
        # Lưu tham chiếu trên đối tượng widget để tránh bị Python thu hồi bộ nhớ (garbage collection crash)
        widget._bento_shadow = shadow

    # ============================================================
    # MODE SWITCH LOGIC (Hot-swap Real <-> Sim)
    # ============================================================
    # ============================================================
    # MODE SWITCH LOGIC (Hot-swap Real <-> Sim)
    # ============================================================
    def _refresh_mode_toggle(self):
        mode = getattr(self, 'mode', 'simulation')
        if mode == "real":
            self.btn_real.setChecked(True)
            self.btn_virtual.setChecked(False)
            self.btn_real.setStyleSheet("""
                QPushButton {
                    background-color: #0A4B8F;
                    color: white;
                    border: none;
                    border-radius: 16px;
                    font-weight: bold;
                }
            """)
            self.btn_virtual.setStyleSheet("""
                QPushButton {
                    background-color: transparent;
                    color: #666666;
                    border: none;
                    border-radius: 16px;
                }
            """)
            self.lbl_uart_title.setText("Gateway | Cài đặt cổng COM")
            self.frame_hw_stations.setVisible(True)
            self.frame_sim_conn.setVisible(False)
            self.btn_call_home.setVisible(True)
            self.spin_count.setRange(1, len(settings.HW_START_POSES))
            self.lbl_count_title.setText(f"Số Robot (1-{len(settings.HW_START_POSES)}):")
            
            # Cập nhật trạng thái các nút kết nối trạm
            from comms.multi_gateway import MultiGateway
            if isinstance(self.gateway, MultiGateway):
                for i, st in enumerate(self.gateway.stations):
                    if i < len(self.station_buttons):
                        if st["gw"].is_connected():
                            self.station_buttons[i].setText("Ngắt")
                            self.station_buttons[i].setStyleSheet("background-color: #D34545; color: white; border-radius: 6px; padding: 4px 10px; font-weight: bold; font-size: 10px;")
                        else:
                            self.station_buttons[i].setText("Kết nối")
                            self.station_buttons[i].setStyleSheet("background-color: #3AA867; color: white; border-radius: 6px; padding: 4px 10px; font-weight: bold; font-size: 10px;")
        else:
            self.btn_virtual.setChecked(True)
            self.btn_real.setChecked(False)
            self.btn_virtual.setStyleSheet("""
                QPushButton {
                    background-color: #0A4B8F;
                    color: white;
                    border: none;
                    border-radius: 16px;
                    font-weight: bold;
                }
            """)
            self.btn_real.setStyleSheet("""
                QPushButton {
                    background-color: transparent;
                    color: #666666;
                    border: none;
                    border-radius: 16px;
                }
            """)
            self.lbl_uart_title.setText("Mô phỏng kết nối ảo")
            self.frame_hw_stations.setVisible(False)
            self.frame_sim_conn.setVisible(True)
            self.btn_call_home.setVisible(False)
            self.spin_count.setRange(1, 72)
            self.lbl_count_title.setText("Số Robot Ảo (1-72):")
            
            if hasattr(self, 'gateway') and self.gateway and self.gateway.is_connected():
                self.btn_virtual_conn.setText("Ngắt ảo")
                self.btn_virtual_conn.setStyleSheet("background-color: #D34545; color: white; border-radius: 6px; padding: 5px 12px; font-weight: bold; font-size: 11px;")
            else:
                self.btn_virtual_conn.setText("Kết nối ảo")
                self.btn_virtual_conn.setStyleSheet("background-color: #2563EB; color: white; border-radius: 6px; padding: 5px 12px; font-weight: bold; font-size: 11px;")

    def _on_switch_virtual(self):
        from config.run_mode import get_mode
        if get_mode() == "simulation":
            self.btn_virtual.setChecked(True)
            return
        if self.request_mode_switch:
            self.request_mode_switch("simulation")

    def _on_switch_real(self):
        from config.run_mode import get_mode
        if get_mode() == "real":
            self.btn_real.setChecked(True)
            return
        if self.request_mode_switch:
            self.request_mode_switch("real")

    def _toggle_log_visibility(self):
        if self.frame_system_log.isVisible():
            self.frame_system_log.setVisible(False)
        else:
            self.frame_system_log.setVisible(True)

    # ============================================================
    # INTERACTIVE METHODS
    # ============================================================
    def _toggle_station(self, idx):
        from comms.multi_gateway import MultiGateway
        if not isinstance(self.gateway, MultiGateway):
            return
        
        st = self.gateway.stations[idx]
        if st["gw"].is_connected():
            self.gateway.disconnect_station(idx)
            if idx < len(self.station_buttons):
                self.station_buttons[idx].setText("Kết nối")
                self.station_buttons[idx].setStyleSheet("background-color: #3AA867; color: white; border-radius: 6px; padding: 4px 10px; font-weight: bold; font-size: 10px;")
            self.append_log(f"[UART] Đã ngắt kết nối trạm: {st['name']}")
        else:
            port = self.station_entries[idx].text().strip() if idx < len(self.station_entries) else ""
            if not port:
                self.append_log(f"[UART] Vui lòng nhập cổng COM cho {st['name']}")
                return
            if self.gateway.connect_station(idx, port):
                if idx < len(self.station_buttons):
                    self.station_buttons[idx].setText("Ngắt")
                    self.station_buttons[idx].setStyleSheet("background-color: #D34545; color: white; border-radius: 6px; padding: 4px 10px; font-weight: bold; font-size: 10px;")
                self.append_log(f"[UART] Đã kết nối {st['name']} qua {port} ({', '.join(st['robots'])})")
                
                # Kiểm tra xem còn trạm nào chưa kết nối không
                pending = [s["name"] for s in self.gateway.stations if not s["gw"].is_connected()]
                if pending:
                    self.append_log(f"[UART] Chờ trạm {', '.join(pending)} — SET MAP sẽ tự chạy khi đủ trạm. (Hoặc bấm Set Map để chạy ngay)")
                else:
                    self.append_log(f"[UART] Tất cả các trạm đã kết nối. Tự động chạy SET MAP sau {self.SETMAP_BOOT_DELAY_MS/1000:.1f}s...")
                    QTimer.singleShot(self.SETMAP_BOOT_DELAY_MS, lambda: self._set_pose_all(attempt=1))
            else:
                self.append_log(f"[LỖI] Không thể kết nối {st['name']} qua {port}")

    def toggle_connection(self):
        mode = getattr(self, 'mode', 'simulation')
        
        if not self.gateway.is_connected():
            if mode == "real":
                # Kết nối tất cả các trạm
                from comms.multi_gateway import MultiGateway
                if isinstance(self.gateway, MultiGateway):
                    any_ok = False
                    for i, st in enumerate(self.gateway.stations):
                        port = self.station_entries[i].text().strip() if i < len(self.station_entries) else st["port"]
                        if self.gateway.connect_station(i, port):
                            any_ok = True
                            if i < len(self.station_buttons):
                                self.station_buttons[i].setText("Ngắt")
                                self.station_buttons[i].setStyleSheet("background-color: #D34545; color: white; border-radius: 6px; padding: 4px 10px; font-weight: bold; font-size: 10px;")
                    if any_ok:
                        self.append_log(f"[Hệ thống] Kết nối các trạm UART thành công. Tự động SET MAP sau {self.SETMAP_BOOT_DELAY_MS/1000:.1f}s...")
                        QTimer.singleShot(self.SETMAP_BOOT_DELAY_MS, lambda: self._set_pose_all(attempt=1))
                    else:
                        self.append_log("[LỖI] Không thể kết nối trạm UART nào.")
            else:
                self.gateway.connect()
                self.btn_virtual_conn.setText("Ngắt ảo")
                self.btn_virtual_conn.setStyleSheet("background-color: #D34545; color: white; border-radius: 6px; padding: 5px 12px; font-weight: bold; font-size: 11px;")
                self.append_log("[Hệ thống] Đã kết nối Virtual Gateway thành công.")
        else:
            self.gateway.disconnect()
            self._refresh_mode_toggle()
            self.append_log("[Hệ thống] Đã ngắt kết nối gateway.")

    # ============================================================
    # SET MAP & POSACK PRUNING (Giữ nguyên logic chuẩn từ software gốc)
    # ============================================================
    def _set_pose_all(self, attempt=1, only=None):
        """SET MAP: gửi POS cho robot, chờ POSACK. Robot nào chưa trả lời thì GỬI LẠI
        (tối đa SETMAP_ATTEMPTS lượt) rồi mới xóa khỏi phiên."""
        if not self.gateway.is_connected():
            if attempt == 1:
                self.append_log("[CẢNH BÁO] Phải kết nối UART Gateway trước khi Set Map!")
            self._setmap_finish_ui()
            return
        if attempt == 1:
            self._posack_names = set()
            
        poses = only if only is not None else self.START_POSE
        if not poses:
            self._setmap_finish_ui()
            return
            
        if attempt > 1:
            self.append_log(f"[SET MAP] Lượt {attempt}/{self.SETMAP_ATTEMPTS} — hỏi lại {len(poses)} robot chưa trả POSACK: {', '.join(poses)}")
        else:
            self.append_log(f"[SET MAP] Bắt đầu đồng bộ vị trí cho {len(poses)} robot: {', '.join(poses)}")
            
        self._setmap_running = True
        self._setmap_attempt = attempt
        self.btn_start.setEnabled(False)
        self.gateway.set_pose_all(poses, delay_callback=QTimer.singleShot)
        
        n = max(1, len(poses))
        prune_delay = 200 + n * 80 + 1500
        self._cancel_setmap_timer()
        self._setmap_timer = QTimer(self)
        self._setmap_timer.setSingleShot(True)
        self._setmap_timer.timeout.connect(lambda: self._prune_unacked_robots(attempt))
        self._setmap_timer.start(prune_delay)

    def _abort_setmap(self):
        self._cancel_setmap_timer()
        self._setmap_running = False
        self._setmap_attempt = 0

    def _cancel_setmap_timer(self):
        if self._setmap_timer is not None:
            try:
                self._setmap_timer.stop()
            except Exception:
                pass
            self._setmap_timer = None

    def _setmap_finish_ui(self):
        self._setmap_running = False
        self._cancel_setmap_timer()
        if not getattr(self.fleet, "is_running", False):
            self.btn_start.setEnabled(True)

    def _maybe_finish_setmap(self):
        """Gọi mỗi khi có POSACK về. Nếu MỌI robot trên map đã ack thì không cần chờ hết prune_delay."""
        if not self._setmap_running or not self.fleet.robots:
            return
        if any(name not in self._posack_names for name in self.fleet.robots):
            return
        self._cancel_setmap_timer()
        self._prune_unacked_robots(self._setmap_attempt)

    def _prune_unacked_robots(self, attempt=1):
        """Xóa hẳn robot không trả POSACK sau lượt hỏi cuối cùng."""
        if self._stopped:
            return
        self._cancel_setmap_timer()
        removed = [name for name in list(self.fleet.robots.keys())
                   if name not in self._posack_names]
                   
        # Còn lượt thì hỏi lại chính những xe im lặng
        if removed and attempt < self.SETMAP_ATTEMPTS:
            retry = {n: self.START_POSE[n] for n in removed if n in self.START_POSE}
            if retry:
                self._set_pose_all(attempt=attempt + 1, only=retry)
                return
                
        for name in removed:
            self.fleet.robots.pop(name, None)
            try:
                self.fleet.coop_manager.clear_reservation(name)
            except Exception:
                pass
            for d in (getattr(self.gateway, "_inflight_path", None),
                      getattr(self.gateway, "_inflight_end_pose", None),
                      getattr(self.gateway, "_braked", None)):
                if isinstance(d, dict):
                    d.pop(name, None)
                    
        if removed:
            self.append_log(f"[SET MAP] Đã loại bỏ {len(removed)} robot không có phản hồi POSACK: {', '.join(removed)}")
            
        self._map_set_done = True
        self._setmap_finish_ui()
        self.map_view.update()
        self.rebuild_control_panel()
        if hasattr(self, "main_controller") and self.main_controller:
            self.main_controller._refresh_status_tick()
        self.append_log(f"[SET MAP] Hoàn tất — sẵn sàng KHỞI ĐỘNG ({len(self.fleet.robots)} robot online: {', '.join(self.fleet.robots.keys())}).")

    def rebuild_control_panel(self):
        """Tự động tạo động danh sách các ô nhập và nút điều khiển thủ công cho toàn bộ robot đang hoạt động."""
        if not hasattr(self, "goto_layout"):
            return
            
        while self.goto_layout.count():
            item = self.goto_layout.takeAt(0)
            widget = item.widget()
            if widget:
                widget.deleteLater()
                
        self.goto_entries.clear()
        
        active_names = sorted(self.fleet.robots.keys())
        if not active_names:
            if hasattr(self, "START_POSE") and self.START_POSE:
                active_names = sorted(self.START_POSE.keys())
            else:
                count = getattr(self, 'robot_count', DEFAULT_ROBOT_COUNT)
                active_names = [f"ESP{i+1}" for i in range(count)]
                
        default_pickups = list(settings.PICKUP_NODES)
        
        for i, name in enumerate(active_names):
            row, col = i // 3, i % 3
            
            sub_f = QFrame(self.goto_frame)
            sub_f.setStyleSheet("""
                QFrame {
                    border: 1px solid #E4E4E7;
                    border-radius: 8px;
                    background-color: #FFFFFF;
                    padding: 4px;
                }
            """)
            sub_layout = QHBoxLayout(sub_f)
            sub_layout.setContentsMargins(6, 4, 6, 4)
            sub_layout.setSpacing(6)
            
            lbl_name = QLabel(name, sub_f)
            lbl_name.setFont(QFont("Segoe UI", 9, QFont.Weight.Bold))
            lbl_name.setStyleSheet("color: #0A4B8F; min-width: 45px;")
            
            # Vị trí gợi ý mặc định
            idx = int(''.join(ch for ch in name if ch.isdigit()) or 1) - 1
            if idx < len(default_pickups):
                px, py = default_pickups[idx]
                def_val = f"({px},{py})"
            else:
                def_val = "(0,0)"
                
            entry = QLineEdit(sub_f)
            entry.setText(def_val)
            entry.setFixedWidth(65)
            entry.setStyleSheet("QLineEdit { background-color: #FAF9F6; border: 1px solid #D4D4D8; border-radius: 4px; padding: 3px; font-size: 11px; }")
            self.goto_entries[name] = entry
            
            btn_go = QPushButton("Go", sub_f)
            btn_go.setFixedWidth(36)
            btn_go.setStyleSheet("QPushButton { background-color: #0A4B8F; color: white; border: none; border-radius: 4px; font-size: 11px; font-weight: bold; padding: 3px; } QPushButton:hover { background-color: #0c3e72; }")
            btn_go.clicked.connect(lambda checked, n=name: self._send_goto(n))
            
            sub_layout.addWidget(lbl_name)
            sub_layout.addWidget(entry)
            sub_layout.addWidget(btn_go)
            
            self.goto_layout.addWidget(sub_f, row, col)

    def _call_esp_home(self):
        """GỌI VỀ: Chỉ khôi phục/định vị lại các robot MẤT KẾT NỐI (thiếu trên map).
        Các robot đang kết nối bình thường giữ NGUYÊN vị trí và trạng thái hiện tại."""
        if not self.gateway.is_connected():
            self.append_log("[CẢNH BÁO] Phải kết nối UART Gateway trước khi gọi robot!")
            return
            
        all_configured = list(self.START_POSE.keys())
        missing_names = []
        for name in all_configured:
            r = self.fleet.robots.get(name)
            if r is None or not getattr(r, 'alive', False):
                missing_names.append(name)
                
        if not missing_names:
            self.append_log("[GỌI VỀ] Tất cả robot đều đang ONLINE kết nối bình thường! Không có robot mất kết nối.")
            return
            
        self.append_log(f"[GỌI VỀ] Phát hiện {len(missing_names)} robot mất kết nối: {', '.join(missing_names)}. "
                        f"Giữ nguyên {len(all_configured) - len(missing_names)} robot đang chạy.")
                        
        occupied_cells = set()
        for rname, r in self.fleet.robots.items():
            if rname not in missing_names and getattr(r, 'alive', False):
                occupied_cells.add((r.x, r.y))
                
        all_start_poses = [pose for name, pose in settings.HW_START_POSES]
        used_cells = set(occupied_cells)
        
        poses_to_send = {}
        from core.robot_state import RobotState
        for name in missing_names:
            default_pose = self.START_POSE.get(name, (0, 0, 'N'))
            def_x, def_y, def_h = default_pose
            
            if (def_x, def_y) not in used_cells:
                chosen_pose = default_pose
            else:
                free_start_poses = [p for p in all_start_poses if (p[0], p[1]) not in used_cells]
                if free_start_poses:
                    chosen_pose = random.choice(free_start_poses)
                    self.append_log(f"[GỌI VỀ] {name}: Vị trí ban đầu ({def_x},{def_y}) bị chiếm → đổi sang ({chosen_pose[0]},{chosen_pose[1]},{chosen_pose[2]})")
                else:
                    chosen_pose = default_pose
                    
            poses_to_send[name] = chosen_pose
            used_cells.add((chosen_pose[0], chosen_pose[1]))
            
            x, y, h = chosen_pose
            if name not in self.fleet.robots:
                color = self.map_view.get_robot_color(name)
                r = RobotState(name, color, sub=SUB)
                r.x, r.y, r.heading = x, y, h
                r.visual_heading = h
                r.sync_sub_from_grid()
                r.wait_robot = False
                r.alive = False
                self.fleet.robots[name] = r
            else:
                r = self.fleet.robots[name]
                r.x, r.y, r.heading = x, y, h
                r.visual_heading = h
                r.sync_sub_from_grid()
                r.alive = False
                
        if self.gateway.robots is not self.fleet.robots:
            self.gateway.set_robots(self.fleet.robots)
            
        self._posack_names = set()
        self.gateway.set_pose_all(poses_to_send, delay_callback=QTimer.singleShot)
        
        n = len(poses_to_send)
        prune_delay = 200 + n * 80 + 1500
        QTimer.singleShot(prune_delay, lambda: self._on_call_esp_missing_done(missing_names, poses_to_send))

    def _on_call_esp_missing_done(self, missing_names, poses_to_send):
        if self._stopped:
            return
        acked = set(self._posack_names)
        acked_missing = [n for n in missing_names if n in acked]
        not_acked_missing = [n for n in missing_names if n not in acked]
        
        for name in sorted(acked_missing):
            pose = poses_to_send.get(name, self.START_POSE.get(name))
            if pose:
                self.append_log(f"[GỌI VỀ] {name} (mất kết nối) ĐÃ KHÔI PHỤC VỀ VỊ TRÍ ({pose[0]}, {pose[1]}, {pose[2]}) ✅")
                r = self.fleet.robots.get(name)
                if r:
                    r.alive = True
                    r.last_seen = time.time()
                    
        for name in sorted(not_acked_missing):
            self.fleet.robots.pop(name, None)
            self.append_log(f"[GỌI VỀ] {name} không có phản hồi POSACK → bỏ qua.")
            
        self.map_view.update()
        self.rebuild_control_panel()
        if hasattr(self, "main_controller") and self.main_controller:
            self.main_controller._refresh_status_tick()

    def _on_apply_robot_count(self):
        """Áp dụng số lượng robot tùy chỉnh từ SpinBox."""
        self.scada.finish()
        mode = getattr(self, 'mode', 'simulation')
        n = self.spin_count.value()
        
        self.fleet.is_running = False
        self.fleet.is_benchmark_mode = False
        self.btn_start.setText("Khởi động")
        self.btn_start.setStyleSheet("background-color: #3AA867; color: white; border-radius: 6px; padding: 8px; font-weight: bold; font-size: 11px;")
        
        if mode == "real":
            self.robot_count = min(n, len(settings.HW_START_POSES))
            self._init_hardware_robots()
            self.append_log(f"[Phần cứng] Đã thiết lập {self.robot_count} robot thật.")
        else:
            self.robot_count = n
            self.fleet.setup_robots(n)
            self.gateway.set_robots(self.fleet.robots)
            self.append_log(f"[Mô phỏng] Đã tạo thành công {n} robot ảo.")
            
        self.rfid_delivered_cells.clear()
        self.rfid_flash_count.clear()
        self.rebuild_control_panel()
        self.map_view.update()

    def setup_robots_ui(self):
        self.scada.finish()
        mode = getattr(self, 'mode', 'simulation')
        self.fleet.is_running = False
        self.fleet.is_benchmark_mode = False
        self.btn_start.setText("Khởi động")
        self.btn_start.setStyleSheet("background-color: #3AA867; color: white; border-radius: 6px; padding: 8px; font-weight: bold; font-size: 11px;")
        
        if mode == "real":
            self._init_hardware_robots()
        else:
            n = getattr(self, 'robot_count', DEFAULT_ROBOT_COUNT)
            self.fleet.setup_robots(n)
            self.gateway.set_robots(self.fleet.robots)
            self.gateway.connect()
            self._refresh_mode_toggle()
            
        self.rfid_delivered_cells.clear()
        self.rfid_flash_count.clear()
        
        self.rebuild_control_panel()
        self.map_view.update()
        self.append_log(f"[Hệ thống] Khởi tạo bầy robot hoàn tất (Chế độ: {mode.upper()})")

    def reset_map_ui(self):
        self._abort_setmap()
        self.setup_robots_ui()
        self.append_log("[Hệ thống] Đã Reset Map. Hãy nhấn SET MAP để đồng bộ lại các robot.")

    def _init_hardware_robots(self):
        from core.robot_state import RobotState
        self.fleet.robots.clear()
        self.fleet.tick_counter = 0
        self.fleet.coop_manager.reservations.clear()
        
        count = getattr(self, 'robot_count', DEFAULT_ROBOT_COUNT)
        count = min(max(1, count), len(settings.HW_START_POSES))
        
        # Thêm kiểm tra nạp bản đồ custom
        from config.settings import START_POSES, custom_map_loaded, HW_START_POSES
        if custom_map_loaded and START_POSES:
            START_POSE = {}
            for name, pose in START_POSES.items():
                try:
                    num = int(name.replace("ESP", ""))
                    std_name = f"ESP{num}"
                except ValueError:
                    std_name = name
                START_POSE[std_name] = (pose[0], pose[1], pose[2])
        else:
            START_POSE = {}
            for name, pose in HW_START_POSES:
                START_POSE[name] = pose
        self.START_POSE = START_POSE
        
        for name, (x, y, h) in list(START_POSE.items())[:count]:
            color = self.map_view.get_robot_color(name)
            r = RobotState(name, color, sub=SUB)
            r.x, r.y, r.heading = x, y, h
            r.visual_heading = h
            r.sync_sub_from_grid()
            r.wait_robot = False
            r.alive = False  # Chờ POSACK từ robot thật
            self.fleet.coop_manager.reservations[(x, y, 0)] = name
            self.fleet.robots[name] = r

        self.gateway.set_robots(self.fleet.robots)

    def toggle_system_start(self):
        if not self.gateway.is_connected():
            self.append_log("[CẢNH BÁO] Vui lòng kết nối gateway trước khi khởi động!")
            return
        
        mode = getattr(self, 'mode', 'simulation')
        
        self.fleet.is_benchmark_mode = False
        self.fleet.is_running = not self.fleet.is_running
        if self.fleet.is_running:
            self.fleet.start_time = time.time()
            
            # Giải phóng tất cả các trạng thái dừng khẩn cấp và pause của robot
            self.is_emergency_stopped = False
            self.btn_stop.setText("Dừng Khẩn Cấp")
            self.btn_stop.setStyleSheet("""
                QPushButton {
                    background-color: #D34545;
                    color: white;
                    border-radius: 6px;
                    padding: 10px;
                    font-weight: bold;
                    font-size: 12px;
                }
            """)
            for r in self.fleet.robots.values():
                r.paused = False
                r.alive = True
                if r.manual_override:
                    r.manual_override = False
                    if not r.path_queue:
                        r.state = "IDLE"
                        r.target_node = None
                
            self.btn_start.setText("Dừng lại")
            self.btn_start.setStyleSheet("background-color: #D34545; color: white; border-radius: 6px; padding: 8px; font-weight: bold; font-size: 11px;")
            self.append_log(f"[Hệ thống] Bắt đầu vận hành điều phối tự động ({mode.upper()}).")
        else:
            self.lbl_timer.setText("Thời gian: 00:00:00")
            
            # Tạm dừng các robot
            for r in self.fleet.robots.values():
                r.paused = True
                
            self.btn_start.setText("Khởi động")
            self.btn_start.setStyleSheet("background-color: #3AA867; color: white; border-radius: 6px; padding: 8px; font-weight: bold; font-size: 11px;")
            self.append_log("[Hệ thống] Đã tạm dừng vận hành.")
            self.scada.checkpoint()
            # Tự động xuất log .txt khi dừng phiên chạy
            self._export_serial_log()
            self._export_robot_report()

    def start_benchmark(self):
        if not self.gateway.is_connected():
            self.append_log("[CẢNH BÁO] Vui lòng kết nối gateway trước khi chạy benchmark!")
            return
            
        # Đảm bảo giải phóng trạng thái dừng khẩn cấp và unpause robot
        self.is_emergency_stopped = False
        self.btn_stop.setText("Dừng Khẩn Cấp")
        self.btn_stop.setStyleSheet("""
            QPushButton {
                background-color: #D34545;
                color: white;
                border-radius: 6px;
                padding: 10px;
                font-weight: bold;
                font-size: 12px;
            }
        """)
        for r in self.fleet.robots.values():
            r.delivered_count = 0
            r.paused = False
            
        self.fleet.is_benchmark_mode = True
        self.fleet.start_time = time.time()
        self.fleet.is_running = True
        self.btn_start.setText("Đang Test...")
        self.btn_start.setStyleSheet("background-color: #E59232; color: white; border-radius: 6px; padding: 8px; font-weight: bold; font-size: 11px;")
        self.append_log("[Hệ thống] Bắt đầu chạy đo lường tối ưu (Benchmark 60s).")

    def emergency_stop(self):
        self.is_emergency_stopped = not self.is_emergency_stopped
        if self.is_emergency_stopped:
            self.scada.checkpoint()
            # Bật dừng khẩn cấp
            self.fleet.is_running = False
            self.btn_start.setText("Khởi động")
            self.btn_start.setStyleSheet("background-color: #3AA867; color: white; border-radius: 6px; padding: 8px; font-weight: bold; font-size: 11px;")
            for name, r in self.fleet.robots.items():
                r.paused = True
            
            # Đổi nút dừng khẩn cấp sang trạng thái Khôi phục
            self.btn_stop.setText("Hủy Dừng Khẩn Cấp")
            self.btn_stop.setStyleSheet("""
                QPushButton {
                    background-color: #E59232; /* Orange color for Restore/Cancel Stop */
                    color: white;
                    border-radius: 6px;
                    padding: 10px;
                    font-weight: bold;
                    font-size: 12px;
                }
            """)
            self.append_log("[DỪNG KHẨN CẤP] Đã phát lệnh tạm dừng toàn bộ bầy robot!")
            self._export_serial_log()
            self._export_robot_report()
        else:
            # Tắt dừng khẩn cấp và tiếp tục chạy
            self.fleet.is_running = True
            for name, r in self.fleet.robots.items():
                r.paused = False
                
            self.btn_start.setText("Dừng lại")
            self.btn_start.setStyleSheet("background-color: #D34545; color: white; border-radius: 6px; padding: 8px; font-weight: bold; font-size: 11px;")
            
            # Đổi nút quay lại Dừng khẩn cấp
            self.btn_stop.setText("Dừng Khẩn Cấp")
            self.btn_stop.setStyleSheet("""
                QPushButton {
                    background-color: #D34545;
                    color: white;
                    border-radius: 6px;
                    padding: 10px;
                    font-weight: bold;
                    font-size: 12px;
                }
            """)
            self.append_log("[Hệ thống] Đã hủy dừng khẩn cấp. Tiếp tục vận hành điều phối tự động.")
            
        self.map_view.update()

    def _send_goto(self, name):
        if name not in self.fleet.robots:
            return
        entry = self.goto_entries.get(name)
        if not entry:
            return
        txt = entry.text().strip()
        try:
            # Parse dạng "(x,y)"
            txt = txt.replace("(", "").replace(")", "")
            parts = txt.split(",")
            tx = int(parts[0])
            ty = int(parts[1])
        except Exception:
            self.append_log(f"[LỖI] Sai định dạng tọa độ cho {name}. Định dạng đúng: (x,y)")
            return
            
        if not (0 <= tx < settings.GRID_W and 0 <= ty < settings.GRID_H):
            self.append_log(f"[LỖI] Tọa độ ({tx},{ty}) nằm ngoài bản đồ.")
            return
            
        r = self.fleet.robots[name]
        r.manual_override = True
        r.state = "Đi thủ công"
        r.path_queue.clear()
        r.target_node = (tx, ty)
        
        path = self.fleet.find_path_old((r.x, r.y, r.heading), (tx, ty))
        if path:
            r.path_queue = path
            r.paused = False
            r.wait_robot = False
            self.append_log(f"[Thủ công] Gửi robot {name} di chuyển tới ({tx},{ty})")
        else:
            self.append_log(f"[CẢNH BÁO] Không tìm thấy lộ trình di chuyển cho {name}")

    def append_log(self, msg):
        import re
        t_str = time.strftime("%H:%M:%S")
        
        # Gom vào buffer để xuất .txt
        self._serial_buffer.append(f"[{datetime.now().strftime('%H:%M:%S.%f')[:-3]}] {msg}")
        
        # Tách Phân loại và Nội dung để lưu vào Excel
        category = "Chung"
        clean_msg = msg
        match = re.match(r"^\[(.*?)\]\s*(.*)$", msg)
        if match:
            category = match.group(1)
            clean_msg = match.group(2)
        elif msg.startswith("[TX]") or msg.startswith("[RX]"):
            category = "Truyền thông"
            clean_msg = msg
            
        self.log_list.append((t_str, category, clean_msg))
        
        # Hiển thị trên HMI với nhãn thời gian prefix
        formatted_msg = f"[{t_str}] {msg}"
        self.serial_text.append(formatted_msg)
        self.txt_log_full.append(formatted_msg)
        
        # Scroll to bottom
        self.serial_text.ensureCursorVisible()
        self.txt_log_full.ensureCursorVisible()

    def _export_serial_log(self):
        """Ghi buffer serial của phiên ra software_v2/logs/serial_<time>.txt."""
        if not self._serial_buffer:
            return
        try:
            from datetime import datetime
            software_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
            logs_dir = os.path.join(software_root, "logs")
            os.makedirs(logs_dir, exist_ok=True)
            fname = datetime.now().strftime("serial_%Y%m%d_%H%M%S.txt")
            fpath = os.path.join(logs_dir, fname)
            with open(fpath, "w", encoding="utf-8") as f:
                f.write("\n".join(self._serial_buffer))
                f.write("\n")
            self.append_log(f"[XUẤT LOG] Đã xuất nhật ký serial: logs/{fname} ({len(self._serial_buffer)} dòng)")
        except Exception as e:
            self.append_log(f"[LỖI] Xuất serial log thất bại: {e}")

    def _export_robot_report(self):
        """Xuất báo cáo RIÊNG TỪNG ROBOT ra logs/robot_report_<time>.txt.
        Mỗi robot 1 khối dọc: vị trí ban đầu, vị trí cuối, quãng đường, số hàng
        đã giao, trạng thái cuối, và timeline serial lọc theo tên robot."""
        try:
            from datetime import datetime
            import re
            software_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
            logs_dir = os.path.join(software_root, "logs")
            os.makedirs(logs_dir, exist_ok=True)
            fname = datetime.now().strftime("robot_report_%Y%m%d_%H%M%S.txt")
            fpath = os.path.join(logs_dir, fname)

            robot_names = sorted(self.fleet.robots.keys())
            start_pose_dict = getattr(self, 'START_POSE', {})
            all_names = sorted(set(list(start_pose_dict.keys()) + robot_names))

            pats = {}
            for n in all_names:
                rid = ''.join(ch for ch in n if ch.isdigit())
                alts = [re.escape(n) + r"(?!\d)"]
                if rid:
                    alts.append(r"@" + rid + r"(?!\d)")
                pats[n] = re.compile("|".join(alts))
            robot_lines = {n: [] for n in all_names}
            last_idx = {n: None for n in all_names}
            for idx, line in enumerate(self._serial_buffer):
                if line.lstrip().startswith("@"):
                    tag = "LEN  "
                elif re.match(r">>>\s*ESP\d", line):
                    tag = "XUONG"
                else:
                    tag = "  .  "
                for n in all_names:
                    if not pats[n].search(line):
                        continue
                    prev = last_idx[n]
                    if prev is not None and idx - prev > 1:
                        robot_lines[n].append(
                            f"        ····· (bỏ qua {idx - prev - 1} dòng của xe khác) ·····")
                    robot_lines[n].append(f"{idx:6d} [{tag}] {line}")
                    last_idx[n] = idx

            with open(fpath, "w", encoding="utf-8") as f:
                f.write("=" * 80 + "\n")
                f.write("  BÁO CÁO ROBOT — PHIÊN CHẠY (SOFTWARE V2)\n")
                f.write(f"  Thời điểm: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}\n")
                f.write(f"  Chế độ: {getattr(self, 'mode', 'simulation').upper()}\n")
                f.write(f"  Số robot ban đầu: {len(start_pose_dict)}\n")
                f.write(f"  Số robot còn online: {len(robot_names)}\n")
                f.write("=" * 80 + "\n\n")

                for name in all_names:
                    f.write("-" * 60 + "\n")
                    f.write(f"  | {name}\n")
                    f.write("-" * 60 + "\n")

                    start = start_pose_dict.get(name)
                    if start:
                        f.write(f"  Vị trí ban đầu : ({start[0]}, {start[1]}, {start[2]})\n")
                    else:
                        f.write("  Vị trí ban đầu : (không rõ)\n")

                    r = self.fleet.robots.get(name)
                    if r:
                        f.write(f"  Vị trí cuối    : ({r.x}, {r.y}, {r.heading})\n")
                        f.write(f"  Trạng thái     : {r.state}\n")
                        f.write(f"  Online         : {'CÓ' if r.alive else 'KHÔNG'}\n")
                        f.write(f"  Quãng đường    : {r.total_distance} ô\n")
                        f.write(f"  Hàng đã giao   : {r.delivered_count}\n")
                        f.write(f"  Tổng tick chờ  : {r.total_wait_ticks}\n")
                        f.write(f"  Lần kẹt (stuck): {r.total_stuck_events}\n")
                    else:
                        f.write("  *** ĐÃ BỊ LOẠI KHỎI PHIÊN (mất kết nối / không POSACK) ***\n")

                    lines = robot_lines.get(name, [])
                    up = sum(1 for l in lines if "[LEN  ]" in l)
                    down = sum(1 for l in lines if "[XUONG]" in l)
                    f.write(f"  Số dòng serial : {len(lines)} "
                            f"(robot gửi LÊN: {up} | server gửi XUỐNG: {down})\n\n")
                    if lines:
                        f.write(f"  --- Timeline {name} ---\n")
                        for ln in lines:
                            f.write(f"    {ln}\n")
                        f.write("\n")

                f.write("=" * 80 + "\n")
                f.write("  TÓM TẮT TOÀN PHIÊN\n")
                f.write("=" * 80 + "\n")
                total_delivered = 0
                total_distance = 0
                for name in all_names:
                    r = self.fleet.robots.get(name)
                    if r:
                        total_delivered += r.delivered_count
                        total_distance += r.total_distance
                        f.write(f"  {name:8s} | "
                                f"Giao: {r.delivered_count:3d} | "
                                f"Đường: {r.total_distance:5d} ô | "
                                f"Chờ: {r.total_wait_ticks:5d} tick | "
                                f"Kẹt: {r.total_stuck_events:2d}\n")
                f.write("-" * 80 + "\n")
                f.write(f"  TỔNG HÀNG GIAO : {total_delivered}\n")
                f.write(f"  TỔNG QUÃNG ĐƯỜNG: {total_distance} ô\n")
                f.write("=" * 80 + "\n")

            self.append_log(f"[XUẤT BÁO CÁO] Đã xuất báo cáo robot: logs/{fname}")
        except Exception as e:
            self.append_log(f"[LỖI] Xuất robot report thất bại: {e}")

    def _export_all_logs(self):
        """Xuất cả 2 file log serial và báo cáo robot ra thư mục logs/."""
        self._export_serial_log()
        self._export_robot_report()
        QMessageBox.information(self, "Xuất Log Thành Công", "Đã xuất đầy đủ 2 file:\n1. serial_<time>.txt\n2. robot_report_<time>.txt\ntrong thư mục software_v2/logs/")

    def _export_log_to_excel(self):
        """Xuất danh sách nhật ký hoạt động hệ thống ra file Excel chuyên nghiệp."""
        if not self.log_list:
            QMessageBox.information(self, "Xuất Excel", "Nhật ký hoạt động hiện tại đang trống!")
            return
            
        filepath, _ = QFileDialog.getSaveFileName(
            self, "Lưu file Excel nhật ký", "", "Excel Files (*.xlsx)"
        )
        if not filepath:
            return
            
        if not filepath.endswith(".xlsx"):
            filepath += ".xlsx"
            
        try:
            import openpyxl
            from openpyxl.styles import Font, PatternFill, Alignment, Border, Side
            from openpyxl.utils import get_column_letter
            
            wb = openpyxl.Workbook()
            ws = wb.active
            ws.title = "Nhật ký hoạt động"
            
            # Đảm bảo hiển thị các đường lưới trong Excel
            ws.views.sheetView[0].showGridLines = True
            
            # 1. Vẽ Header chính lớn
            ws.merge_cells("A1:C1")
            ws["A1"] = "NHẬT KÝ HOẠT ĐỘNG HỆ THỐNG ĐA ROBOT UET-VNU-NCKH2026"
            ws["A1"].font = Font(name="Segoe UI", size=14, bold=True, color="FFFFFF")
            ws["A1"].fill = PatternFill("solid", fgColor="0A4B8F") # Primary Dark Blue
            ws["A1"].alignment = Alignment(horizontal="center", vertical="center")
            ws.row_dimensions[1].height = 40
            
            # 2. Tạo tiêu đề cột
            headers = ["Thời gian", "Phân loại", "Nội dung chi tiết"]
            for col_num, header in enumerate(headers, 1):
                cell = ws.cell(row=3, column=col_num)
                cell.value = header
                cell.font = Font(name="Segoe UI", size=10, bold=True, color="FFFFFF")
                cell.fill = PatternFill("solid", fgColor="1D86FE") # Secondary Blue
                cell.alignment = Alignment(horizontal="center", vertical="center")
                cell.border = Border(
                    left=Side(style='thin', color='D4D4D8'),
                    right=Side(style='thin', color='D4D4D8'),
                    top=Side(style='thin', color='D4D4D8'),
                    bottom=Side(style='thin', color='D4D4D8')
                )
            ws.row_dimensions[3].height = 25
            
            # 3. Điền dữ liệu
            thin_border = Border(
                left=Side(style='thin', color='E4E4E7'),
                right=Side(style='thin', color='E4E4E7'),
                top=Side(style='thin', color='E4E4E7'),
                bottom=Side(style='thin', color='E4E4E7')
            )
            
            fill_even = PatternFill("solid", fgColor="F8F9FA")
            fill_odd = PatternFill("solid", fgColor="FFFFFF")
            
            for row_idx, data in enumerate(self.log_list, 4):
                for col_idx, value in enumerate(data, 1):
                    cell = ws.cell(row=row_idx, column=col_idx)
                    cell.value = value
                    cell.font = Font(name="Segoe UI", size=9)
                    cell.border = thin_border
                    cell.fill = fill_even if row_idx % 2 == 0 else fill_odd
                    
                    if col_idx in [1, 2]:
                        cell.alignment = Alignment(horizontal="center", vertical="center")
                    else:
                        cell.alignment = Alignment(horizontal="left", vertical="center")
                        
                ws.row_dimensions[row_idx].height = 20
                
            # 4. Tự động giãn chiều rộng cột
            for col in ws.columns:
                max_len = 0
                col_letter = get_column_letter(col[0].column)
                # Bỏ qua dòng tiêu đề lớn đầu tiên tránh giãn lệch cột
                for cell in col[2:]:
                    if cell.value:
                        max_len = max(max_len, len(str(cell.value)))
                ws.column_dimensions[col_letter].width = max(max_len + 4, 15)
                
            wb.save(filepath)
            QMessageBox.information(self, "Xuất Excel", "Đã xuất file Excel nhật ký hoạt động thành công!")
            
        except Exception as e:
            QMessageBox.critical(self, "Lỗi Xuất Excel", f"Không thể xuất file Excel:\n{str(e)}")

    def _on_tab_changed(self, index):
        """Xử lý ẩn/hiện động các khung thông tin khi người dùng chuyển Tab."""
        # 1. Giám sát trạm (Cột trái): chỉ hiển thị khi ở tab "TỔNG QUAN" (index = 0)
        if index == 0:
            self.station_container.show()
            # Khôi phục tỷ lệ kích cỡ của splitter để hiển thị trạm
            self.left_splitter.setSizes([460, 220])
        else:
            self.station_container.hide()
            
        # 2. Lịch sử hoạt động (Cột phải): ẩn khi ở tab "NHẬT KÝ HỆ THỐNG" (index = 3)
        # 3 Tab còn lại ("TỔNG QUAN", "ĐIỀU KHIỂN", "TRẠNG THÁI ROBOT") vẫn hiển thị bình thường
        if index == 3:
            self.frame_system_log.hide()
        else:
            self.frame_system_log.show()

    def shutdown(self):
        self.scada.finish()
        self._stopped = True
        self.fleet.is_running = False
        try:
            if self.gateway.is_connected():
                self.gateway.disconnect()
        except Exception:
            pass

    def open_map_editor_ui(self):
        """Khởi chạy trình thiết kế bản đồ kéo thả (Map Editor)."""
        from map_editor import MapEditorWindow
        self.editor_win = MapEditorWindow()
        if hasattr(self, "main_controller") and self.main_controller:
            self.editor_win.map_applied.connect(self.main_controller.apply_custom_map)
        self.editor_win.show()
