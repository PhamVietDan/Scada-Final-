# ============================================================
# SIMLAB | Giao diện (phong cách PROTOTYPE 3: Benchmark headless + Replay)
# ============================================================
"""Tab 1 — CẤU HÌNH & CHẠY: chọn map (chuẩn / sinh theo kích thước / file Map
Editor), số xe, thuật toán (bật/tắt tránh va chạm cục bộ), thời gian, vật lý
robot và mức nhiễu (Liu et al. 2021), rồi chạy trong TIẾN TRÌNH RIÊNG
(simlab.worker qua QProcess): giao diện chỉ nhận tiến độ, không bao giờ treo.

Tab 2 — REPLAY: nạp record của phiên (motion.jsonl.gz), tua, phát 0.25×–20×,
bảng trạng thái robot và dòng sự kiện (phanh, nhả, mất/nối kết nối, va chạm,
giao hàng...). Đọc frame lười nên tua tức thì kể cả phiên dài."""
import json
import os
import subprocess
import sys
from pathlib import Path

from PyQt6.QtCore import QPointF, QProcess, QRectF, Qt, QTimer
from PyQt6.QtGui import QBrush, QColor, QFont, QPainter, QPen, QPolygonF
from PyQt6.QtWidgets import (QApplication, QCheckBox, QComboBox, QDoubleSpinBox, QFileDialog, QFrame,
                             QGridLayout, QHBoxLayout, QHeaderView, QLabel, QMainWindow, QMessageBox,
                             QProgressBar, QPushButton, QScrollArea, QSizePolicy, QSlider, QSpinBox,
                             QSplitter, QTableWidget, QTableWidgetItem, QTabWidget, QTextEdit, QVBoxLayout,
                             QWidget)

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from simlab import mapgen                                         # noqa: E402
from config.settings import SIM_BATTERY_LOW_PERCENT
from simlab.algorithms import ALGORITHMS, DEFAULT_ALGORITHM        # noqa: E402
from simlab.params import DEFAULT_COMM_FAIL_PCT, NOISE_LEVELS       # noqa: E402
from simlab.cli import build_spec                                  # noqa: E402
from simlab.params import SimParams                                # noqa: E402
from simlab.recording import (FLAG_BRAKED, FLAG_CARGO, FLAG_COLLIDED, FLAG_COMM_LOST,   # noqa: E402
                              FLAG_DELAYED, FLAG_REMOVED, TraceReader)
from simlab.storage import ROOT as RUNS_ROOT, create_session, list_sessions        # noqa: E402

STYLE = """
QMainWindow { background-color: #F8FAFC; }
QTabWidget::pane { border: 1px solid #E2E8F0; background-color: #FFFFFF; border-radius: 8px; }
QTabBar::tab { background-color: #E2E8F0; color: #475569; font-size: 12px; font-weight: bold;
               padding: 8px 20px; margin-right: 4px; border-top-left-radius: 6px; border-top-right-radius: 6px; }
QTabBar::tab:selected { background-color: #0A4B8F; color: #FFFFFF; }
QFrame[class="card"] { background-color: #FFFFFF; border: 1px solid #E2E8F0; border-radius: 8px; }
QLabel { color: #1E293B; font-size: 12px; }
QLabel[class="title"] { font-size: 13px; font-weight: bold; color: #0A4B8F; }
QLabel[class="kpi_value"] { font-size: 17px; font-weight: bold; color: #0F172A; }
QLabel[class="kpi_label"] { font-size: 10px; color: #64748B; }
QLabel[class="hint"] { font-size: 11px; color: #64748B; }
QSpinBox, QDoubleSpinBox, QComboBox { background-color: #FFFFFF; color: #0F172A; border: 1px solid #CBD5E1;
               border-radius: 6px; padding: 4px 8px; font-weight: bold; font-size: 12px; }
QSpinBox:focus, QDoubleSpinBox:focus, QComboBox:focus { border: 1px solid #0A4B8F; }
QComboBox QAbstractItemView { background-color: #FFFFFF; color: #0F172A; selection-background-color: #DBEAFE;
               selection-color: #0F172A; }
QCheckBox { color: #1E293B; font-size: 12px; }
QPushButton[class="primary"] { background-color: #0A4B8F; color: #FFFFFF; font-weight: bold; font-size: 12px;
               border-radius: 6px; padding: 8px 16px; }
QPushButton[class="primary"]:hover { background-color: #0D5BB0; }
QPushButton[class="primary"]:disabled { background-color: #94A3B8; }
QPushButton[class="secondary"] { background-color: #F1F5F9; color: #334155; font-weight: bold; font-size: 11px;
               border: 1px solid #CBD5E1; border-radius: 6px; padding: 6px 12px; }
QPushButton[class="secondary"]:hover { background-color: #E2E8F0; }
QPushButton[class="danger"] { background-color: #DC2626; color: #FFFFFF; font-weight: bold; font-size: 12px;
               border-radius: 6px; padding: 8px 16px; }
QPushButton[class="danger"]:disabled { background-color: #FCA5A5; }
QProgressBar { border: 1px solid #CBD5E1; border-radius: 5px; text-align: center; font-weight: bold;
               background-color: #F1F5F9; }
QProgressBar::chunk { background-color: #0A4B8F; border-radius: 4px; }
QDialog, QMessageBox { background-color: #FFFFFF; color: #0F172A; }
"""

STATE_COLORS = {'IDLE': '#1D86FE', 'TO_PICKUP': '#1D86FE', 'PICKING': '#41CEC4', 'TO_DELIVERY': '#1D86FE',
                'DROPPING': '#41CEC4', 'WAIT': '#1D86FE', 'OFFLINE': '#94A3B8'}


def _card(title=None):
    frame = QFrame()
    frame.setProperty("class", "card")
    layout = QVBoxLayout(frame)
    layout.setContentsMargins(12, 10, 12, 10)
    if title:
        label = QLabel(title)
        label.setProperty("class", "title")
        layout.addWidget(label)
    return frame, layout


def _spin(low, high, value, step=1, decimals=None, suffix=""):
    box = QDoubleSpinBox() if decimals is not None else QSpinBox()
    if decimals is not None:
        box.setDecimals(decimals)
    box.setRange(low, high)
    box.setSingleStep(step)
    box.setValue(value)
    if suffix:
        box.setSuffix(suffix)
    return box


def _button(text, kind="primary"):
    button = QPushButton(text)
    button.setProperty("class", kind)
    return button


# ============================================================
# BẢN ĐỒ REPLAY
# ============================================================
class ReplayMapView(QWidget):
    """Vẽ map + robot của 1 frame. Phong cách software_v2 / prototype3."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self.setMinimumSize(320, 320)
        self.map = None
        self.names = []
        self.states = []
        self.frame = None
        self.collisions = []                         # [(x, y, tick_hết_hạn)]
        self.selected = None
        self.vehicle = {"length_cm": 10.0, "width_cm": 8.7, "from_rear_cm": 3.5}

    def set_map(self, header):
        self.map = header.get("map")
        self.vehicle = header.get("vehicle") or {"length_cm": 10.0, "width_cm": 8.7, "from_rear_cm": 3.5}
        self.names = header.get("names", [])
        self.states = header.get("states", [])
        self.frame = None
        self.collisions = []
        self.update()

    def set_frame(self, frame, collisions):
        self.frame = frame
        self.collisions = collisions
        self.update()

    def geometry_params(self):
        """(số cột, số hàng, cạnh ô px, gốc x, gốc y) — ô (x, y) vẽ tại (ox + x·cell, oy + (rows-1-y)·cell)."""
        n = self.map["grid_n"]                     # bản ghi cũ chỉ có grid_n: bản đồ vuông
        cols, rows = self.map.get("grid_w", n), self.map.get("grid_h", n)
        margin = max(14, int(min(self.width(), self.height()) * 0.04))
        cell = min((self.width() - 2 * margin) / max(1, cols - 1), (self.height() - 2 * margin) / max(1, rows - 1))
        return cols, rows, cell, (self.width() - cell * (cols - 1)) / 2, (self.height() - cell * (rows - 1)) / 2

    def paintEvent(self, event):
        painter = QPainter(self)
        self.paint_scene(painter)
        painter.end()

    def paint_scene(self, painter):
        """Vẽ map (+ xe nếu có frame). Lớp con vẽ thêm lớp phủ sau lời gọi này."""
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        painter.fillRect(self.rect(), QColor("white"))
        if not self.map:
            painter.setPen(QColor("#94A3B8"))
            painter.drawText(self.rect(), Qt.AlignmentFlag.AlignCenter, "Chưa nạp phiên")
            return
        _, rows, cell, ox, oy = self.geometry_params()

        def pt(x, y):
            return QPointF(ox + x * cell, oy + (rows - 1 - y) * cell)

        # --- đường đi (cạnh có hướng) ---
        painter.setPen(QPen(QColor("#E0E0E0"), max(1.0, cell * 0.08)))
        for x1, y1, x2, y2 in self.map["edges"]:
            painter.drawLine(pt(x1, y1), pt(x2, y2))
        if cell >= 18:                               # mũi tên chiều làn khi đủ chỗ
            painter.setPen(Qt.PenStyle.NoPen)
            painter.setBrush(QBrush(QColor("#CBD5E1")))
            a = cell * 0.10
            for x1, y1, x2, y2 in self.map["edges"]:
                mid = pt((x1 + x2) / 2, (y1 + y2) / 2)
                dx, dy = x2 - x1, -(y2 - y1)
                tip = QPointF(mid.x() + dx * a, mid.y() + dy * a)
                left = QPointF(mid.x() - dx * a - dy * a, mid.y() - dy * a + dx * a)
                right = QPointF(mid.x() - dx * a + dy * a, mid.y() - dy * a - dx * a)
                painter.drawPolygon(QPolygonF([tip, left, right]))
        # --- ô giao (xanh lá, số địa chỉ) ---
        hs = max(3.0, cell * 0.16)
        font = QFont("Segoe UI", max(5, int(cell * 0.16)))
        for x, y, code in self.map["delivery_nodes"]:
            c = pt(x, y)
            painter.setPen(QPen(QColor("green"), 1))
            painter.setBrush(QBrush(QColor("#AAF4B7")))
            painter.drawRect(QRectF(c.x() - hs, c.y() - hs, 2 * hs, 2 * hs))
            if cell >= 22:
                painter.setPen(QColor("black"))
                painter.setFont(font)
                painter.drawText(QRectF(c.x() - hs, c.y() - hs, 2 * hs, 2 * hs), Qt.AlignmentFlag.AlignCenter, str(code))
        # --- trạm nhận (tròn xanh dương, số thứ tự) ---
        rr = max(3.0, cell * 0.15)
        bold = QFont("Segoe UI", max(5, int(cell * 0.16)), QFont.Weight.Bold)
        for index, (x, y) in enumerate(self.map["pickup_nodes"], start=1):
            c = pt(x, y)
            painter.setPen(QPen(QColor("blue"), 1))
            painter.setBrush(QBrush(QColor("#4287f5")))
            painter.drawEllipse(c, rr, rr)
            if cell >= 22:
                painter.setPen(QColor("white"))
                painter.setFont(bold)
                painter.drawText(QRectF(c.x() - rr, c.y() - rr, 2 * rr, 2 * rr), Qt.AlignmentFlag.AlignCenter, str(index))
        # --- dấu va chạm thật ---
        for x, y in self.collisions:
            c = pt(x, y)
            painter.setPen(QPen(QColor("#DC2626"), 2))
            painter.setBrush(Qt.BrushStyle.NoBrush)
            painter.drawEllipse(c, cell * 0.55, cell * 0.55)
        if not self.frame:
            return
        # --- robot: thân chữ nhật xoay theo góc thật ---
        cell_cm = self.map.get("cell_cm", 15.0)
        length = cell * self.vehicle["length_cm"] / cell_cm
        width = cell * self.vehicle["width_cm"] / cell_cm
        front = cell * (self.vehicle["length_cm"] - self.vehicle["from_rear_cm"]) / cell_cm
        label_font = QFont("Segoe UI", max(5, int(cell * 0.17)), QFont.Weight.Bold)
        for index, (x, y, angle, state_index, flags) in enumerate(self.frame["r"]):
            c = pt(x, y)
            state = self.states[state_index] if state_index < len(self.states) else 'IDLE'
            painter.save()
            painter.translate(c)
            painter.rotate(angle)
            removed = flags & FLAG_REMOVED
            color = QColor('#94A3B8' if removed else STATE_COLORS.get(state, '#1D86FE'))
            if flags & FLAG_COLLIDED:
                color = QColor('#DC2626')
            elif flags & FLAG_COMM_LOST:
                color = QColor('#94A3B8')
            if flags & FLAG_BRAKED:
                painter.setPen(QPen(QColor("#DC2626"), max(1.5, cell * 0.06)))
            elif flags & FLAG_DELAYED:
                painter.setPen(QPen(QColor("#F59E0B"), max(1.5, cell * 0.06), Qt.PenStyle.DashLine))
            elif self.names and self.names[index] == self.selected:
                painter.setPen(QPen(QColor("#F59E0B"), max(1.5, cell * 0.07)))
            else:
                painter.setPen(Qt.PenStyle.NoPen)
            painter.setBrush(QBrush(color))
            painter.drawRect(QRectF(-width / 2, -front, width, length))
            if flags & FLAG_CARGO:
                cs = width * 0.32
                painter.setPen(QPen(QColor("black"), 1))
                painter.setBrush(QBrush(QColor("#E1720A")))
                painter.drawRect(QRectF(-cs, -front + length * 0.18, 2 * cs, 2 * cs))
            painter.setPen(Qt.PenStyle.NoPen)
            painter.setBrush(QBrush(QColor("#0A4B8F")))
            tip = max(3.0, cell * 0.12)
            painter.drawPolygon(QPolygonF([QPointF(0, -front - tip), QPointF(-tip * 0.7, -front),
                                           QPointF(tip * 0.7, -front)]))
            painter.restore()
            if cell >= 26 and self.names:
                painter.setPen(QColor("white"))
                painter.setFont(label_font)
                painter.drawText(QRectF(c.x() - width / 2, c.y() - width / 2, width, width),
                                 Qt.AlignmentFlag.AlignCenter, self.names[index].replace("ESP", ""))
            levels = self.frame.get("battery", [])
            if index < len(levels):
                level = levels[index]
                bar = QRectF(c.x() - width / 2, max(1, c.y() - front - tip - 5), width, 4)
                painter.fillRect(bar, QColor("#CBD5E1"))
                bar.setWidth(width * level / 100)
                painter.fillRect(bar, QColor("#DC2626" if level <= SIM_BATTERY_LOW_PERCENT else "#15803D"))


# ============================================================
# CỬA SỔ CHÍNH
# ============================================================
class SimLabWindow(QMainWindow):
    SPEEDS = [0.25, 0.5, 1.0, 2.0, 4.0, 8.0, 20.0]

    def __init__(self):
        super().__init__()
        self.setWindowTitle("SIMLAB — Nền tảng mô phỏng thực nghiệm (nhiễu Liu et al. 2021)  |  UET NCKH 2026")
        self.resize(1280, 820)
        self.setStyleSheet(STYLE)
        self.process = None
        self.session_dir = None
        self.last_result = None
        self.paused = False
        self.trace = None
        self.frame_index = 0
        self.playing = False
        self.speed = 1.0
        self._play_accum = 0.0
        self._last_table_ms = 0
        self.replay_timer = QTimer(self)
        self.replay_timer.setInterval(40)
        self.replay_timer.timeout.connect(self._on_play_tick)
        tabs = QTabWidget()
        self.setCentralWidget(tabs)
        self.tabs = tabs
        run_tab, replay_tab = QWidget(), QWidget()
        self._build_run_tab(run_tab)
        self._build_replay_tab(replay_tab)
        tabs.addTab(run_tab, "1. CẤU HÌNH & CHẠY")
        tabs.addTab(replay_tab, "2. REPLAY & TRỰC QUAN")
        from simlab.data_page import DataPage
        self.data_page = DataPage()
        tabs.addTab(self.data_page, "3. DATA")
        live = QWidget()
        live_layout = QHBoxLayout(live)
        self.live_map = ReplayMapView()
        live_layout.addWidget(self.live_map, 2)
        self.live_orders = QTableWidget(0, 6)
        self.live_orders.setHorizontalHeaderLabels(["Mã lệnh", "Trạm nhận", "Mã đích", "Xe", "Trạng thái", "Tuổi lệnh (s)"])
        self.live_orders.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
        details = QVBoxLayout()
        details.addWidget(QLabel("Lệnh vật tư đang chờ và đang thực hiện"))
        details.addWidget(self.live_orders, 2)
        details.addWidget(QLabel("Cảnh báo và phục hồi gần nhất"))
        self.live_alarms = QTextEdit()
        self.live_alarms.setReadOnly(True)
        details.addWidget(self.live_alarms, 1)
        live_layout.addLayout(details, 2)
        tabs.addTab(live, "4. GIÁM SÁT TRỰC TIẾP")
        headers = ["Phiên", "Lưới", "Số xe", "Thuật toán", "Seed", "Nhiễu", "Thời lượng (s)",
                   "Đơn/giờ", "Chờ giao xe (s)", "Thực hiện (s)", "Hoàn thành (%)"]
        self.comparison = QTableWidget(0, len(headers))
        self.comparison.setHorizontalHeaderLabels(headers)
        self.comparison.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
        tabs.addTab(self.comparison, "5. SO SÁNH KPI")
        self._refresh_map_info()
        self._refresh_sessions()

    # ==================================================================
    # TAB 1
    # ==================================================================
    def _build_run_tab(self, parent):
        outer = QVBoxLayout(parent)
        outer.setContentsMargins(10, 10, 10, 10)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.Shape.NoFrame)
        body = QWidget()
        layout = QVBoxLayout(body)
        layout.setSpacing(10)
        scroll.setWidget(body)
        outer.addWidget(scroll)

        top = QHBoxLayout()
        top.setSpacing(10)
        # --- bản đồ ---
        card, lay = _card("BẢN ĐỒ")
        grid = QGridLayout()
        self.cb_map = QComboBox()
        self.cb_map.addItems(["Map chuẩn 11×11 (hệ thật, RFID thật)", "Sinh map theo kích thước N×N",
                              "Nạp file từ Map Editor (.json)"])
        self.cb_map.currentIndexChanged.connect(self._refresh_map_info)
        grid.addWidget(QLabel("Nguồn bản đồ:"), 0, 0)
        grid.addWidget(self.cb_map, 0, 1, 1, 2)
        self.sp_n = _spin(11, 98, 20, step=3)
        self.sp_n.valueChanged.connect(self._snap_size)
        grid.addWidget(QLabel("Kích thước N (3k+2):"), 1, 0)
        grid.addWidget(self.sp_n, 1, 1)
        self.btn_map_file = _button("Chọn file...", "secondary")
        self.btn_map_file.clicked.connect(self._pick_map_file)
        grid.addWidget(self.btn_map_file, 1, 2)
        self.map_file = None
        self.lbl_map = QLabel("")
        self.lbl_map.setProperty("class", "hint")
        self.lbl_map.setWordWrap(True)
        grid.addWidget(self.lbl_map, 2, 0, 1, 3)
        lay.addLayout(grid)
        top.addWidget(card, 1)

        # --- đội xe & thuật toán ---
        card, lay = _card("ĐỘI XE · THUẬT TOÁN · THỜI GIAN")
        grid = QGridLayout()
        self.sp_robots = _spin(1, 2000, 8)
        self.sp_robots.valueChanged.connect(lambda _v: self.cb_map.currentIndex() == 1 and self._refresh_map_info())
        grid.addWidget(QLabel("Số xe:"), 0, 0)
        grid.addWidget(self.sp_robots, 0, 1)
        self.cb_algo = QComboBox()
        for key, label in ALGORITHMS.items():
            self.cb_algo.addItem(label, key)
        self.cb_algo.setCurrentIndex(list(ALGORITHMS).index(DEFAULT_ALGORITHM))
        grid.addWidget(QLabel("Thuật toán:"), 1, 0)
        grid.addWidget(self.cb_algo, 1, 1, 1, 3)
        self.ck_lca = QCheckBox("Tránh va chạm cục bộ theo thời gian thực (!B/!K) — tắt = chỉ chờ theo bảng đặt chỗ CA*")
        self.ck_lca.setChecked(True)
        grid.addWidget(self.ck_lca, 4, 0, 1, 4)
        self.ck_safe = QCheckBox("Lập kế hoạch an toàn (bản sửa CA* 17/10 — chỉ mô phỏng); tắt = CA* mode REAL chưa sửa")
        self.ck_safe.setChecked(True)
        grid.addWidget(self.ck_safe, 5, 0, 1, 4)
        self.ck_slot = QCheckBox("Gửi từng hành động theo slot CA* (tắt = gửi trọn đường đi, xe chạy liên tục như mode REAL)")
        self.ck_slot.setChecked(False)
        grid.addWidget(self.ck_slot, 6, 0, 1, 4)
        self.sp_minutes = _spin(0.1, 600.0, 5.0, step=1.0, decimals=1, suffix=" phút")
        self.sp_minutes.valueChanged.connect(self._update_ticks_label)
        grid.addWidget(QLabel("Thời gian mô phỏng:"), 2, 0)
        grid.addWidget(self.sp_minutes, 2, 1)
        self.lbl_ticks = QLabel("")
        self.lbl_ticks.setStyleSheet("color:#0A4B8F;font-weight:bold;")
        grid.addWidget(self.lbl_ticks, 2, 2, 1, 2)
        self.sp_seed = _spin(0, 10 ** 6, 1)
        grid.addWidget(QLabel("Seed:"), 0, 2)
        grid.addWidget(self.sp_seed, 0, 3)
        self.sp_target = _spin(0, 10 ** 6, 0)
        grid.addWidget(QLabel("Dừng sớm khi đạt số đơn (0 = không):"), 3, 0, 1, 2)
        grid.addWidget(self.sp_target, 3, 2)
        lay.addLayout(grid)
        top.addWidget(card, 1)
        layout.addLayout(top)

        mid = QHBoxLayout()
        mid.setSpacing(10)
        d = SimParams()
        # --- vật lý robot ---
        card, lay = _card("VẬT LÝ ROBOT (mặc định = HETHONG/Toàn)")
        grid = QGridLayout()
        self.sp_speed = _spin(1, 500, d.speed_cm_s, 1, 1, " cm/s")
        self.sp_accel = _spin(1, 10000, d.acceleration_cm_s2, 10, 0, " cm/s²")
        self.sp_turn = _spin(1, 1000, d.turn_deg_s, 5, 0, " °/s")
        self.sp_pick = _spin(0, 300, d.pickup_s, 0.5, 1, " s")
        self.sp_drop = _spin(0, 300, d.drop_s, 0.5, 1, " s")
        self.sp_len = _spin(1, 100, d.vehicle_length_cm, 0.5, 1, " cm")
        self.sp_wid = _spin(1, 100, d.vehicle_width_cm, 0.5, 1, " cm")
        self.sp_rear = _spin(0, 100, d.localization_from_rear_cm, 0.5, 1, " cm")
        self.sp_bstop = _spin(1, 500, d.brake_stop_cm, 1, 1, " cm")
        self.sp_brel = _spin(1, 500, d.brake_release_cm, 1, 1, " cm")
        cells = [("Tốc độ thẳng:", self.sp_speed), ("Gia tốc:", self.sp_accel), ("Tốc độ quay:", self.sp_turn),
                 ("Bốc hàng:", self.sp_pick), ("Trả hàng:", self.sp_drop),
                 ("Dài thân xe:", self.sp_len), ("Rộng thân xe:", self.sp_wid), ("Điểm định vị cách đuôi:", self.sp_rear),
                 ("Phanh khi cách:", self.sp_bstop), ("Nhả khi cách:", self.sp_brel)]
        for i, (label, box) in enumerate(cells):
            grid.addWidget(QLabel(label), i % 5, (i // 5) * 2)
            grid.addWidget(box, i % 5, (i // 5) * 2 + 1)
        self.lbl_step = QLabel("")
        self.lbl_step.setProperty("class", "hint")
        self.lbl_step.setWordWrap(True)
        grid.addWidget(self.lbl_step, 5, 0, 1, 4)
        for box in (self.sp_speed, self.sp_accel, self.sp_turn):
            box.valueChanged.connect(self._update_step_label)
        lay.addLayout(grid)
        mid.addWidget(card, 1)

        # --- nhiễu ---
        card, lay = _card("NHIỄU — Liu et al., IEEE T-ASE 2021, Table I")
        grid = QGridLayout()
        self.cb_level = QComboBox()
        for level, (fm, fc) in NOISE_LEVELS.items():
            text = "Mức 0 — không nhiễu" if fc is None else f"Mức {level} — fm {fm:g}%, fc {fc:g}%"
            self.cb_level.addItem(text, level)
        self.cb_level.addItem("Tuỳ chỉnh", None)
        self.cb_level.currentIndexChanged.connect(self._apply_level)
        grid.addWidget(QLabel("Mức bất định:"), 0, 0)
        grid.addWidget(self.cb_level, 0, 1, 1, 3)
        self.sp_fm = _spin(0, 100, 0.0, 0.5, 2, " %")
        self.sp_pc = _spin(0, 100, 0.0, 0.01, 6, " %")
        self.sp_fc = _spin(0, 100, 100.0, 5, 1, " %")
        for i, (label, box, tip) in enumerate([
                ("Motion delay fm:", self.sp_fm, "Mỗi bước, mỗi xe đang chạy có xác suất fm đứng thêm 1 bước."),
                ("Mất kết nối pc:", self.sp_pc, "Mỗi bước, mỗi xe đang nối có xác suất pc mất kết nối "
                                                f"(bài báo: 1 xe/bước với 1008 xe = {DEFAULT_COMM_FAIL_PCT:.4f}%/xe)."),
                ("Nối lại fc:", self.sp_fc, "Mỗi bước, mỗi xe đang mất kết nối có xác suất fc nối lại.")]):
            grid.addWidget(QLabel(label), 1 + i, 0)
            grid.addWidget(box, 1 + i, 1)
            box.setToolTip(tip)
            box.valueChanged.connect(self._mark_custom)
        self.ck_stop_collision = QCheckBox("Va chạm đầu tiên kết thúc phiên")
        self.ck_stop_collision.setChecked(d.stop_on_collision)
        grid.addWidget(self.ck_stop_collision, 4, 0, 1, 4)
        self.ck_perfect_loc = QCheckBox("Định vị hoàn hảo (server luôn biết vị trí + hướng thật, kể cả xe mất kết nối)")
        self.ck_perfect_loc.setChecked(d.perfect_localization)
        grid.addWidget(self.ck_perfect_loc, 5, 0, 1, 2)
        self.ck_ack = QCheckBox("Giao thức chốt an toàn {A, B} (mất gói + ACK)")
        self.ck_ack.setToolTip("Bật: gói mất khi đứt kết nối; robot dừng tại tâm ô khi báo cáo không có ACK; "
                               "server phát hiện bằng timeout tiến độ và phong toả 2 ô {A, B}.\n"
                               "Tắt: mô hình cũ — gói bị giữ lại, robot chạy nốt batch.")
        self.ck_ack.setChecked(d.comm_model == 'ack')
        grid.addWidget(self.ck_ack, 5, 2, 1, 2)
        self.sp_hung = _spin(1, 3600, d.hung_timeout_s, 5, 0, " s")
        self.sp_hung.setToolTip("Mất kết nối liên tục quá ngưỡng này và đứng yên -> xe TREO = vật cản tĩnh "
                                "(mode REAL: DISCONNECT_TIMEOUT_S).")
        grid.addWidget(QLabel("Coi là xe treo sau:"), 6, 0)
        grid.addWidget(self.sp_hung, 6, 1)
        hint = QLabel("1 bước thời gian = thời gian kế hoạch CA* dành cho 1 hành động (1 ô hoặc 1 lần quay). "
                      "Mất kết nối: lệnh xuống và phản hồi lên bị giữ lại tới khi nối lại; xe chạy nốt lệnh đã nhận.")
        hint.setProperty("class", "hint")
        hint.setWordWrap(True)
        grid.addWidget(hint, 7, 0, 1, 4)
        lay.addLayout(grid)
        mid.addWidget(card, 1)
        layout.addLayout(mid)

        # --- ghi dữ liệu + nút ---
        card, lay = _card()
        row = QHBoxLayout()
        row.addWidget(QLabel("Log chữ:"))
        self.cb_log = QComboBox()
        self.cb_log.addItems(["events — sự kiện server (khuyên dùng)", "full — mọi frame như Serial Monitor",
                              "off — không ghi"])
        row.addWidget(self.cb_log)
        row.addWidget(QLabel("Ghi frame replay mỗi:"))
        self.sp_every = _spin(1, 200, 1, suffix=" tick")
        self.sp_every.setToolTip("1 tick = 50 ms (20 frame/giây). Tăng lên để file nhỏ hơn khi chạy rất lâu/rất nhiều xe.")
        row.addWidget(self.sp_every)
        row.addStretch(1)
        self.btn_start = _button("▶ BẮT ĐẦU MÔ PHỎNG")
        self.btn_start.setFixedHeight(38)
        self.btn_start.clicked.connect(self._start)
        self.btn_pause = _button("⏸ TẠM DỪNG", "secondary")
        self.btn_pause.setFixedHeight(38)
        self.btn_pause.setEnabled(False)
        self.btn_pause.clicked.connect(self._toggle_pause)
        self.btn_stop = _button("⏹ KẾT THÚC & XUẤT DATA", "danger")
        self.btn_stop.setFixedHeight(38)
        self.btn_stop.setEnabled(False)
        self.btn_stop.clicked.connect(self._stop)
        for button in (self.btn_start, self.btn_pause, self.btn_stop):
            row.addWidget(button)
        lay.addLayout(row)
        self.lbl_status = QLabel("Trạng thái: sẵn sàng")
        self.lbl_status.setStyleSheet("font-weight:bold;color:#334155;")
        lay.addWidget(self.lbl_status)
        self.ck_outage = QCheckBox("Thử mất liên lạc xe đầu tiên từ giây 10 đến giây 30")
        lay.addWidget(self.ck_outage)
        self.progress = QProgressBar()
        self.progress.setFixedHeight(22)
        lay.addWidget(self.progress)
        layout.addWidget(card)
        self.cb_algo.currentIndexChanged.connect(self._on_algo_changed)
        self._on_algo_changed()

        # --- KPI ---
        card, lay = _card("KẾT QUẢ PHIÊN")
        grid = QGridLayout()
        grid.setSpacing(8)
        self.kpi = {}
        specs = [("collision", "VA CHẠM (THÂN XE)"), ("delivered", "ĐƠN GIAO (XÁC NHẬN RFID)"),
                 ("throughput", "THÔNG LƯỢNG"), ("sim", "THỜI GIAN MÔ PHỎNG"),
                 ("wait", "AveTaskWaitT / AveTaskAccomT"), ("makespan", "MAKESPAN (ĐỦ SỐ ĐƠN MỤC TIÊU)"),
                 ("brakes", "PHANH / NHẢ / PHÁ DEADLOCK"), ("motion", "TRỄ CHUYỂN ĐỘNG (TB / MAX XE)"),
                 ("comm", "MẤT KẾT NỐI (TB / MAX XE / DÀI NHẤT)"), ("dist", "TỔNG QUÃNG ĐƯỜNG THẬT"),
                 ("compute", "THUẬT TOÁN / CHU KỲ"), ("accel", "TỐC ĐỘ SO VỚI THỜI GIAN THỰC")]
        for i, (key, title) in enumerate(specs):
            box = QFrame()
            box.setStyleSheet("background-color:#F8FAFC;border:1px solid #E2E8F0;border-radius:6px;")
            bl = QVBoxLayout(box)
            bl.setContentsMargins(8, 6, 8, 6)
            lt = QLabel(title)
            lt.setProperty("class", "kpi_label")
            lv = QLabel("--")
            lv.setProperty("class", "kpi_value")
            bl.addWidget(lt)
            bl.addWidget(lv)
            self.kpi[key] = lv
            grid.addWidget(box, i // 4, i % 4)
        lay.addLayout(grid)
        row = QHBoxLayout()
        self.btn_to_replay = _button("Nạp phiên này vào Replay")
        self.btn_to_replay.setEnabled(False)
        self.btn_to_replay.clicked.connect(self._open_result_in_replay)
        self.btn_open_data = _button("Mở thư mục DATA", "secondary")
        self.btn_open_data.setEnabled(False)
        self.btn_open_data.clicked.connect(self._open_data_folder)
        self.lbl_result_path = QLabel("")
        self.lbl_result_path.setProperty("class", "hint")
        row.addWidget(self.btn_to_replay)
        row.addWidget(self.btn_open_data)
        row.addWidget(self.lbl_result_path, 1)
        lay.addLayout(row)
        layout.addWidget(card)
        layout.addStretch(1)
        self._update_ticks_label()
        self._update_step_label()

    # ---------------- bản đồ ----------------
    def _snap_size(self, value):
        snapped = value - ((value - 2) % 3)
        if snapped < 11:
            snapped = 11
        if snapped != value:
            self.sp_n.blockSignals(True)
            self.sp_n.setValue(snapped)
            self.sp_n.blockSignals(False)
        self._refresh_map_info()

    def _pick_map_file(self):
        start = str(ROOT)
        path, _ = QFileDialog.getOpenFileName(self, "Chọn bản đồ Map Editor", start, "Bản đồ (*.json)")
        if path:
            self.map_file = path
            self.cb_map.setCurrentIndex(2)
            self._refresh_map_info()

    def _map_choice(self):
        index = self.cb_map.currentIndex()
        if index == 0:
            return "standard"
        if index == 1:
            return str(self.sp_n.value())
        return self.map_file

    def _refresh_map_info(self):
        index = self.cb_map.currentIndex()
        self.sp_n.setEnabled(index == 1)
        self.btn_map_file.setEnabled(index == 2)
        try:
            if index == 0:
                n, pickups, deliveries, addresses = 11, 8, 36, 12
                capacity = self._capacity(11, mapgen.lane_edges(11), mapgen.delivery_cells(11))
                where = "≤ 8 xe xuất phát tại trạm như hệ thật"
            elif index == 1:
                n = self.sp_n.value()
                pickups, deliveries = len(mapgen.pickup_nodes(n)), len(mapgen.delivery_cells(n))
                addresses = mapgen.address_count(n)
                capacity = pickups                          # xe xuất phát ngay tại trạm nhận
                bands = (n - 2) // 3
                self.lbl_map.setText(
                    f"{n}×{n} ô · {pickups} trạm nhận trên 4 cạnh · {deliveries} ô giao · "
                    f"{addresses} địa chỉ ({addresses // 4}×4) · {bands} phân vùng ngang · "
                    f"xe xuất phát tại trạm, tối đa {capacity} xe (mật độ {n * n / max(1, self.sp_robots.value()):.1f} ô/xe).")
                self.max_robots = capacity
                self.sp_robots.setMaximum(max(1, capacity))
                return
            else:
                if not self.map_file:
                    self.lbl_map.setText("Chưa chọn file bản đồ.")
                    return
                data = mapgen.load_map_file(self.map_file)
                n = data["grid_size"]
                pickups, deliveries = len(data["pickup_nodes"]), len(data["delivery_nodes"])
                addresses = len({d[2] for d in data["delivery_nodes"] if len(d) == 3}) or 1
                edges = [(tuple(e["from"]), tuple(e["to"])) for e in data["directed_edges"]]
                capacity = self._capacity(n, edges, [tuple(d[:2]) for d in data["delivery_nodes"]])
                where = "xe xuất phát tại trạm nhận"
            self.max_robots = capacity
            self.sp_robots.setMaximum(max(1, capacity))
            shape = f"{data.get('grid_width', n)}×{data.get('grid_height', n)}" if index == 2 else f"{n}×{n}"
            self.lbl_map.setText(f"{shape} ô · {pickups} trạm nhận · {deliveries} ô giao ({addresses} địa chỉ) · "
                                 f"{where} · tối đa ~{capacity} xe.")
        except (OSError, ValueError, KeyError) as error:
            self.lbl_map.setText(f"Lỗi bản đồ: {error}")

    @staticmethod
    def _capacity(n, edges, deliveries):
        drivable = {a for a, _ in edges}
        return len(drivable - set(map(tuple, deliveries)))

    def _update_ticks_label(self):
        ticks = int(round(self.sp_minutes.value() * 60 / 0.05))
        self.lbl_ticks.setText(f"➜ {ticks:,} tick logic × 50 ms")

    def _on_algo_changed(self, _index=None):
        """ieee2021 (Liu et al. 2021): khoá các tuỳ chọn thuộc HỆ CỦA NHÓM (tầng phanh !B/!K, CA*
        an toàn, gửi trọn đường) — hệ Liu điều phối từng bước theo slot và có K-step riêng trên
        xe. Thông số NỀN TẢNG (vật lý, nhiễu, kênh mất gói + ACK, định vị) giữ nguyên như hệ
        của nhóm để so sánh công bằng."""
        liu = str(self.cb_algo.currentData()).startswith('ieee2021')
        if liu:
            self.ck_lca.setChecked(False)
            self.ck_slot.setChecked(True)
            self.ck_ack.setChecked(True)
            self.ck_ack.setText("Kênh mất gói + ACK (hệ Liu: K-step trên xe thay chốt {A, B})")
        else:
            self.ck_ack.setText("Giao thức chốt an toàn {A, B} (mất gói + ACK)")
        for box in (self.ck_lca, self.ck_safe, self.ck_slot, self.ck_ack):
            box.setEnabled(not liu)

    # ---------------- chạy ----------------
    def _params(self):
        return SimParams(
            speed_cm_s=self.sp_speed.value(), acceleration_cm_s2=self.sp_accel.value(),
            turn_deg_s=self.sp_turn.value(), pickup_s=self.sp_pick.value(), drop_s=self.sp_drop.value(),
            vehicle_length_cm=self.sp_len.value(), vehicle_width_cm=self.sp_wid.value(),
            localization_from_rear_cm=self.sp_rear.value(),
            brake_stop_cm=self.sp_bstop.value(), brake_release_cm=self.sp_brel.value(),
            motion_delay_pct=self.sp_fm.value(), comm_fail_pct=self.sp_pc.value(),
            comm_recover_pct=self.sp_fc.value(), stop_on_collision=self.ck_stop_collision.isChecked(),
            perfect_localization=self.ck_perfect_loc.isChecked(), hung_timeout_s=self.sp_hung.value(),
            comm_model='ack' if self.ck_ack.isChecked() else 'hold')

    def _apply_level(self, _index=None):
        level = self.cb_level.currentData()
        if level is None:
            return
        p = SimParams.with_noise_level(level)
        for box, value in ((self.sp_fm, p.motion_delay_pct), (self.sp_pc, p.comm_fail_pct),
                           (self.sp_fc, p.comm_recover_pct)):
            box.blockSignals(True)
            box.setValue(value)
            box.blockSignals(False)

    def _mark_custom(self, _value=None):
        self.cb_level.blockSignals(True)
        self.cb_level.setCurrentIndex(self.cb_level.count() - 1)
        self.cb_level.blockSignals(False)

    def _update_step_label(self, _value=None):
        try:
            p = SimParams(speed_cm_s=self.sp_speed.value(), acceleration_cm_s2=self.sp_accel.value(),
                          turn_deg_s=self.sp_turn.value())
        except ValueError:
            return
        self.lbl_step.setText(f"1 ô (đứng→đứng): {p.move_seconds_for(1):.2f}s · quay 90°: {p.turn_seconds:.2f}s · "
                              f"1 bước kế hoạch CA* = {p.action_ticks} tick = {p.action_ticks * 0.05:.2f}s")

    def _start(self):
        if self.process is not None:
            return
        choice = self._map_choice()
        if not choice:
            QMessageBox.warning(self, "Thiếu bản đồ", "Hãy chọn file bản đồ trước.")
            return
        try:
            params = self._params()
            spec, map_data = build_spec(choice, self.sp_robots.value(), self.cb_algo.currentData(),
                                        self.sp_minutes.value(), self.sp_seed.value(), params,
                                        self.sp_target.value(), self.cb_log.currentText().split(" ")[0],
                                        self.sp_every.value(), local_avoidance=self.ck_lca.isChecked(),
                                        safe_planning=self.ck_safe.isChecked(),
                                        slot_pacing=self.ck_slot.isChecked())
            spec["demo_outage"] = self.ck_outage.isChecked()
            self.session_dir, _ = create_session(spec, map_data)
        except (OSError, ValueError) as error:
            QMessageBox.critical(self, "Cấu hình không hợp lệ", str(error))
            return
        self.process = QProcess(self)
        self.process.setWorkingDirectory(str(ROOT))
        env = self.process.processEnvironment()
        env.insert("PYTHONIOENCODING", "utf-8")
        env.insert("PYTHONUNBUFFERED", "1")
        self.process.setProcessEnvironment(env)
        self.process.readyReadStandardOutput.connect(self._on_stdout)
        self.process.finished.connect(self._on_finished)
        self._stdout_buffer = b""
        self.process.start(sys.executable, ["-m", "simlab.worker", str(self.session_dir)])
        self.paused = False
        self.btn_start.setEnabled(False)
        self.btn_pause.setEnabled(True)
        self.btn_pause.setText("⏸ TẠM DỪNG")
        self.btn_stop.setEnabled(True)
        self.btn_to_replay.setEnabled(False)
        self.btn_open_data.setEnabled(False)
        self.progress.setValue(0)
        for label in self.kpi.values():
            label.setText("--")
            label.setStyleSheet("")
        self.lbl_status.setText(f"⏳ Khởi tạo phiên {self.session_dir.name} (tiến trình riêng)...")

    def _send(self, command):
        if self.process is not None:
            self.process.write((command + "\n").encode())

    def _toggle_pause(self):
        self.paused = not self.paused
        self._send("pause" if self.paused else "resume")
        self.btn_pause.setText("▶ TIẾP TỤC" if self.paused else "⏸ TẠM DỪNG")

    def _stop(self):
        self._send("stop")
        self.btn_stop.setEnabled(False)
        self.btn_pause.setEnabled(False)
        self.lbl_status.setText("⏹ Đang kết thúc, chốt thống kê và xuất DATA...")

    def _on_stdout(self):
        self._stdout_buffer += bytes(self.process.readAllStandardOutput())
        *lines, self._stdout_buffer = self._stdout_buffer.split(b"\n")
        for raw in lines:
            try:
                message = json.loads(raw.decode("utf-8", errors="replace"))
            except ValueError:
                continue
            self._on_message(message)

    def _on_message(self, m):
        phase = m.get("phase")
        if phase == "map":
            self.live_map.set_map(m["header"])
            self.live_orders.setRowCount(0)
            self.live_alarms.clear()
        if "frame" in m:
            self.live_map.set_frame(m["frame"], [])
            self.live_alarms.setPlainText("\n".join(reversed(m["alarms"])))
            rows = m["missions"]
            self.live_orders.setRowCount(len(rows))
            for row, values in enumerate(rows):
                for column, value in enumerate(values):
                    self.live_orders.setItem(row, column, QTableWidgetItem(value))
        if phase == "compute" and "tick" in m:
            pct = int(min(100, m["tick"] * 100 / max(1, m["limit"])))
            self.progress.setValue(pct)
            self.lbl_status.setText(
                f"⚡ {m['sim_s']:,.1f}s mô phỏng ({pct}%) · giao {m['delivered']} đơn · phanh {m['brakes']} · "
                f"mất kết nối {m['comm_lost']} xe · {m['k']:.1f}× thời gian thực")
        elif phase == "paused":
            self.lbl_status.setText("⏸ Đã tạm dừng — giữ nguyên nhiệm vụ và đồng hồ mô phỏng.")
        elif phase == "finished":
            self.last_result = m["result"]
            self._show_result(m["result"])
        elif phase == "error":
            QMessageBox.critical(self, "Lỗi mô phỏng", f"{m.get('message')}\n\n{m.get('trace', '')[-1500:]}")
            self.lbl_status.setText("❌ Lỗi — xem log.txt trong thư mục phiên.")

    def _on_finished(self, *_):
        self.process = None
        self.btn_start.setEnabled(True)
        self.btn_pause.setEnabled(False)
        self.btn_stop.setEnabled(False)

    def _show_result(self, r):
        self.progress.setValue(100)
        reason = {"duration": "hết thời gian", "stopped": "người dùng kết thúc",
                  "target_orders": "đạt số đơn mục tiêu", "collision": "VA CHẠM"}.get(r["reason"], r["reason"])
        self.lbl_status.setText(f"✅ Xong ({reason}) — {r['sim_s']:,.1f}s mô phỏng trong {r['wall_s']:.1f}s · "
                                f"{r['algorithm_label']} · {r['noise_label']}")
        k = self.kpi
        c = r.get("collision")
        if c:
            k["collision"].setText(f"❌ {c['robots'][0]}↔{c['robots'][1]} @ {c['time_s']:.1f}s")
            k["collision"].setStyleSheet("color:#DC2626;")
        else:
            k["collision"].setText("✅ 0")
            k["collision"].setStyleSheet("color:#059669;")
        k["delivered"].setText(f"{r['delivered']} đơn")
        k["throughput"].setText(f"{r['throughput_per_h']:.0f} đơn/giờ")
        k["sim"].setText(f"{r['sim_s']:,.1f} s")

        def fmt(value):
            return "--" if value is None else f"{value:.1f}s"
        k["wait"].setText(f"{fmt(r['ave_task_wait_s'])} / {fmt(r['ave_task_accom_s'])}")
        k["makespan"].setText(fmt(r["makespan_s"]) if r.get("target_orders") else "— (không đặt mục tiêu)")
        k["brakes"].setText(f"{r['brake_decisions']} / {r['distance_releases']} / {r['deadlock_breaks']}")
        k["motion"].setText(f"{r['ave_mo_delay_n']:.2f} / {r['max_mo_delay_n']}")
        k["comm"].setText(f"{r['ave_comm_lost_n']:.2f} / {r['max_comm_lost_n']} / {r['max_comm_lost_steps']:.0f} bước")
        k["dist"].setText(f"{r['total_distance_m']:.1f} m")
        k["compute"].setText(f"{(r['compute_ms_per_tick'] or 0):.2f} ms")
        k["accel"].setText(f"{(r['acceleration'] or 0):.1f}×")
        self.btn_to_replay.setEnabled(True)
        self.btn_open_data.setEnabled(True)
        self.lbl_result_path.setText(f"record: {r.get('record_directory', '')}")
        self._refresh_sessions()
        self.data_page.refresh_sessions()

    def _open_result_in_replay(self):
        if self.session_dir:
            self.load_session(self.session_dir)
            self.tabs.setCurrentIndex(1)

    def _open_data_folder(self):
        if self.last_result and self.last_result.get("data_directory"):
            path = self.last_result["data_directory"]
            if os.name == "nt":
                os.startfile(path)
            else:
                subprocess.Popen(["xdg-open", path])

    # ==================================================================
    # TAB 2
    # ==================================================================
    def _build_replay_tab(self, parent):
        layout = QVBoxLayout(parent)
        layout.setContentsMargins(10, 10, 10, 10)
        bar = QHBoxLayout()
        bar.addWidget(QLabel("Phiên:"))
        self.cb_sessions = QComboBox()
        self.cb_sessions.setMinimumWidth(280)
        bar.addWidget(self.cb_sessions)
        load = _button("Nạp", "primary")
        load.clicked.connect(lambda: self.cb_sessions.currentData() and self.load_session(Path(self.cb_sessions.currentData())))
        bar.addWidget(load)
        refresh = _button("Làm mới", "secondary")
        refresh.clicked.connect(self._refresh_sessions)
        bar.addWidget(refresh)
        browse = _button("Mở file replay (.gz)...", "secondary")
        browse.clicked.connect(self._browse_session)
        bar.addWidget(browse)
        crash = _button("💥 Tới lúc va chạm", "secondary")
        crash.setToolTip("Nhảy tới 5 giây trước va chạm (nếu phiên có va chạm)")
        crash.clicked.connect(self._jump_to_collision)
        bar.addWidget(crash)
        self.lbl_replay = QLabel("Chưa nạp phiên nào")
        self.lbl_replay.setStyleSheet("font-weight:bold;color:#0A4B8F;")
        bar.addWidget(self.lbl_replay, 1)
        layout.addLayout(bar)

        splitter = QSplitter(Qt.Orientation.Horizontal)
        left = QWidget()
        ll = QVBoxLayout(left)
        ll.setContentsMargins(0, 0, 0, 0)
        self.map_view = ReplayMapView()
        ll.addWidget(self.map_view, 1)
        controls, cl = _card()
        self.slider = QSlider(Qt.Orientation.Horizontal)
        self.slider.setRange(0, 0)
        self.slider.valueChanged.connect(self._on_slider)
        cl.addWidget(self.slider)
        row = QHBoxLayout()
        for text, handler in (("⏮ Đầu", lambda: self._seek(0)), ("−5 s", lambda: self._jump(-5.0)),
                              ("−1", lambda: self._seek(self.frame_index - 1))):
            b = _button(text, "secondary")
            b.clicked.connect(handler)
            row.addWidget(b)
        self.btn_play = _button("▶ Phát")
        self.btn_play.clicked.connect(self._toggle_play)
        row.addWidget(self.btn_play)
        for text, handler in (("+1", lambda: self._seek(self.frame_index + 1)), ("+5 s", lambda: self._jump(5.0))):
            b = _button(text, "secondary")
            b.clicked.connect(handler)
            row.addWidget(b)
        row.addWidget(QLabel("Tốc độ:"))
        self.cb_speed = QComboBox()
        self.cb_speed.addItems([f"{s:g}×" for s in self.SPEEDS])
        self.cb_speed.setCurrentIndex(self.SPEEDS.index(1.0))
        self.cb_speed.currentIndexChanged.connect(lambda i: setattr(self, "speed", self.SPEEDS[i]))
        row.addWidget(self.cb_speed)
        cl.addLayout(row)
        ll.addWidget(controls)
        splitter.addWidget(left)

        right = QWidget()
        rl = QVBoxLayout(right)
        rl.setContentsMargins(0, 0, 0, 0)
        title = QLabel("TRẠNG THÁI ROBOT (vị trí THẬT của thân xe)")
        title.setProperty("class", "title")
        rl.addWidget(title)
        self.table = QTableWidget(0, 7)
        self.table.setHorizontalHeaderLabels(["AGV", "Vị trí (ô)", "Góc", "Trạng thái", "Phanh", "Nhiễu", "Pin"])
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.table.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
        self.table.setSelectionBehavior(QTableWidget.SelectionBehavior.SelectRows)
        self.table.itemSelectionChanged.connect(self._on_select_robot)
        self.table.setMinimumHeight(220)
        rl.addWidget(self.table, 2)
        title = QLabel("DÒNG SỰ KIỆN (tới thời điểm đang xem)")
        title.setProperty("class", "title")
        rl.addWidget(title)
        self.events_view = QTextEdit()
        self.events_view.setReadOnly(True)
        self.events_view.setStyleSheet("QTextEdit{background-color:#0F172A;color:#E2E8F0;border-radius:8px;"
                                       "font-family:Consolas,monospace;font-size:11px;padding:8px;}")
        rl.addWidget(self.events_view, 3)
        splitter.addWidget(right)
        splitter.setStretchFactor(0, 6)
        splitter.setStretchFactor(1, 4)
        layout.addWidget(splitter, 1)

    def _refresh_sessions(self):
        current = self.cb_sessions.currentData() if hasattr(self, "cb_sessions") else None
        self.cb_sessions.blockSignals(True)
        self.cb_sessions.clear()
        self.comparison.setRowCount(0)
        for path in list_sessions():
            label = path.name
            result = path / "result.json"
            if result.exists():
                try:
                    r = json.loads(result.read_text(encoding="utf-8"))
                    row = self.comparison.rowCount()
                    self.comparison.insertRow(row)
                    if r.get("demo_outage"):
                        r["noise_label"] = f"{r.get('noise_label', '')} · mất 1 xe (10–30s)"
                    keys = ("grid_n", "robots", "algorithm_label", "seed", "noise_label", "sim_s",
                            "throughput_per_h", "dispatch_wait_s", "execution_s", "completion_pct")
                    for column, value in enumerate([path.name] + [r.get(key) for key in keys]):
                        label_value = f"{value:.2f}" if isinstance(value, float) else str(value)
                        self.comparison.setItem(row, column, QTableWidgetItem("—" if value is None else label_value))
                    lca = "" if r.get("local_avoidance", True) else " (không TVCCB)"
                    label += (f"  ·  {r.get('grid_w', r['grid_n'])}×{r.get('grid_h', r['grid_n'])}, {r['robots']} xe, {r['algorithm']}{lca}, "
                              f"{r.get('noise_label', '')}, {r['sim_s']:.0f}s" + (" 💥" if r.get("collision") else ""))
                except (ValueError, KeyError):
                    pass
            self.cb_sessions.addItem(label, str(path))
        # Các lần chạy của thực nghiệm (sim_runs/TN1/<đợt>/traces) — lần va chạm lên trước.
        for batch in sorted((RUNS_ROOT / "TN1").glob("*"), reverse=True) if (RUNS_ROOT / "TN1").exists() else []:
            rows = []
            for result in (batch / "runs").glob("*.json"):
                try:
                    r = json.loads(result.read_text(encoding="utf-8"))
                except ValueError:
                    continue
                trace = batch / "traces" / f"{r['run']}.jsonl.gz"
                if trace.exists():
                    rows.append((not r["collided"], r["level"], r["config"], r["seed"], r, trace))
            for _, _, _, _, r, trace in sorted(rows, key=lambda x: x[:4]):
                what = (f"💥 va chạm @ {r['collision_s'] / 60:.1f} phút ({r['collision_robots']})" if r["collided"]
                        else f"chạy đủ {r['operating_s'] / 3600:.2f} giờ")
                self.cb_sessions.addItem(f"TN1 {batch.name} · {r['config']} mức {r['level']} seed {r['seed']} · {what}",
                                         str(trace))
        index = self.cb_sessions.findData(current)
        if index >= 0:
            self.cb_sessions.setCurrentIndex(index)
        self.cb_sessions.blockSignals(False)

    def _browse_session(self):
        path, _ = QFileDialog.getOpenFileName(self, "Chọn file replay", str(RUNS_ROOT),
                                              "Replay (*.jsonl.gz *.gz)")
        if path:
            self.load_session(Path(path))

    def _jump_to_collision(self):
        if not self.trace or not len(self.trace):
            return
        last = len(self.trace) - 1
        if not any(e.get("k") == "COLLISION" for e in self.trace.frame(last).get("e", [])):
            QMessageBox.information(self, "Không có va chạm", "Phiên này không có va chạm.")
            return
        self._seek(max(0, last - int(5000 / self.frame_ms)))

    def load_session(self, directory):
        """directory: thư mục phiên (chứa motion.jsonl.gz) HOẶC đường dẫn thẳng tới file replay."""
        directory = Path(directory)
        trace_path = directory if directory.is_file() else directory / "motion.jsonl.gz"
        if not trace_path.exists():
            QMessageBox.warning(self, "Không có dữ liệu", f"Không thấy {trace_path}")
            return
        self._stop_play()
        try:
            QApplication.setOverrideCursor(Qt.CursorShape.WaitCursor)
            self.trace = TraceReader(trace_path)
        except (OSError, ValueError) as error:
            QMessageBox.critical(self, "Lỗi đọc record", str(error))
            return
        finally:
            QApplication.restoreOverrideCursor()
        header = self.trace.header
        self.frame_ms = header.get("frame_ms", 50)
        self.map_view.set_map(header)
        self.names = header.get("names", [])
        self.states = header.get("states", [])
        self.slider.blockSignals(True)
        self.slider.setRange(0, max(0, len(self.trace) - 1))
        self.slider.setValue(0)
        self.slider.blockSignals(False)
        self._collision_marks = []
        self.lbl_replay.setText(f"{directory.name.replace('.jsonl.gz', '')} · {header['map'].get('grid_w', header['map']['grid_n'])}×{header['map'].get('grid_h', header['map']['grid_n'])} · "
                                f"{len(self.names)} xe · {header.get('algorithm_label', '')} · "
                                f"{header.get('noise_label', '')} · "
                                f"{len(self.trace):,} frame")
        self.table.setRowCount(len(self.names))
        for row, name in enumerate(self.names):
            self.table.setItem(row, 0, QTableWidgetItem(name))
        self._seek(0, rebuild_events=True)

    # ---------------- phát ----------------
    def _seek(self, index, rebuild_events=True):
        if not self.trace or not len(self.trace):
            return
        index = max(0, min(len(self.trace) - 1, int(index)))
        self.frame_index = index
        if self.slider.value() != index:
            self.slider.blockSignals(True)
            self.slider.setValue(index)
            self.slider.blockSignals(False)
        self._render(rebuild_events)

    def _jump(self, seconds):
        self._seek(self.frame_index + seconds * 1000 / self.frame_ms)

    def _on_slider(self, value):
        self._seek(value)

    def _toggle_play(self):
        if not self.trace:
            return
        if self.playing:
            self._stop_play()
        else:
            self.playing = True
            self.btn_play.setText("⏸ Dừng")
            self._play_accum = 0.0
            self.replay_timer.start()

    def _stop_play(self):
        self.playing = False
        self.replay_timer.stop()
        if hasattr(self, "btn_play"):
            self.btn_play.setText("▶ Phát")

    def _on_play_tick(self):
        if not self.trace:
            return
        self._play_accum += self.replay_timer.interval() * self.speed / self.frame_ms
        steps = int(self._play_accum)
        if steps <= 0:
            return
        self._play_accum -= steps
        target = self.frame_index + steps
        if target >= len(self.trace) - 1:
            target = len(self.trace) - 1
            self._stop_play()
        # gom sự kiện của các frame bị nhảy qua để dòng sự kiện không sót
        for i in range(self.frame_index + 1, target):
            self._append_events(self.trace.frame(i))
        self.frame_index = target
        self.slider.blockSignals(True)
        self.slider.setValue(target)
        self.slider.blockSignals(False)
        self._render(rebuild_events=False)

    def _render(self, rebuild_events):
        frame = self.trace.frame(self.frame_index)
        if rebuild_events:
            self.events_view.clear()
            self._collision_marks = []
            back = int(10_000 / self.frame_ms)            # 10 giây gần nhất
            for i in range(max(0, self.frame_index - back), self.frame_index):
                self._append_events(self.trace.frame(i))
        self._append_events(frame)
        t = frame["t"]
        # dấu va chạm hiện trong 2 giây mô phỏng (40 tick) kể từ lúc xảy ra
        self._collision_marks = [m for m in self._collision_marks if m[2] >= t]
        self.map_view.set_frame(frame, [(x, y) for x, y, _ in self._collision_marks])
        sim_s = (t - self.trace.frame(0)["t"]) * 0.05
        self.lbl_replay.setText(self.lbl_replay.text().split("  ⏱")[0] +
                                f"  ⏱ {sim_s:,.1f}s · đã giao {frame['d']}")
        if not self.playing or self.frame_index % 5 == 0:
            self._fill_table(frame)

    def _fill_table(self, frame):
        rows = frame["r"]
        self.table.setUpdatesEnabled(False)
        for row, (x, y, angle, state_index, flags) in enumerate(rows):
            levels = frame.get("battery", [])
            self.table.setItem(row, 6, QTableWidgetItem(f"{levels[row]:.1f}%" if row < len(levels) else "—"))
            state = self.states[state_index] if state_index < len(self.states) else "?"
            if flags & FLAG_REMOVED:
                state = "GỠ KHỎI PHIÊN"
            self.table.setItem(row, 1, QTableWidgetItem(f"({x:.2f}, {y:.2f})"))
            self.table.setItem(row, 2, QTableWidgetItem(f"{angle:.0f}°"))
            self.table.setItem(row, 3, QTableWidgetItem(state + (" 📦" if flags & FLAG_CARGO else "")))
            item = QTableWidgetItem("🛑 !B" if flags & FLAG_BRAKED else "OK")
            item.setForeground(QColor("#DC2626" if flags & FLAG_BRAKED else "#059669"))
            self.table.setItem(row, 4, item)
            noise = " ".join(t for f, t in ((FLAG_COMM_LOST, "📵 mất KN"), (FLAG_DELAYED, "⏳ trễ"),
                                            (FLAG_COLLIDED, "💥")) if flags & f)
            self.table.setItem(row, 5, QTableWidgetItem(noise or "—"))
        self.table.setUpdatesEnabled(True)

    def _append_events(self, frame):
        events = frame.get("e")
        if not events:
            return
        t = frame["t"]
        lines = []
        for e in events:
            kind, r = e.get("k"), e.get("r", "")
            if kind == "LOW_BATTERY":
                lines.append(f"<b>[{t}] {r}: pin thấp ({e['percent']}%)</b>")
            elif kind == "ORDER_FAULT":
                lines.append(f"<b>[{t}] {r}: lỗi nhiệm vụ — {e['reason']}</b>")
            if kind == "BRAKE":
                lines.append(f"<span style='color:#F87171'>🛑 [{t}] <b>{r}</b> !B nhường <b>{e.get('b')}</b> "
                             f"d={e.get('d')}cm</span>")
            elif kind == "RELEASE":
                lines.append(f"<span style='color:#4ADE80'>🟢 [{t}] <b>{r}</b> !K</span>")
            elif kind == "DEADLOCK":
                lines.append(f"<span style='color:#FB923C'>⚠️ [{t}] PHÁ DEADLOCK cho <b>{r}</b></span>")
            elif kind == "COLLISION":
                lines.append(f"<span style='color:#FF4D4D'><b>💥 [{t}] VA CHẠM THẬT {r} ↔ {e.get('b')} "
                             f"tại {e.get('at')}</b></span>")
                at = e.get("at") or [0, 0]
                self._collision_marks.append((at[0], at[1], t + 40))
            elif kind == "DELIVER":
                lines.append(f"<span style='color:#FBBF24'>📦 [{t}] <b>{r}</b> giao hàng (RFID xác nhận)</span>")
            elif kind == "BATCH":
                lines.append(f"<span style='color:#7DD3FC'>[{t}] {r} ← batch '{e.get('c')}'</span>")
            elif kind == "RESEND":
                lines.append(f"<span style='color:#C084FC'>↻ [{t}] gửi lại batch cho {r}</span>")
            elif kind == "LOST":
                lines.append(f"<span style='color:#C084FC'>✖ [{t}] MẤT BATCH {r}</span>")
            elif kind == "COMM_LOST":
                lines.append(f"<span style='color:#94A3B8'>📵 [{t}] <b>{r}</b> MẤT KẾT NỐI</span>")
            elif kind == "COMM_BACK":
                lines.append(f"<span style='color:#CBD5E1'>📶 [{t}] <b>{r}</b> nối lại</span>")
        if lines:
            self.events_view.append("<br>".join(lines))

    def _on_select_robot(self):
        rows = self.table.selectionModel().selectedRows()
        self.map_view.selected = self.names[rows[0].row()] if rows else None
        self.map_view.update()

    def closeEvent(self, event):
        if self.process is not None:
            if QMessageBox.question(self, "Đang chạy", "Phiên đang chạy. Kết thúc và xuất DATA rồi thoát?") \
                    != QMessageBox.StandardButton.Yes:
                event.ignore()
                return
            self._send("stop")
            self.process.waitForFinished(15000)
        event.accept()


def main():
    app = QApplication(sys.argv)
    window = SimLabWindow()
    window.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
