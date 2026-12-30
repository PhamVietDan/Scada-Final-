"""Bảng alarm theo mức của HMI.

  NẶNG        hệ thống mất năng lực, cần người xử lý: hết pin, kẹt tuyến, deadlock, lỗi trạm, mất liên lạc,
              vào vùng cấm. Cả trang nháy đỏ kèm còi tới khi được xác nhận; đã xác nhận mà chưa hết lỗi thì đỏ đứng yên.
  CẢNH BÁO    cần chú ý, hệ thống vẫn chạy: pin thấp, quá tải, tuyến đang khóa.
  THÔNG TIN   xảy ra thường xuyên, tự hết: xung đột tuyến. Mặc định không hiện."""
from PyQt6.QtCore import QTimer, Qt, pyqtSignal
from PyQt6.QtGui import QBrush, QColor, QGuiApplication
from PyQt6.QtWidgets import (QAbstractItemView, QCheckBox, QComboBox, QHBoxLayout, QHeaderView, QLabel, QPushButton, QTableWidget,
                             QTableWidgetItem, QVBoxLayout, QWidget)

from ui.siren import Siren
from ui.style import COMBO

SEVERE, WARNING, INFO = 2, 1, 0
NAMES = {SEVERE: "NẶNG", WARNING: "CẢNH BÁO", INFO: "THÔNG TIN"}
SHOWN = 200                 # số dòng tối đa trong bảng; file CSV vẫn đủ
FLASH_MS = 500


class AlarmPanel(QWidget):
    title_changed = pyqtSignal(str)

    def __init__(self, page):
        super().__init__()
        self.page = page                    # cả trang ALARM nháy theo
        page.setObjectName("alarmPage")
        page.setAttribute(Qt.WidgetAttribute.WA_StyledBackground, True)
        self.records, self.running, self.rows, self.lit = [], False, [], False
        self.look = self.title = None
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        self.banner = QLabel()
        self.banner.setWordWrap(True)
        self.banner.setMinimumHeight(74)
        layout.addWidget(self.banner)
        self.level = QComboBox()
        self.level.setStyleSheet(COMBO)
        for text, least in (("Nặng và cảnh báo", WARNING), ("Chỉ lỗi nặng", SEVERE), ("Tất cả (gồm xung đột tuyến)", INFO)):
            self.level.addItem(text, least)
        self.level.currentIndexChanged.connect(lambda _: self.refresh())
        self.one, self.all = QPushButton("Xác nhận dòng đang chọn"), QPushButton("Xác nhận tất cả")
        self.one.clicked.connect(self.acknowledge)
        self.all.clicked.connect(self.acknowledge_all)
        for button in (self.one, self.all):
            button.setStyleSheet("QPushButton { background-color: #0A4B8F; color: white; border-radius: 6px;"
                                 " padding: 7px 12px; font-weight: bold; }")
        bar = QHBoxLayout()
        self.sound = QCheckBox("Còi báo")
        self.sound.setChecked(True)
        self.sound.setToolTip("Còi kêu khi có lỗi nặng chưa xác nhận")
        self.sound.toggled.connect(lambda _: self.paint())
        self.siren = Siren()
        self.audible = QGuiApplication.platformName() != "offscreen"       # chạy kiểm thử không màn hình: không kêu
        for widget in (self.level, self.sound, self.one, self.all):
            bar.addWidget(widget)
        layout.addLayout(bar)
        self.table = QTableWidget(0, 6)
        self.table.setHorizontalHeaderLabels(["Mức", "Phát sinh (s)", "Nội dung", "Trạng thái", "Phục hồi (s)", "Xác nhận"])
        self.table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.table.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        self.table.verticalHeader().hide()
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.ResizeToContents)
        self.table.horizontalHeader().setSectionResizeMode(2, QHeaderView.ResizeMode.Stretch)
        self.table.setStyleSheet("QTableWidget { background-color: #FFFFFF; } QHeaderView::section "
                                 "{ background-color: #F1F5F9; color: #1A1A1A; }")
        layout.addWidget(self.table, 1)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.flash)
        self.timer.start(FLASH_MS)
        self.paint()

    # ------------------------------------------------------------------
    def active(self, level):
        return [r for r in self.records if r["end"] is None and r["level"] == level] if self.running else []

    def update_records(self, records, running):
        """Gọi mỗi tick; chỉ vẽ lại màu và biểu ngữ khi có thay đổi."""
        self.records, self.running = records, running
        self.paint()

    def flash(self):
        self.lit = not self.lit
        self.paint()

    def paint(self):
        severe, warning = self.active(SEVERE), self.active(WARNING)
        fresh = [r for r in severe if not r["ack"]]
        self.siren.set(bool(fresh) and self.sound.isChecked() and self.audible)
        if severe:
            strong = self.lit or not fresh
            back, page = ("#B91C1C", "#FCA5A5") if strong else ("#EF4444", "#FFFFFF")
            text = f"{len(severe)} LỖI NẶNG" + ("" if fresh else " (đã xác nhận, chưa phục hồi)")
            shown = [r["message"] for r in sorted(severe, key=lambda r: (r["ack"], -r["start"]))]
            text += "\n" + "\n".join(shown[:3]) + (f"\n… và {len(shown) - 3} lỗi khác" if len(shown) > 3 else "")
            size = 16
        elif warning:
            back, page, size = "#B45309", "#FFFFFF", 14
            text = f"{len(warning)} cảnh báo: " + "; ".join(r["message"] for r in warning)
        elif self.running:
            back, page, text, size = "#15803D", "#FFFFFF", "Hệ thống bình thường", 14
        else:
            total = sum(r["level"] == SEVERE for r in self.records)
            back, page, size = "#52525B", "#FFFFFF", 14
            text = f"Hệ thống đang dừng. Phiên vừa rồi có {total} lần lỗi nặng." if self.records else "Hệ thống chưa chạy"
        look = back, page, text, size
        if look != self.look:
            self.look = look
            self.banner.setText(text)
            self.banner.setStyleSheet(f"background-color: {back}; color: #FFFFFF; font-size: {size}px; font-weight: bold;"
                                      " border-radius: 8px; padding: 10px;")
            self.page.setStyleSheet(f"QWidget#alarmPage {{ background-color: {page}; }}")
        title = "ALARM"
        if severe:                          # thấy được từ các tab khác
            title = f"{'🔴' if self.lit or not fresh else '⚪'} ALARM ({len(severe)})"
        if title != self.title:
            self.title = title
            self.title_changed.emit(title)

    # ------------------------------------------------------------------
    def refresh(self):
        """Lỗi nặng đang xảy ra lên đầu, rồi tới cảnh báo đang xảy ra, rồi lịch sử mới nhất trước."""
        chosen = self.selected()
        least = self.level.currentData()
        self.rows = sorted((r for r in self.records if r["level"] >= least),
                           key=lambda r: (r["end"] is not None, -r["level"] if r["end"] is None else 0, -r["start"]))[:SHOWN]
        self.table.setRowCount(len(self.rows))
        self.table.clearSelection()
        for i, r in enumerate(self.rows):
            live = r["end"] is None
            state = "Đã phục hồi" if not live else "Đang lỗi" if self.running else "Chưa phục hồi khi dừng"
            back, ink = {SEVERE: ("#DC2626", "#FFFFFF") if live else ("#FEE2E2", "#7F1D1D"),
                         WARNING: ("#FDE68A", "#1A1A1A") if live else ("#FEF9E7", "#1A1A1A"),
                         INFO: ("#FFFFFF", "#52525B")}[r["level"]]
            for j, value in enumerate((NAMES[r["level"]], r["start"], r["message"], state,
                                       "—" if live else r["end"], "Đã xác nhận" if r["ack"] else "Chưa")):
                item = QTableWidgetItem(str(value))
                item.setBackground(QBrush(QColor(back)))
                item.setForeground(QBrush(QColor(ink)))
                self.table.setItem(i, j, item)
            if r is chosen:
                self.table.setCurrentCell(i, 0)
        self.paint()

    def selected(self):
        row = self.table.currentRow()
        return self.rows[row] if self.table.selectedItems() and 0 <= row < len(self.rows) else None

    def acknowledge(self):
        record = self.selected()
        if record is not None:
            record["ack"] = True
            self.refresh()

    def acknowledge_all(self):
        for record in self.records:
            record["ack"] = True
        self.refresh()
