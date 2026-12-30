"""Tab DÒNG VẬT TƯ: bản đồ lưu lượng vật tư trên từng đoạn đường và bảng theo vật tư / trạm sản xuất."""
import math

from PyQt6.QtCore import QPointF, QRectF, Qt
from PyQt6.QtGui import QColor, QFont, QPainter, QPen, QPolygonF
from PyQt6.QtWidgets import (QComboBox, QHBoxLayout, QHeaderView, QLabel, QTableWidget, QTableWidgetItem, QToolTip,
                             QVBoxLayout, QWidget)

from config import settings
from ui.map_symbols import draw_charger, draw_fault, draw_forbidden, draw_waiting, grid_geometry
from ui.style import COMBO

INK, MUTED, ROAD = QColor("#1A1A1A"), QColor("#52525B"), QColor("#E1E4E8")
LIGHT, DARK = QColor("#9EC5F4"), QColor("#0D366B")         # một tông xanh: nhạt = ít, đậm = nhiều
LABELS = 5                                                 # chỉ ghi số ở từng này đoạn đông nhất


def number(value):
    return f"{value:.1f}".replace(".", ",")


class FlowMap(QWidget):
    def __init__(self, fleet):
        super().__init__()
        self.fleet = fleet
        self.flows, self.top = {}, 2.0
        self.setMouseTracking(True)
        self.setMinimumSize(420, 360)

    def show_flows(self, flows):
        self.flows = flows
        # Thang không co nhỏ hơn 2 kiện/phút, để lúc vắng một chuyến lẻ không vẽ thành đường đông.
        self.top = max([2.0] + [sum(by.values()) for by in flows.values()])
        self.update()

    def _place(self):
        self.cell, self.off_x, self.off_y = grid_geometry(
            self.width(), self.height() - 44, settings.GRID_W, settings.GRID_H, 0.05, 24)

    def _at(self, node):
        return QPointF(self.off_x + node[0] * self.cell, self.off_y + (settings.GRID_H - 1 - node[1]) * self.cell)

    def style_of(self, rate):
        """(bề rộng nét, màu) theo lưu lượng."""
        share = min(1.0, rate / self.top)
        blend = [round(a + (b - a) * share) for a, b in zip(LIGHT.getRgb()[:3], DARK.getRgb()[:3])]
        return 2 + share * max(5.0, self.cell * 0.2), QColor(*blend)

    def labelled(self):
        """Các đoạn đông nhất được ghi số, bỏ đoạn quá gần đoạn đã ghi (cùng dòng xe, số như nhau)."""
        chosen = []
        for edge, by in sorted(self.flows.items(), key=lambda item: (-sum(item[1].values()), item[0])):
            middle = [(edge[0][i] + edge[1][i]) / 2 for i in (0, 1)]
            if all(math.dist(middle, other) >= 2.5 for _, other in chosen):
                chosen.append((edge, middle))
            if len(chosen) == LABELS:
                break
        return [edge for edge, _ in chosen]

    def paintEvent(self, _event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        painter.fillRect(self.rect(), QColor("#FFFFFF"))
        self._place()
        traffic, radius = self.fleet.traffic_mgr, max(8, int(self.cell * 0.24))
        for node in settings.FORBIDDEN_NODES:
            at = self._at(node)
            draw_forbidden(painter, at.x(), at.y(), self.cell)
        painter.setPen(QPen(ROAD, 2))
        for x in range(settings.GRID_W):
            for y in range(settings.GRID_H):
                for target, _ in traffic.get_valid_neighbors(x, y):
                    painter.drawLine(self._at((x, y)), self._at(target))
        for edge, by in sorted(self.flows.items(), key=lambda item: sum(item[1].values())):
            width, color = self.style_of(sum(by.values()))
            a, b = map(self._at, edge)
            painter.setPen(QPen(color, width, Qt.PenStyle.SolidLine, Qt.PenCapStyle.FlatCap))
            painter.drawLine(a, b)
            self._arrow(painter, a, b, width, color)
        painter.setPen(QPen(QColor("#DC2626"), 4, Qt.PenStyle.DashLine))
        for a, b in traffic.closed_edges:
            painter.drawLine(self._at(a), self._at(b))
        for nodes, draw in ((settings.CHARGING_NODES, draw_charger), (settings.WAITING_NODES, draw_waiting)):
            for node in nodes:
                at = self._at(node)
                draw(painter, at.x(), at.y(), radius)
        for index, node in enumerate(settings.PICKUP_NODES):
            self._station(painter, self._at(node), settings.material_of(node).split()[-1], radius, True)
        for address, cells in settings.CONFIG_DELIVERY_LOCATIONS.items():
            for node in cells:
                self._station(painter, self._at(node), str(address), radius * 0.85, False)
        if self.fleet.station_faults is not None:
            for node in self.fleet.station_faults.down:
                at = self._at(node)
                draw_fault(painter, at.x(), at.y(), radius)
        for edge in self.labelled():
            self._label(painter, *map(self._at, edge), number(sum(self.flows[edge].values())))
        self._legend(painter)

    def _arrow(self, painter, a, b, width, color):
        size, dx, dy = 3 + width * 0.8, b.x() - a.x(), b.y() - a.y()
        length = math.hypot(dx, dy) or 1
        ux, uy = dx / length, dy / length
        tip = QPointF((a.x() + b.x()) / 2 + ux * size, (a.y() + b.y()) / 2 + uy * size)
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(color)
        painter.drawPolygon(QPolygonF([tip, QPointF(tip.x() - ux * 2 * size - uy * size, tip.y() - uy * 2 * size + ux * size),
                                       QPointF(tip.x() - ux * 2 * size + uy * size, tip.y() - uy * 2 * size - ux * size)]))

    def _station(self, painter, at, text, radius, warehouse):
        box = QRectF(at.x() - radius, at.y() - radius, radius * 2, radius * 2)
        painter.setPen(QPen(INK, 1.5))
        painter.setBrush(QColor("#FFFFFF"))
        painter.drawEllipse(box) if warehouse else painter.drawRect(box)
        painter.setFont(QFont("Segoe UI", max(7, int(radius * 0.7)), QFont.Weight.Bold))
        painter.drawText(box, Qt.AlignmentFlag.AlignCenter, text)

    def _label(self, painter, a, b, text):
        painter.setFont(QFont("Segoe UI", 9, QFont.Weight.Bold))
        size = painter.fontMetrics().size(0, text)
        # Đặt cạnh đoạn đường, không đè lên nét vẽ và mũi tên.
        x, y = (a.x() + b.x()) / 2, (a.y() + b.y()) / 2
        if abs(b.x() - a.x()) > abs(b.y() - a.y()):
            y += self.cell * 0.36
        else:
            x += self.cell * 0.2 + size.width() / 2
        box = QRectF(x - size.width() / 2 - 3, y - size.height() / 2, size.width() + 6, size.height())
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(QColor(255, 255, 255, 235))
        painter.drawRoundedRect(box, 3, 3)
        painter.setPen(INK)
        painter.drawText(box, Qt.AlignmentFlag.AlignCenter, text)

    def _legend(self, painter):
        y, x = self.height() - 26, 24
        painter.setFont(QFont("Segoe UI", 9))
        for share in (0.25, 0.5, 1.0):
            width, color = self.style_of(self.top * share)
            painter.setPen(QPen(color, width, Qt.PenStyle.SolidLine, Qt.PenCapStyle.FlatCap))
            painter.drawLine(QPointF(x, y), QPointF(x + 30, y))
            painter.setPen(MUTED)
            painter.drawText(QPointF(x + 36, y + 4), number(self.top * share))
            x += 68
        painter.drawText(QPointF(x, y + 4), "kiện/phút   ·   ○ kho (chữ = vật tư)   ·   □ ô trả (số = trạm sản xuất)")

    def segment_at(self, point):
        """Đoạn đường có hàng gần con trỏ nhất (trong 12 điểm ảnh), hoặc None."""
        self._place()
        best = None
        for edge in self.flows:
            a, b = map(self._at, edge)
            dx, dy = b.x() - a.x(), b.y() - a.y()
            t = max(0.0, min(1.0, ((point.x() - a.x()) * dx + (point.y() - a.y()) * dy) / (dx * dx + dy * dy)))
            gap = math.hypot(point.x() - a.x() - t * dx, point.y() - a.y() - t * dy)
            if gap <= 12 and (best is None or gap < best[0]):
                best = gap, edge
        return best and best[1]

    def describe(self, edge):
        by = self.flows[edge]
        lines = [f"{edge[0]} → {edge[1]}: {number(sum(by.values()))} kiện/phút"]
        return "\n".join(lines + [f"{name}: {number(rate)}" for name, rate in sorted(by.items(), key=lambda i: (-i[1], i[0]))])

    def mouseMoveEvent(self, event):
        edge = self.segment_at(event.position())
        if edge:
            QToolTip.showText(event.globalPosition().toPoint(), self.describe(edge), self)
        else:
            QToolTip.hideText()


def make_table(headers):
    widget = QTableWidget(0, len(headers))
    widget.setHorizontalHeaderLabels(headers)
    widget.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
    widget.verticalHeader().hide()
    widget.verticalHeader().setDefaultSectionSize(26)
    widget.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
    widget.setStyleSheet("QTableWidget { background-color: #FFFFFF; color: #1A1A1A; gridline-color: #EEF0F2; }"
                         "QHeaderView::section { background-color: #F1F5F9; color: #1A1A1A; border: none; padding: 5px; }")
    return widget


def fill(widget, rows):
    """Cột đầu canh trái, cột số canh phải; dòng cuối là tổng, in đậm."""
    widget.setRowCount(len(rows))
    for i, row in enumerate(rows):
        for j, value in enumerate(row):
            item = QTableWidgetItem(str(value))
            item.setTextAlignment((Qt.AlignmentFlag.AlignRight if j else Qt.AlignmentFlag.AlignLeft)
                                  | Qt.AlignmentFlag.AlignVCenter)
            font = item.font()
            font.setBold(i == len(rows) - 1)
            item.setFont(font)
            widget.setItem(i, j, item)


class FlowPage(QWidget):
    def __init__(self, fleet):
        super().__init__()
        self.flow = None
        self.setAttribute(Qt.WidgetAttribute.WA_StyledBackground, True)
        self.setStyleSheet("FlowPage { background-color: #EBF1F6; } QLabel { color: #1A1A1A; }")
        layout, left, right = QHBoxLayout(self), QVBoxLayout(), QVBoxLayout()
        self.material = QComboBox()
        self.material.setStyleSheet(COMBO)
        self.material.addItem("Tất cả vật tư", None)
        for pickup in settings.PICKUP_NODES:
            self.material.addItem(settings.material_of(pickup), settings.material_of(pickup))
        self.material.currentIndexChanged.connect(self.refresh)
        self.material.setMinimumWidth(170)
        self.summary = QLabel("Chưa có phiên vận hành")
        top = QHBoxLayout()
        top.addWidget(QLabel("Hiển thị:"))
        top.addWidget(self.material)
        top.addWidget(self.summary, 1)
        left.addLayout(top)
        self.map = FlowMap(fleet)
        left.addWidget(self.map, 1)
        self.materials = make_table(["Vật tư", "Kho", "Chờ lấy", "Đang chở", "Đã giao", "Kiện/phút", "Đúng hạn"])
        self.stations = make_table(["Trạm SX", "Chờ nhận", "Đang đến", "Đã nhận", "Kiện/phút"])
        self.station_title = QLabel()
        right.addWidget(QLabel("<b>Theo vật tư</b>"))
        right.addWidget(self.materials, 10)
        right.addWidget(self.station_title)
        right.addWidget(self.stations, 14)
        layout.addLayout(left, 3)
        layout.addLayout(right, 2)
        self.refresh()

    def refresh(self):
        chosen = self.material.currentData()
        self.station_title.setText(f"<b>Theo trạm sản xuất</b> · {self.material.currentText().lower() if chosen is None else chosen}")
        if self.flow is None:
            return
        flow, q = self.flow, self.flow.queue
        self.map.show_flows(flow.segments(chosen))
        rows = flow.by_material()
        ok, due = q.on_time()
        percent = lambda value: "—" if value is None else f"{value:.0f}%"
        total = ["Tổng", "", *(sum(r[k] for r in rows) for k in (2, 3, 4)), number(sum(r[5] for r in rows)),
                 percent(100 * ok / due if due else None)]
        fill(self.materials, [[*r[:5], number(r[5]), percent(r[6])] for r in rows] + [total])
        rows = flow.by_station(chosen)
        fill(self.stations, [[f"Trạm {r[0]}", *r[1:4], number(r[4])] for r in rows]
             + [["Tổng", *(sum(r[k] for r in rows) for k in (1, 2, 3)), number(sum(r[4] for r in rows))]])
        span = f"{settings.FLOW_WINDOW_S // 60} phút gần nhất" if flow.minutes >= settings.FLOW_WINDOW_S / 60 else f"{flow.minutes * 60:.0f} giây gần nhất"
        self.summary.setText(f"Lưu lượng xe có hàng trong {span} · phiên đã chạy {q.elapsed_s:.0f} giây"
                             + ("" if q.active and q.fleet.order_queue is q else " · đã kết thúc"))
