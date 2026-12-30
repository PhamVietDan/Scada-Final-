"""Ký hiệu bản đồ dùng chung cho HMI và Map Editor."""
from PyQt6.QtCore import QPointF, QRectF, Qt
from PyQt6.QtGui import QColor, QFont, QPainter, QPen


def grid_geometry(width, height, cols, rows, ratio, least):
    """Bản đồ cols x rows ô vuông, to nhất có thể và nằm giữa khung: (cạnh ô, gốc x, gốc y).

    Ô (x, y) vẽ tại (gốc x + x·cạnh, gốc y + (rows - 1 - y)·cạnh)."""
    margin = max(least, int(min(width, height) * ratio))
    cell = max(1, min((width - 2 * margin) // max(1, cols - 1), (height - 2 * margin) // max(1, rows - 1)))
    return cell, (width - cell * (cols - 1)) // 2, (height - cell * (rows - 1)) // 2


def draw_forbidden(painter, cx, cy, cell):
    """Ô vùng cấm: gạch chéo vàng đen. Các ô kề nhau liền thành một vùng."""
    box = QRectF(cx - cell / 2, cy - cell / 2, cell, cell)
    painter.save()
    painter.setRenderHint(QPainter.RenderHint.Antialiasing, False)   # không để hở viền giữa các ô
    painter.setClipRect(box)
    painter.fillRect(box, QColor("#FACC15"))
    step = cell / 2
    painter.setPen(QPen(QColor("#1A1A1A"), step * 0.35))
    for k in range(-1, 4):
        x = box.left() + (k - 1) * step
        painter.drawLine(QPointF(x, box.bottom() + step), QPointF(x + cell + 2 * step, box.top() - step))
    painter.restore()


def draw_charger(painter, cx, cy, radius):
    """Trạm sạc: ô vuông xanh lá có biểu tượng tia sét."""
    box = QRectF(cx - radius, cy - radius, radius * 2, radius * 2)
    painter.save()
    painter.setPen(QPen(QColor("#116044"), 2))
    painter.setBrush(QColor("#D9F5DD"))
    painter.drawRoundedRect(box, 4, 4)
    painter.setFont(QFont("Segoe UI", max(7, int(radius * 0.7)), QFont.Weight.Bold))
    painter.drawText(box, Qt.AlignmentFlag.AlignCenter, "⚡")
    painter.restore()


def draw_fault(painter, cx, cy, radius):
    """Trạm đang lỗi: gạch chéo đỏ đè lên ký hiệu trạm."""
    painter.save()
    for color, width in (("#FFFFFF", max(5, radius * 0.55)), ("#DC2626", max(3, radius * 0.3))):
        painter.setPen(QPen(QColor(color), width))
        painter.drawLine(QPointF(cx - radius, cy - radius), QPointF(cx + radius, cy + radius))
        painter.drawLine(QPointF(cx - radius, cy + radius), QPointF(cx + radius, cy - radius))
    painter.restore()


def draw_waiting(painter, cx, cy, radius):
    """Ô vùng đệm chờ sạc: ô vuông viền nét đứt, chữ C."""
    box = QRectF(cx - radius, cy - radius, radius * 2, radius * 2)
    painter.save()
    painter.setPen(QPen(QColor("#116044"), 2, Qt.PenStyle.DashLine))
    painter.setBrush(QColor("#FFFFFF"))
    painter.drawRoundedRect(box, 4, 4)
    painter.setFont(QFont("Segoe UI", max(7, int(radius * 0.7)), QFont.Weight.Bold))
    painter.drawText(box, Qt.AlignmentFlag.AlignCenter, "C")
    painter.restore()
