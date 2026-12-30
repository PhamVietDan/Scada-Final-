# ============================================================
# UET | NCKH 2026 | BỘ THIẾT KẾ BẢN ĐỒ ROBOT (AGV MAP EDITOR TOOL)
# ============================================================
import os
import json
from PyQt6.QtWidgets import (
    QWidget, QFrame, QLabel, QPushButton, QLineEdit, QVBoxLayout, 
    QHBoxLayout, QFileDialog, QMessageBox, QComboBox,
    QSpinBox, QRadioButton, QButtonGroup, QGraphicsView, QGraphicsScene
)
from PyQt6.QtGui import QPainter, QColor, QPen, QBrush, QFont, QPolygonF
from PyQt6.QtCore import Qt, QPoint, QPointF, QRect, QRectF, pyqtSignal

from config import settings
from config.map_rules import check_routes
from ui.map_symbols import draw_charger, draw_forbidden, draw_waiting, grid_geometry

class MapEditorWindow(QWidget):
    """Cửa sổ thiết kế bản đồ kéo thả trực quan PyQt6 (AGV Map Editor)."""
    # Signal phát ra khi người dùng áp dụng bản đồ mới thiết kế
    map_applied = pyqtSignal(str) 

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setWindowModality(Qt.WindowModality.ApplicationModal)
        self.setWindowTitle("Bộ Thiết Kế Bản Đồ Hệ Thống Robot")
        self.resize(1100, 750)
        self.setStyleSheet("""
            QWidget {
                background-color: #EBF1F6;
                font-family: 'Segoe UI';
                color: #1A1A1A;
            }
            QFrame#toolbox_card {
                background-color: #FFFFFF;
                border: 1px solid #E4E4E7;
                border-radius: 16px;
            }
            QLabel {
                background-color: transparent;
                color: #1A1A1A;
            }
            QRadioButton {
                background-color: transparent;
                color: #1A1A1A;
                font-size: 12px;
                padding: 4px;
            }
            QSpinBox {
                background-color: #FFFFFF;
                border: 1px solid #D4D4D8;
                border-radius: 6px;
                padding: 4px;
                color: #1A1A1A;
            }
            QComboBox {
                background-color: #FFFFFF;
                border: 1px solid #D4D4D8;
                border-radius: 4px;
                padding: 4px;
                color: #1A1A1A;
            }
            QComboBox QAbstractItemView {
                background-color: #FFFFFF;
                color: #1A1A1A;
                border: 1px solid #D4D4D8;
                selection-background-color: #0A4B8F;
                selection-color: #FFFFFF;
            }
        """)
        
        # Dữ liệu bản đồ thiết kế
        self.grid_width = 11       # số ô ngang (chiều dài)
        self.grid_height = 11      # số ô dọc (chiều rộng)
        self.pickup_nodes = []     # Danh sách tọa độ (x,y)
        self.delivery_nodes = []   # Danh sách tọa độ (x,y)
        self.start_poses = {}      # dict {"ESP1": [x,y, heading]}
        self.directed_edges = []   # Danh sách dict [{"from": (x,y), "to": (x,y)}]
        self.forbidden_nodes = []  # Vùng cấm: danh sách ô (x,y)
        self.charging_nodes = []   # Trạm sạc: danh sách ô (x,y)
        self.waiting_nodes = []    # Vùng đệm chờ sạc: danh sách ô (x,y)
        
        # Trạng thái tương tác chuột trên Canvas
        self.active_tool = "pickup" # "pickup", "delivery", "edge", "spawn"
        self.selected_heading = "N" # "N", "S", "E", "W"
        self.selected_delivery_cell = 1 # 1 đến 12
        self.drag_start_node = None # Node khởi đầu khi kéo thả vẽ Edge
        
        self.init_ui()
        self.reset_layout()
        self.load_current_map()
        self.set_tool("pickup")

    def init_ui(self):
        main_layout = QHBoxLayout(self)
        main_layout.setContentsMargins(15, 15, 15, 15)
        main_layout.setSpacing(15)
        
        # ============================================================
        # 1. CỘT TRÁI: TOOLBOX & PALETTE CONTROL (25% Chiều rộng)
        # ============================================================
        toolbox = QFrame(self)
        toolbox.setObjectName("toolbox_card")
        toolbox.setStyleSheet("""
            QFrame#toolbox_card {
                background-color: #FFFFFF;
                border: 1px solid #E4E4E7;
                border-radius: 16px;
            }
        """)
        toolbox_layout = QVBoxLayout(toolbox)
        toolbox_layout.setContentsMargins(15, 15, 15, 15)
        toolbox_layout.setSpacing(9)
        
        # Tiêu đề bộ thiết kế
        lbl_title = QLabel("CÔNG CỤ THIẾT KẾ", toolbox)
        lbl_title.setFont(QFont("Segoe UI", 12, QFont.Weight.Bold))
        lbl_title.setStyleSheet("color: #0A4B8F;")
        toolbox_layout.addWidget(lbl_title)
        
        # Kích thước lưới
        grid_ctrl_layout = QHBoxLayout()
        self.spin_width, self.spin_height = QSpinBox(toolbox), QSpinBox(toolbox)
        for text, spin, tip in (("Dài:", self.spin_width, "Số ô theo chiều ngang"),
                                ("Rộng:", self.spin_height, "Số ô theo chiều dọc")):
            lbl_grid = QLabel(text, toolbox)
            lbl_grid.setFont(QFont("Segoe UI", 9, QFont.Weight.Bold))
            spin.setRange(5, 25)
            spin.setValue(11)
            spin.setToolTip(tip)
            spin.setSuffix(" ô")
            spin.setKeyboardTracking(False)      # gõ xong mới đổi, không cắt bản đồ giữa chừng
            spin.valueChanged.connect(self.on_grid_size_changed)
            spin.setStyleSheet("QSpinBox { background-color: #FFFFFF; border: 1px solid #D4D4D8; border-radius: 6px; padding: 4px; }")
            grid_ctrl_layout.addWidget(lbl_grid)
            grid_ctrl_layout.addWidget(spin, 1)
        toolbox_layout.addLayout(grid_ctrl_layout)
        
        # Vùng chọn Palette vẽ
        lbl_palette = QLabel("Chọn đối tượng vẽ:", toolbox)
        lbl_palette.setFont(QFont("Segoe UI", 9, QFont.Weight.Bold))
        lbl_palette.setStyleSheet("color: #555555;")
        toolbox_layout.addWidget(lbl_palette)
        
        self.btn_pickup = QPushButton(" Đặt Trạm nhận ", toolbox)
        self.btn_pickup.clicked.connect(lambda: self.set_tool("pickup"))
        toolbox_layout.addWidget(self.btn_pickup)
        
        # Trạm giao + Tùy chọn chỉ số địa chỉ
        delivery_ctrl = QVBoxLayout()
        self.btn_delivery = QPushButton(" Đặt Trạm giao ", toolbox)
        self.btn_delivery.clicked.connect(lambda: self.set_tool("delivery"))
        delivery_ctrl.addWidget(self.btn_delivery)
        
        cell_select_row = QHBoxLayout()
        cell_select_row.setContentsMargins(20, 0, 0, 0)
        lbl_cell = QLabel("Mã ô (1-12):", toolbox)
        lbl_cell.setStyleSheet("color: #666666; font-size: 11px;")
        self.combo_cell = QComboBox(toolbox)
        self.combo_cell.addItems([str(i) for i in range(1, 13)])
        self.combo_cell.currentIndexChanged.connect(self.on_delivery_cell_changed)
        self.combo_cell.setStyleSheet("QComboBox { background-color: #FFFFFF; border: 1px solid #D4D4D8; border-radius: 4px; font-size: 11px; }")
        cell_select_row.addWidget(lbl_cell)
        cell_select_row.addWidget(self.combo_cell)
        delivery_ctrl.addLayout(cell_select_row)
        toolbox_layout.addLayout(delivery_ctrl)
        
        # Vẽ đường di chuyển một chiều
        self.btn_edge = QPushButton(" Vẽ đường một chiều (Kéo thả)", toolbox)
        self.btn_edge.clicked.connect(lambda: self.set_tool("edge"))
        toolbox_layout.addWidget(self.btn_edge)
        
        # Đặt Robot xuất phát
        spawn_ctrl = QVBoxLayout()
        self.btn_spawn = QPushButton(" Đặt vị trí Robot (quy ước hướng)", toolbox)
        self.btn_spawn.clicked.connect(lambda: self.set_tool("spawn"))
        spawn_ctrl.addWidget(self.btn_spawn)
        
        heading_select_row = QHBoxLayout()
        heading_select_row.setContentsMargins(20, 0, 0, 0)
        lbl_head = QLabel("Hướng xuất phát:", toolbox)
        lbl_head.setStyleSheet("color: #666666; font-size: 11px;")
        self.combo_heading = QComboBox(toolbox)
        self.combo_heading.addItems(["Bắc (N)", "Nam (S)", "Đông (E)", "Tây (W)"])
        self.combo_heading.currentIndexChanged.connect(self.on_spawn_heading_changed)
        self.combo_heading.setStyleSheet("QComboBox { background-color: #FFFFFF; border: 1px solid #D4D4D8; border-radius: 4px; font-size: 11px; }")
        heading_select_row.addWidget(lbl_head)
        heading_select_row.addWidget(self.combo_heading)
        spawn_ctrl.addLayout(heading_select_row)
        toolbox_layout.addLayout(spawn_ctrl)
        
        self.btn_charger = QPushButton(" Đặt Trạm sạc", toolbox)
        self.btn_charger.clicked.connect(lambda: self.set_tool("charger"))
        toolbox_layout.addWidget(self.btn_charger)
        self.btn_waiting = QPushButton(" Đặt Vùng đệm (xuất phát / chờ / tránh kẹt)", toolbox)
        self.btn_waiting.clicked.connect(lambda: self.set_tool("waiting"))
        toolbox_layout.addWidget(self.btn_waiting)
        self.btn_forbidden = QPushButton(" Vẽ Vùng cấm (nhấp hoặc kéo)", toolbox)
        self.btn_forbidden.clicked.connect(lambda: self.set_tool("forbidden"))
        toolbox_layout.addWidget(self.btn_forbidden)
        self.lbl_hint = QLabel("", toolbox)
        self.lbl_hint.setWordWrap(True)
        self.lbl_hint.setStyleSheet("color: #B42318; font-size: 11px;")
        toolbox_layout.addWidget(self.lbl_hint)
        
        toolbox_layout.addStretch()
        
        # Các nút chức năng điều khiển thiết kế
        btn_validate = QPushButton(" Kiểm tra bản đồ", toolbox)
        btn_validate.setStyleSheet("background-color: #0A4B8F; color: white; border: none; border-radius: 6px; padding: 8px; font-weight: bold;")
        btn_validate.clicked.connect(self.on_validate_clicked)
        toolbox_layout.addWidget(btn_validate)
        
        btn_clear = QPushButton(" Xóa toàn bộ", toolbox)
        btn_clear.setStyleSheet("background-color: #D34545; color: white; border: none; border-radius: 6px; padding: 8px; font-weight: bold;")
        btn_clear.clicked.connect(self.reset_layout)
        toolbox_layout.addWidget(btn_clear)
        
        # Khung lưu/tải
        file_row = QHBoxLayout()
        btn_save = QPushButton(" Lưu thiết kế", toolbox)
        btn_save.setStyleSheet("background-color: #3AA867; color: white; border: none; border-radius: 6px; padding: 8px; font-weight: bold;")
        btn_save.clicked.connect(self.save_layout)
        
        btn_load = QPushButton(" Tải thiết kế", toolbox)
        btn_load.setStyleSheet("background-color: #E59232; color: white; border: none; border-radius: 6px; padding: 8px; font-weight: bold;")
        btn_load.clicked.connect(self.load_layout)
        
        file_row.addWidget(btn_save)
        file_row.addWidget(btn_load)
        toolbox_layout.addLayout(file_row)
        
        # Nút áp dụng ngay vào chương trình chạy
        self.btn_apply = QPushButton(" ÁP DỤNG LÊN SERVER", toolbox)
        self.btn_apply.setStyleSheet("background-color: #107C41; color: white; border: none; border-radius: 8px; padding: 12px; font-weight: bold; font-size: 12px;")
        self.btn_apply.clicked.connect(self.apply_layout_to_scada)
        toolbox_layout.addWidget(self.btn_apply)
        
        main_layout.addWidget(toolbox, 28)
        
        # ============================================================
        # 2. CỘT PHẢI: CANVAS HIỂN THỊ TRỰC QUAN (75% Chiều rộng)
        # ============================================================
        canvas_container = QFrame(self)
        canvas_container.setObjectName("canvas_card")
        canvas_container.setStyleSheet("""
            QFrame#canvas_card {
                background-color: #FFFFFF;
                border: 1px solid #E4E4E7;
                border-radius: 16px;
            }
        """)
        canvas_layout = QVBoxLayout(canvas_container)
        canvas_layout.setContentsMargins(10, 10, 10, 10)
        
        self.editor_view = MapEditorCanvas(self)
        canvas_layout.addWidget(self.editor_view)
        
        main_layout.addWidget(canvas_container, 72)
        
        # Đổ bóng Bento
        self.apply_shadow(toolbox, blur=15, opacity=8, dx=0, dy=4)
        self.apply_shadow(canvas_container, blur=15, opacity=8, dx=0, dy=4)

    def apply_shadow(self, widget, blur=12, opacity=12, dx=0, dy=3):
        from PyQt6.QtWidgets import QGraphicsDropShadowEffect
        shadow = QGraphicsDropShadowEffect(widget)
        shadow.setBlurRadius(blur)
        shadow.setColor(QColor(0, 0, 0, int(opacity * 2.55)))
        shadow.setOffset(dx, dy)
        widget.setGraphicsEffect(shadow)

    def reset_layout(self):
        """Khởi động hoặc đặt lại cấu trúc bản đồ trống."""
        self.pickup_nodes = []
        self.delivery_nodes = []
        self.start_poses = {}
        self.directed_edges = []
        self.forbidden_nodes = []
        self.charging_nodes = []
        self.waiting_nodes = []
        self.drag_start_node = None
        self.lbl_hint.clear()
        self.editor_view.update()

    def load_current_map(self):
        """Mở sẵn bản đồ hệ thống đang dùng để sửa tiếp, thay vì bắt đầu từ lưới trống."""
        if settings.custom_map_loaded and os.path.exists(settings.custom_map_path or ""):
            with open(settings.custom_map_path, 'r', encoding='utf-8') as f:
                self.set_layout_data(json.load(f))
            return
        from algorithms.traffic import TrafficManager
        traffic = TrafficManager(settings.GRID_N, settings.REMOVE_NODES)
        self.set_layout_data({
            "grid_width": settings.GRID_W,
            "grid_height": settings.GRID_H,
            "pickup_nodes": settings.PICKUP_NODES,
            "delivery_nodes": [[x, y, address] for address, nodes in settings.CONFIG_DELIVERY_LOCATIONS.items()
                               for x, y in nodes],
            "directed_edges": [{"from": (x, y), "to": target} for x in range(settings.GRID_W) for y in range(settings.GRID_H)
                               for target, _ in traffic.get_valid_neighbors(x, y)],
        })

    def set_tool(self, tool_name):
        self.active_tool = tool_name
        self.lbl_hint.clear()
        self.drag_start_node = None
        
        # Cập nhật style cho các nút bấm lựa chọn
        style_inactive = "background-color: #F4F4F5; color: #1A1A1A; border: 1px solid #D4D4D8; border-radius: 6px; padding: 8px;"
        
        self.btn_pickup.setStyleSheet(
            "background-color: #1D86FE; color: #FFFFFF; border: none; border-radius: 6px; padding: 8px; font-weight: bold;"
            if tool_name == "pickup" else style_inactive
        )
        self.btn_delivery.setStyleSheet(
            "background-color: #16A34A; color: #FFFFFF; border: none; border-radius: 6px; padding: 8px; font-weight: bold;"
            if tool_name == "delivery" else style_inactive
        )
        self.btn_edge.setStyleSheet(
            "background-color: #0A4B8F; color: #FFFFFF; border: none; border-radius: 6px; padding: 8px; font-weight: bold;"
            if tool_name == "edge" else style_inactive
        )
        self.btn_spawn.setStyleSheet(
            "background-color: #EA580C; color: #FFFFFF; border: none; border-radius: 6px; padding: 8px; font-weight: bold;"
            if tool_name == "spawn" else style_inactive
        )
        self.btn_charger.setStyleSheet(
            "background-color: #15803D; color: #FFFFFF; border: none; border-radius: 6px; padding: 8px; font-weight: bold;"
            if tool_name == "charger" else style_inactive
        )
        self.btn_waiting.setStyleSheet(
            "background-color: #FFFFFF; color: #116044; border: 2px dashed #116044; border-radius: 6px; padding: 8px; font-weight: bold;"
            if tool_name == "waiting" else style_inactive
        )
        self.btn_forbidden.setStyleSheet(
            "background-color: #FACC15; color: #1A1A1A; border: 2px solid #1A1A1A; border-radius: 6px; padding: 8px; font-weight: bold;"
            if tool_name == "forbidden" else style_inactive
        )

    def on_grid_size_changed(self, _value=None):
        """Đổi kích thước: giữ phần đang vẽ, chỉ bỏ những gì nằm ngoài lưới mới."""
        self.grid_width, self.grid_height = self.spin_width.value(), self.spin_height.value()

        def inside(node):
            return node[0] < self.grid_width and node[1] < self.grid_height

        stations = (len(self.pickup_nodes) + len(self.delivery_nodes) + len(self.charging_nodes)
                    + len(self.waiting_nodes) + len(self.start_poses))
        self.pickup_nodes = [n for n in self.pickup_nodes if inside(n)]
        self.delivery_nodes = [d for d in self.delivery_nodes if inside(d[0])]
        self.charging_nodes = [n for n in self.charging_nodes if inside(n)]
        self.waiting_nodes = [n for n in self.waiting_nodes if inside(n)]
        self.forbidden_nodes = [n for n in self.forbidden_nodes if inside(n)]
        self.start_poses = {name: pose for name, pose in self.start_poses.items() if inside(pose)}
        self.reorganize_robots()
        self.directed_edges = [e for e in self.directed_edges if inside(e["from"]) and inside(e["to"])]
        lost = stations - (len(self.pickup_nodes) + len(self.delivery_nodes) + len(self.charging_nodes)
                           + len(self.waiting_nodes) + len(self.start_poses))
        self.drag_start_node = None
        self.lbl_hint.setText(f"Đã bỏ {lost} trạm/xe nằm ngoài lưới mới." if lost else "")
        self.editor_view.update()

    def on_spawn_heading_changed(self, idx):
        headings = ["N", "S", "E", "W"]
        self.selected_heading = headings[idx]

    def on_delivery_cell_changed(self, idx):
        self.selected_delivery_cell = idx + 1

    def station_at(self, coord):
        """Tên trạm/vị trí xe đang nằm ở ô, hoặc None."""
        if coord in self.pickup_nodes:
            return "Trạm nhận"
        if any(c == coord for c, _ in self.delivery_nodes):
            return "Trạm giao"
        if coord in self.charging_nodes:
            return "Trạm sạc"
        if coord in self.waiting_nodes:
            return "Vùng đệm"
        if any((p[0], p[1]) == coord for p in self.start_poses.values()):
            return "vị trí Robot"
        return None

    def finish_zone_drag(self, x, y):
        """Vẽ vùng cấm hình chữ nhật từ ô bắt đầu kéo tới (x, y); vùng đã cấm hết thì xóa."""
        x0, y0 = self.drag_start_node
        self.drag_start_node = None
        cells = [(cx, cy) for cx in range(min(x0, x), max(x0, x) + 1) for cy in range(min(y0, y), max(y0, y) + 1)]
        free = [c for c in cells if not self.station_at(c)]
        if free and all(c in self.forbidden_nodes for c in free):
            self.forbidden_nodes = [c for c in self.forbidden_nodes if c not in free]
        else:
            self.forbidden_nodes += [c for c in free if c not in self.forbidden_nodes]
        skipped = len(cells) - len(free)
        self.lbl_hint.setText(f"Bỏ qua {skipped} ô đang có trạm hoặc xe. Muốn cấm ô đó, hãy xóa trạm trước."
                              if skipped else "")
        self.editor_view.update()

    def handle_node_click(self, x, y):
        """Nhấp chuột lên tọa độ node."""
        coord = (x, y)
        self.lbl_hint.clear()
        if coord in self.forbidden_nodes:
            self.lbl_hint.setText(f"Ô {coord} đang là vùng cấm.")
            return
        if self.active_tool in ("charger", "waiting"):
            nodes = self.charging_nodes if self.active_tool == "charger" else self.waiting_nodes
            if coord in nodes:
                nodes.remove(coord)
            elif self.station_at(coord) and not (
                    self.active_tool == "waiting" and self.station_at(coord) == "vị trí Robot"):
                self.lbl_hint.setText(f"Ô {coord} đang là {self.station_at(coord)}, hãy xóa trước.")
            else:
                nodes.append(coord)
            self.editor_view.update()
            return
        if coord in self.charging_nodes + self.waiting_nodes and not (
                self.active_tool == "spawn" and coord in self.waiting_nodes):      # đệm là chỗ xuất phát được
            self.lbl_hint.setText(f"Ô {coord} đang là {self.station_at(coord)}, hãy xóa trước.")
            return
        if self.active_tool == "pickup":
            # Đặt hoặc xóa trạm nhận
            if coord in self.pickup_nodes:
                self.pickup_nodes.remove(coord)
            else:
                if coord in [d_n[0] for d_n in self.delivery_nodes]:
                    # Xóa trạm giao trùng tọa độ
                    self.delivery_nodes = [d for d in self.delivery_nodes if d[0] != coord]
                self.pickup_nodes.append(coord)
                
        elif self.active_tool == "delivery":
            # Đặt hoặc xóa trạm giao hàng
            found = False
            for c_node, cell_num in list(self.delivery_nodes):
                if c_node == coord:
                    self.delivery_nodes.remove((c_node, cell_num))
                    found = True
                    break
            if not found:
                if coord in self.pickup_nodes:
                    self.pickup_nodes.remove(coord)
                self.delivery_nodes.append((coord, self.selected_delivery_cell))
                
        elif self.active_tool == "spawn":
            # Đặt hoặc xóa vị trí robot
            found_robot = None
            for r_name, r_pose in self.start_poses.items():
                if (r_pose[0], r_pose[1]) == coord:
                    found_robot = r_name
                    break
            if found_robot:
                del self.start_poses[found_robot]
                self.reorganize_robots()
            else:
                idx = len(self.start_poses) + 1
                r_name = f"ESP{idx}"
                self.start_poses[r_name] = [x, y, self.selected_heading]
                
        self.editor_view.update()

    def reorganize_robots(self):
        """Tự động đổi tên các robot dạng ESP1, ESP2, ESP3... sau khi xóa một xe."""
        poses = list(self.start_poses.values())
        self.start_poses = {}
        for i, pose in enumerate(poses, 1):
            self.start_poses[f"ESP{i}"] = pose

    def start_edge_drag(self, x, y):
        """Khởi động thao tác kéo thả vẽ Edge."""
        if self.active_tool == "edge":
            self.drag_start_node = (x, y)

    def finish_edge_drag(self, x, y):
        """Hoàn tất kéo thả vẽ Edge nối các Node."""
        print(f"[DEBUG EDITOR] finish_edge_drag: from={self.drag_start_node} to={(x, y)}")
        if self.active_tool == "edge" and self.drag_start_node:
            f = self.drag_start_node
            t = (x, y)
            
            if f == t:
                self.drag_start_node = None
                self.editor_view.update()
                return

            dx = t[0] - f[0]
            dy = t[1] - f[1]
            
            # Chỉ cho phép vẽ theo đường thẳng (ngang hoặc dọc)
            if dx == 0 or dy == 0:
                # Tạo danh sách các cặp node kế tiếp nhau trên đường đi
                segments = []
                if dx == 0: # Đường dọc
                    x_coord = f[0]
                    y_start, y_end = f[1], t[1]
                    step = 1 if y_start < y_end else -1
                    curr_y = y_start
                    while curr_y != y_end:
                        segments.append(((x_coord, curr_y), (x_coord, curr_y + step)))
                        curr_y += step
                else: # Đường ngang
                    y_coord = f[1]
                    x_start, x_end = f[0], t[0]
                    step = 1 if x_start < x_end else -1
                    curr_x = x_start
                    while curr_x != x_end:
                        segments.append(((curr_x, y_coord), (curr_x + step, y_coord)))
                        curr_x += step
                
                print(f"[DEBUG EDITOR] Calculated segments to draw: {segments}")
                
                # Nếu chỉ vẽ duy nhất 1 đoạn (độ dài 1) -> Giữ nguyên cơ chế click/toggled tắt-mở
                if len(segments) == 1:
                    seg_from, seg_to = segments[0]
                    edge_to_remove = None
                    for edge in self.directed_edges:
                        ef = tuple(edge["from"])
                        et = tuple(edge["to"])
                        if ef == seg_from and et == seg_to:
                            edge_to_remove = edge
                            break
                        elif ef == seg_to and et == seg_from:
                            edge_to_remove = edge
                            break
                    
                    if edge_to_remove:
                        self.directed_edges.remove(edge_to_remove)
                        # Nếu là cùng chiều cũ -> Xóa (Toggle off)
                        if tuple(edge_to_remove["from"]) == seg_from and tuple(edge_to_remove["to"]) == seg_to:
                            print(f"[DEBUG EDITOR] Toggled off segment: {seg_from} -> {seg_to}")
                            self.drag_start_node = None
                            self.editor_view.update()
                            return
                    
                    self.directed_edges.append({"from": seg_from, "to": seg_to})
                    print(f"[DEBUG EDITOR] Toggled on segment: {seg_from} -> {seg_to}")
                
                # Nếu vẽ đường dài nối nhiều nút (độ dài > 1) -> Luôn vẽ đè đứt đuôi (Overwrite brush)
                else:
                    for seg_from, seg_to in segments:
                        # 1. Tìm và xóa bất kỳ liên kết ngược chiều hay cùng chiều có sẵn tại phân đoạn này
                        edges_to_remove = []
                        for edge in self.directed_edges:
                            ef = tuple(edge["from"])
                            et = tuple(edge["to"])
                            if (ef == seg_from and et == seg_to) or (ef == seg_to and et == seg_from):
                                edges_to_remove.append(edge)
                        
                        for edge in edges_to_remove:
                            self.directed_edges.remove(edge)
                        
                        # 2. Thêm liên kết mới theo chiều kéo
                        self.directed_edges.append({"from": seg_from, "to": seg_to})
                    print(f"[DEBUG EDITOR] Painted {len(segments)} segments successfully.")
            else:
                print(f"[DEBUG EDITOR] Rejected: Drag must be strictly horizontal or vertical.")
                
            self.drag_start_node = None
            self.editor_view.update()

    def validate_map(self):
        """Xác thực các quy tắc bản đồ thiết kế."""
        if not self.pickup_nodes:
            return False, "Bản đồ bắt buộc phải có nhất 1 Trạm nhận hàng!"
        if not self.delivery_nodes:
            return False, "Bản đồ bắt buộc phải có ít nhất 1 Trạm giao hàng!"
            
        spawn_coords = [(pose[0], pose[1]) for pose in self.start_poses.values()]
        if len(spawn_coords) != len(set(spawn_coords)):
            return False, "Phát hiện có 2 Robot xuất phát trùng tại một tọa độ node!"
            
        active_nodes = set()
        for edge in self.directed_edges:
            active_nodes.add(tuple(edge["from"]))
            active_nodes.add(tuple(edge["to"]))
            
        for p in self.pickup_nodes:
            active_nodes.add(p)
        for d, _ in self.delivery_nodes:
            active_nodes.add(d)
        for (rx, ry, _) in self.start_poses.values():
            active_nodes.add((rx, ry))
        active_nodes.update(self.charging_nodes + self.waiting_nodes)
            
        if not active_nodes:
            return False, "Bản đồ chưa có bất kỳ tuyến đường giao thông (Edges) nào!"

        in_degrees = {node: 0 for node in active_nodes}
        out_degrees = {node: 0 for node in active_nodes}
        for edge in self.directed_edges:
            f = tuple(edge["from"])
            t = tuple(edge["to"])
            if f in out_degrees:
                out_degrees[f] += 1
            if t in in_degrees:
                in_degrees[t] += 1

        special_nodes = set(self.pickup_nodes)
        for d, _ in self.delivery_nodes:
            special_nodes.add(d)
        for (rx, ry, _) in self.start_poses.values():
            special_nodes.add((rx, ry))

        for node in active_nodes:
            if node not in special_nodes:
                if in_degrees.get(node, 0) == 0:
                    return False, f"Tọa độ {node} là nút di chuyển không có lối vào (Unreachable)!"
                if out_degrees.get(node, 0) == 0:
                    return False, f"Tọa độ {node} bị cụt đường, không có lối ra (Dead-end)!"

        adj = {node: set() for node in active_nodes}
        for edge in self.directed_edges:
            f = tuple(edge["from"])
            t = tuple(edge["to"])
            if f in adj and t in adj:
                adj[f].add(t)
                adj[t].add(f)
                
        visited = set()
        start_node = next(iter(active_nodes))
        queue = [start_node]
        visited.add(start_node)
        
        while queue:
            curr = queue.pop(0)
            for neighbor in adj[curr]:
                if neighbor not in visited:
                    visited.add(neighbor)
                    queue.append(neighbor)
                    
        if len(visited) < len(active_nodes):
            isolated_nodes = active_nodes - visited
            return False, f"Phát hiện có phân vùng bản đồ bị cô lập hoàn toàn tại tọa độ {next(iter(isolated_nodes))}!"

        error = check_routes(self.pickup_nodes, self.delivery_nodes, self.charging_nodes, spawn_coords,
                             self.directed_edges, self.forbidden_nodes, self.waiting_nodes)
        if error:
            return False, error
            
        return True, "Bản đồ hoàn toàn hợp lệ!"

    def on_validate_clicked(self):
        ok, msg = self.validate_map()
        if ok:
            QMessageBox.information(self, "Kiểm tra bản đồ", msg)
        else:
            QMessageBox.warning(self, "Lỗi kiểm tra bản đồ", msg)

    def layout_data(self):
        return {
            "grid_size": max(self.grid_width, self.grid_height),
            "grid_width": self.grid_width,
            "grid_height": self.grid_height,
            "pickup_nodes": self.pickup_nodes,
            "delivery_nodes": [[coord[0], coord[1], cell_id] for coord, cell_id in self.delivery_nodes],
            "start_poses": self.start_poses,
            "directed_edges": self.directed_edges,
            "forbidden_nodes": self.forbidden_nodes,
            "charging_nodes": self.charging_nodes,
            "waiting_nodes": self.waiting_nodes
        }

    def save_layout(self):
        """Lưu bản đồ ra file JSON."""
        ok, msg = self.validate_map()
        if not ok:
            QMessageBox.warning(self, "Lưu bản đồ", f"Không thể lưu bản đồ do chưa hợp lệ:\n{msg}")
            return
            
        filepath, _ = QFileDialog.getSaveFileName(
            self, "Lưu bản đồ tùy chỉnh", "", "JSON Files (*.json)"
        )
        if not filepath:
            return
            
        if not filepath.endswith(".json"):
            filepath += ".json"
            
        data = self.layout_data()
        
        try:
            with open(filepath, 'w', encoding='utf-8') as f:
                json.dump(data, f, indent=4, ensure_ascii=False)
            QMessageBox.information(self, "Lưu bản đồ", "Đã lưu bản đồ tùy chỉnh thành công!")
        except Exception as e:
            QMessageBox.critical(self, "Lỗi lưu bản đồ", f"Không thể lưu file bản đồ:\n{str(e)}")

    def load_layout(self):
        """Nạp bản đồ từ file JSON."""
        filepath, _ = QFileDialog.getOpenFileName(
            self, "Nạp bản đồ tùy chỉnh", "", "JSON Files (*.json)"
        )
        if not filepath:
            return
            
        try:
            with open(filepath, 'r', encoding='utf-8') as f:
                data = json.load(f)
            self.set_layout_data(data)
            QMessageBox.information(self, "Nạp bản đồ", "Nạp cấu hình bản đồ thành công!")
            
        except Exception as e:
            QMessageBox.critical(self, "Lỗi nạp bản đồ", f"Không thể nạp file bản đồ:\n{str(e)}")

    def set_layout_data(self, data):
        size = data.get("grid_size", 11)       # file cũ chỉ có grid_size: bản đồ vuông
        self.grid_width, self.grid_height = data.get("grid_width", size), data.get("grid_height", size)
        for spin, value in ((self.spin_width, self.grid_width), (self.spin_height, self.grid_height)):
            spin.blockSignals(True)
            spin.setRange(min(5, value), max(25, value))
            spin.setValue(value)
            spin.blockSignals(False)
        
        self.pickup_nodes = [tuple(n) for n in data.get("pickup_nodes", [])]
        
        self.delivery_nodes = []
        for item in data.get("delivery_nodes", []):
            if len(item) == 3:
                self.delivery_nodes.append(((item[0], item[1]), item[2]))
            else:
                self.delivery_nodes.append(((item[0], item[1]), 1))
                
        self.start_poses = data.get("start_poses", {})
        self.directed_edges = []
        for edge in data.get("directed_edges", []):
            self.directed_edges.append({
                "from": tuple(edge["from"]),
                "to": tuple(edge["to"])
            })
            
        self.forbidden_nodes = [tuple(n) for n in data.get("forbidden_nodes", [])]
        self.charging_nodes = [tuple(n) for n in data.get("charging_nodes", [])]
        self.waiting_nodes = [tuple(n) for n in data.get("waiting_nodes", [])]
        self.drag_start_node = None
        self.editor_view.update()

    def apply_layout_to_scada(self):
        """Áp dụng trực tiếp bản đồ lên HMI."""
        ok, msg = self.validate_map()
        if not ok:
            QMessageBox.warning(self, "Áp dụng bản đồ", f"Không thể áp dụng bản đồ:\n{msg}")
            return
            
        temp_path = os.path.join(os.path.dirname(__file__), "temp_map_editor_layout.json")
        data = self.layout_data()
        
        try:
            with open(temp_path, 'w', encoding='utf-8') as f:
                json.dump(data, f, indent=4, ensure_ascii=False)
            
            self.map_applied.emit(temp_path)
            QMessageBox.information(self, "Áp dụng bản đồ", "Áp dụng lên Server thành công!")
            self.close()
        except Exception as e:
            QMessageBox.critical(self, "Lỗi áp dụng", f"Không thể ghi file cấu hình tạm:\n{str(e)}")


class MapEditorCanvas(QWidget):
    """Vùng Canvas hiển thị lưới và vẽ tương tác kéo thả trực tiếp bằng tọa độ Widget pixel."""
    def __init__(self, editor):
        super().__init__()
        self.editor = editor
        self.setMouseTracking(True)
        self.setMinimumSize(450, 450)
        
        self.MARGIN = 40
        self.cell_size = 40

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        
        # Vẽ nền trắng tinh khôi
        painter.fillRect(self.rect(), QColor("#FFFFFF"))
        
        cols, rows = self.editor.grid_width, self.editor.grid_height
        self.cell_size, off_x, off_y = grid_geometry(self.width(), self.height(), cols, rows, 0.07, 20)
        
        for x, y in self.editor.forbidden_nodes:
            draw_forbidden(painter, off_x + x * self.cell_size, off_y + (rows - 1 - y) * self.cell_size, self.cell_size)

        # 1. Vẽ các đường Edge có hướng
        pen_edge = QPen(QColor("#0A4B8F"), 3, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap, Qt.PenJoinStyle.RoundJoin)
        painter.setPen(pen_edge)
        
        for edge in self.editor.directed_edges:
            fx, fy = edge["from"]
            tx, ty = edge["to"]
            
            px1 = off_x + fx * self.cell_size
            py1 = off_y + (rows - 1 - fy) * self.cell_size
            px2 = off_x + tx * self.cell_size
            py2 = off_y + (rows - 1 - ty) * self.cell_size
            
            painter.setPen(pen_edge)     # draw_arrow đổi bút vẽ sau mỗi đoạn
            painter.drawLine(int(px1), int(py1), int(px2), int(py2))
            self.draw_arrow(painter, px1, py1, px2, py2)

        # 2. Vẽ các Nodes tròn tương tác
        for x in range(cols):
            for y in range(rows):
                cx = off_x + x * self.cell_size
                cy = off_y + (rows - 1 - y) * self.cell_size
                coord = (x, y)
                
                if coord in self.editor.charging_nodes:
                    draw_charger(painter, cx, cy, 13)
                elif coord in self.editor.waiting_nodes and not any(
                        (p[0], p[1]) == coord for p in self.editor.start_poses.values()):
                    draw_waiting(painter, cx, cy, 13)
                elif coord in self.editor.pickup_nodes:
                    # Trạm nhận
                    idx = self.editor.pickup_nodes.index(coord) + 1
                    painter.setPen(QPen(QColor("#1D86FE"), 2))
                    painter.setBrush(QBrush(QColor("#D6E8FF")))
                    painter.drawEllipse(QPoint(int(cx), int(cy)), 13, 13)
                    
                    painter.setPen(QPen(QColor("#0A4B8F")))
                    painter.setFont(QFont("Segoe UI", 9, QFont.Weight.Bold))
                    painter.drawText(QRect(int(cx - 13), int(cy - 13), 26, 26), Qt.AlignmentFlag.AlignCenter, f"N{idx}")
                    
                elif any(c == coord for c, _ in self.editor.delivery_nodes):
                    # Trạm trả
                    cell_num = 1
                    for c_node, c_num in self.editor.delivery_nodes:
                        if c_node == coord:
                            cell_num = c_num
                            break
                            
                    painter.setPen(QPen(QColor("#16A34A"), 2))
                    painter.setBrush(QBrush(QColor("#DCFCE7")))
                    painter.drawEllipse(QPoint(int(cx), int(cy)), 13, 13)
                    
                    painter.setPen(QPen(QColor("#15803D")))
                    painter.setFont(QFont("Segoe UI", 9, QFont.Weight.Bold))
                    painter.drawText(QRect(int(cx - 13), int(cy - 13), 26, 26), Qt.AlignmentFlag.AlignCenter, f"T{cell_num}")
                    
                elif any((p[0], p[1]) == coord for p in self.editor.start_poses.values()):
                    # Spawn Robot
                    r_name = ""
                    r_heading = "N"
                    for name, pose in self.editor.start_poses.items():
                        if (pose[0], pose[1]) == coord:
                            r_name = name
                            r_heading = pose[2]
                            break
                            
                    if coord in self.editor.waiting_nodes:
                        draw_waiting(painter, cx, cy, 17)
                    painter.setPen(QPen(QColor("#EA580C"), 2))
                    painter.setBrush(QBrush(QColor("#FFEDD5")))
                    painter.drawEllipse(QPoint(int(cx), int(cy)), 13, 13)
                    
                    self.draw_robot_heading(painter, cx, cy, r_heading)
                    
                    painter.setPen(QPen(QColor("#C2410C")))
                    painter.setFont(QFont("Segoe UI", 8, QFont.Weight.Bold))
                    painter.drawText(QRect(int(cx - 13), int(cy - 13), 26, 26), Qt.AlignmentFlag.AlignCenter, r_name.replace("ESP", ""))
                elif coord not in self.editor.forbidden_nodes:
                    # Giao lộ trống
                    painter.setPen(Qt.PenStyle.NoPen)
                    painter.setBrush(QBrush(QColor("#CBD5E1")))
                    painter.drawEllipse(QPoint(int(cx), int(cy)), 5, 5)

        if self.editor.active_tool == "forbidden" and self.editor.drag_start_node:
            sx, sy = self.editor.drag_start_node
            start = QPoint(off_x + sx * self.cell_size, off_y + (rows - 1 - sy) * self.cell_size)
            painter.setPen(QPen(QColor("#1A1A1A"), 2, Qt.PenStyle.DashLine))
            painter.setBrush(Qt.BrushStyle.NoBrush)
            painter.drawRect(QRect(start, self.mapFromGlobal(self.cursor().pos())).normalized())

        # 3. Vẽ liên kết phụ tạm khi kéo thả
        if self.editor.active_tool == "edge" and self.editor.drag_start_node:
            f = self.editor.drag_start_node
            px1 = off_x + f[0] * self.cell_size
            py1 = off_y + (rows - 1 - f[1]) * self.cell_size
            
            cursor_pos = self.mapFromGlobal(self.cursor().pos())
            painter.setPen(QPen(QColor("#E59232"), 2, Qt.PenStyle.DashLine))
            painter.drawLine(QPoint(int(px1), int(py1)), cursor_pos)

    def draw_arrow(self, painter, x1, y1, x2, y2):
        mx = (x1 + x2) / 2.0
        my = (y1 + y2) / 2.0
        
        import math
        angle = math.atan2(y2 - y1, x2 - x1)
        
        arrow_size = 8
        arrow_angle = 0.5
        
        x_left = mx - arrow_size * math.cos(angle - arrow_angle)
        y_left = my - arrow_size * math.sin(angle - arrow_angle)
        x_right = mx - arrow_size * math.cos(angle + arrow_angle)
        y_right = my - arrow_size * math.sin(angle + arrow_angle)
        
        poly = QPolygonF()
        poly.append(QPointF(mx, my))
        poly.append(QPointF(x_left, y_left))
        poly.append(QPointF(x_right, y_right))
        
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(QBrush(QColor("#0A4B8F")))
        painter.drawPolygon(poly)

    def draw_robot_heading(self, painter, cx, cy, heading):
        import math
        angles = {"N": -math.pi/2, "S": math.pi/2, "E": 0, "W": math.pi}
        angle = angles.get(heading, -math.pi/2)
        
        offset = 11
        tx = cx + offset * math.cos(angle)
        ty = cy + offset * math.sin(angle)
        
        sz = 5
        x1 = tx - sz * math.cos(angle - 0.7)
        y1 = ty - sz * math.sin(angle - 0.7)
        x2 = tx - sz * math.cos(angle + 0.7)
        y2 = ty - sz * math.sin(angle + 0.7)
        
        poly = QPolygonF()
        poly.append(QPointF(tx, ty))
        poly.append(QPointF(x1, y1))
        poly.append(QPointF(x2, y2))
        
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(QBrush(QColor("#EA580C")))
        painter.drawPolygon(poly)

    def get_clicked_node(self, local_pos):
        cols, rows = self.editor.grid_width, self.editor.grid_height
        cell_size, off_x, off_y = grid_geometry(self.width(), self.height(), cols, rows, 0.07, 20)
        
        click_x = local_pos.x()
        click_y = local_pos.y()
        
        x_idx = round((click_x - off_x) / cell_size)
        y_idx = rows - 1 - round((click_y - off_y) / cell_size)
        
        print(f"[DEBUG CANVAS] get_clicked_node: click_pos=({click_x}, {click_y}), calc_idx=({x_idx}, {y_idx})")
        if 0 <= x_idx < cols and 0 <= y_idx < rows:
            node_x = off_x + x_idx * cell_size
            node_y = off_y + (rows - 1 - y_idx) * cell_size
            dist = math_distance(click_x, click_y, node_x, node_y)
            print(f"[DEBUG CANVAS] Node distance to ({x_idx}, {y_idx}) = {dist:.2f}px")
            if dist < 26:
                return x_idx, y_idx
        return None

    def mousePressEvent(self, event):
        local_pos = event.position().toPoint()
        clicked = self.get_clicked_node(local_pos)
        print(f"[DEBUG CANVAS] mousePressEvent: local_pos={local_pos}, clicked_node={clicked}")
        if clicked:
            x, y = clicked
            if self.editor.active_tool == "forbidden":
                self.editor.drag_start_node = (x, y)
            elif self.editor.active_tool == "edge":
                self.editor.start_edge_drag(x, y)
                print(f"[DEBUG CANVAS] Drag started from node ({x}, {y})")
            else:
                self.editor.handle_node_click(x, y)
        super().mousePressEvent(event)

    def mouseMoveEvent(self, event):
        if self.editor.active_tool in ("edge", "forbidden") and self.editor.drag_start_node:
            self.update()
        super().mouseMoveEvent(event)

    def mouseReleaseEvent(self, event):
        print(f"[DEBUG CANVAS] mouseReleaseEvent: drag_start={self.editor.drag_start_node}")
        if self.editor.active_tool == "edge" and self.editor.drag_start_node:
            local_pos = event.position().toPoint()
            clicked = self.get_clicked_node(local_pos)
            print(f"[DEBUG CANVAS] Drag released over node={clicked}")
            if clicked:
                self.editor.finish_edge_drag(clicked[0], clicked[1])
            else:
                self.editor.drag_start_node = None
                self.update()
        elif self.editor.active_tool == "forbidden" and self.editor.drag_start_node:
            clicked = self.get_clicked_node(event.position().toPoint())
            if clicked:
                self.editor.finish_zone_drag(*clicked)
            else:
                self.editor.drag_start_node = None
                self.update()
        super().mouseReleaseEvent(event)

def math_distance(x1, y1, x2, y2):
    import math
    return math.sqrt((x2 - x1) ** 2 + (y2 - y1) ** 2)
