# ============================================================
# SIMLAB | Tab DATA — theo trang DATA của HETHONG/Toàn (ui/data_page.py)
# ============================================================
"""Xem số liệu của MỘT phiên đã chạy: phiên lẻ (sim_runs/record + sim_runs/DATA) hoặc
một lần chạy của thực nghiệm (sim_runs/TN1/<đợt>/stats).

Giữ bố cục và 15 thông số (5 nhóm) như trang DATA của Toàn: Thông số hệ thống,
Từng robot, Tải trạm, Mật độ trên map (bản đồ tô 3x3 vùng + bảng, bấm để đối
chiếu). Bỏ STATS xe/gateway (số đếm ESP-NOW của phần cứng thật — mô phỏng không
có). Thêm tab "An toàn & nhiễu" riêng của nền tảng thực nghiệm: va chạm, phanh,
và các chỉ số bất định của Liu et al. 2021 (Table II)."""
import gzip
import json
from pathlib import Path

from PyQt6.QtCore import QRectF, Qt, pyqtSignal
from PyQt6.QtGui import QColor, QFont, QPen
from PyQt6.QtWidgets import (QComboBox, QHBoxLayout, QHeaderView, QLabel, QPushButton, QSizePolicy,
                             QTableWidget, QTableWidgetItem, QTabWidget, QVBoxLayout, QWidget)

from simlab.storage import ROOT as RUNS_ROOT

METRIC_GROUPS = (
    ('Hiệu năng vận hành tổng hệ thống', ('makespan', 'throughput', 'response', 'empty_distance', 'total_distance', 'success', 'pending')),
    ('Chất lượng đường đi và tiêu hao năng lượng', ('trip_distance', 'stretch')),
    ('Hiệu năng xử lý', ('compute', 'replans')),
    ('Các thông số bất định', ('deadlock', 'disconnect_rate', 'disconnected_robots')),
    ('Cân bằng tải', ('density', 'station_load')),
)
REGION_NAMES = {'1,1': 'Dưới trái', '1,2': 'Giữa trái', '1,3': 'Trên trái',
                '2,1': 'Dưới giữa', '2,2': 'Trung tâm', '2,3': 'Trên giữa',
                '3,1': 'Dưới phải', '3,2': 'Giữa phải', '3,3': 'Trên phải'}
STATE_NAMES = {'IDLE': 'Chờ lệnh', 'TO_PICKUP': 'Đi nhận hàng', 'PICKING': 'Đang nhận',
               'TO_DELIVERY': 'Đi trả hàng', 'DROPPING': 'Đang trả', 'OFFLINE': 'Mất kết nối'}


def grouped_metrics(records):
    by_key = {record['key']: record for record in records}
    rows = []
    for title, keys in METRIC_GROUPS:
        members = [by_key.pop(key) for key in keys if key in by_key]
        if members:
            rows.append({'section': title})
            rows.extend(members)
    return rows


def _map_header(trace_path):
    try:
        with gzip.open(trace_path, 'rt', encoding='utf-8') as stream:
            return json.loads(stream.readline())
    except (OSError, ValueError):
        return None


def list_data_sessions():
    """[(nhãn, {'stats', 'trace', 'result'})] — phiên mới nhất trước."""
    out = []
    record = RUNS_ROOT / 'record'
    if record.exists():
        for directory in sorted(record.iterdir(), key=lambda p: p.stat().st_mtime, reverse=True):
            stats = RUNS_ROOT / 'DATA' / directory.name / 'statistics.json'
            if not stats.exists() or not (directory / 'motion.jsonl.gz').exists():
                continue
            label = directory.name
            result = directory / 'result.json'
            try:
                r = json.loads(result.read_text(encoding='utf-8'))
                if 'noise_label' in r:
                    label += (f"  ·  {r.get('grid_w', r['grid_n'])}×{r.get('grid_h', r['grid_n'])}, {r['robots']} xe, "
                              f"{'có' if r.get('local_avoidance', True) else 'không'} TVCCB, {r['noise_label']}, "
                              f"{r['sim_s']:.0f}s" + (' 💥' if r.get('collision') else ''))
            except (OSError, ValueError, KeyError):
                pass
            out.append((label, dict(stats=stats, trace=directory / 'motion.jsonl.gz', result=result)))
    tn1 = RUNS_ROOT / 'TN1'
    if tn1.exists():
        for batch in sorted(tn1.iterdir(), reverse=True):
            for stats in sorted((batch / 'stats').glob('*.json')) if (batch / 'stats').exists() else []:
                name = stats.stem
                result = batch / 'runs' / f'{name}.json'
                label = f'TN1 {batch.name} · {name}'
                try:
                    r = json.loads(result.read_text(encoding='utf-8'))
                    label = (f"TN1 {batch.name} · {r['config']} mức {r['level']} seed {r['seed']} · " +
                             (f"💥 va chạm @ {r['collision_s'] / 60:.1f} phút" if r['collided']
                              else f"chạy đủ {r['operating_s'] / 3600:.2f} giờ"))
                except (OSError, ValueError, KeyError):
                    pass
                out.append((label, dict(stats=stats, trace=batch / 'traces' / f'{name}.jsonl.gz', result=result)))
    return out


class DensityMapView(QWidget):
    """Bản đồ thật + lớp tô 9 vùng (đúng cách chia của Toàn: chia đều độ dài thực
    0..n-1 của mỗi trục thành 3 phần)."""
    region_selected = pyqtSignal(str)

    def __init__(self, parent=None):
        super().__init__(parent)
        from simlab.ui import ReplayMapView
        self.view = ReplayMapView(self)
        self.view.paintEvent = self._paint
        self.view.mousePressEvent = self._press
        self.view.setMouseTracking(True)
        self.view.mouseMoveEvent = self._move
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addWidget(self.view)
        self.records = {}
        self.selected_region = None
        self.region_rects = {}
        self.setMinimumSize(300, 300)

    def set_map(self, header):
        self.view.set_map(header or {})
        if not header:
            self.view.map = None

    def set_data(self, records):
        self.records = {record['region']: record for record in records}
        self.view.update()

    def select_region(self, region):
        self.selected_region = region
        self.view.update()

    def _paint(self, event):
        from PyQt6.QtGui import QPainter
        view = self.view
        painter = QPainter(view)
        view.paint_scene(painter)
        if view.map:
            cols, rows, cell, ox, oy = view.geometry_params()
            marks_x = [(cols - 1) * part / 3 for part in range(4)]
            marks_y = [(rows - 1) * part / 3 for part in range(4)]
            maximum = max((r['share_pct'] for r in self.records.values()), default=0)
            self.region_rects = {}
            for x in range(3):
                for y in range(3):
                    region = f'{x + 1},{y + 1}'
                    rect = QRectF(ox + marks_x[x] * cell, oy + (rows - 1 - marks_y[y + 1]) * cell,
                                  (marks_x[x + 1] - marks_x[x]) * cell, (marks_y[y + 1] - marks_y[y]) * cell)
                    self.region_rects[region] = rect
                    record = self.records.get(region)
                    share = record['share_pct'] if record else 0
                    if maximum and share:
                        painter.fillRect(rect, QColor(245, 126, 30, round(20 + 110 * share / maximum)))
                    painter.setPen(QPen(QColor('#0A4B8F'), 1, Qt.PenStyle.DashLine))
                    painter.setBrush(Qt.BrushStyle.NoBrush)
                    painter.drawRect(rect)
                    if record and rect.width() > 48 and rect.height() > 36:
                        text = f'{share:.1f}%'
                        painter.setFont(QFont('Segoe UI', max(9, min(15, int(min(rect.width(), rect.height()) / 10))),
                                              QFont.Weight.Bold))
                        label = painter.fontMetrics().boundingRect(text)
                        box = QRectF(rect.center().x() - label.width() / 2 - 6, rect.center().y() - label.height() / 2 - 3,
                                     label.width() + 12, label.height() + 6)
                        painter.fillRect(box, QColor(255, 255, 255, 225))
                        painter.setPen(QColor('#0A4B8F'))
                        painter.drawText(box, Qt.AlignmentFlag.AlignCenter, text)
            selected = self.region_rects.get(self.selected_region)
            if selected is not None:
                painter.setPen(QPen(QColor('#0068BC'), 3))
                painter.setBrush(Qt.BrushStyle.NoBrush)
                painter.drawRect(selected.adjusted(2, 2, -2, -2))
        painter.end()

    def _press(self, event):
        if event.button() == Qt.MouseButton.LeftButton:
            for region, rect in self.region_rects.items():
                if rect.contains(event.position()):
                    self.select_region(region)
                    self.region_selected.emit(region)
                    return

    def _move(self, event):
        for region, rect in self.region_rects.items():
            if rect.contains(event.position()):
                record = self.records.get(region)
                self.view.setToolTip(REGION_NAMES[region] + (f" — {record['share_pct']:.3f}%" if record else ''))
                return
        self.view.setToolTip('')


class DataPage(QWidget):
    COLUMNS = {
        'metrics': ('Thông số hệ thống', ['Thông số', 'Giá trị', 'Đơn vị', 'Cách tính / ghi chú'],
                    ('name', 'value', 'unit', 'note')),
        'robots': ('Từng robot', ['Robot', 'Đã giao (đơn)', 'Quãng đường (cm)', 'Chạy không tải (cm)',
                                  'Chuyến trung bình (cm)', 'Hệ số kéo dài (lần)', 'Tái lập kế hoạch'],
                   ('name', 'delivered_orders', 'distance_cm', 'empty_distance_cm', 'average_trip_cm',
                    'stretch_factor', 'replans')),
        'stations': ('Tải trạm', ['Loại trạm', 'Tọa độ (x, y)', 'Bận (s)', 'Mức tải (%)'],
                     ('kind', 'coordinate', 'busy_s', 'utilization_pct')),
        'density': ('Mật độ trên map', ['Vùng', 'Hiện diện (xe·s)', 'Xe trung bình', 'Tỷ trọng (%)'],
                    ('region', 'robot_seconds', 'average_robots', 'share_pct')),
        'safety': ('An toàn & nhiễu', ['Mục', 'Giá trị', 'Ghi chú'], ('name', 'value', 'note')),
    }

    def __init__(self, parent=None):
        super().__init__(parent)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(10, 10, 10, 10)
        bar = QHBoxLayout()
        bar.addWidget(QLabel('Phiên:'))
        self.cb_sessions = QComboBox()
        self.cb_sessions.setMinimumWidth(420)
        bar.addWidget(self.cb_sessions, 1)
        load = QPushButton('Nạp')
        load.setProperty('class', 'primary')
        load.clicked.connect(self.load_current)
        bar.addWidget(load)
        refresh = QPushButton('Làm mới')
        refresh.setProperty('class', 'secondary')
        refresh.clicked.connect(self.refresh_sessions)
        bar.addWidget(refresh)
        layout.addLayout(bar)
        heading = QHBoxLayout()
        self.status = QLabel('Chọn một phiên rồi bấm Nạp. Số liệu lấy từ statistics.json đã xuất khi phiên kết thúc.')
        self.status.setWordWrap(True)
        heading.addWidget(self.status, 1)
        self.delivered_total = QLabel('Tổng hàng đã giao đúng: —')
        self.delivered_total.setStyleSheet('font-weight:bold;color:#0A4B8F;')
        self.delivered_total.setToolTip('Số đơn đã trả xong đúng ô trong phiên; bằng tổng cột Đã giao của từng xe.')
        heading.addWidget(self.delivered_total)
        layout.addLayout(heading)

        self.tabs = QTabWidget()
        layout.addWidget(self.tabs, 1)
        self.tables = {}
        self.density_records = []
        for key, (title, columns, _fields) in self.COLUMNS.items():
            table = QTableWidget(0, len(columns))
            table.setHorizontalHeaderLabels(columns)
            table.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
            table.setAlternatingRowColors(True)
            table.verticalHeader().hide()
            table.setSizePolicy(QSizePolicy.Policy.Preferred, QSizePolicy.Policy.Expanding)
            self.tables[key] = table
            if key in ('metrics', 'safety'):
                header = table.horizontalHeader()
                header.setSectionResizeMode(QHeaderView.ResizeMode.Interactive)
                header.setStretchLastSection(True)
                self.tabs.addTab(table, title)
            elif key == 'density':
                page = QWidget()
                page_layout = QVBoxLayout(page)
                note = QLabel('Màu cam đậm hơn = xe tập trung nhiều hơn trong cả phiên. '
                              'Bấm vùng trên map hoặc dòng trong bảng để đối chiếu.')
                note.setWordWrap(True)
                page_layout.addWidget(note)
                self.density_map = DensityMapView(page)
                self.density_map.region_selected.connect(self._select_density_row)
                table.currentCellChanged.connect(self._select_density_region)
                row = QHBoxLayout()
                row.setSpacing(12)
                row.addWidget(self.density_map, 1)
                row.addWidget(table, 0)
                page_layout.addLayout(row, 1)
                self.tabs.addTab(page, title)
            else:
                page = QWidget()
                page_layout = QHBoxLayout(page)
                page_layout.setContentsMargins(0, 0, 0, 0)
                page_layout.addWidget(table)
                page_layout.addStretch(1)
                self.tabs.addTab(page, title)
        self.refresh_sessions()

    # ------------------------------------------------------------------
    def refresh_sessions(self):
        current = self.cb_sessions.currentText()
        self.cb_sessions.clear()
        for label, paths in list_data_sessions():
            self.cb_sessions.addItem(label, paths)
        index = self.cb_sessions.findText(current)
        if index >= 0:
            self.cb_sessions.setCurrentIndex(index)

    def load_current(self):
        paths = self.cb_sessions.currentData()
        if paths:
            self.load(paths, self.cb_sessions.currentText())

    def load(self, paths, label=''):
        try:
            data = json.loads(Path(paths['stats']).read_text(encoding='utf-8'))
        except (OSError, ValueError) as error:
            self.status.setText(f'Không đọc được số liệu: {error}')
            return
        result = {}
        try:
            result = json.loads(Path(paths['result']).read_text(encoding='utf-8'))
        except (OSError, ValueError):
            pass
        header = _map_header(paths['trace'])
        self.density_map.set_map(header)
        self.density_records = data.get('density', [])
        self.density_map.set_data(self.density_records)
        total = data.get('calculation_context', {}).get('delivered_orders')
        self.delivered_total.setText('Tổng hàng đã giao đúng: ' + ('—' if total is None else str(total)))
        title = (header or {}).get('algorithm_label', '')
        noise = (header or {}).get('noise_label', '')
        self.status.setText(f'{label}\n{title} · {noise} · DATA: {Path(paths["stats"]).parent}')
        stations = [dict(s, coordinate=f"({s['x']}, {s['y']})") for s in data.get('stations', [])]
        self._fill('metrics', grouped_metrics(data.get('metrics', [])), data)
        self._fill('robots', data.get('robots', []), data)
        self._fill('stations', stations, data)
        self._fill('density', self.density_records, data)
        self._fill('safety', self._safety_rows(result, header), data)

    @staticmethod
    def _safety_rows(r, header):
        """Gom từ result.json (phiên lẻ) hoặc dòng runs/<tên>.json (TN1)."""
        def get(*keys):
            for key in keys:
                if r.get(key) is not None:
                    return r[key]
            return None
        collision = r.get('collision')
        if collision is None and r.get('collided'):
            collision = {'time_s': r.get('collision_s'), 'robots': (r.get('collision_robots') or '').split('-'),
                         'at': r.get('collision_at'), 'states': (r.get('collision_states') or '').split('-')}
        rows = [
            {'section': 'Phiên'},
            dict(name='Cấu hình thuật toán', value=(header or {}).get('algorithm_label') or get('algorithm_label'),
                 note='TVCCB = tránh va chạm cục bộ'),
            dict(name='Mức nhiễu', value=(header or {}).get('noise_label') or get('noise_label'),
                 note='Liu et al., IEEE T-ASE 2021, Table I'),
            dict(name='Thời gian vận hành', value=get('sim_s', 'operating_s'), unit='s',
                 note='Đồng hồ mô phỏng; dừng sớm nếu va chạm'),
            dict(name='Lý do kết thúc', value={'duration': 'Hết thời gian', 'collision': 'VA CHẠM',
                                               'target_orders': 'Đủ số đơn mục tiêu', 'stopped': 'Người dùng dừng'}
                 .get(get('reason'), get('reason'))),
            {'section': 'An toàn'},
            dict(name='Va chạm', value=('Không' if not collision else
                                        f"{'–'.join(collision['robots'])} lúc {collision['time_s']:.1f}s tại {collision['at']}"),
                 note='Thân xe chồng lấn; va chạm đầu tiên kết thúc phiên'),
            dict(name='Trạng thái 2 xe lúc va chạm', value=' / '.join(STATE_NAMES.get(s, s) for s in collision['states'])
                 if collision and collision.get('states') else None),
            dict(name='Số lần phanh (!B)', value=get('brake_decisions'), note='Do tránh va chạm cục bộ quyết định'),
            dict(name='Số lần nhả theo khoảng cách', value=get('distance_releases', 'releases')),
            dict(name='Số lần phá deadlock', value=get('deadlock_breaks'),
                 note='Xe bị phanh quá ngưỡng (40s) mà xe chặn nó cũng đang phanh'),
            {'section': 'Nhiễu (Table II, Liu et al. 2021)'},
            dict(name='Số lần trễ chuyển động', value=get('motion_delay_events')),
            dict(name='AveMoDelayN', value=get('ave_mo_delay_n'), note='Số xe đang trễ trung bình mỗi bước'),
            dict(name='MaxMoDelayN', value=get('max_mo_delay_n'), note='Số xe trễ cùng lúc nhiều nhất'),
            dict(name='Số lần mất kết nối', value=get('disconnect_events', 'comm_disconnects')),
            dict(name='AveCommLostN', value=get('ave_comm_lost_n'), note='Số xe mất kết nối trung bình mỗi bước'),
            dict(name='MaxCommLostN', value=get('max_comm_lost_n'), note='Số xe mất kết nối cùng lúc nhiều nhất'),
            dict(name='MaxCommLostT', value=get('max_comm_lost_steps'), unit='bước',
                 note='Lần mất kết nối dài nhất (1 bước = 1 hành động kế hoạch)'),
            dict(name='AveTaskWaitT', value=get('ave_task_wait_s'), unit='s', note='Đơn xuất hiện → lấy hàng'),
            dict(name='AveTaskAccomT', value=get('ave_task_accom_s'), unit='s', note='Đơn xuất hiện → giao xong'),
        ]
        for row in rows:
            if 'unit' in row and row.get('value') is not None and isinstance(row['value'], (int, float)):
                row['value'] = f"{row['value']:.2f} {row.pop('unit')}"
        return rows

    def _fill(self, key, records, data):
        table = self.tables[key]
        names = self.COLUMNS[key][2]
        table.clearSpans()
        table.clearContents()
        table.setRowCount(len(records))
        for row, record in enumerate(records):
            if 'section' in record:
                item = QTableWidgetItem(record['section'])
                font = item.font()
                font.setBold(True)
                item.setFont(font)
                item.setForeground(QColor('#0A4B8F'))
                item.setBackground(QColor('#E7EFF9'))
                item.setFlags(Qt.ItemFlag.ItemIsEnabled)
                table.setItem(row, 0, item)
                table.setSpan(row, 0, 1, table.columnCount())
                continue
            for column, name in enumerate(names):
                value = record.get(name)
                text = 'Chưa có dữ liệu' if value is None else f'{value:.3f}' if isinstance(value, float) else str(value)
                if value is None and record.get('key') == 'makespan':
                    text = 'Không áp dụng (đơn liên tục)'
                elif value is None and record.get('key') == 'deadlock':
                    text = 'Chưa có tình huống chờ'
                if isinstance(value, dict):
                    if 'probability_pct' in value:
                        def fmt(v, unit):
                            return 'chưa có dữ liệu' if v is None else f'{v:.3f} {unit}'
                        text = (f"Mất: {fmt(value['probability_pct'], '%')}\n"
                                f"Tần suất: {fmt(value['frequency_per_robot_hour'], 'lần/xe·giờ')}\n"
                                f"Kết nối lại: {fmt(value['reconnect_pct'], '%')}")
                    else:
                        text = f"{value['robots']} xe — lâu nhất {value['longest_s']:.3f} s"
                if name == 'kind':
                    text = {'pickup': 'Nhận hàng', 'delivery': 'Trả hàng'}.get(text, text)
                elif name == 'region':
                    text = REGION_NAMES.get(text, text)
                item = QTableWidgetItem(text)
                item.setToolTip(record.get('note') or text)
                if key not in ('metrics', 'safety'):
                    item.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
                table.setItem(row, column, item)
        if key in ('metrics', 'safety'):
            table.resizeColumnToContents(0)
            table.resizeColumnToContents(1)
            table.resizeRowsToContents()
        else:
            table.resizeColumnsToContents()
            width = sum(table.columnWidth(i) for i in range(table.columnCount())) + 28
            table.setMinimumWidth(width)
            table.setMaximumWidth(width)

    def _select_density_row(self, region):
        for row, record in enumerate(self.density_records):
            if record['region'] == region:
                self.tables['density'].setCurrentCell(row, 0)
                self.tables['density'].selectRow(row)
                break

    def _select_density_region(self, row, *_):
        if 0 <= row < len(self.density_records):
            self.density_map.select_region(self.density_records[row]['region'])
