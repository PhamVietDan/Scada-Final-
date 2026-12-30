"""Cấu hình dùng chung: tìm thư mục phần mềm, đọc bản đồ, quy đổi ô lưới <-> mét.

Ô (gx, gy) -> (gx*cell_m, gy*cell_m); hướng N=+Y, E=+X; yaw ROS 0=+X, ngược chiều kim đồng hồ.
"""
import json
import math
import os
from pathlib import Path

WORLD = 'agv_warehouse'
DEFAULT_MAP = 'map scada.json'          # trùng settings.SIM_DEFAULT_MAP của phần mềm
CARGO_SIZE = 0.16            # cạnh thùng hàng (m)
TRAY_Z = 0.231 + CARGO_SIZE / 2     # tâm thùng khi nằm trên khay robot
SHELF_OFFSET = 0.72         # kệ/trạm cách tâm ô bao nhiêu phần cạnh ô
SHELF_Z = 0.68              # tâm thùng khi nằm trên kệ
HEADING_YAW = {'E': 0.0, 'N': math.pi / 2, 'W': math.pi, 'S': -math.pi / 2}
DIR = {'N': (0, 1), 'E': (1, 0), 'S': (0, -1), 'W': (-1, 0)}
LEFT = {'N': 'W', 'W': 'S', 'S': 'E', 'E': 'N'}
RIGHT = {'N': 'E', 'E': 'S', 'S': 'W', 'W': 'N'}


def find_app(explicit=None):
    candidates = [Path(p) for p in (explicit, os.environ.get('AGV_APP_PATH')) if p]
    candidates += Path(__file__).resolve().parents
    for c in candidates:
        if (c / 'core' / 'fleet_manager.py').is_file() and (c / 'main.py').is_file():
            return c.resolve()
    raise FileNotFoundError('Không tìm thấy thư mục phần mềm. Đặt AGV_APP_PATH hoặc app_path:=...')


def resolve_map(app, name):
    p = Path(name or DEFAULT_MAP).expanduser()
    if not p.is_absolute():
        p = Path(app) / p
    if not p.is_file():
        raise FileNotFoundError(f'Không thấy bản đồ: {p}')
    return p


def load_map(path):
    return json.loads(Path(path).read_text(encoding='utf-8'))


def grid_size(data):
    size = data.get('grid_size', 11)
    return int(data.get('grid_width', size)), int(data.get('grid_height', size))


def parking_pose(index, cell):
    """Chỗ đỗ ngoài tường cho robot chưa được phần mềm sử dụng: (x, y) mét."""
    return index * 0.6, -(1.2 * cell + 0.6)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))
