# ============================================================
# SIMLAB | Bản đồ: chuẩn 11x11, sinh theo kích thước, hoặc file Map Editor
# ============================================================
"""Ba nguồn bản đồ cho một phiên:

  standard  — đúng map chuẩn 11x11 của hệ thật (settings mặc định, 36 UID RFID
              THẬT, luật làn mặc định của TrafficManager).
  generated — map N×N sinh theo ĐÚNG mẫu của map chuẩn, N = 3k+2 (11, 14, 17, ...).
  file      — JSON xuất từ Map Editor (định dạng load_custom_map của settings).

MẪU LÀN (giữ nguyên map chuẩn): cột x%3==0 đi XUỐNG, x%3==1 đi LÊN, x%3==2 là kệ;
hàng y%3==0 sang PHẢI, y%3==1 sang TRÁI, y%3==2 là kệ.

TRẠM NHẬN — ô nơi một làn kết thúc ở biên map, cách nhau 3 ô (cấu trúc 3k+2):
  dưới  (x, 0)    x%3==0   (cột đi xuống chạm đáy)
  trên  (x, N-1)  x%3==1   (cột đi lên chạm đỉnh)
  trái  (0, y)    y%3==1   (hàng đi sang trái chạm biên trái)
  phải  (N-1, y)  y%3==0   (hàng đi sang phải chạm biên phải)
  pickup_sides="tb" chỉ dùng trên/dưới như map chuẩn; "all" (mặc định) dùng cả
  4 cạnh: 32x32 có 44 trạm thay vì 22.

ĐỊA CHỈ GIAO — tổng quát hoá ĐÚNG cách đánh số của map chuẩn (đã kiểm khớp
CONFIG_DELIVERY_LOCATIONS của settings với N=11):
  - mỗi hàng kệ (y%3==2) là một PHÂN VÙNG NGANG; mỗi kệ có 4 ô giao (dưới, 2 bên, trên);
  - mỗi phân vùng chứa ĐỦ mọi địa chỉ: số địa chỉ = 4 × số kệ mỗi hàng;
  - đánh số ZÍC-ZẮC: phân vùng chẵn trái→phải, phân vùng lẻ phải→trái; trong một
    kệ: ô dưới, ô bên gặp trước theo chiều đánh số, ô bên còn lại, ô trên.
  N=11: 3 phân vùng × 12 địa chỉ (3x4). N=32: 10 phân vùng × 40 địa chỉ (10x4).

Hệ thật (settings.load_custom_map) chỉ nhận địa chỉ 1..12; apply_map dựng lại bảng
địa chỉ + thẻ RFID cho map nhiều địa chỉ hơn — CHỈ trong tiến trình mô phỏng,
không sửa code mode REAL.

Bản đồ được nạp vào config.settings TRƯỚC khi import thuật toán (worker lo)."""
import json
import os

LEGACY_ADDRESS_COUNT = 12   # load_custom_map của hệ thật chỉ nhận 1..12


def valid_generated_size(n):
    return isinstance(n, int) and n >= 11 and (n - 2) % 3 == 0


def is_intersection(x, y):
    """khaibao.h isIntersection: ô giao của 2 làn (đúng 64 điểm của map 11x11)."""
    return x % 3 != 2 and y % 3 != 2


def lane_edges(n):
    edges = []
    for x in range(n):
        for y in range(n):
            if x % 3 == 0 and y > 0:
                edges.append(((x, y), (x, y - 1)))            # cột đi xuống
            elif x % 3 == 1 and y < n - 1:
                edges.append(((x, y), (x, y + 1)))            # cột đi lên
            if y % 3 == 0 and x < n - 1:
                edges.append(((x, y), (x + 1, y)))            # hàng sang phải
            elif y % 3 == 1 and x > 0:
                edges.append(((x, y), (x - 1, y)))            # hàng sang trái
    return edges


def pickup_sides_nodes(n):
    """{cạnh: [ô trạm nhận]} theo thứ tự đi vòng quanh biên (ngược chiều kim đồng hồ)."""
    return {
        "bottom": [(x, 0) for x in range(n) if x % 3 == 0],
        "right": [(n - 1, y) for y in range(n) if y % 3 == 0],
        "top": [(x, n - 1) for x in reversed(range(n)) if x % 3 == 1],
        "left": [(0, y) for y in reversed(range(n)) if y % 3 == 1],
    }


def pickup_nodes(n, sides="all"):
    found = pickup_sides_nodes(n)
    if sides == "tb":                                   # đúng thứ tự map chuẩn
        return found["bottom"] + list(reversed(found["top"]))
    return found["bottom"] + found["right"] + found["top"] + found["left"]


def shelf_addresses(n):
    """{ô giao: địa chỉ} — xem docstring module (phân vùng ngang, zíc-zắc)."""
    shelves = [x for x in range(n) if x % 3 == 2 and x + 1 <= n - 2]
    bands = [y for y in range(n) if y % 3 == 2 and y + 1 <= n - 2]
    codes = {}
    for band, y in enumerate(bands):
        forward = band % 2 == 0
        for j, x in enumerate(shelves if forward else reversed(shelves)):
            near, far = ((x - 1, y), (x + 1, y)) if forward else ((x + 1, y), (x - 1, y))
            for k, cell in enumerate(((x, y - 1), near, far, (x, y + 1))):
                codes[cell] = 4 * j + k + 1
    return codes


def address_count(n):
    return 4 * len([x for x in range(n) if x % 3 == 2 and x + 1 <= n - 2])


def delivery_cells(n):
    return sorted(shelf_addresses(n))


def generate_map(n, pickup_sides="all"):
    """Map N×N theo mẫu map chuẩn → dict đúng định dạng Map Editor."""
    if not valid_generated_size(n):
        raise ValueError(f"Kích thước map phải là 3k+2 và >= 11 (11, 14, 17, 20, ...), nhận {n}")
    codes = shelf_addresses(n)
    pickups = pickup_nodes(n, pickup_sides)
    return {
        "grid_size": n, "grid_width": n, "grid_height": n, "cell_cm": 15.0,
        "lock_vehicle_scale": True,
        "pickup_nodes": [list(p) for p in pickups],
        "delivery_nodes": [[x, y, codes[(x, y)]] for x, y in sorted(codes)],
        "next_delivery_code": address_count(n) + 1,
        "start_poses": {},
        "directed_edges": [{"from": list(a), "to": list(b)} for a, b in lane_edges(n)],
        "generator": {"kind": "lane_pattern_3k+2", "version": 2, "n": n, "pickup_sides": pickup_sides,
                      "addresses": address_count(n), "bands": len([y for y in range(n) if y % 3 == 2 and y + 1 <= n - 2])},
    }


def load_map_file(path):
    with open(path, encoding="utf-8") as stream:
        data = json.load(stream)
    if "directed_edges" not in data or "grid_size" not in data:
        raise ValueError("File không phải bản đồ Map Editor (thiếu grid_size/directed_edges)")
    return data


def _extend_addresses(settings, map_data):
    """load_custom_map (mode REAL) bỏ địa chỉ > 12. Dựng lại bảng địa chỉ, danh sách ô
    giao và thẻ RFID (UID giả, cùng cách đặt tên của load_custom_map) cho mọi địa chỉ."""
    codes = sorted({int(item[2]) for item in map_data.get("delivery_nodes", []) if len(item) == 3})
    if not codes or max(codes) <= LEGACY_ADDRESS_COUNT:
        return
    locations = {code: [] for code in range(1, max(codes) + 1)}
    for item in map_data["delivery_nodes"]:
        if len(item) == 3:
            locations[int(item[2])].append((item[0], item[1]))
    settings.CONFIG_DELIVERY_LOCATIONS = locations
    settings.DELIVERY_NODES = [cell for cells in locations.values() for cell in cells]
    rfid, index = {}, 0
    for code, cells in locations.items():
        for i, coord in enumerate(cells):
            suffix = "ABC"[i] if i < 3 else f"_{i}"
            rfid[f"SIM{index:05d}"] = {"cell": code, "coord": coord, "address": code,
                                       "name": f"Ô giao {code}{suffix}"}
            index += 1
    settings.RFID_DELIVERY_MAP = rfid


def apply_map(kind, map_path=None):
    """Nạp bản đồ vào config.settings. Trả về module settings.

    standard: dùng nguyên settings mặc định (reset_to_default_map).
    generated/file: map_path là JSON trong thư mục phiên (bất biến)."""
    from config import settings
    if kind == "standard":
        settings.reset_to_default_map()
    else:
        if not map_path or not os.path.exists(map_path):
            raise ValueError(f"Không thấy file bản đồ phiên: {map_path}")
        if not settings.load_custom_map(map_path):
            raise ValueError("config.settings không nạp được bản đồ phiên")
        _extend_addresses(settings, load_map_file(map_path))
    return settings


def describe_current_map(traffic_mgr):
    """Hình học bản đồ ĐANG nạp (dùng cho header replay & giao diện)."""
    from config import settings
    n = settings.GRID_N
    edges = []
    for x in range(n):
        for y in range(n):
            for target, _ in traffic_mgr.get_valid_neighbors(x, y):
                edges.append([x, y, target[0], target[1]])
    deliveries = [[x, y, int(code)] for code, nodes in settings.CONFIG_DELIVERY_LOCATIONS.items()
                  for x, y in nodes]
    return {"grid_n": n, "grid_w": settings.GRID_W, "grid_h": settings.GRID_H, "cell_cm": 15.0,
            "pickup_nodes": [list(p) for p in settings.PICKUP_NODES],
            "delivery_nodes": deliveries,
            "edges": edges,
            "addresses": len([c for c, nodes in settings.CONFIG_DELIVERY_LOCATIONS.items() if nodes]),
            "custom": bool(settings.custom_map_loaded)}
