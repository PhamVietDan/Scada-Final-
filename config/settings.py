# ============================================================
# UET | NCKH 2026 | Cấu hình hệ thống Robot kho hàng — SOFTWARE V2
# Hợp nhất settings của bản Hardware (timing thực tế + MultiGateway + RFID map + tầng phanh)
# và bản Simulation (BENCHMARK_TICKS_LIMIT + VirtualRobotSim),
# cùng cơ chế nạp động bản đồ (Custom Map Loader từ Map Editor).
# ============================================================
import os
import json

from config.map_rules import usable_edges

# ============================================================
# CẤU HÌNH LƯỚI (GRID)
# ============================================================
GRID_W = GRID_H = 11   # Số ô ngang / dọc của bản đồ
GRID_N = 11            # Cạnh lớn hơn (khung vuông bao ngoài): ô ngoài GRID_W x GRID_H luôn thuộc REMOVE_NODES
SUB = 10

# ============================================================
# CẤU HÌNH TỌA ĐỘ VÀ BẢN ĐỒ MẶC ĐỊNH
# ============================================================
PICKUP_NODES = [(0, 0), (3, 0), (6, 0), (9, 0), (1, 10), (4, 10), (7, 10), (10, 10)]

# CẤU HÌNH 12 addresses giao hàng
CONFIG_DELIVERY_LOCATIONS = {
    1:  [(2, 1), (8, 4), (2, 7)],
    2:  [(1, 2), (9, 5), (1, 8)],
    3:  [(3, 2), (7, 5), (3, 8)],
    4:  [(2, 3), (8, 6), (2, 9)],
    5:  [(5, 1), (5, 4), (5, 7)],
    6:  [(4, 2), (6, 5), (4, 8)],
    7:  [(6, 2), (4, 5), (6, 8)],
    8:  [(5, 3), (5, 6), (5, 9)],
    9:  [(8, 1), (2, 4), (8, 7)],
    10: [(7, 2), (3, 5), (7, 8)],
    11: [(9, 2), (1, 5), (9, 8)],
    12: [(8, 3), (2, 6), (8, 9)],
}

DELIVERY_NODES = []
for locs in CONFIG_DELIVERY_LOCATIONS.values():
    DELIVERY_NODES.extend(locs)

REMOVE_NODES = set()
BLUE_NODES = set(PICKUP_NODES)

# Cấu hình các đường không link (mặc định)
SKIP_COLS = {2, 5, 8}
SKIP_ROWS = {2, 5, 8}

# ============================================================
# CẤU HÌNH THỜI GIAN (TIMING) — nhịp thực tế, khớp tốc độ robot thật
# ============================================================
LOGIC_INTERVAL_MS = 50   # Tốc độ xử lý logic (ms)
ANIM_MS = 10             # Tốc độ animation (ms)
UI_REFRESH_MS = 200      # Tốc độ cập nhật UI (ms)

# Tốc độ UART (baud) PC <-> ESP32 gateway
UART_BAUDRATE = 115200 

# ============================================================
# CẤU HÌNH ROBOT & VỊ TRÍ XUẤT PHÁT
# ============================================================
MAX_ROBOTS = 72
DEFAULT_ROBOT_COUNT = 8   # Số robot mặc định

HW_START_POSES = [
    ("ESP1", (0,  0,  'N')),
    ("ESP2", (3,  0,  'N')),
    ("ESP3", (6,  0,  'N')),
    ("ESP4", (9,  0,  'N')),
    ("ESP5", (1,  10, 'S')),
    ("ESP6", (4,  10, 'S')),
    ("ESP7", (7,  10, 'S')),
    ("ESP8", (10, 10, 'S')),
]

# PHÂN TRẠM GATEWAY — mỗi trạm là 1 ESP32 gateway trên 1 cổng COM riêng.
GATEWAY_STATIONS = [
    {"name": "GW1", "port": "COM6", "robots": ["ESP1", "ESP2", "ESP3", "ESP4"]},
    {"name": "GW2", "port": "COM8", "robots": ["ESP5", "ESP6", "ESP7", "ESP8"]},
]

WAIT_TIMER_PICK = 20     # Thời gian bốc hàng (ticks)
WAIT_TIMER_DROP = 20     # Thời gian trả hàng (ticks)
MAX_STUCK = 150          # Số tick tối đa trước khi replan

FRONT_LOOKAHEAD_CELLS = 2
CA_FOLLOW_GAP_CELLS = 1
CA_MAX_DEPTH = 60
CA_MAX_ALT_TARGETS = 2
REAL_ACTION_TICKS = 30
# Mode REAL dùng CHUNG bộ thuật toán của simlab (simlab/real_stack.py): CA* an toàn có
# đứng chờ, PSO tăng tốc, phá deadlock theo vòng chờ, lịch thời gian theo động học
# SimParams — để TN3 so sánh robot thật với mô phỏng trên cùng một thuật toán.
# False: bộ thuật toán gốc của mode REAL (CooperativePlanner + REAL_ACTION_TICKS).
REAL_USE_SIMLAB_ALGORITHMS = True

BRAKE_LOOKAHEAD_CELLS = 3
STEP_CM = 2.5
HW_SUB_STEPS = 6
CELL_CM = STEP_CM * HW_SUB_STEPS          # 15.0 cm mỗi ô
BRAKE_STOP_CM = 30
RELEASE_CM = 40

BATCH_ACK_TIMEOUT_TICKS = 8
BATCH_ACK_MAX_RETRIES = 1
ADG_DEADLOCK_TICKS = 800
RESERVATION_KEEP_ACTIONS = 2
DISCONNECT_TIMEOUT_S = 30
# Watchdog liên lạc (core/comm_watchdog.py):
#  - xe im lặng >= COMM_PROBE_INTERVAL_S thì server GỌI LẠI bằng HELLO (firmware trả
#    HELLO_OK ngay trong callback ESP-NOW, kể cả khi đang phanh/đứng chờ), lặp lại
#    mỗi COMM_PROBE_INTERVAL_S;
#  - im lặng >= COMM_SILENT_S: coi là MẤT LIÊN LẠC — không lập kế hoạch/không gửi
#    batch mới cho xe đó, tầng phanh luôn bắt xe KHÁC nhường nó;
#  - im lặng >= DISCONNECT_TIMEOUT_S và đứng yên: xe TREO -> thành VẬT CẢN TĨNH.
COMM_PROBE_INTERVAL_S = 1.0
COMM_SILENT_S = 2.5
PROBE_COMMAND = 'HELLO'
# Lệnh HUỶ BATCH (firmware robot cần hỗ trợ): mở khoá phanh, bỏ mọi lệnh chưa chạy,
# hành động đang dở thì làm nốt (chưa bắt đầu thì bỏ), rồi báo POSACK,x,y,h +
# BATCH_DONE (kể cả khi đang rảnh). Server dùng khi một xe bị treo chặn đường.
ABORT_COMMAND = '!R'
TEST_DURATION = 60

# Benchmark harness
BENCHMARK_TICKS_LIMIT = 4675
BENCHMARK_LOGIC_INTERVAL_MS = 13
BENCHMARK_ANIM_MS = 1
BENCHMARK_WAIT_TIMER_PICK = 5
BENCHMARK_WAIT_TIMER_DROP = 5
BENCHMARK_MAX_STUCK = 12

# ============================================================
# ROBOT ẢO (MÔ PHỎNG)
# ============================================================
VIRTUAL_MOVE_TICKS = 15   # 0.75 s/ô, gần động học mặc định SimLab
VIRTUAL_TURN_TICKS = 20   # 1 s/quay 90 độ
VIRTUAL_STARTUP_TICKS = 10
VIRTUAL_BLOCKED_ABORT_TICKS = 20

# ============================================================
# TRỌNG SỐ HÀM FITNESS (6 thành phần — đúng công thức báo cáo mục 3.4.2)
# ============================================================
FITNESS_W1 = 0.6          # Total
FITNESS_W2 = 0.4          # Max
FITNESS_W3 = 5000         # Dup
FITNESS_W4 = 8            # Cong_sum
FITNESS_W5 = 500          # Col
FITNESS_W6 = 15           # Traffic_Penalty

TRAFFIC_THETA = 2
CONGESTION_HORIZON = 8

# ============================================================
# CẤU HÌNH RFID MẶC ĐỊNH — 36 thẻ RFID ứng với 36 điểm giao
# ============================================================
RFID_DELIVERY_MAP_DEFAULT = {
    # Cột 1: (1,2), (1,5), (1,8)
    "31720616": {"cell": 1,  "coord": (1, 2), "address": 2,  "name": "Ô giao 1"},
    "A7672249": {"cell": 2,  "coord": (1, 5), "address": 11, "name": "Ô giao 2"},
    "F338CA95": {"cell": 3,  "coord": (1, 8), "address": 2,  "name": "Ô giao 3"},

    # Cột 2: (2,1), (2,3), (2,4), (2,6), (2,7), (2,9)
    "33F16996": {"cell": 4,  "coord": (2, 1), "address": 1,  "name": "Ô giao 4"},
    "6370A295": {"cell": 5,  "coord": (2, 3), "address": 4,  "name": "Ô giao 5"},
    "67D04E24": {"cell": 6,  "coord": (2, 4), "address": 9,  "name": "Ô giao 6"},
    "A3E197A9": {"cell": 7,  "coord": (2, 6), "address": 12, "name": "Ô giao 7"},
    "B3DAE995": {"cell": 8,  "coord": (2, 7), "address": 1,  "name": "Ô giao 8"},
    "F3F94096": {"cell": 9,  "coord": (2, 9), "address": 4,  "name": "Ô giao 9"},

    # Cột 3: (3,2), (3,5), (3,8)
    "6378F895": {"cell": 10, "coord": (3, 2), "address": 3,  "name": "Ô giao 10"},
    "53966AA9": {"cell": 11, "coord": (3, 5), "address": 10, "name": "Ô giao 11"},
    "43949AA9": {"cell": 12, "coord": (3, 8), "address": 3,  "name": "Ô giao 12"},

    # Cột 4: (4,2), (4,5), (4,8)
    "43C9BF95": {"cell": 13, "coord": (4, 2), "address": 6,  "name": "Ô giao 13"},
    "A3F73A96": {"cell": 14, "coord": (4, 5), "address": 7,  "name": "Ô giao 14"},
    "63BD5B96": {"cell": 15, "coord": (4, 8), "address": 6,  "name": "Ô giao 15"},

    # Cột 5: (5,1), (5,3), (5,4), (5,6), (5,7), (5,9)
    "E34988A9": {"cell": 16, "coord": (5, 1), "address": 5,  "name": "Ô giao 16"},
    "03D96F96": {"cell": 17, "coord": (5, 3), "address": 8,  "name": "Ô giao 17"},
    "4174CB16": {"cell": 18, "coord": (5, 4), "address": 5,  "name": "Ô giao 18"},
    "A39BA695": {"cell": 19, "coord": (5, 6), "address": 8,  "name": "Ô giao 19"},
    "435C2D96": {"cell": 20, "coord": (5, 7), "address": 5,  "name": "Ô giao 20"},
    "933FB695": {"cell": 21, "coord": (5, 9), "address": 8,  "name": "Ô giao 21"},

    # Cột 6: (6,2), (6,5), (6,8)
    "D3708DA9": {"cell": 22, "coord": (6, 2), "address": 7,  "name": "Ô giao 22"},
    "73A0A395": {"cell": 23, "coord": (6, 5), "address": 6,  "name": "Ô giao 23"},
    "73926396": {"cell": 24, "coord": (6, 8), "address": 7,  "name": "Ô giao 24"},

    # Cột 7: (7,2), (7,5), (7,8)
    "03AC1596": {"cell": 25, "coord": (7, 2), "address": 10, "name": "Ô giao 25"},
    "D3CE6996": {"cell": 26, "coord": (7, 5), "address": 3,  "name": "Ô giao 26"},
    "C3B65F96": {"cell": 27, "coord": (7, 8), "address": 10, "name": "Ô giao 27"},

    # Cột 8: (8,1), (8,3), (8,4), (8,6), (8,7), (8,9)
    "67674E24": {"cell": 28, "coord": (8, 1), "address": 9,  "name": "Ô giao 28"},
    "67C53425": {"cell": 29, "coord": (8, 3), "address": 12, "name": "Ô giao 29"},
    "D39745A9": {"cell": 30, "coord": (8, 4), "address": 1,  "name": "Ô giao 30"},
    "F0131B5F": {"cell": 31, "coord": (8, 6), "address": 4,  "name": "Ô giao 31"},
    "73EC9BA9": {"cell": 32, "coord": (8, 7), "address": 9,  "name": "Ô giao 32"},
    "E324BD95": {"cell": 33, "coord": (8, 9), "address": 12, "name": "Ô giao 33"},

    # Cột 9: (9,2), (9,5), (9,8)
    "B32A1C96": {"cell": 34, "coord": (9, 2), "address": 11, "name": "Ô giao 34"},
    "D3420396": {"cell": 35, "coord": (9, 5), "address": 2,  "name": "Ô giao 35"},
    "83410E96": {"cell": 36, "coord": (9, 8), "address": 11, "name": "Ô giao 36"},
}

RFID_DELIVERY_MAP = dict(RFID_DELIVERY_MAP_DEFAULT)

# ============================================================
# NẠP ĐỘNG BẢN ĐỒ TÙY CHỈNH (DYNAMIC JSON MAP OVERRIDE)
# ============================================================
custom_map_path = None
custom_map_loaded = False
CUSTOM_ALLOWED_MOVES = None
DIRECTED_EDGES = None
START_POSES = None
FORBIDDEN_NODES = set()    # Vùng cấm: xe không bao giờ được vào (vẽ trong Map Editor)
CHARGING_NODES = set()     # Trạm sạc riêng (vẽ trong Map Editor); rỗng -> 4 góc bản đồ
WAITING_NODES = set()      # Vùng đệm: xe cần sạc đứng xếp hàng khi hết trạm trống

def reset_to_default_map():
    global custom_map_path, custom_map_loaded, GRID_N, GRID_W, GRID_H, PICKUP_NODES, BLUE_NODES
    global CONFIG_DELIVERY_LOCATIONS, DELIVERY_NODES, DIRECTED_EDGES, CUSTOM_ALLOWED_MOVES
    global START_POSES, REMOVE_NODES, RFID_DELIVERY_MAP, SKIP_COLS, SKIP_ROWS
    global FORBIDDEN_NODES, CHARGING_NODES, WAITING_NODES

    if "AGV_CUSTOM_MAP_PATH" in os.environ:
        del os.environ["AGV_CUSTOM_MAP_PATH"]

    custom_map_path = None
    custom_map_loaded = False
    CUSTOM_ALLOWED_MOVES = None
    DIRECTED_EDGES = None
    START_POSES = None
    FORBIDDEN_NODES = set()
    CHARGING_NODES = set()
    WAITING_NODES = set()

    GRID_N = GRID_W = GRID_H = 11
    PICKUP_NODES = [(0, 0), (3, 0), (6, 0), (9, 0), (1, 10), (4, 10), (7, 10), (10, 10)]
    BLUE_NODES = set(PICKUP_NODES)
    CONFIG_DELIVERY_LOCATIONS = {
        1:  [(2, 1), (8, 4), (2, 7)],
        2:  [(1, 2), (9, 5), (1, 8)],
        3:  [(3, 2), (7, 5), (3, 8)],
        4:  [(2, 3), (8, 6), (2, 9)],
        5:  [(5, 1), (5, 4), (5, 7)],
        6:  [(4, 2), (6, 5), (4, 8)],
        7:  [(6, 2), (4, 5), (6, 8)],
        8:  [(5, 3), (5, 6), (5, 9)],
        9:  [(8, 1), (2, 4), (8, 7)],
        10: [(7, 2), (3, 5), (7, 8)],
        11: [(9, 2), (1, 5), (9, 8)],
        12: [(8, 3), (2, 6), (8, 9)],
    }
    DELIVERY_NODES = []
    for locs in CONFIG_DELIVERY_LOCATIONS.values():
        DELIVERY_NODES.extend(locs)
    REMOVE_NODES = set()
    SKIP_COLS = {2, 5, 8}
    SKIP_ROWS = {2, 5, 8}
    RFID_DELIVERY_MAP = dict(RFID_DELIVERY_MAP_DEFAULT)

def load_custom_map(target_path=None):
    global custom_map_path, custom_map_loaded, GRID_N, GRID_W, GRID_H, PICKUP_NODES, BLUE_NODES
    global CONFIG_DELIVERY_LOCATIONS, DELIVERY_NODES, DIRECTED_EDGES, CUSTOM_ALLOWED_MOVES
    global START_POSES, REMOVE_NODES, RFID_DELIVERY_MAP, SKIP_COLS, SKIP_ROWS
    global FORBIDDEN_NODES, CHARGING_NODES, WAITING_NODES

    if target_path:
        os.environ["AGV_CUSTOM_MAP_PATH"] = target_path
    
    path = os.environ.get("AGV_CUSTOM_MAP_PATH")
    if not path or not os.path.exists(path):
        reset_to_default_map()
        return False

    try:
        with open(path, 'r', encoding='utf-8') as f:
            map_data = json.load(f)
        
        custom_map_path = path
        size = map_data.get("grid_size", GRID_N)
        GRID_W, GRID_H = map_data.get("grid_width", size), map_data.get("grid_height", size)
        GRID_N = max(GRID_W, GRID_H)
        PICKUP_NODES = [tuple(n) for n in map_data.get("pickup_nodes", [])]
        BLUE_NODES = set(PICKUP_NODES)
        START_POSES = map_data.get("start_poses", {})
        
        CONFIG_DELIVERY_LOCATIONS = {addr: [] for addr in range(1, 13)}
        for item in map_data.get("delivery_nodes", []):
            if len(item) == 3:
                x, y, cell_id = item
                if 1 <= cell_id <= 12:
                    CONFIG_DELIVERY_LOCATIONS[cell_id].append((x, y))
            elif len(item) == 2:
                x, y = item
                CONFIG_DELIVERY_LOCATIONS[1].append((x, y))
                
        FORBIDDEN_NODES = {tuple(n) for n in map_data.get("forbidden_nodes", [])}
        CHARGING_NODES = {tuple(n) for n in map_data.get("charging_nodes", [])}
        WAITING_NODES = {tuple(n) for n in map_data.get("waiting_nodes", [])}
        directed_edges = usable_edges(map_data.get("directed_edges", []), FORBIDDEN_NODES)
        DIRECTED_EDGES = directed_edges
        CUSTOM_ALLOWED_MOVES = {}
        for edge in directed_edges:
            f_node = tuple(edge["from"])
            t_node = tuple(edge["to"])
            if f_node not in CUSTOM_ALLOWED_MOVES:
                CUSTOM_ALLOWED_MOVES[f_node] = set()
            CUSTOM_ALLOWED_MOVES[f_node].add(t_node)
            
        DELIVERY_NODES = []
        for locs in CONFIG_DELIVERY_LOCATIONS.values():
            DELIVERY_NODES.extend(locs)
            
        all_drivable_nodes = set()
        for edge in directed_edges:
            all_drivable_nodes.add(tuple(edge["from"]))
            all_drivable_nodes.add(tuple(edge["to"]))
            
        for node in PICKUP_NODES:
            all_drivable_nodes.add(node)
        for node in DELIVERY_NODES:
            all_drivable_nodes.add(node)
        if START_POSES:
            for pose in START_POSES.values():
                all_drivable_nodes.add((pose[0], pose[1]))
            
        REMOVE_NODES = set()
        for x in range(GRID_N):
            for y in range(GRID_N):
                if (x, y) not in all_drivable_nodes:
                    REMOVE_NODES.add((x, y))
                    
        RFID_DELIVERY_MAP = {}
        fake_uids = list(RFID_DELIVERY_MAP_DEFAULT.keys())
        uid_idx = 0
        for addr, coords in CONFIG_DELIVERY_LOCATIONS.items():
            suffixes = ["A", "B", "C"]
            for i, coord in enumerate(coords):
                suffix = suffixes[i] if i < len(suffixes) else f"_{i}"
                if uid_idx < len(fake_uids):
                    uid = fake_uids[uid_idx]
                else:
                    uid = f"FAKE{uid_idx:04X}"
                RFID_DELIVERY_MAP[uid] = {
                    "cell": addr,
                    "coord": coord,
                    "address": addr,
                    "name": f"Ô giao {addr}{suffix}"
                }
                uid_idx += 1
                
        SKIP_COLS = set()
        SKIP_ROWS = set()
        custom_map_loaded = True
        return True
        
    except Exception as e:
        print("[ERROR] Failed to load dynamic map in settings.py:", e)
        return False


# Bản đồ mở sẵn khi khởi động phần mềm ở chế độ mô phỏng. Không có file này thì dùng bản đồ gốc 11×11.
SIM_DEFAULT_MAP = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "map scada.json")


def select_startup_map(mode):
    """Mô phỏng: mở SIM_DEFAULT_MAP nếu chưa có bản đồ nào được nạp. Xe thật: vẫn là bản đồ gốc, trừ khi
    người dùng đã tự áp dụng một bản đồ khác."""
    if mode == "real":
        if custom_map_path == SIM_DEFAULT_MAP:
            reset_to_default_map()
    elif not custom_map_loaded and os.path.exists(SIM_DEFAULT_MAP):
        load_custom_map(SIM_DEFAULT_MAP)


# Tự động nạp bản đồ nếu có biến môi trường
load_custom_map()
# ============================================================
# LỆNH CẤP VẬT TƯ (chỉ chế độ mô phỏng — core/supply_queue.py)
# ============================================================
SUPPLY_DEADLINE_S = 90            # Hạn giao đủ, tính từ lúc lệnh xuất hiện
SUPPLY_WINDOW_S = 60              # Lượng lệnh được tính theo từng khoảng thời gian này
SUPPLY_ORDERS = 6                 # Số lệnh CẢ HỆ THỐNG nhận trong một khoảng (bình thường);
                                  # thời điểm, kho, trạm sản xuất, số lượng đều ngẫu nhiên
SUPPLY_INITIAL_ORDERS = 4         # Số lệnh đã có sẵn ở giây 0 (mỗi lệnh một kho khác nhau), ngoài SUPPLY_ORDERS
SUPPLY_QUANTITIES = (1, 2, 3)     # Số vật tư mỗi lệnh; mỗi xe chở 1 vật tư/chuyến
SURGE_LOAD = 3                    # Kịch bản tăng lượng lệnh: gấp mấy lần bình thường
SURGE_WINDOW_S = (60, 120)        # Tăng từ giây ... đến giây ... (bội số của SUPPLY_WINDOW_S)
OVERLOAD_TRIPS_PER_ROBOT = 2      # Báo quá tải khi số chuyến chờ > hệ số này × số xe
FITNESS_W7 = 200                  # Trọng số độ gấp của lệnh trong PSO (0..1 mỗi chuyến)


ALARM_JAM_S = 3                   # Báo lỗi nặng khi xe kẹt / deadlock chưa thoát sau từng này giây
FLOW_WINDOW_S = 120               # Tab dòng vật tư: lưu lượng tính trên từng này giây gần nhất
STATION_FAULT_WINDOW_S = 60       # Lỗi trạm ngẫu nhiên: cứ mỗi khoảng này...
STATION_FAULTS = 1                # ...có từng này lần lỗi (một nửa ở trạm nhận, một nửa ở ô trả)
STATION_FAULT_S = (20, 40)        # Mỗi lần kéo dài từ ... đến ... giây


def material_of(pickup):
    """Mỗi trạm nhận là kho của đúng một loại vật tư: Vật tư A, B, C..."""
    index = [tuple(p) for p in PICKUP_NODES].index(tuple(pickup))
    return f"Vật tư {chr(65 + index)}" if index < 26 else f"Vật tư {index + 1}"


SIM_BATTERY_USE_PER_CELL = 1.0    # % pin mỗi ô
SIM_BATTERY_LOW_PERCENT = 20
SIM_CHARGE_PERCENT_PER_SECOND = 5
SIM_BATTERY_RESERVE = 15          # % dự phòng khi xét đủ pin nhận lệnh (core/battery.py)
SIM_CHARGE_DETOUR = 4             # Xe đi sạc chấp nhận vòng thêm tối đa từng này ô...
SIM_CHARGE_PATIENCE_S = 6         # ...nếu không thì đứng chờ lối vào trống, tối đa từng này giây mỗi ô
SIM_REFUGE_AFTER_S = 4            # Xe trống đứng kẹt / chắn đường từng này giây thì vào vùng đệm...
SIM_REFUGE_CELLS = 8              # ...nếu có ô đệm trống cách tối đa từng này ô
SIM_DELIVERY_PATIENCE_S = 3       # Xe chở hàng bị chắn: chờ tối đa từng này giây rồi mới chịu vòng xa
SIM_CHARGE_TOPUP = 80             # Từ mức này xe được rời trạm sạc khi có việc hoặc có xe chờ


def charging_stations():
    """Trạm sạc xe được phép dùng. Bản đồ chưa vẽ trạm sạc: các góc không trùng trạm nhận."""
    if CHARGING_NODES:
        return set(CHARGING_NODES)
    ports = sim_charging_ports()
    return ports - set(PICKUP_NODES) or ports


def sim_charging_ports():
    """Trạm sạc vẽ trong Map Editor; bản đồ không có thì dùng các góc tới được."""
    if CHARGING_NODES:
        return set(CHARGING_NODES)
    right, top = GRID_W - 1, GRID_H - 1
    corners = {(0, 0), (right, 0), (0, top), (right, top)}
    if custom_map_loaded and DIRECTED_EDGES is not None:
        arrivals = {tuple(segment["to"]) for segment in DIRECTED_EDGES}
        corners &= arrivals
    return corners.difference(REMOVE_NODES)

