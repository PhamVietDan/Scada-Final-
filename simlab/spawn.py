# ============================================================
# SIMLAB | Vị trí xuất phát của đội xe
# ============================================================
"""Map chuẩn + tối đa 8 xe → dùng ĐÚNG HW_START_POSES của hệ thật (xe đặt ở các
trạm nhận). Nhiều xe hơn hoặc map khác → bể xuất phát cố định rải đều bốn cạnh
(port fixed_spawn_pool của HETHONG/Toàn), bỏ ô giao hàng để xe không đứng chắn
ô đích ngay từ đầu (như FleetManager.setup_robots)."""
from config import settings


def _side_fraction(index):
    """Tâm cạnh trước, rồi các trung điểm kế tiếp — rải đều một tiền tố cố định."""
    level = (index + 1).bit_length() - 1
    offset = index + 1 - (1 << level)
    return (2 * offset + 1) / (1 << (level + 1))


def spawn_pool(planner):
    pickups = list(settings.PICKUP_NODES)
    deliveries = set(settings.DELIVERY_NODES)
    n = settings.GRID_N
    cells = [(x, y) for x in range(n) for y in range(n)
             if (x, y) not in settings.REMOVE_NODES and (x, y) not in deliveries
             and planner.traffic_mgr.get_valid_neighbors(x, y)
             and (not pickups or any(planner.get_heuristic((x, y, 'N'), p) < 9999 for p in pickups))]
    if not cells:
        return []
    min_x, max_x = min(x for x, _ in cells), max(x for x, _ in cells)
    min_y, max_y = min(y for _, y in cells), max(y for _, y in cells)
    groups = [[] for _ in range(4)]
    for x, y in cells:
        distances = (max_y - y, y - min_y, x - min_x, max_x - x)
        side = min(range(4), key=lambda i: distances[i])
        axis = x if side < 2 else y
        groups[side].append((distances[side], axis, x, y))
    inward = ('S', 'N', 'E', 'W')
    pool, counts = [], [0] * 4
    while any(groups):
        for side, group in enumerate(groups):
            if not group:
                continue
            low, high = (min_x, max_x) if side < 2 else (min_y, max_y)
            target = low + (high - low) * _side_fraction(counts[side])
            candidate = min(group, key=lambda item: (item[0], abs(item[1] - target), item[1]))
            group.remove(candidate)
            _, _, x, y = candidate
            headings = [heading for _, heading in planner.traffic_mgr.get_valid_neighbors(x, y)]
            heading = inward[side] if inward[side] in headings else headings[0]
            pool.append([x, y, heading])
            counts[side] += 1
    return pool


def pickup_spawn(planner, count):
    """Xe xuất phát NGAY TẠI trạm nhận (như hệ thật: HW_START_POSES đặt xe ở trạm).
    Trạm lấy theo thứ tự đi vòng quanh biên (settings.PICKUP_NODES của map sinh);
    nếu ít xe hơn trạm thì chọn cách đều nhau trên vòng biên. Hướng = hướng làn đi
    ra khỏi trạm."""
    pickups = list(settings.PICKUP_NODES)
    if count > len(pickups):
        return None
    chosen = [pickups[round(i * len(pickups) / count) % len(pickups)] for i in range(count)]
    poses = []
    for index, (x, y) in enumerate(chosen):
        headings = [heading for _, heading in planner.traffic_mgr.get_valid_neighbors(x, y)]
        poses.append([f"ESP{index + 1}", x, y, headings[0] if headings else 'N'])
    return poses


def start_poses(planner, count, standard_map, at_pickups=True):
    """[[tên, x, y, hướng], ...] cho `count` xe; lỗi nếu map không đủ chỗ.

    Map chuẩn ≤ 8 xe: đúng HW_START_POSES. Map khác: tại trạm nhận (mặc định, khi
    đủ trạm) hoặc rải quanh biên (spawn_pool)."""
    if standard_map and count <= len(settings.HW_START_POSES):
        return [[name, x, y, h] for name, (x, y, h) in settings.HW_START_POSES[:count]]
    if at_pickups and not standard_map:
        poses = pickup_spawn(planner, count)
        if poses is not None:
            return poses
        raise ValueError(f"Map chỉ có {len(settings.PICKUP_NODES)} trạm nhận, không đủ cho {count} xe "
                         f"xuất phát tại trạm.")
    pool = spawn_pool(planner)
    if count > len(pool):
        raise ValueError(f"Bản đồ chỉ có {len(pool)} vị trí xuất phát hợp lệ, không đủ cho {count} xe. "
                         f"Hãy tăng kích thước map.")
    return [[f"ESP{index + 1}", x, y, h] for index, (x, y, h) in enumerate(pool[:count])]


def max_robots(planner):
    return len(spawn_pool(planner))
