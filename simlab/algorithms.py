# ============================================================
# SIMLAB | Cấu hình thuật toán
# ============================================================
"""Tổ hợp phân nhiệm + lập kế hoạch (4 cấu hình của HETHONG/Toàn), cộng cờ
tránh va chạm cục bộ (TN1 bật/tắt), và hệ đối chuẩn Liu et al. 2021 (TN2) —
'ieee2021' chạy bộ điều phối riêng (simlab/ieee2021_fleet.py), không dùng tầng
phanh, CA* an toàn hay watchdog của nhóm."""
DEFAULT_ALGORITHM = 'ca_pso'
ALGORITHMS = {
    'ca_pso': 'CA* + PSO cải tiến (hệ của nhóm)',
    'ca_pso_distance': 'CA* + PSO bỏ phần cải tiến',
    'ca_hungarian': 'CA* + Hungarian',
    'a_pso': 'A* + PSO cải tiến',
    'ieee2021': 'IEEE 2021 — Liu et al. (FTEN + CBS-A*)',
    # L+: Liu + cảm biến trên xe cho K-step (giả định của bài báo) + ràng buộc vật lý thân xe
    # khi quay (giới hạn chung của nền tảng; hệ của nhóm xử lý ở tầng tránh va chạm).
    'ieee2021_plus': 'IEEE 2021 — Liu et al. + cảm biến K-step + ràng buộc quay',
    # Luật giao thông của MAP (áp cho mọi thuật toán, TN2 bổ sung): vòng giao lộ 4 ô tối đa 3 xe.
    'ieee2021_plus_cap': 'IEEE 2021 — Liu et al. + cảm biến + quay + luật giao lộ ≤ 3 xe',
    'ca_pso_cap': 'CA* + PSO cải tiến (hệ của nhóm) + luật giao lộ ≤ 3 xe',
}


def label(algorithm, local_avoidance, safe_planning=True):
    if algorithm.startswith('ieee2021'):
        return ALGORITHMS[algorithm] + ' — điều phối từng bước + K-step'
    base = ALGORITHMS.get(algorithm, algorithm)
    base += '' if safe_planning else ' [CA* mode REAL chưa sửa]'
    return base + (' + tránh va chạm cục bộ' if local_avoidance else ' — chỉ chờ theo bảng đặt chỗ')


def make_algorithm(key, grid_n, traffic, safe=False, fast=True):
    """Trả (planner, allocator_class). Import muộn: settings phải nạp map trước.
    safe=True: CA* an toàn của simlab.safe_planning thay cho CA* mode REAL.
    fast=True: PSO tăng tốc của simlab.fast_pso (cùng kết quả tới từng bit)."""
    if key not in ALGORITHMS:
        raise ValueError(f"Thuật toán không hợp lệ: {key}")
    if key.startswith('ieee2021'):
        from algorithms.ieee2021_framework import IEEE2021Planner, IEEETaskAllocator
        from simlab.ieee2021_fleet import LiuFleetManager
        planner = IEEE2021Planner(grid_n, traffic)
        planner.fleet_class = LiuFleetManager       # OurSystem dựng bộ điều phối của bài báo
        if key in ('ieee2021_plus', 'ieee2021_plus_cap'):
            planner.body_turn_guard = True
            planner.onboard_sensor = True
        planner.intersection_cap = key == 'ieee2021_plus_cap'
        if fast:
            from simlab.static_tables import StaticTables
            StaticTables(planner)                   # khoảng cách tra bảng (đặc tả mục 4.4)
        return planner, IEEETaskAllocator
    if safe:
        from simlab.safe_planning import SafeCooperativePlanner as CooperativePlanner
    else:
        from algorithms.coop_astar import CooperativePlanner
    from algorithms.astar_planner import AStarPlanner
    from algorithms.pso_allocator import PSO_TaskAllocator
    from algorithms.comparison_allocators import DistancePSOAllocator, BatchHungarianAllocator
    allocators = {'ca_pso': PSO_TaskAllocator, 'ca_pso_cap': PSO_TaskAllocator, 'a_pso': PSO_TaskAllocator,
                  'ca_pso_distance': DistancePSOAllocator, 'ca_hungarian': BatchHungarianAllocator}
    planner = AStarPlanner if key == 'a_pso' else CooperativePlanner
    allocator = allocators[key]
    planner = planner(grid_n, traffic)
    if key == 'ca_pso_cap':
        if not safe:
            raise ValueError("ca_pso_cap cần CA* an toàn của simlab (safe_planning)")
        planner.intersection_cap = True        # luật giao lộ của map (simlab.safe_planning)
    if fast:
        from simlab.fast_pso import FAST_ALLOCATORS
        from simlab.static_tables import StaticTables
        allocator = FAST_ALLOCATORS[allocator]
        StaticTables(planner)          # bảng chỉ phụ thuộc bản đồ — cùng kết quả, tính 1 lần
    return planner, allocator
