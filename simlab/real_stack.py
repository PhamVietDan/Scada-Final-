# ============================================================
# SIMLAB -> MODE REAL | Bộ thuật toán dùng chung (TN3: so sánh robot thật - mô phỏng)
# ============================================================
"""Dựng planner + FleetManager + tầng tránh va chạm cục bộ cho mode REAL ĐÚNG như
simlab.system_ours.OurSystem dựng cho mô phỏng (cấu hình mặc định SimParams), để robot
thật và simlab chạy CÙNG một code thuật toán:

  - CA* an toàn (simlab.safe_planning): bám đuôi 2 ô, giữ ô đích, ĐỨNG CHỜ (WaitToken),
    đồ thị chờ chung hai tầng; lịch thời gian theo động học SimParams (kinematic_timing).
  - PSO tăng tốc + bảng tính sẵn (cùng kết quả với PSO gốc tới từng bit).
  - Tránh va chạm cục bộ: phá deadlock theo vòng chờ (simlab.deadlock_break), KHÔNG dùng
    nhánh !R (firmware chưa hỗ trợ) — deadlock_abort=False.
  - Thời gian bốc / trả hàng theo SimParams (2 s).

Mất kết nối: mode REAL giữ CommWatchdog phát hiện im lặng như cũ (firmware chưa có ACK
và !R). Khi chạy TN3, simlab dùng comm_model='hold' và deadlock_abort=False cho giống.

Bật / tắt bằng config.settings.REAL_USE_SIMLAB_ALGORITHMS (main.py đọc)."""
from dataclasses import replace


def tn3_params(base=None):
    """SimParams cho TN3: cùng động học mặc định, kênh mất kết nối kiểu cũ (gói bị giữ,
    robot chạy nốt batch — như firmware hiện tại), không dùng nhánh !R."""
    from simlab.params import SimParams
    return replace(base or SimParams(), comm_model='hold', deadlock_abort=False)


def build_real_stack(grid_n, traffic_mgr, proxy, sub, params=None):
    """-> (planner, fleet, avoidance) cho mode REAL."""
    from simlab.algorithms import make_algorithm
    from simlab.deadlock_break import make_avoidance
    from simlab.params import TICK_MS
    from simlab.safe_planning import SafeFleetManager, kinematic_timing, set_work_times

    p = params or tn3_params()
    set_work_times(p.ticks(p.pickup_s) if p.pickup_s else 0, p.ticks(p.drop_s) if p.drop_s else 0)
    planner, allocator = make_algorithm('ca_pso', grid_n, traffic_mgr, safe=True)
    planner.action_ticks = p.action_ticks
    planner.timing = kinematic_timing(p)          # gửi trọn đường đi, như simlab mặc định
    fleet = SafeFleetManager(grid_n, traffic_mgr, planner, proxy, sub=sub,
                             algorithm_mode='ca_pso', allocator_class=allocator)
    fleet.index_rest_cells = True
    return planner, fleet, make_avoidance(p, TICK_MS)
