# ============================================================
# SIMLAB | Đồng hồ mô phỏng
# ============================================================
"""Code server thật đọc giờ tường bằng time.time() ở vài chỗ (mốc last_seen của
watchdog rớt kết nối, chống quét RFID trùng 2 giây, nhãn trễ ACK). Mô phỏng
chạy nhanh hơn thời gian thực hàng chục lần, nên các phép so "đã qua X giây"
đó phải đọc đồng hồ MÔ PHỎNG — nếu không watchdog 30s sẽ thành 30s giờ tường
(= hàng chục phút mô phỏng) và chống trùng RFID sẽ chặn oan.

Cách làm: thay thuộc tính `time` của ĐÚNG các module server bằng một vỏ bọc chỉ
đổi time()/monotonic()/sleep(); mọi hàm khác (perf_counter để đo thời gian tính
toán) vẫn là thật. Không sửa một dòng nào trong các module đó."""
import time as _real_time

_PATCHED = ("comms.serial_gateway", "core.fleet_manager", "main")


class SimClock:
    def __init__(self):
        self.ms = 0

    def seconds(self):
        return self.ms / 1000.0


class _TimeShim:
    def __init__(self, clock):
        self._clock = clock

    def time(self):
        return self._clock.seconds()

    def monotonic(self):
        return self._clock.seconds()

    def sleep(self, _seconds):
        # Server thật chỉ sleep trong set_pose_all khi KHÔNG có delay_callback;
        # simlab luôn truyền delay_callback nên tới đây là lỗi lập trình.
        raise RuntimeError("time.sleep() bị gọi trong mô phỏng — phải dùng bộ hẹn giờ mô phỏng")

    def __getattr__(self, name):
        return getattr(_real_time, name)


def install(clock):
    """Gắn đồng hồ mô phỏng vào các module server. Gọi SAU khi đã import chúng."""
    import sys
    shim = _TimeShim(clock)
    for name in _PATCHED:
        module = sys.modules.get(name)
        if module is not None and hasattr(module, "time"):
            module.time = shim
    return shim
