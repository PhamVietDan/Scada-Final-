# ============================================================
# SIMLAB | Nhiễu chuyển động (motion delay — Liu et al. 2021)
# ============================================================
"""Ở mỗi bước thời gian, mỗi xe đang chạy có xác suất fm bị trễ: đứng yên thêm
đúng 1 bước (step_ticks), bỏ qua kế hoạch. Trên nền tảng liên tục, "mỗi bước"
được hiện thực ở đầu mỗi HÀNH ĐỘNG của xe (mỗi ô của chuỗi F, mỗi lần quay) —
một hành động chiếm đúng 1 bước thời gian của kế hoạch.

Mỗi xe có dòng ngẫu nhiên RIÊNG gieo từ (seed, tên xe), tách khỏi RNG của thuật
toán: lần rút thăm thứ k của xe X giống nhau ở mọi thuật toán chạy cùng seed.
Đếm AveMoDelayN / MaxMoDelayN của Table II."""
import random


class MotionNoise:
    def __init__(self, params, seed, step_ticks):
        self.probability = params.motion_delay_pct / 100.0
        self.seed = seed
        self._streams = {}
        self.step_ticks = max(1, int(step_ticks))
        self.events = 0
        self._samples = 0
        self._sum = 0
        self.max_delayed = 0

    def __call__(self, robot):
        if self.probability <= 0:
            return 0
        stream = self._streams.get(robot.name)
        if stream is None:
            stream = self._streams[robot.name] = random.Random(f"{self.seed}:motion:{robot.name}")
        if stream.random() < self.probability:
            self.events += 1
            return self.step_ticks
        return 0

    def observe(self, robots, tick):
        """Gọi mỗi tick; lấy mẫu số xe đang trễ ở biên mỗi bước thời gian."""
        if tick % self.step_ticks:
            return
        delayed = sum(1 for r in robots if r.hold > 0)
        self._samples += 1
        self._sum += delayed
        self.max_delayed = max(self.max_delayed, delayed)

    def stats(self):
        return {"motion_delay_events": self.events,
                "ave_mo_delay_n": self._sum / self._samples if self._samples else 0.0,
                "max_mo_delay_n": self.max_delayed}
