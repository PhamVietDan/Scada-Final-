# ============================================================
# SIMLAB | Thông số nền tảng mô phỏng thực nghiệm
# ============================================================
"""Ba nhóm thông số:

  1. Vật lý robot — LẤY NGUYÊN từ HETHONG/Toàn (config/simulation.py): ô 15cm,
     thân 10 x 8.7cm, điểm định vị cách đuôi 3.5cm, 25cm/s, 200cm/s², quay 90°/s,
     bốc/trả hàng 2s.
  2. Tránh va chạm cục bộ — ngưỡng phanh/nhả của hệ thật (30/40cm) và thời gian
     phá deadlock (ADG_DEADLOCK_TICKS = 800 tick = 40s).
  3. Nhiễu — mô hình bất định của Liu et al., IEEE T-ASE 18(4) 2021, Table I:
       motion delay  fm : mỗi BƯỚC THỜI GIAN, mỗi xe đang chạy có xác suất fm
                          đứng yên thêm 1 bước (bỏ qua kế hoạch).
       communication    : mỗi bước, mỗi xe đang nối có xác suất pc mất kết nối;
                          mỗi xe đang mất kết nối có xác suất fc nối lại.
     Bài báo cho đúng 1 xe mất kết nối mỗi bước với đội 1008 xe; ở đây giữ NGUYÊN
     TỈ LỆ THEO TỪNG XE: pc = 1/1008 mỗi xe mỗi bước (đã chốt với nhóm).
     BƯỚC THỜI GIAN = thời gian kế hoạch dành cho 1 hành động (action_ticks của
     CA*), tức 1 ô hoặc 1 lần quay — đúng nghĩa "time step" trong bài báo.

Đơn vị: cm, cm/s, độ, giây; xác suất ghi bằng % để khớp cách bài báo trình bày."""
import json
import math
from dataclasses import asdict, dataclass, fields
from pathlib import Path

TICK_MS = 50                       # config.settings.LOGIC_INTERVAL_MS — nhịp logic server
PAPER_FLEET = 1008                 # số xe trong mô phỏng của Liu et al.
DEFAULT_COMM_FAIL_PCT = 100.0 / PAPER_FLEET

# Table I — Uncertainty level definition (Liu et al. 2021). Mức 0 = không nhiễu.
NOISE_LEVELS = {
    0: (0.0, None),
    1: (0.5, 35.0),
    2: (1.0, 30.0),
    3: (1.5, 25.0),
    4: (2.0, 20.0),
    5: (2.5, 15.0),
    6: (3.0, 10.0),
}


@dataclass(frozen=True)
class SimParams:
    # ---------------- 1. Vật lý robot (HETHONG/Toàn) ----------------
    cell_cm: float = 15.0
    vehicle_width_cm: float = 8.7
    vehicle_length_cm: float = 10.0
    localization_from_rear_cm: float = 3.5
    speed_cm_s: float = 25.0
    acceleration_cm_s2: float = 200.0
    turn_deg_s: float = 90.0
    pickup_s: float = 2.0
    drop_s: float = 2.0

    # ---------------- 2. Tránh va chạm cục bộ ----------------
    brake_stop_cm: float = 30.0
    brake_release_cm: float = 40.0
    deadlock_s: float = 40.0
    # Phá deadlock (simlab/deadlock_break.py, 19/10):
    #   'cycle'  (mặc định) tìm VÒNG trong đồ thị chờ, phá sau deadlock_cycle_s bằng cách
    #            cho đúng MỘT xe có đường trống đi trước (quyền ưu tiên tạm, tối đa
    #            deadlock_s); không xe nào có đường trống -> !R + CA* tìm đường khác.
    #   'legacy' luật của mode REAL: phanh >= deadlock_s mà xe chặn cũng phanh -> !K.
    deadlock_policy: str = 'cycle'
    deadlock_cycle_s: float = 2.0
    # Nhánh dự phòng của 'cycle': không xe nào đi được -> !R cho một xe. Robot thật chưa
    # có firmware hỗ trợ !R nên mode REAL tắt nhánh này; TN3 (so sánh thật - mô phỏng)
    # đặt False cho simlab chạy giống REAL.
    deadlock_abort: bool = True

    # ---------------- 3. Nhiễu (Liu et al. 2021) ----------------
    motion_delay_pct: float = 0.0          # fm — % mỗi bước, mỗi xe đang chạy
    comm_fail_pct: float = 0.0             # pc — % mỗi bước, mỗi xe đang nối
    comm_recover_pct: float = 100.0        # fc — % mỗi bước, mỗi xe đang mất kết nối

    # ---------------- 4. Truyền thông + định vị + watchdog liên lạc ----------------
    # Mô hình kênh khi mất kết nối:
    #   'ack'  (mặc định, 19/10 — giao thức chốt an toàn 2 nút {A, B}): gói không tới
    #          nơi là MẤT; robot biết gửi thất bại qua ACK khi báo cáo tại tâm ô (STEP /
    #          TURN / RFID / BATCH_DONE) -> dừng tại tâm ô đó, huỷ lệnh còn lại, giữ báo
    #          cáo chưa ACK để gửi lại; server phát hiện bằng timeout tiến độ và khoá {A, B}.
    #   'hold' (cũ, "communication delay"): gói bị GIỮ, tới nơi khi nối lại; robot không
    #          biết mình mất kết nối và chạy nốt batch.
    comm_model: str = 'ack'
    # Biên cộng vào thời lượng một hành động để ra timeout tiến độ của server ('ack'):
    # T_timeout = T_step + biên. Mặc định gồm 1 bước motion delay (robot đứng thêm 1 bước
    # = 1.0s ở đầu hành động) + 0.3s, để trễ chuyển động không bị nhận nhầm là mất kết nối.
    comm_timeout_margin_s: float = 1.3
    # True: server dùng tư thế THẬT (giả thuyết lý tưởng, để đối chứng). False (mặc định):
    # server chỉ biết vị trí qua gói tin (STEP/TURN + telemetry POSE khi còn kết nối).
    perfect_localization: bool = False
    # Mất kết nối liên tục >= ngưỡng này -> xe TREO = vật cản tĩnh
    # (config.settings.DISCONNECT_TIMEOUT_S của mode REAL).
    hung_timeout_s: float = 30.0

    # ---------------- Phiên ----------------
    stop_on_collision: bool = True         # va chạm đầu tiên kết thúc phiên (đã chốt)

    def __post_init__(self):
        positive = ("cell_cm", "vehicle_width_cm", "vehicle_length_cm", "speed_cm_s",
                    "acceleration_cm_s2", "turn_deg_s", "brake_stop_cm", "brake_release_cm", "deadlock_s",
                    "deadlock_cycle_s", "hung_timeout_s")
        for key in positive:
            value = getattr(self, key)
            if isinstance(value, bool) or not isinstance(value, (int, float)) \
                    or not math.isfinite(value) or value <= 0:
                raise ValueError(f"Thông số phải > 0: {key}")
        for key in ("pickup_s", "drop_s", "localization_from_rear_cm"):
            if getattr(self, key) < 0:
                raise ValueError(f"Thông số không được âm: {key}")
        for key in ("motion_delay_pct", "comm_fail_pct", "comm_recover_pct"):
            if not 0 <= getattr(self, key) <= 100:
                raise ValueError(f"Xác suất phải trong [0, 100] %: {key}")
        if self.comm_fail_pct > 0 and self.comm_recover_pct <= 0:
            raise ValueError("Có mất kết nối thì xác suất nối lại phải > 0")
        if self.localization_from_rear_cm > self.vehicle_length_cm:
            raise ValueError("Điểm định vị phải nằm trong thân xe")
        if self.brake_release_cm <= self.brake_stop_cm:
            raise ValueError("Ngưỡng nhả phanh phải lớn hơn ngưỡng phanh")
        if self.deadlock_policy not in ('cycle', 'legacy'):
            raise ValueError("deadlock_policy phải là 'cycle' hoặc 'legacy'")
        if self.comm_model not in ('ack', 'hold'):
            raise ValueError("comm_model phải là 'ack' hoặc 'hold'")
        if self.comm_timeout_margin_s < 0:
            raise ValueError("Biên timeout không được âm")

    # ---------------- nhiễu theo mức ----------------
    @classmethod
    def with_noise_level(cls, level, base=None, comm_fail_pct=DEFAULT_COMM_FAIL_PCT):
        """Áp mức nhiễu 0..6 của Table I lên bộ thông số `base`."""
        if level not in NOISE_LEVELS:
            raise ValueError(f"Mức nhiễu phải là 0..6, nhận {level}")
        fm, fc = NOISE_LEVELS[level]
        data = (base or cls()).to_dict()
        data.update(motion_delay_pct=fm,
                    comm_fail_pct=0.0 if fc is None else comm_fail_pct,
                    comm_recover_pct=100.0 if fc is None else fc)
        return cls(**data)

    # ---------------- động học (công thức của HETHONG/Toàn) ----------------
    @staticmethod
    def ticks(seconds, tick_ms=TICK_MS):
        return max(1, math.ceil(seconds * 1000 / tick_ms - 1e-9))

    def move_seconds_for(self, cells):
        """Đi `cells` ô từ đứng yên tới đứng yên (hình thang/tam giác)."""
        return ProfileFrom(0.0, self.cell_cm * cells, self.speed_cm_s, self.acceleration_cm_s2).duration

    @property
    def turn_seconds(self):
        return 90.0 / self.turn_deg_s

    def command_ticks(self, command, tick_ms=TICK_MS):
        return self.ticks(self.move_seconds_for(1) if command == 'F' else self.turn_seconds, tick_ms)

    @property
    def action_ticks(self):
        """Số tick kế hoạch dành cho 1 hành động = 1 bước thời gian của nhiễu.
        Giống MinimalSimulation của Toàn: max(1 ô, 1 lần quay)."""
        return max(self.command_ticks('F'), self.command_ticks('L'))

    @property
    def vehicle_front_cm(self):
        return self.vehicle_length_cm - self.localization_from_rear_cm

    def body_corners_cm(self, x, y, angle_deg):
        """Thân xe quanh điểm định vị (cm); góc 0 = N, 90 = E."""
        angle = math.radians(angle_deg)
        fx, fy = math.sin(angle), math.cos(angle)
        rx, ry = math.cos(angle), -math.sin(angle)
        half = self.vehicle_width_cm / 2
        front, back = self.vehicle_front_cm, -self.localization_from_rear_cm
        return [(x + s * half * rx + t * fx, y + s * half * ry + t * fy)
                for s, t in ((-1, front), (1, front), (1, back), (-1, back))]

    def noise_label(self):
        for level, (fm, fc) in NOISE_LEVELS.items():
            if level == 0 and self.motion_delay_pct == 0 and self.comm_fail_pct == 0:
                return "Mức 0 (không nhiễu)"
            if fc is not None and self.motion_delay_pct == fm and self.comm_recover_pct == fc \
                    and abs(self.comm_fail_pct - DEFAULT_COMM_FAIL_PCT) < 1e-5:
                return f"Mức {level}"
        return (f"Tuỳ chỉnh (fm={self.motion_delay_pct:g}%, pc={self.comm_fail_pct:g}%, "
                f"fc={self.comm_recover_pct:g}%)")

    @classmethod
    def from_dict(cls, data):
        known = {f.name for f in fields(cls)}
        return cls(**{k: v for k, v in (data or {}).items() if k in known})

    def to_dict(self):
        return asdict(self)


class ProfileFrom:
    """Biên dạng vận tốc 1 đoạn thẳng: bắt đầu ở v0, tăng tốc (a) tới tối đa vmax,
    chạy đều, giảm tốc (a) về 0 đúng cuối quãng `length`.

    v0 = 0 trùng khít SimulationSettings.move_seconds_for / move_fraction của Toàn
    (kiểm trong tests). v0 > 0 dùng khi xe ĐANG CHẠY nhận thêm lệnh F nối tiếp:
    biên dạng được lập lại từ vận tốc hiện tại thay vì dừng hẳn ở cuối ô."""

    def __init__(self, v0, length, vmax, accel):
        self.v0, self.length, self.a = max(0.0, v0), max(0.0, length), accel
        v0, a = self.v0, accel
        if v0 * v0 / (2 * a) >= self.length:
            # Quãng còn lại ngắn hơn quãng phanh: phanh gấp đúng tới cuối quãng.
            self.peak = v0
            self.a_dec = v0 * v0 / (2 * self.length) if self.length > 0 else a
            self.t_acc, self.t_cruise = 0.0, 0.0
            self.t_dec = v0 / self.a_dec if self.a_dec > 0 else 0.0
        else:
            self.a_dec = a
            peak2 = a * self.length + v0 * v0 / 2          # tam giác: (vp²-v0²)/2a + vp²/2a = L
            self.peak = min(vmax, math.sqrt(peak2)) if v0 <= vmax else v0
            d_acc = (self.peak ** 2 - v0 * v0) / (2 * a)
            d_dec = self.peak ** 2 / (2 * a)
            self.t_acc = (self.peak - v0) / a
            self.t_cruise = max(0.0, self.length - d_acc - d_dec) / self.peak if self.peak > 0 else 0.0
            self.t_dec = self.peak / a
        self.duration = self.t_acc + self.t_cruise + self.t_dec

    def distance(self, t):
        t = max(0.0, min(t, self.duration))
        v0, a, vp = self.v0, self.a, self.peak
        if t <= self.t_acc:
            return v0 * t + 0.5 * a * t * t
        d = v0 * self.t_acc + 0.5 * a * self.t_acc ** 2
        if t <= self.t_acc + self.t_cruise:
            return d + vp * (t - self.t_acc)
        remaining = self.duration - t
        return self.length - 0.5 * self.a_dec * remaining * remaining

    def velocity(self, t):
        t = max(0.0, min(t, self.duration))
        if t <= self.t_acc:
            return self.v0 + self.a * t
        if t <= self.t_acc + self.t_cruise:
            return self.peak
        return self.a_dec * (self.duration - t)


def save_params(params, path):
    Path(path).write_text(json.dumps(params.to_dict(), indent=2, ensure_ascii=False), encoding="utf-8")


def load_params(path):
    try:
        return SimParams.from_dict(json.loads(Path(path).read_text(encoding="utf-8")))
    except (OSError, ValueError, TypeError):
        return SimParams()
