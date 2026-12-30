# ============================================================
# SIMLAB | Robot ảo (mô hình của HETHONG/Toàn, core/virtual_robot_sim.py)
# ============================================================
"""Thực thi F/L/R theo TICK 50ms với đúng quy ước của robot ảo Toàn:

  - Chuỗi F liên tiếp chạy chung MỘT biên dạng vận tốc (không dừng ở ô giữa);
    mỗi khi tâm xe tới tâm ô kế tiếp: cập nhật ô logic + phát STEP. Tối đa 1 ô/tick.
  - L/R: quay 90° tại chỗ trong turn_seconds, phát TURN khi quay XONG.
  - Hết lệnh: phát BATCH_DONE.
  - !B: đứng yên ngay tại chỗ; !K: chạy tiếp.
  - !R (huỷ batch — đặc tả cho firmware, xem config.settings.ABORT_COMMAND): mở
    phanh, bỏ mọi lệnh chưa chạy; hành động đang dở thì làm nốt cho xe đứng đúng
    tâm ô / đúng hướng, chưa bắt đầu thì bỏ; rồi LUÔN báo BATCH_DONE.
  - HELLO: trả HELLO_OK (gọi lại của watchdog server) — do runner xử lý.
  - Chốt an toàn liên lạc (params.comm_model='ack', mặc định — giao thức 2 nút {A, B}):
    robot KHÔNG biết kênh đứt lúc nào. Giữa hai tâm ô nó không báo cáo gì (telemetry
    POSE gửi-không-chờ-ACK không tính). Tới tâm ô kế tiếp, nó gửi báo cáo (STEP / TURN /
    RFID / BATCH_DONE); gửi thất bại (không có ACK) -> interlock(): đứng ngay tại tâm ô
    đó, huỷ mọi lệnh còn lại, halted=True, giữ các báo cáo chưa ACK trong outbox. Nhận
    được bất kỳ gói nào từ server (HELLO, !R...) = liên kết đã thông -> gửi lại outbox
    trước (server biết robot đứng ở ô nào), rồi mới xử lý gói. Chỉ !R gỡ halted và
    trả BATCH_DONE. Robot vì vậy luôn đứng ở TÂM Ô: A (chưa nhận batch) hoặc ô vừa tới.

Khác Toàn (có chủ ý, đã chốt):
  1. BỎ chốt is_cell_free — robot KHÔNG tự chờ ô trống. Việc hai xe không vào
     cùng một ô là trách nhiệm của THUẬT TOÁN; khi nhiễu làm lệch kế hoạch, va
     chạm được phép xảy ra để nền tảng ĐO được.
  2. Nối lệnh khi đang chạy: nếu lệnh F tới lúc xe còn đang chạy đoạn F cuối,
     biên dạng được lập lại từ vận tốc hiện tại (xe không phanh về 0 ở cuối ô).
     Với batch gửi trọn (hệ của nhóm) nhánh này không bao giờ chạy -> giống hệt
     Toàn. Cần cho thuật toán gửi từng bước (Liu et al.) để không bị chậm oan.
  3. Sau !K xe tăng tốc lại từ 0 (Toàn giữ nguyên vận tốc cũ — phi vật lý).
  4. Motion delay (nhiễu): ở đầu mỗi hành động (mỗi ô của chuỗi F, mỗi lần
     quay), bộ nhiễu có thể bắt xe đứng thêm 1 bước thời gian. Nếu đang giữa
     chuỗi F, xe dừng tại tâm ô rồi tăng tốc lại."""
from simlab.params import TICK_MS, ProfileFrom

_DIR = {'N': (0, 1), 'E': (1, 0), 'S': (0, -1), 'W': (-1, 0)}
_LEFT = {'N': 'W', 'W': 'S', 'S': 'E', 'E': 'N'}
_RIGHT = {'N': 'E', 'E': 'S', 'S': 'W', 'W': 'N'}
_ANGLE = {'N': 0.0, 'E': 90.0, 'S': 180.0, 'W': 270.0}


class Robot:
    def __init__(self, name, x, y, heading, params, motion_noise=None):
        self.name = name
        self.p = params
        self.dt = TICK_MS / 1000.0
        self.x, self.y, self.heading = x, y, heading
        self.pending = []
        self.cmd = None
        self.locked = False                 # !B
        self.halted = False                 # chốt an toàn liên lạc — chỉ !R gỡ
        self.outbox = []                    # báo cáo chưa được ACK, gửi lại khi liên kết thông
        self.hold = 0                       # tick còn phải đứng do motion delay
        self.motion_noise = motion_noise    # callable(robot) -> số tick đứng thêm (0 = không trễ)
        self.delayed_now = False            # tick vừa rồi xe đứng vì motion delay
        self.odometer_cm = 0.0
        # chuỗi F
        self._cells = 0                     # số ô của chuỗi
        self._done = 0                      # số ô đã tới
        self._dist = 0.0                    # cm đã đi trong chuỗi
        self._seg_start = 0.0               # cm tại lúc lập biên dạng hiện tại
        self._profile = None
        self._k = 0                         # tick đã trôi trong biên dạng hiện tại
        # quay
        self._turn_total = 0
        self._turn_left = 0
        self._report_done = False           # !R khi không còn hành động dở -> BATCH_DONE ở tick kế

    # ------------------------------------------------------------------
    # Nhận lệnh
    # ------------------------------------------------------------------
    def accept_batch(self, commands):
        commands = [c for c in commands if c in ('F', 'L', 'R')]
        if not commands:
            return
        if self.cmd == 'F' and not self.pending and commands[0] == 'F':
            extra = 0
            while commands and commands[0] == 'F':
                commands.pop(0)
                extra += 1
            self._extend_chain(extra)
        self.pending.extend(commands)
        if self.cmd is None:
            self._start_next()

    def set_locked(self, locked):
        if locked == self.locked:
            return
        self.locked = locked
        if not locked and self.cmd == 'F':
            self._replan(0.0)               # đứng phanh xong -> tăng tốc lại từ 0

    def clear(self):
        """Huỷ mọi lệnh còn lại (không dùng bởi hệ của nhóm)."""
        self.pending.clear()

    def interlock(self, unsent):
        """Báo cáo tại tâm ô gửi thất bại (không ACK): đứng NGAY tại tâm ô vừa tới,
        huỷ mọi lệnh còn lại của batch, chờ !R. Gọi ngay sau tick() phát báo cáo đó —
        lúc ấy robot đúng tâm ô (STEP/TURN chỉ phát khi tới tâm ô / quay xong) và lệnh
        kế tiếp nếu đã bắt đầu thì chưa nhích."""
        self.outbox.extend(unsent)
        self.pending.clear()
        self.cmd, self._profile = None, None
        self._turn_left = self._turn_total = 0
        self.hold = 0
        self.halted = True

    def take_outbox(self):
        out, self.outbox = self.outbox, []
        return out

    def abort(self):
        """!R — huỷ batch (xem docstring module)."""
        velocity = self._velocity()         # 0 nếu đang bị phanh / trễ / đứng do mất kết nối
        self.pending.clear()
        self.locked = False
        self.halted = False
        if self.cmd == 'F':
            progress = self._dist - self._done * self.p.cell_cm
            if progress <= 1e-9:
                self.cmd, self._profile, self.hold = None, None, 0
            else:
                self._cells = self._done + 1          # chỉ đi nốt ô đang vào
                self._replan(velocity)
        elif self.cmd in ('L', 'R') and self._turn_left == self._turn_total:
            self.cmd, self.hold = None, 0
        if self.cmd is None:
            self._report_done = True

    # ------------------------------------------------------------------
    def _remaining_cm(self):
        return self._cells * self.p.cell_cm - self._dist

    def _replan(self, v0):
        self._seg_start = self._dist
        self._k = 0
        self._profile = ProfileFrom(v0, self._remaining_cm(), self.p.speed_cm_s, self.p.acceleration_cm_s2)

    def _velocity(self):
        if self._profile is None or self.locked or self.halted or self.hold > 0:
            return 0.0
        return self._profile.velocity(self._k * self.dt)

    def _extend_chain(self, extra):
        v = self._velocity()
        self._cells += extra
        self._replan(v)

    def _roll_delay(self):
        if self.motion_noise is None:
            return 0
        return max(0, int(self.motion_noise(self)))

    def _start_next(self):
        if not self.pending:
            self.cmd = None
            self._profile = None
            return False
        self.cmd = self.pending.pop(0)
        if self.cmd == 'F':
            cells = 1
            while self.pending and self.pending[0] == 'F':
                self.pending.pop(0)
                cells += 1
            self._cells, self._done, self._dist = cells, 0, 0.0
            self._replan(0.0)
        else:
            self._turn_total = self._turn_left = self.p.command_ticks(self.cmd)
        self.hold = self._roll_delay()
        return True

    # ------------------------------------------------------------------
    # Một tick
    # ------------------------------------------------------------------
    def tick(self):
        """Tiến 1 tick. Trả list sự kiện: ('STEP', heading) | ('TURN', 'L'|'R', heading_mới)
        | ('BATCH_DONE',)."""
        events = []
        self.delayed_now = False
        if self._report_done:
            self._report_done = False
            if self.cmd is None:
                return [('BATCH_DONE',)]
        if self.locked or self.halted or self.cmd is None:
            return events
        if self.hold > 0:
            self.hold -= 1
            self.delayed_now = True
            return events

        if self.cmd == 'F':
            self._k += 1
            target = self._seg_start + self._profile.distance(self._k * self.dt)
            if self._k * self.dt >= self._profile.duration:
                target = self._cells * self.p.cell_cm
            # Tối đa 1 ô mỗi tick (như Toàn) để mọi lần vào ô đều được ghi nhận.
            limit = (self._done + 1) * self.p.cell_cm
            new = min(target, limit)
            if new > self._dist:
                self.odometer_cm += new - self._dist
                self._dist = new
            if self._dist < limit - 1e-9:
                return events
            dx, dy = _DIR[self.heading]
            self.x, self.y = self.x + dx, self.y + dy
            self._done += 1
            events.append(('STEP', self.heading))
            if self._done < self._cells:
                delay = self._roll_delay()
                if delay:
                    self.hold = delay
                    self._replan(0.0)       # dừng ở tâm ô, lát nữa tăng tốc lại
                return events
        else:
            self._turn_left -= 1
            if self._turn_left > 0:
                return events
            self.heading = (_LEFT if self.cmd == 'L' else _RIGHT)[self.heading]
            events.append(('TURN', self.cmd, self.heading))

        if not self._start_next():
            events.append(('BATCH_DONE',))
        return events

    # ------------------------------------------------------------------
    def pose(self):
        """(x, y, góc) THẬT — x, y theo đơn vị ô; góc 0 = N, 90 = E."""
        x, y = float(self.x), float(self.y)
        angle = _ANGLE[self.heading]
        if self.cmd == 'F':
            progress = (self._dist - self._done * self.p.cell_cm) / self.p.cell_cm
            dx, dy = _DIR[self.heading]
            x += dx * progress
            y += dy * progress
        elif self.cmd in ('L', 'R') and self._turn_total:
            done = (self._turn_total - self._turn_left) * self.dt
            progress = min(1.0, done / self.p.turn_seconds)
            angle += (-90.0 if self.cmd == 'L' else 90.0) * progress
        return x, y, angle % 360.0

    @property
    def moving(self):
        return self.cmd is not None and not self.locked and not self.halted
