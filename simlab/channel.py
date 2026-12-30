# ============================================================
# SIMLAB | Kênh truyền thông server <-> robot + nhiễu (Liu et al. 2021)
# ============================================================
"""Mặc định LÝ TƯỞNG: lệnh xuống tới robot ngay trong tick gửi, phản hồi lên tới
server ngay trong tick phát (như HETHONG/Toàn). Không mô phỏng gateway/ESP-NOW.

Nhiễu "communication" theo Liu et al. (mục VI): ở mỗi BƯỚC THỜI GIAN,
  - mỗi xe đang mất kết nối được nối lại với xác suất fc;
  - mỗi xe đang nối bị mất kết nối với xác suất pc (= 1/1008, tỉ lệ theo xe
    của bài báo).
Trong lúc mất kết nối, gói tin KHÔNG mất mà bị GIỮ LẠI và tới nơi theo đúng thứ
tự ngay khi nối lại — tức là "communication delay":
  - lệnh xuống (batch, !B, !K) chưa tới robot -> robot cứ chạy nốt lệnh đã nhận;
  - phản hồi lên (STEP/TURN/BATCH_DONE/RFID) chưa tới server;
  - tư thế server biết về xe đứng yên ở giá trị nhận được lần cuối.

Đó là mô hình 'hold' (params.comm_model). Mô hình 'ack' (mặc định, 19/10 — giao thức
chốt an toàn 2 nút {A, B}): gói không tới nơi thì MẤT và bên gửi BIẾT là thất bại
(send_* trả False — tương đương không nhận được ACK của tầng liên kết). Không ai biết
"ngay lúc t=0" là kênh đã đứt: robot biết khi báo cáo tại tâm ô thất bại, server biết
khi quá hạn không thấy tiến độ (core/comm_watchdog.py).

Kênh cũng đếm các chỉ số bất định của Table II (AveCommLostN, MaxCommLostN,
MaxCommLostT)."""
from collections import deque


class Channel:
    def __init__(self, names, params, rng, step_ticks):
        self.p = params
        self.rng = rng
        self.step_ticks = max(1, int(step_ticks))
        self.connected = {name: True for name in names}
        self.lost_since = {}                 # tên -> tick bắt đầu mất kết nối
        self._down = {name: deque() for name in names}
        self._up = {name: deque() for name in names}
        self.on_down = None                  # callable(name, message) -> robot nhận lệnh
        self.on_up = None                    # callable(name, event) -> server nhận phản hồi
        self.on_link = None                  # callable(name, connected)
        self.disconnect_events = 0
        self.longest_lost_ticks = 0
        self._lost_samples = 0
        self._steps = 0
        self.max_lost = 0
        self.held_down = 0                   # số gói xuống từng phải giữ ('hold')
        self.held_up = 0
        self.mode = getattr(params, 'comm_model', 'hold')
        self.dropped_down = 0                # gói xuống bị mất ('ack')
        self.failed_up = 0                   # gói lên gửi thất bại ('ack')
        self.forced_offline = set()

    def force_outage(self, name, tick):
        self.forced_offline.add(name)
        if self.connected[name]:
            self.connected[name] = False
            self.lost_since[name] = tick
            self.disconnect_events += 1
            if self.on_link:
                self.on_link(name, False)

    def end_outage(self, name, tick):
        self.forced_offline.discard(name)
        if not self.connected[name]:
            self._reconnect(name, tick)

    # ------------------------------------------------------------------
    def send_down(self, name, message):
        """True nếu tới nơi. 'hold': chưa tới thì giữ lại; 'ack': chưa tới thì mất."""
        if self.connected.get(name, True):
            self.on_down(name, message)
            return True
        if self.mode == 'hold':
            self._down[name].append(message)
            self.held_down += 1
        else:
            self.dropped_down += 1
        return False

    def send_up(self, name, event):
        """True nếu tới nơi (= có ACK). 'hold': chưa tới thì giữ lại; 'ack': thất bại."""
        if self.connected.get(name, True):
            self.on_up(name, event)
            return True
        if self.mode == 'hold':
            self._up[name].append(event)
            self.held_up += 1
        else:
            self.failed_up += 1
        return False

    def is_connected(self, name):
        return self.connected.get(name, True)

    # ------------------------------------------------------------------
    def update(self, tick):
        """Gọi mỗi tick; tung xác suất ở mỗi biên bước thời gian."""
        if tick % self.step_ticks:
            return
        lost = [n for n, ok in self.connected.items() if not ok]
        self._steps += 1
        self._lost_samples += len(lost)
        self.max_lost = max(self.max_lost, len(lost))
        fail, recover = self.p.comm_fail_pct / 100.0, self.p.comm_recover_pct / 100.0
        if not lost and fail <= 0:
            return
        healthy = [n for n, ok in self.connected.items() if ok]
        # Cùng một ảnh chụp đầu bước: xe vừa nối lại không bị tung "mất" ngay trong bước đó.
        for name in lost:
            if name not in self.forced_offline and self.rng.random() < recover:
                self._reconnect(name, tick)
        for name in healthy:
            if fail > 0 and self.rng.random() < fail:
                self.connected[name] = False
                self.lost_since[name] = tick
                self.disconnect_events += 1
                if self.on_link:
                    self.on_link(name, False)

    def _reconnect(self, name, tick):
        self.connected[name] = True
        self.longest_lost_ticks = max(self.longest_lost_ticks, tick - self.lost_since.pop(name, tick))
        if self.on_link:
            self.on_link(name, True)
        # Tới nơi đúng thứ tự: lệnh xuống trước (robot), phản hồi lên sau (server).
        down, up = self._down[name], self._up[name]
        while down:
            self.on_down(name, down.popleft())
        while up:
            self.on_up(name, up.popleft())

    def lost_count(self):
        return sum(1 for ok in self.connected.values() if not ok)

    def stats(self, tick):
        longest = max([self.longest_lost_ticks] + [tick - t for t in self.lost_since.values()])
        return {"disconnect_events": self.disconnect_events,
                "ave_comm_lost_n": self._lost_samples / self._steps if self._steps else 0.0,
                "max_comm_lost_n": self.max_lost,
                "max_comm_lost_steps": longest / self.step_ticks,
                "held_down": self.held_down, "held_up": self.held_up,
                "dropped_down": self.dropped_down, "failed_up": self.failed_up}
