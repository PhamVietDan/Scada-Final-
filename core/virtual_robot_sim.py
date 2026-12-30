# ============================================================
# Virtual Robot Sim | Mô hình robot ẢO — thực thi lệnh theo TICK
# ============================================================
"""
Mô phỏng hành vi vật lý của 1 robot thật ở mức "đủ dùng": nhận batch lệnh
[F, L, R], thực thi TỪNG lệnh một với thời gian tính bằng TICK theo quy ước
động học ảo (VIRTUAL_MOVE_TICKS / VIRTUAL_TURN_TICKS trong config/settings.py)
— KHÔNG phải tức thời, KHÔNG phải wall-clock.

Robot ảo giữ "sự thật mặt đất" (ground truth: x, y, heading) RIÊNG, độc lập với
RobotState trong FleetManager — giống hệt cách robot thật có vị trí vật lý
riêng mà server chỉ biết qua phản hồi UART. VirtualGateway đọc sự kiện từ đây
và bắn lại y hệt luồng callback mà SerialGateway dùng cho robot thật.
"""
from config.settings import (
    VIRTUAL_MOVE_TICKS, VIRTUAL_TURN_TICKS, VIRTUAL_STARTUP_TICKS,
    VIRTUAL_BLOCKED_ABORT_TICKS,
)

_DIR = {'N': (0, 1), 'E': (1, 0), 'S': (0, -1), 'W': (-1, 0)}
_LEFT = {'N': 'W', 'W': 'S', 'S': 'E', 'E': 'N'}
_RIGHT = {'N': 'E', 'E': 'S', 'S': 'W', 'W': 'N'}


class VirtualRobotSim:
    """1 robot ảo — thực thi batch lệnh theo tick, sinh sự kiện phản hồi."""

    def __init__(self, name, x, y, heading):
        self.name = name
        self.x = x
        self.y = y
        self.heading = heading
        self.pending_commands = []
        self.current_cmd = None
        self.ticks_left = 0
        self.online = False
        self._startup_ticks_left = VIRTUAL_STARTUP_TICKS
        self._blocked_streak = 0  # số tick liên tiếp bị chặn bởi is_cell_free

    def accept_batch(self, commands):
        """Nhận thêm 1 batch lệnh mới (giống ESP32 nhận gói UART)."""
        self.pending_commands.extend(commands)
        if self.current_cmd is None:
            self._start_next()

    def visual_pose(self, fraction=0.0):
        """Nội suy trên đúng đoạn đang thực thi, không nối tắt qua góc."""
        if not self.online or self.current_cmd != 'F' or self._blocked_streak:
            return float(self.x), float(self.y)
        progress = min(1.0, max(0.0, (VIRTUAL_MOVE_TICKS - self.ticks_left + fraction) / VIRTUAL_MOVE_TICKS))
        dx, dy = _DIR[self.heading]
        return self.x + dx * progress, self.y + dy * progress

    def _start_next(self):
        """Bắt đầu lệnh kế tiếp trong hàng đợi. Trả False nếu hàng đợi đã rỗng (batch xong)."""
        self._blocked_streak = 0
        if not self.pending_commands:
            self.current_cmd = None
            return False
        self.current_cmd = self.pending_commands.pop(0)
        self.ticks_left = VIRTUAL_MOVE_TICKS if self.current_cmd == 'F' else VIRTUAL_TURN_TICKS
        return True

    def tick(self, is_cell_free=None):
        """Tiến 1 tick. Trả về list sự kiện đã hoàn thành trong tick này, VD:
        [('ONLINE',)], [('STEP', 'N', 1)], [('TURN', 'L')], [('BATCH_DONE',)].

        `is_cell_free(x, y)`: hàm kiểm tra ô đích có đang bị 1 robot ảo KHÁC
        chiếm giữ NGAY THỜI ĐIỂM này không. Vì bảng đặt chỗ (reservation) của
        CA* giả định "1 hành động = 1 tick lập kế hoạch", trong khi robot ảo
        thực thi F/L/R mất NHIỀU tick thực (VIRTUAL_MOVE_TICKS/VIRTUAL_TURN_TICKS)
        — 2 mốc thời gian này lệch nhau, nên chỉ riêng bảng đặt chỗ không còn đủ
        đảm bảo an toàn tuyệt đối. Robot ảo (khác robot thật) HOÀN TOÀN có thể bị
        giữ lại giữa chừng một cách an toàn, nên ta tận dụng đặc quyền đó: nếu ô
        đích đang có robot khác đứng, trì hoãn thêm 1 tick rồi thử lại.

        QUAN TRỌNG: việc trì hoãn này CÓ GIỚI HẠN (VIRTUAL_BLOCKED_ABORT_TICKS).
        Trong khi robot đang "chờ BATCH_DONE" (wait_robot=True), FleetManager
        HOÀN TOÀN bỏ qua robot này — không kiểm tra kẹt, không replan, không có
        cơ chế phá deadlock nào chạy được (đây là thiết kế đúng cho robot THẬT,
        vì server không thể ngắt giữa chừng 1 lệnh vật lý). Nếu cứ trì hoãn vô
        hạn định, một khu vực đông robot ảo có thể tự khoá nhau vĩnh viễn mà
        không thành phần nào phát hiện ra để xử lý (ùn tắc không tự giải phóng).
        Do đó, sau khi bị chặn liên tục quá ngưỡng, robot ảo TỰ HUỶ phần lệnh
        còn lại và báo BATCH_DONE sớm — trả quyền replan lại cho FleetManager
        (vốn đã có sẵn cơ chế chờ/né/phá deadlock hoạt động tốt, chỉ là không
        chạy được khi wait_robot=True kéo dài quá lâu).
        """
        events = []

        if not self.online:
            self._startup_ticks_left -= 1
            if self._startup_ticks_left <= 0:
                self.online = True
                events.append(('ONLINE',))
            return events

        if self.current_cmd is None:
            return events

        self.ticks_left -= 1
        if self.ticks_left > 0:
            return events

        cmd = self.current_cmd
        if cmd == 'F':
            dx, dy = _DIR[self.heading]
            nx, ny = self.x + dx, self.y + dy
            if is_cell_free is not None and not is_cell_free(nx, ny):
                self._blocked_streak += 1
                if self._blocked_streak >= VIRTUAL_BLOCKED_ABORT_TICKS:
                    # Bị chặn quá lâu — huỷ phần lệnh còn lại, báo BATCH_DONE
                    # SỚM để FleetManager replan lại từ vị trí hiện tại, thay vì
                    # tiếp tục lặng lẽ thử lại vô thời hạn.
                    self.pending_commands.clear()
                    self.current_cmd = None
                    self._blocked_streak = 0
                    events.append(('BATCH_DONE',))
                    return events
                # Ô đích đang bị chiếm — trì hoãn 1 tick, KHÔNG hoàn thành lệnh
                self.ticks_left = 1
                return events
            self.x, self.y = nx, ny
            events.append(('STEP', self.heading, 1))
        elif cmd == 'L':
            self.heading = _LEFT[self.heading]
            events.append(('TURN', 'L'))
        elif cmd == 'R':
            self.heading = _RIGHT[self.heading]
            events.append(('TURN', 'R'))

        has_more = self._start_next()
        if not has_more:
            events.append(('BATCH_DONE',))
        return events
