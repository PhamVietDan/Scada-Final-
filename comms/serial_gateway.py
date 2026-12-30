# ============================================================
# Serial Gateway Controller | Giao tiếp UART với ESP32 Gateway
# Kế thừa logic từ SEVER (1).py - RobotControllerApp
# ============================================================
import serial
import threading
import queue
import time
import re
import math
import random

from comms.protocol import parse_master_line
from comms.dispatch import StepDispatcher, _DIR, _LEFT, _RIGHT
from algorithms.local_avoidance import (
    LocalCollisionAvoidance, BRAKE, conflict_point, parallel_opposite, signed_ahead,
)
from config.settings import (
    BRAKE_LOOKAHEAD_CELLS, ADG_DEADLOCK_TICKS, UART_BAUDRATE,
    STEP_CM, CELL_CM, BRAKE_STOP_CM, RELEASE_CM,
    BATCH_ACK_TIMEOUT_TICKS, BATCH_ACK_MAX_RETRIES,
)


class SerialGateway:
    """Quản lý kết nối UART với ESP32 Gateway.
    
    Kế thừa trực tiếp logic từ SEVER (1).py:
    - toggle_connection: Kết nối/ngắt Serial
    - read_serial: Thread đọc data liên tục
    - pump_queues: Gửi batch lệnh cho từng robot
    - _parse_master_line: Parse tin nhắn từ Gateway
    - set_pose: Gửi vị trí đến robot
    """

    def __init__(self):
        self.ser = None
        self.connected = False
        self.reading = False
        # Queue an toàn cho Tkinter thread
        self.ui_q = queue.Queue()
        # HÀNG ĐỢI SỰ KIỆN ROBOT — luồng đọc serial CHỈ xếp hàng vào đây, toàn bộ
        # việc sửa trạng thái do drain_events() làm trên LUỒNG LOGIC. Một Queue duy
        # nhất, một producer → thứ tự frame được giữ nguyên tuyệt đối.
        # Phần tử: (ts, kind, target, data) với kind ∈ STEP/POS/TURN/BATCH_DONE/
        # RFID/DONE/OTHER. Xem _read_loop và drain_events.
        self.event_q = queue.Queue()
        # Callbacks
        self._on_serial_log = None       # callback(msg: str)
        self._on_robot_online = None     # callback(target: str)
        self._on_step = None             # callback(target, heading, count)
        self._on_pos_update = None       # callback(target, x, y, heading)
        self._on_batch_done = None       # callback(target: str)
        self._on_turn = None             # callback(target, direction)
        self._on_rfid = None             # callback(target, uid: str)
        # Reference to robots dict (set by main_hardware)
        self.robots = None
        # ADG: tham chiếu CooperativePlanner (dashboard tiêm vào) để đọc cell_seq —
        # thứ tự-ô do kế hoạch quyết định. None = chưa tiêm → tầng phanh fallback
        # Phương án A (ID cho cắt ngang, phanh xe-sau cho bám đuôi).
        self.coop = None
        # StepDispatcher (per-cell dispatch) KHÔNG còn là trọng tài gửi lệnh:
        # pump_queues() nay gửi TRỌN batch path giống main_hardware.py. Instance
        # này chỉ giữ lại để force_release()/reset() trong _read_loop & set_robots
        # không lỗi (trở thành no-op vô hại vì sổ in_flight luôn rỗng).
        self.dispatcher = StepDispatcher(
            timeout_for=lambda cmds: len(cmds) * 20 + 200,
            warn=self._log,
        )
        # Cổng chính sách do dashboard tiêm vào: callable(RobotState) -> bool.
        # None = cho phép tất cả (giữ tương thích khi chạy headless).
        self.dispatch_allow = None
        # Watchdog liên lạc (core/comm_watchdog.py) — main.py tiêm vào ở mode REAL.
        # None = hành vi cũ.
        self.watchdog = None

        # === CHỐNG VA CHẠM RUNTIME (lệnh phanh 'B') ===
        # _inflight_path[name] = danh sách ô (x,y) mà batch đang chạy sẽ đi qua
        # (theo thứ tự). Kết hợp vị trí XÁC NHẬN (STEP) để tính "cửa sổ trượt".
        self._inflight_path = {}
        # _inflight_turns[name] = các ô batch đang chạy sẽ QUAY TẠI CHỖ (+ ô cuối batch).
        # Chỉ tầng tránh va chạm của simlab đọc (vòng quét khi quay); bộ gốc bỏ qua.
        self._inflight_turns = {}
        # _inflight_end_pose[name] = (x, y, heading): vị trí + hướng DỰ KIẾN sau khi
        # robot chạy hết batch (tính từ lệnh đã gửi). Dùng để SNAP vị trí server khi
        # nhận BATCH_DONE → sửa desync tích lũy do mất gói STEP trên UART.
        self._inflight_end_pose = {}
        # TRÁNH VA CHẠM CỤC BỘ — thuật toán nằm ở algorithms/local_avoidance.py;
        # gateway chỉ gửi lệnh nó quyết định. Hai sổ dưới đây LÀ sổ của module
        # (cùng đối tượng dict), giữ tên cũ vì pump_queues/check_pending_acks/
        # dashboard đọc trực tiếp:
        # _braked[name] = {'blocker': xe được ưu tiên, 'point': (px,py) ĐIỂM XUNG ĐỘT,
        #                  'kind': 'cross'|'follow'} — xe đang bị giữ bởi '!B'.
        # _braked_ticks[name] = số logic-tick liên tục xe đang bị phanh (phá deadlock).
        self.local_avoidance = LocalCollisionAvoidance()
        self._braked = self.local_avoidance.braked
        self._braked_ticks = self.local_avoidance.braked_ticks
        # _last_motion[name] = 'TURN' | 'STEP' — loại frame CHUYỂN ĐỘNG gần nhất robot
        # gửi lên. Dùng để phá thế HOÀ ở CA 1 của check_collisions_and_brake (xem đó).
        # CHỈ ghi bởi STEP và TURN, cố ý BỎ QUA RX/HT/DONE/ERR/MSG: robot đang quay mà
        # nhận !B sẽ vọng lại '@n,RX:!B', nếu lấy "frame @ gần nhất" thì frame vọng đó
        # che mất TURN và cờ tắt oan. Firmware KHÔNG gửi DONE cho lệnh TURN (log xác
        # nhận chuỗi luôn là TURN → 6×STEP → DONE), nên cờ 'TURN' đứng đúng từ lúc
        # nhận lệnh quay tới bước đi thẳng ĐẦU TIÊN sau đó — đúng nghĩa "vừa quay xong".
        self._last_motion = {}
        # _pending_ack[name] = {'cmds': [...], 'wait': tick còn lại, 'tries': đã gửi lại}
        # Batch ĐÃ RỜI server nhưng CHƯA có bằng chứng tới nơi. Firmware gateway bản
        # mới không còn retry, nên phát hiện mất gói là việc của server — xem
        # check_pending_acks(). Chỉ facade giữ bảng này; trạm con không bao giờ chạm.
        self._pending_ack = {}
        # Sổ đếm cả phiên cho báo cáo lúc DỪNG — xem ack_report().
        # _ack_sent[name]   = số batch đã gửi (không kể lần gửi lại)
        # _ack_resent[name] = số lần PHẢI gửi lại vì không thấy hồi âm
        # _ack_lost[name]   = số batch mất hẳn (gửi lại rồi vẫn im)
        self._ack_sent = {}
        self._ack_resent = {}
        self._ack_lost = {}
        # Thẻ THẾ HỆ của luồng đọc. connect() vứt handle thread và disconnect()
        # không join, nên nếu connect() được gọi trong ~20-50ms sau disconnect()
        # thì luồng đọc CŨ chưa kịp thấy reading=False; nó sẽ chạy tiếp trên
        # self.ser MỚI => 2 producer trên cùng 1 event_q => frame STEP nhân đôi =>
        # desync vị trí âm thầm. Mỗi lần connect tăng thẻ; luồng cũ thấy thẻ đổi
        # thì tự thoát. Cửa sổ đua hẹp nhưng hậu quả nặng, chặn thì rẻ.
        self._gen = 0
        # (_pair_dist / _at_risk / _passed_pairs ĐÃ BỎ — tầng phanh nay quyết định
        #  bằng HÌNH HỌC TỨC THỜI của 1 tick, không còn so với tick trước.)

    def use_local_avoidance(self, avoidance):
        """Thay tầng tránh va chạm cục bộ (VD bộ dùng chung với simlab — main.py khi
        bật REAL_USE_SIMLAB_ALGORITHMS). _braked/_braked_ticks trỏ sang sổ của bộ mới."""
        self.local_avoidance = avoidance
        self._braked = avoidance.braked
        self._braked_ticks = avoidance.braked_ticks

    def set_robots(self, robots_dict):
        """Liên kết với dict robots từ FleetManager."""
        self.robots = robots_dict
        # Vứt sự kiện tồn đọng: chúng thuộc về danh sách robot CŨ, áp vào danh
        # sách mới là sai (VD frame STEP của robot vừa bị gỡ khỏi phiên).
        self._clear_event_q()
        self.dispatcher.reset()
        self._inflight_path.clear()
        self._inflight_turns.clear()
        self._inflight_end_pose.clear()
        self._braked.clear()
        self._braked_ticks.clear()
        self._last_motion.clear()

    # ============================================================
    # KẾT NỐI / NGẮT SERIAL (giống toggle_connection trong SEVER)
    # ============================================================
    def connect(self, port, baudrate=UART_BAUDRATE):
        """Kết nối UART. Return True nếu thành công.
        baudrate mặc định lấy từ config UART_BAUDRATE (phải khớp firmware gateway)."""
        try:
            # write_timeout=0.5: KHÔNG để ser.write() chặn vô hạn. Mọi lệnh ghi đều
            # chạy trên LUỒNG LOGIC (Tk), nên một cổng treo (đệm OS đầy mà thiết bị
            # không rút) sẽ đóng băng cả drain_events/pump_queues/
            # check_collisions_and_brake — tức mất luôn giám sát phanh. Nguy hiểm
            # hơn hẳn khi chạy NHIỀU trạm: cổng trạm A treo là robot trạm B vẫn
            # chạy mà không còn ai phanh. SerialTimeoutException đã được except
            # trong send_raw_line/send_batch nuốt sẵn.
            self.ser = serial.Serial(port, baudrate, timeout=1, write_timeout=0.5)
            self.connected = True
            self.reading = True
            self._clear_event_q()      # không để frame phiên cũ rò sang phiên mới
            self._gen += 1             # vô hiệu hoá luồng đọc của lần kết nối trước
            threading.Thread(target=self._read_loop, args=(self._gen,),
                             daemon=True).start()
            self._log(f">>> CONNECTED to {port}")
            return True
        except Exception as e:
            self._log(f"ERR: Không kết nối được: {e}")
            return False

    def disconnect(self):
        """Ngắt kết nối."""
        self.connected = False
        self.reading = False
        if self.ser:
            try:
                self.ser.close()
            except:
                pass
        self._clear_event_q()
        self._log(">>> DISCONNECTED")

    def is_connected(self):
        return self.connected and self.ser is not None

    # ============================================================
    # GỬI LỆNH (kế thừa từ pump_queues + _send_raw_line)
    # ============================================================
    def send_raw_line(self, cmd):
        """Gửi 1 dòng raw qua Serial. Giống _send_raw_line trong SEVER."""
        if not cmd:
            return
        if self.ser and self.connected:
            try:
                self.ser.write((cmd + "\n").encode())
                self._log(f">>> {cmd}")
            except Exception as e:
                self._log(f"ERR Send: {e}")
        else:
            self._log("ERR: CHƯA KẾT NỐI UART")

    def send_batch(self, robot_name, commands):
        """Gửi batch lệnh đến 1 robot. Giống pump_queues logic trong SEVER.

        Args:
            robot_name: VD "ESP1"
            commands: List lệnh VD ['F', 'F', 'L']
        """
        if not self.ser or not self.connected:
            self._log("ERR: CHƯA KẾT NỐI UART")
            return False
        if not commands:
            return False
        try:
            full_cmd = "".join(commands)
            msg = f"{robot_name} {full_cmd}\n"
            self.ser.write(msg.encode())
            self._log(f">>> SENT BATCH: {robot_name} {full_cmd}")
            return True
        except Exception as e:
            self._log(f"ERR Send: {e}")
            return False

    def pump_queues(self):
        """Gửi TRỌN batch path xuống robot — GIỐNG main_hardware.py.

        Gom các lệnh di chuyển F/L/R liên tiếp trong path_queue cho tới khi gặp
        WAIT rồi gửi 1 lần duy nhất, khóa robot (wait_robot=True) chờ BATCH_DONE.

        LƯU Ý AN TOÀN: đây là gửi VÒNG HỞ — batch đã rời server thì không thu hồi
        được, KHÔNG có cấp-phép-theo-ô như StepDispatcher. An toàn va chạm phụ
        thuộc HOÀN TOÀN vào chất lượng quy hoạch Cooperative A*. Cổng chính sách
        dispatch_allow (DỪNG hệ / pause / manual_override) vẫn được tôn trọng,
        nhưng chỉ chặn batch MỚI — robot đang chạy dở batch sẽ đi hết batch đó."""
        if not self.ser or not self.connected:
            return
        if not self.robots:
            return
        for name, r in self.robots.items():
            # Robot đang bận chờ BATCH_DONE → bỏ qua
            if getattr(r, 'wait_robot', False):
                continue
            # Robot chưa online (chờ tín hiệu robot thật) → bỏ qua
            if not getattr(r, 'alive', True):
                continue
            # Xe TREO / MẤT LIÊN LẠC: batch gửi lúc này sẽ tới muộn, chạy theo lịch cũ.
            if getattr(r, 'hung', False) or not getattr(r, 'comm_ok', True):
                continue
            if not r.path_queue:
                continue
            # Cổng chính sách của dashboard (DỪNG hệ, robot pause, manual...)
            if self.dispatch_allow is not None and not self.dispatch_allow(r):
                continue
            # Chưa hết đoạn ĐỨNG CHỜ theo lịch CA* (WaitToken của CA* simlab). CA* gốc
            # không đặt dispatch_not_before (luôn 0) nên điều kiện này không bao giờ chặn.
            if getattr(r, 'dispatch_tick', 0) < getattr(r, 'dispatch_not_before', 0):
                continue

            # Trích các lệnh di chuyển liên tiếp cho tới khi gặp WAIT
            hw_cmds = []
            for c in r.path_queue:
                if c in ('F', 'L', 'R'):
                    hw_cmds.append(c)
                elif c == 'WAIT':
                    break  # Chạm block WAIT → dừng gom, gửi phần đã có
            if not hw_cmds:
                # Đầu queue là WAIT → KHÔNG gửi, để FleetManager tự pop() từng vòng
                continue

            # (GATE prefix-an-toàn ĐÃ GỠ — chỉ còn DUY NHẤT 1 cơ chế tránh va chạm là
            #  phanh theo KHOẢNG CÁCH !B/!K trong check_collisions_and_brake.)
            # Gửi TRỌN batch; việc dừng/tránh hoàn toàn do tầng phanh lo.

            # Nếu robot còn cờ phanh treo (firmware có thể vẫn đang HOLD do !B
            # chưa được !K khớp lại) → gửi !K trước, nếu không batch mới sẽ bị
            # firmware NUỐT vì đang ở trạng thái dừng-chờ.
            if name in self._braked:
                self.send_raw_line(f"{name} !K")
                self._braked.pop(name, None)

            if self.send_batch(name, hw_cmds):
                # Mở phiếu chờ ACK. Gateway không còn retry nên nếu batch rơi trên
                # sóng thì đây là thứ duy nhất phát hiện ra — trong 50ms thay vì
                # 18 giây của hardware_busy_timeout. Xem check_pending_acks().
                self._pending_ack[name] = {'cmds': list(hw_cmds),
                                           'wait': BATCH_ACK_TIMEOUT_TICKS,
                                           'tries': 0,
                                           'sent_at': time.time()}
                self._ack_sent[name] = self._ack_sent.get(name, 0) + 1
                r.wait_robot = True  # Khóa robot, chờ BATCH_DONE
                # Timeout: mỗi lệnh ~1s (20 tick) + 10s (200 tick) đệm — như main_hardware
                r.hardware_busy_timeout = len(hw_cmds) * 20 + 200
                # Lưu "đường ô" batch sẽ đi qua (để check cửa sổ trượt chống va chạm)
                self._inflight_path[name] = self._project_cells(
                    r.x, r.y, r.heading, hw_cmds)
                self._inflight_turns[name] = self._turn_cells(r.x, r.y, r.heading, hw_cmds)
                # Lưu vị trí + hướng DỰ KIẾN cuối batch (để snap khi BATCH_DONE)
                self._inflight_end_pose[name] = self._compute_end_pose(
                    r.x, r.y, r.heading, hw_cmds)
                # Cắt bỏ những lệnh vừa gửi khỏi queue
                r.path_queue = r.path_queue[len(hw_cmds):]

    def check_pending_acks(self):
        """Phát hiện batch rơi trên sóng và GỬI LẠI ĐÚNG CHUỖI BYTE CŨ.

        Gọi mỗi logic tick, TRƯỚC pump_queues (xem _logic_tick_wrapper).

        Vì sao việc này về server: firmware gateway bản mới đã bỏ vòng retry —
        retry ở đó chặn loop() tới 45ms mỗi lệnh, làm nghẽn cả đường gộp sub-step
        và làm trễ luôn lệnh phanh của xe khác. Server không có ràng buộc ấy, lại
        là nơi DUY NHẤT nhìn thấy được cả hai chiều để biết gói có tới hay không.

        KHÔNG đụng vào wait_robot / path_queue / _inflight_* / kế hoạch. Đây thuần
        là gửi lại ở tầng vận chuyển — với tầng trên, chuyện này không xảy ra.
        """
        if not self._pending_ack:
            return
        for name in list(self._pending_ack.keys()):
            ent = self._pending_ack[name]
            r = self.robots.get(name) if self.robots else None

            # Batch đã kết thúc bằng đường khác (BATCH_DONE, hoặc watchdog
            # hardware_busy_timeout đã hết giờ và xoá path_queue) → phiếu ôi, bỏ.
            # Không có nhánh này thì một lần watchdog nổ sẽ để lại phiếu treo và
            # server gửi lại một batch mà kế hoạch đã vứt đi.
            if r is not None and not getattr(r, 'wait_robot', False):
                self._pending_ack.pop(name, None)
                continue
            # Robot đã bị gỡ khỏi phiên → không gửi gì nữa.
            if r is not None and not getattr(r, 'alive', True):
                self._pending_ack.pop(name, None)
                continue

            # ĐANG BỊ PHANH thì im lặng là ĐÚNG, không phải mất gói: firmware robot
            # quay vòng chờ !K ngay ở đầu lệnh (run.h) nên không phát STEP/DONE nào.
            # Gia hạn phiếu thay vì gửi lại — gửi lại lúc này chắc chắn là nhầm.
            if name in self._braked:
                ent['wait'] = BATCH_ACK_TIMEOUT_TICKS
                continue

            ent['wait'] -= 1
            if ent['wait'] > 0:
                continue

            if ent['tries'] >= BATCH_ACK_MAX_RETRIES:
                # Im lặng qua cả lần gửi lại thì gần như chắc không phải rơi gói lẻ mà
                # là robot có vấn đề. Nhường lại cho hardware_busy_timeout + quy hoạch
                # lại, và nói rõ trong log để còn lần ra được.
                self._log(f"!!! {name} MẤT BATCH sau {ent['tries']} lần gửi lại — "
                          f"BỎ CUỘC, nhường cho watchdog. Kiểm tra nguồn/sóng của xe này.")
                self._ack_lost[name] = self._ack_lost.get(name, 0) + 1
                self._pending_ack.pop(name, None)
                continue

            # Tới đây nghĩa là suốt BATCH_ACK_TIMEOUT_TICKS vừa rồi robot KHÔNG phát
            # RX, cũng KHÔNG phát STEP/TURN/DONE/BATCH_DONE nào (5 loại đó đều đã
            # được _apply_event dùng để huỷ phiếu). Hạn được chọn dài hơn thời điểm
            # muộn nhất mà một robot khoẻ mạnh phải phát ra dấu hiệu chuyển động
            # (~265ms — xem BATCH_ACK_TIMEOUT_TICKS), nên im lặng ở đây là BẰNG
            # CHỨNG batch chưa tới, không phải "còn quá sớm để biết".
            tre_ms = (time.time() - ent['sent_at']) * 1000.0
            ent['tries'] += 1
            ent['wait'] = BATCH_ACK_TIMEOUT_TICKS
            self._ack_resent[name] = self._ack_resent.get(name, 0) + 1
            self._log(f"!!! {name} KHÔNG CÓ HỒI ÂM sau {tre_ms:.0f}ms → GỬI LẠI batch "
                      f"(lần {ent['tries']}/{BATCH_ACK_MAX_RETRIES})")
            self.send_batch(name, ent['cmds'])

    def ack_report(self):
        """In bảng tổng kết giao nhận batch của cả phiên. Gọi lúc DỪNG.

        Đây là thước đo TRỰC TIẾP chất lượng chặng gateway→robot — chặng duy nhất
        trước giờ không có dòng log nào chứng minh. Cột 'gửi lại' đếm số lần server
        không thấy hồi âm nào trong hạn; cột 'mất hẳn' là số batch gửi lại rồi vẫn im.

        Đọc thế nào: tỉ lệ gửi lại của TỪNG XE mới là thứ có nghĩa. Log 26-08 cho
        thấy 99/101 batch tới nơi và cả 2 lần mất đều dồn vào MỘT xe — kiểu phân bố
        đó chỉ ra phần cứng một nút, không phải nhiễu chung. Nếu bảng này rải đều
        ở mọi xe thì mới là vấn đề kênh/airtime.
        """
        names = sorted(set(self._ack_sent) | set(self._ack_resent)
                       | set(self._ack_lost))
        if not names:
            self._log(">>> GIAO NHẬN BATCH: chưa gửi batch nào trong phiên này.")
            return
        tong_g = tong_l = tong_m = 0
        self._log("=" * 62)
        self._log(">>> GIAO NHẬN BATCH CẢ PHIÊN (server tự gửi lại khi mất hồi âm)")
        self._log(f"    {'robot':<8}{'đã gửi':>8}{'gửi lại':>9}{'mất hẳn':>9}"
                  f"   tỉ lệ gửi lại")
        for n in names:
            g = self._ack_sent.get(n, 0)
            l = self._ack_resent.get(n, 0)
            m = self._ack_lost.get(n, 0)
            tong_g += g; tong_l += l; tong_m += m
            ti_le = f"{(l / g * 100):.1f}%" if g else "—"
            canh = "  <-- XEM LẠI XE NÀY" if g and (l / g) > 0.05 else ""
            self._log(f"    {n:<8}{g:>8}{l:>9}{m:>9}   {ti_le:>6}{canh}")
        ti_le_all = f"{(tong_l / tong_g * 100):.1f}%" if tong_g else "—"
        self._log(f"    {'TỔNG':<8}{tong_g:>8}{tong_l:>9}{tong_m:>9}"
                  f"   {ti_le_all:>6}")
        self._log("=" * 62)

    @staticmethod
    def _project_cells(x, y, heading, cmds):
        """Từ pose (x,y,heading), áp chuỗi cmds → list ô (x,y) mà mỗi lệnh F đi VÀO
        (theo thứ tự). Lệnh xoay chỉ đổi hướng, không thêm ô."""
        cells = []
        h = heading
        cx, cy = x, y
        for c in cmds:
            if c == 'L':
                h = _LEFT.get(h, h)
            elif c == 'R':
                h = _RIGHT.get(h, h)
            elif c == 'F':
                dx, dy = _DIR.get(h, (0, 0))
                cx, cy = cx + dx, cy + dy
                cells.append((cx, cy))
        return cells

    @staticmethod
    def _turn_cells(x, y, heading, cmds):
        """Các ô batch QUAY TẠI CHỖ, cộng ô cuối (batch sau có thể quay ngay ở đó) —
        như simlab.system_ours._turn_cells."""
        cells = []
        h = heading
        cx, cy = x, y
        for c in cmds:
            if c in ('L', 'R'):
                cells.append((cx, cy))
                h = (_LEFT if c == 'L' else _RIGHT).get(h, h)
            elif c == 'F':
                dx, dy = _DIR.get(h, (0, 0))
                cx, cy = cx + dx, cy + dy
        cells.append((cx, cy))
        return cells

    @staticmethod
    def _compute_end_pose(x, y, heading, cmds):
        """Tính vị trí + hướng CUỐI CÙNG sau khi chạy trọn batch. Dùng để snap
        server khi nhận BATCH_DONE → sửa desync tích lũy từ mất gói STEP (sai số
        chỉ tích lũy, không tự giảm nếu không có cơ chế đối chiếu)."""
        h = heading
        cx, cy = x, y
        for c in cmds:
            if c == 'L':
                h = _LEFT.get(h, h)
            elif c == 'R':
                h = _RIGHT.get(h, h)
            elif c == 'F':
                dx, dy = _DIR.get(h, (0, 0))
                cx, cy = cx + dx, cy + dy
        return (cx, cy, h)

    # ============================================================
    # HÌNH HỌC THẬT — toạ độ robot (cm) & điểm xung đột, CHỈ từ phản hồi vị trí
    # ============================================================
    def _pos_cm(self, r):
        """Toạ độ THẬT của robot trên bản đồ, đơn vị cm, phân giải tới từng step.
        Tâm ô (x,y) = (x*CELL_CM, y*CELL_CM); nếu robot đang đi dở giữa 2 ô thì cộng
        step_cnt bước theo hướng đang chạy (mỗi bước STEP_CM=2.5cm)."""
        dx, dy = _DIR.get(getattr(r, 'heading', 'N'), (0, 0))
        s = getattr(r, 'step_cnt', 0) * STEP_CM
        return (r.x * CELL_CM + dx * s, r.y * CELL_CM + dy * s)

    # Hình học điểm xung đột — định nghĩa ở algorithms/local_avoidance.py.
    _parallel_opposite = staticmethod(parallel_opposite)
    _conflict_point = staticmethod(conflict_point)
    _signed_ahead = staticmethod(signed_ahead)

    # ============================================================
    # CHỐNG VA CHẠM RUNTIME — check cửa sổ trượt + gửi lệnh phanh 'B'
    # ============================================================
    def _priority(self, name):
        """Số nhỏ = ưu tiên CAO. Robot ưu tiên THẤP (số lớn) sẽ nhường (bị phanh).
        VD ESP1 ưu tiên cao nhất, ESP8 thấp nhất. CHỈ dùng làm FALLBACK (khi thiếu
        thứ tự ADG) cho tình huống CẮT NGANG/ĐỐI ĐẦU — xem _plan_a_yielder."""
        digits = ''.join(ch for ch in name if ch.isdigit())
        return int(digits) if digits else 999

    def _region_tick(self, name, cells):
        """ADG: tick vào SỚM NHẤT (theo kế hoạch CA*) của robot `name` trong tập ô
        `cells`. Đây là "thời điểm robot dự kiến chạm vùng tranh chấp". So giữa 2
        robot: tick nhỏ hơn = tới trước = được đi trước. Trả None nếu chưa có kế
        hoạch (robot đỗ/chờ/IDLE) → caller tự fallback Phương án A."""
        if not self.coop:
            return None
        seq = getattr(self.coop, 'cell_seq', {}).get(name)
        if not seq:
            return None
        ticks = [seq[c] for c in cells if c in seq]
        return min(ticks) if ticks else None

    def _plan_a_yielder(self, a, b):
        """FALLBACK Phương án A khi thiếu thứ tự ADG. Trả (xe_nhường, xe_ưu_tiên).

        - BÁM ĐUÔI (cùng hướng + thẳng hàng theo hướng đó): phanh xe ĐI SAU (chiếu
          vị trí theo hướng để xác định ai ở phía sau) → không húc đuôi xe dẫn đầu.
        - CẮT NGANG / ĐỐI ĐẦU / khác hướng: ưu tiên tĩnh theo ID (xe số lớn nhường).
        """
        ra = self.robots.get(a) if self.robots else None
        rb = self.robots.get(b) if self.robots else None
        ha = getattr(ra, 'heading', None)
        hb = getattr(rb, 'heading', None)
        if ra is not None and rb is not None and ha and ha == hb:
            dx, dy = _DIR.get(ha, (0, 0))
            ax, ay, bx, by = ra.x, ra.y, rb.x, rb.y
            # Thẳng hàng theo hướng đi: N/S cùng cột (x), E/W cùng hàng (y)
            colinear = (ax == bx) if dy != 0 else (ay == by)
            if colinear:
                dot = (bx - ax) * dx + (by - ay) * dy  # >0: b ở TRƯỚC a
                if dot > 0:
                    return a, b   # a là xe sau → nhường
                if dot < 0:
                    return b, a   # b là xe sau → nhường
        # Mặc định: ưu tiên ID
        lower = a if self._priority(a) > self._priority(b) else b
        higher = b if lower == a else a
        return lower, higher

    def _extend_after_brake(self, name, pos, delay=None):
        """#3 — Sau khi phanh D tick rồi gửi !K: robot TRỄ D tick so với kế hoạch nên
        dời +D tick cho các ô CHƯA đi qua của nó, để lịch reservation khớp lại thời
        điểm robot THẬT SỰ tới → xe phân-nhiệm-SAU (lập kế hoạch lại) né đúng.
        delay=None: đọc D từ _braked_ticks (gọi TRƯỚC khi pop). Tầng tránh va chạm
        trả sẵn D trong AvoidanceAction.braked_ticks.
        An toàn luồng: cùng luồng logic (_logic_tick_wrapper) với reservations."""
        D = self._braked_ticks.get(name, 0) if delay is None else delay
        if D > 0 and self.coop is not None and pos is not None:
            self.coop.shift_reservations(name, D, pos)
            r = self.robots.get(name) if self.robots else None
            if r is not None:
                self._delay_planned_waits(r, D)

    @staticmethod
    def _delay_planned_waits(r, delay):
        """Xe vừa đứng phanh `delay` tick -> các đoạn ĐỨNG CHỜ còn lại theo lịch CA*
        (WaitToken, CA* simlab) dời theo, như SimGateway. CA* gốc không có WaitToken và
        không đặt dispatch_not_before nên đây là no-op."""
        if any(hasattr(c, 'until') for c in r.path_queue):
            r.path_queue = [type(c)(c.until + delay) if hasattr(c, 'until') else c
                            for c in r.path_queue]
        if getattr(r, 'dispatch_not_before', 0) > getattr(r, 'dispatch_tick', 0):
            r.dispatch_not_before += delay

    def check_collisions_and_brake(self):
        """TRÁNH VA CHẠM CỤC BỘ — cơ chế an toàn DUY NHẤT sau kế hoạch ở mode REAL.

        Thuật toán (luật phanh / ai nhường / nhả / phá deadlock) nằm ở
        algorithms/local_avoidance.py. Ở đây chỉ:
          1. chụp toạ độ THẬT (ô + step_cnt, cm) và hướng của mọi xe online;
          2. gửi từng lệnh !B/!K module trả về, đúng thứ tự, kèm dòng log;
          3. sau mỗi lần nhả: dời lịch đặt chỗ CA* theo số tick xe đã đứng;
          4. giữ timeout cho xe đang bị phanh.
        Gọi mỗi logic tick."""
        if not self.ser or not self.connected or not self.robots:
            return

        pos, hd = {}, {}
        for name, r in self.robots.items():
            if not getattr(r, 'alive', False) or getattr(r, 'hung', False):
                continue
            pos[name] = self._pos_cm(r)
            hd[name] = getattr(r, 'heading', 'N')

        # Xe treo = vật cản tĩnh; xe mất liên lạc không nhận được !B (core/comm_watchdog.py).
        static, uncontrollable = None, ()
        if self.watchdog is not None:
            static = self.watchdog.static_points_cm(CELL_CM)
            uncontrollable = self.watchdog.uncontrollable()
        # Tầng tránh va chạm của simlab cần batch đang chạy (ô đi qua, ô quay tại chỗ).
        if hasattr(self.local_avoidance, 'inflight'):
            self.local_avoidance.inflight = self._inflight_path
            self.local_avoidance.turns = self._inflight_turns

        for action in self.local_avoidance.step(pos, hd, self._last_motion,
                                                static=static, uncontrollable=uncontrollable):
            if action.reason == 'deadlock_abort':
                continue          # !R: firmware chưa hỗ trợ — mode REAL tắt nhánh này
            self.send_raw_line(f"{action.robot} {action.command}")
            self._log(action.message)
            if action.command != BRAKE:
                rr = self.robots.get(action.robot)
                if rr is not None:
                    self._extend_after_brake(action.robot, (rr.x, rr.y), action.braked_ticks)

        # Xe bị !B ngừng gửi STEP → hardware_busy_timeout (fleet_manager) đếm lùi
        # và có thể HẾT GIỜ ngay giữa lúc đang phanh → fleet_manager tưởng robot
        # "treo" rồi mở khóa/replan sai. Làm tươi timeout mỗi tick để robot đang
        # phanh KHÔNG bị timeout oan; nó chỉ đếm lùi khi thực sự đang chạy.
        for name in self._braked:
            r = self.robots.get(name)
            if r is not None and hasattr(r, 'hardware_busy_timeout'):
                r.hardware_busy_timeout = max(r.hardware_busy_timeout, 200)

    def tick(self, now_tick):
        """No-op cho SerialGateway — timing của mode THỰC TẾ đến từ phản hồi vật lý
        qua UART (thread _read_loop), KHÔNG đi theo tick_counter. Method này chỉ tồn
        tại để dashboard có thể gọi gateway.tick(...) thống nhất cho cả 2 chế độ mà
        không cần biết đang chạy SerialGateway hay VirtualGateway."""
        pass

    def set_pose(self, target, x, y, heading):
        """Gửi lệnh set vị trí. Giống set_pose trong SEVER."""
        h = str(heading).strip().upper()
        if h not in ('N', 'E', 'S', 'W'):
            return
        self.send_raw_line(f"{target} POS,{x},{y},{h}")

    def set_pose_all(self, start_poses, delay_callback=None):
        """Gửi vị trí ban đầu tất cả robot. Giống set_pose_all_from_start.
        
        Args:
            start_poses: Dict {"ESP1": (x, y, h), ...}
            delay_callback: Hàm root.after(ms, func) để delay giữa các gói
        """
        if not self.is_connected():
            self._log("ERR: CHƯA KẾT NỐI UART")
            return
        items = list(start_poses.items())
        self._log(">>> SETMAP START (sending START_POSE...)")

        def send_i(i=0):
            if i >= len(items):
                self._log(">>> SETMAP DONE (START_POSE -> ALL)")
                return
            name, (x, y, h) = items[i]
            self.set_pose(name, x, y, h)
            if delay_callback:
                delay_callback(60, lambda: send_i(i + 1))
            else:
                time.sleep(0.06)
                send_i(i + 1)

        send_i(0)

    # ============================================================
    # ĐỌC SERIAL (kế thừa từ read_serial trong SEVER)
    # ============================================================
    def _read_loop(self, gen=None):
        """Thread đọc Serial liên tục — CHỈ ĐỌC, PHÂN TÍCH, XẾP HÀNG.

        `gen` là thẻ thế hệ do connect() cấp: nếu đã có lần connect mới hơn thì
        luồng này tự thoát, tránh 2 producer cùng đẩy vào một event_q (xem _gen ở
        __init__). gen=None = bỏ qua check, giữ tương thích nếu ai gọi tay.

        LUỒNG NÀY TUYỆT ĐỐI KHÔNG ĐƯỢC SỬA TRẠNG THÁI ROBOT/FLEET và KHÔNG ĐƯỢC
        GHI RA CỔNG SERIAL. Lý do:
          - Vòng logic Tk (_logic_tick_wrapper) đọc/ghi đúng những biến đó mỗi
            50ms. Hai luồng xen kẽ nhau giữa chừng → đọc trạng thái cũ rồi hành
            động sai. VD thật: update_tick vào nhánh TO_DELIVERY, luồng này chạy
            handle_rfid_scan đặt target_node=None, update_tick chạy tiếp và gọi
            find_path_space_time(..., None) → TypeError, mất trắng 1 tick.
          - r.delivered_count += 1 / rfid_total_delivered += 1 là đọc-sửa-ghi,
            không nguyên tử → xen kẽ là mất hoặc đếm trùng đơn giao.
          - self.ser.write() từ 2 luồng (pump_queues ở luồng Tk + !K ở luồng này)
            có thể xen byte trên đường truyền → lệnh xuống robot bị hỏng.
        Mọi diễn giải + thay đổi trạng thái nằm ở drain_events(), chạy trên đúng
        luồng logic. Riêng self._log() an toàn vì nó chỉ đẩy vào ui_q.
        """
        try:
            self.ser.timeout = 0.05
        except:
            pass

        while (self.reading and self.connected
               and (gen is None or gen == self._gen)):
            try:
                line = self.ser.readline()
                if not line:
                    continue

                s = line.decode("ascii", errors="replace").strip("\r\n")
                if not s:
                    continue

                # Log raw data (nguyên văn, trước khi tách)
                self._log(s)

                # TÁCH FRAME DÍNH NHAU. Gateway đôi khi đẩy nhiều frame ra UART mà
                # thiếu '\n' ngăn cách, hay gặp nhất khi nhiều robot POSACK dồn dập
                # lúc Set Map. Đo trên log thật: 170 dòng dính, TẤT CẢ đều chứa
                # POSACK, và 169 dòng bị parser cũ NUỐT SẠCH — vì nó chỉ đọc mảnh
                # đầu ("@1,POSACK," → split(',') không ra 4 phần → except → bỏ).
                # Hệ quả dây chuyền: POSACK mất → _posack_names thiếu tên → Set Map
                # XOÁ HẲN con robot đang sống → nó biến mất khỏi map, mọi frame sau
                # đó bị bỏ (target not in robots) → nhìn như "treo / mất định vị".
                # VD thật: "@1,POSACK,@1,POSACK@1,POSACK,3,0,N" — mảnh CUỐI hoàn
                # chỉnh, tách ra là đọc được.
                for frag in self._split_frames(s):
                    self._handle_frame(frag)
            except:
                time.sleep(0.02)

    @staticmethod
    def _split_frames(s):
        """Cắt 1 dòng thành các frame con tại mỗi mốc '@<số>'. Dòng bình thường
        (0 hoặc 1 dấu '@') trả về nguyên vẹn — không đụng tới log boot/STATS."""
        if s.count("@") <= 1:
            return (s,)
        parts = re.split(r'(?=@\d)', s)
        return tuple(p for p in (x.strip().strip(',') for x in parts) if p)

    def _handle_frame(self, s):
        """Phân tích 1 frame ĐÃ TÁCH và XẾP HÀNG vào event_q.
        CHẠY TRÊN LUỒNG SERIAL — tuyệt đối không sửa trạng thái, không ghi UART."""
        target, payload = parse_master_line(s)
        if not target.startswith("ESP"):
            return

        # Mốc "vừa nghe thấy" lấy NGAY LÚC ĐỌC (không phải lúc xử lý) để
        # watchdog rớt kết nối không bị lệch bởi độ trễ hàng đợi.
        ts = time.time()
        kind, data = 'OTHER', None

        # --- CHỈ TÁCH TRƯỜNG, KHÔNG ÁP DỤNG GÌ ---
        if payload.startswith("STEP"):
            parts = payload.split(",")
            if len(parts) >= 2 and parts[1].strip() in ('N', 'E', 'S', 'W'):
                h = parts[1].strip()
                cnt = 1
                if len(parts) >= 3:
                    # KẸP <= 6 (=1 ô). Trước đây cho tới 50 → CHỈ MỘT frame
                    # lỗi/gộp là robot "nhảy" 8 ô trên server rồi văng khỏi
                    # map (desync vĩnh viễn vì không có hiệu chỉnh tuyệt đối).
                    try: raw = int(parts[2])
                    except: raw = 1
                    cnt = max(1, min(6, raw))
                    if raw > 6:
                        self._log(f"!!! {target} STEP cnt={raw} BẤT THƯỜNG "
                                  f"→ kẹp về {cnt} (nghi frame lỗi/gộp)")
                kind, data = 'STEP', (h, cnt)

        elif payload.startswith("POS") or payload.startswith("POSACK"):
            try:
                _, xs, ys, hs = payload.split(",")
                x, y, hs = int(xs), int(ys), hs.strip()
                if hs in ('N', 'E', 'S', 'W'):
                    kind, data = 'POS', (x, y, hs)
            except:
                pass          # frame hỏng → vẫn tính là "có nghe thấy"

        elif payload.startswith("TURN"):
            parts = payload.split(",", 1)
            d = 'R'
            if len(parts) == 2:
                d = parts[1].strip().upper()
                if d not in ('L', 'R'):
                    d = 'R'
            kind, data = 'TURN', d

        elif payload.startswith("RX:"):
            # Robot vọng lại NGUYÊN VĂN gói vừa nhận, phát TRƯỚC khi thực thi
            # (cmd_core.h). Đây là bằng chứng giao nhận trực tiếp và sớm nhất của
            # chặng ESP-NOW — chặng duy nhất không có dòng log nào khác chứng minh.
            kind, data = 'RX', payload[3:].strip()

        elif payload.startswith("BATCH_DONE"):
            self._log(f">>> {target} ĐÃ CHẠY XONG HẾT LỆNH!")
            kind = 'BATCH_DONE'

        elif payload.startswith("RFID") or payload.startswith("HT"):
            parts = payload.split(",", 1)
            uid = parts[1].strip().replace(" ", "").upper() if len(parts) >= 2 else ""
            self._log(f">>> {target} RFID SCANNED: {uid}")
            kind, data = 'RFID', uid

        elif payload.startswith("DONE"):
            kind = 'DONE'

        elif payload.startswith("ERR"):
            # Firmware robot tự báo lỗi. Log thật có 494 lần ERR:RFID_HANG nhưng chỉ
            # 403 lần MSG:RFID_RECOVERED → 91 lần treo đầu đọc KHÔNG hồi phục. Trước
            # đây chỉ nằm lẫn trong dòng raw nên không ai để ý. Đẩy lên thành cảnh
            # báo rõ ràng. LƯU Ý: frame này VẪN tính là "còn sống" (sóng còn thông),
            # nên watchdog rớt-kết-nối KHÔNG bắt được robot kiểu treo này.
            self._log(f"!!! {target} BÁO LỖI: {payload}")

        # Mọi frame @n (kể cả loại không hiểu) đều được xếp hàng, để
        # last_seen luôn được làm tươi → không bị watchdog loại oan.
        try:
            self.event_q.put_nowait((ts, kind, target, data))
        except:
            pass

    # ============================================================
    # XỬ LÝ SỰ KIỆN ROBOT — CHẠY TRÊN LUỒNG LOGIC (Tk), KHÔNG PHẢI LUỒNG SERIAL
    # ============================================================
    def _clear_event_q(self):
        """Vứt sạch sự kiện tồn đọng — gọi khi kết nối/ngắt/đổi danh sách robot,
        để frame của phiên cũ không rò sang phiên mới."""
        # Batch đang chờ ACK của phiên cũ cũng phải bỏ: gửi lại nó sau khi đã ngắt
        # rồi nối lại là bơm một đường đi cũ vào robot đã đổi vị trí.
        self._pending_ack.clear()
        try:
            while True:
                self.event_q.get_nowait()
        except queue.Empty:
            pass

    def drain_events(self):
        """Rút HẾT sự kiện đã xếp hàng và áp dụng chúng. PHẢI gọi ở ĐẦU mỗi logic
        tick, TRƯỚC update_tick() — để trạng thái robot ổn định trong suốt tick.

        Trả về số sự kiện đã xử lý. Mỗi sự kiện được bọc try/except riêng: một
        frame hỏng không được phép chặn các frame còn lại."""
        n = 0
        while True:
            try:
                ev = self.event_q.get_nowait()
            except queue.Empty:
                break
            n += 1
            try:
                self._apply_event(*ev)
            except Exception:
                import traceback
                self._log("!!! LỖI XỬ LÝ FRAME (bỏ qua frame này):\n"
                          + traceback.format_exc())
        if n > 500:
            self._log(f"!!! DỒN {n} frame trong 1 tick — nghi vòng logic bị nghẽn")
        return n

    def _apply_event(self, ts, kind, target, data):
        """Áp dụng 1 sự kiện robot. Toàn bộ thay đổi trạng thái của hệ do frame từ
        robot gây ra đều đi qua đây — và đây chạy trên LUỒNG LOGIC."""
        # Robot đã bị gỡ khỏi phiên (rớt / không POSACK) thì frame của nó KHÔNG
        # hồi sinh nó — giữ đúng hành vi "không reconnect" như trước.
        if self.robots and target not in self.robots:
            return
        r = self.robots.get(target) if self.robots else None

        if r is not None:
            if hasattr(r, 'last_seen'):
                r.last_seen = ts
            if self.watchdog is not None:
                # Xe treo được NỐI LẠI bởi watchdog ở tick kế tiếp, không phải tại đây.
                self.watchdog.on_frame(target, ts)
            if hasattr(r, 'alive') and not r.alive and not getattr(r, 'hung', False):
                r.alive = True
                self._log(f">>> PHÁT HIỆN KẾT NỐI: {target} (ONLINE)")
                if self._on_robot_online:
                    self._on_robot_online(target)

        # BẰNG CHỨNG GIAO NHẬN. Năm loại frame này chỉ tồn tại được nếu batch ĐÃ tới
        # robot: RX là lời vọng lại trực tiếp; STEP/TURN/DONE/BATCH_DONE là hệ quả của
        # việc robot đang thực thi. Nhận bất kỳ cái nào → thôi canh gửi lại.
        # Dùng cả 5 chứ không riêng RX là có chủ đích: nếu chỉ tin RX thì một lần mất
        # RX trên đường lên (đo được 5.9% ở ESP7) sẽ khiến server gửi lại một batch
        # mà robot ĐANG CHẠY — mà firmware robot hiện NỐI ĐUÔI batch trùng chứ không
        # bỏ, tức xe sẽ đi hết đường HAI LẦN. Đòi hỏi mất CẢ 5 loại mới gửi lại nhầm.
        if kind in ('RX', 'STEP', 'TURN', 'DONE', 'BATCH_DONE'):
            self._pending_ack.pop(target, None)

        def _busy():
            if r is not None and hasattr(r, 'hardware_busy_timeout') \
                    and r.hardware_busy_timeout < 60:
                r.hardware_busy_timeout = 60

        if kind == 'STEP':
            h, cnt = data
            # Đã đi thẳng được 1 bước → hết "vừa quay xong" (xem _last_motion).
            self._last_motion[target] = 'STEP'
            # Heading/position update do callback dashboard xử lý (tránh cập nhật
            # 2 lần). Không có callback thì tự cộng dồn tại đây.
            if not self._on_step:
                if r is not None:
                    r.heading = h
                    r.step_backlog += cnt
            else:
                self._on_step(target, h, cnt)
            _busy()

        elif kind == 'POS':
            x, y, hs = data
            if r is not None:
                r.x, r.y, r.heading = x, y, hs
                r.sync_sub_from_grid()
            # Vị trí vừa được ghi đè bằng nguồn tin cậy hơn → nhả quyền in-flight
            # cũ (SAU khi đã ghi toạ độ, để ô mới luôn được che phủ).
            self.dispatcher.force_release(target)
            if self._on_pos_update:
                self._on_pos_update(target, x, y, hs)

        elif kind == 'TURN':
            self._last_motion[target] = 'TURN'
            if r is not None:
                if data == 'L':
                    r.heading = _LEFT.get(r.heading, r.heading)
                else:
                    r.heading = _RIGHT.get(r.heading, r.heading)
                _busy()
            if self._on_turn:
                self._on_turn(target, data)

        elif kind == 'BATCH_DONE':
            if r is not None:
                if hasattr(r, 'wait_robot'):
                    r.wait_robot = False
                # === SNAP ĐÃ TẮT ===
                # Trước đây ghi đè r.x,r.y,heading = end_pose khi BATCH_DONE để sửa
                # desync do mất STEP. NHƯNG nó LÀM HỎNG cơ chế phanh:
                # check_collisions_and_brake quyết định !B/!K dựa HOÀN TOÀN vào
                # r.x,r.y. Chỉ cần snap sai 1 lần (robot không chạy đúng/đủ batch,
                # rớt frame) → vị trí sai → phanh tính sai ô/sai lúc → vẫn đâm dù
                # có gửi !B/!K. Đã bisect: bản KHÔNG snap → phanh chạy đúng.
                self._inflight_end_pose.pop(target, None)
                # Cooldown: chờ ÍT NHẤT 2 ticks để vị trí ổn định trước khi replan.
                # Dùng max() chứ KHÔNG gán đè: nếu robot vừa được đặt
                # wait_timer = WAIT_TIMER_DROP (đang trả hàng) thì gán thẳng =2 sẽ
                # nuốt mất thời gian trả hàng.
                r.wait_timer = max(getattr(r, 'wait_timer', 0), 2)
            else:
                self._inflight_end_pose.pop(target, None)
            self._inflight_path.pop(target, None)
            self._inflight_turns.pop(target, None)
            if target in self._braked:
                # Robot kết thúc batch khi CÒN cờ phanh treo → firmware có thể vẫn
                # đang HOLD. Gửi !K để đồng bộ, tránh batch kế tiếp bị nuốt
                # (nguyên nhân ESP4 nhận FRFFFLF nhưng đứng im).
                self.send_raw_line(f"{target} !K")
                self._braked.pop(target, None)
            if self._on_batch_done:
                self._on_batch_done(target)
            # Còn lệnh chờ thì gửi tiếp ngay trong tick này
            self.pump_queues()

        elif kind == 'RFID':
            if self._on_rfid:
                self._on_rfid(target, data)

        elif kind == 'DONE':
            _busy()
        # 'OTHER': frame không cần diễn giải, chỉ để làm tươi last_seen ở trên.

    # ============================================================
    # INTERNAL LOG
    # ============================================================
    def _log(self, msg):
        """Đẩy log vào queue an toàn cho Tkinter."""
        try:
            self.ui_q.put_nowait(msg)
        except:
            pass
        if self._on_serial_log:
            try:
                self._on_serial_log(msg)
            except:
                pass
