# ============================================================
# Multi Gateway | Gộp NHIỀU ESP32 gateway (nhiều cổng COM) thành MỘT đội robot
# ============================================================
"""Phân trạm truyền thông: mỗi gateway (1 cổng COM) chỉ phục vụ một nhóm robot.

VÌ SAO: chạy 8 robot qua MỘT gateway thì nghẽn ESP-NOW — đo trên log thật, dòng
STATS cho tỉ lệ Fail 55-72%, tức 3/4 lệnh gửi xuống robot không tới nơi. Chia đôi
số peer cho 2 trạm để giảm tải (xem GATEWAY_STATIONS trong config/settings.py).

KIẾN TRÚC — facade kế thừa, con làm đường truyền thuần tuý:

    MultiGateway(SerialGateway)            <- dashboard chỉ thấy đối tượng này
      ├── _StationGateway (COM3 : ESP1-4)  <- CHỈ connect/read/write + event_q
      └── _StationGateway (COM10: ESP5-8)  <- CHỈ connect/read/write + event_q

MultiGateway KẾ THỪA SerialGateway để dùng lại NGUYÊN VẸN toàn bộ logic toàn-đội:
check_collisions_and_brake, pump_queues, _apply_event, set_pose_all, _pos_cm,
_conflict_point, _extend_after_brake... Không nhân bản một dòng logic phanh nào,
nên hành vi tránh va chạm không hề đổi khi bật phân trạm.

BA ĐIỀU KIỆN khiến cách này chạy đúng (đã kiểm chứng trên code hiện tại):

 1. MỌI lệnh gửi ra đều có đích là robot — cả 7 chỗ gọi send_raw_line trong
    serial_gateway.py đều dạng f"{name} ...", và PC không bao giờ gửi lệnh
    broadcast. Nên định tuyến bằng token ESPn đầu dòng là đúng 100%.

 2. Gộp 2 hàng đợi sự kiện KHÔNG phá thứ tự frame của từng robot, vì mỗi robot chỉ
    nói chuyện với đúng một trạm. sorted() của Python ỔN ĐỊNH và event của cùng
    một trạm được nối liền khối trước khi sort, nên ts bằng nhau vẫn giữ nguyên
    thứ tự trong trạm. Thứ tự chéo trạm không quan trọng.

 3. Gateway con TUYỆT ĐỐI KHÔNG được chạy _apply_event. Lý do: _apply_event gọi
    self.pump_queues() sau mỗi BATCH_DONE, mà pump_queues duyệt TOÀN BỘ self.robots
    — một BATCH_DONE về cổng A sẽ bơm lệnh của cả 8 robot ra cổng A. Ở đây điều đó
    được CHẶN BẰNG CODE: _StationGateway ném RuntimeError nếu bị gọi nhầm.

TẦNG PHANH VẪN THẤY ĐỦ 8 XE: _braked/_braked_ticks nằm trên facade và là sổ cái
chung. Robot bị trạm A phanh vẫn là chướng ngại đứng yên với robot trạm B — đúng
như khi còn 1 gateway.

MUỐN QUAY LẠI 1 CỔNG: để GATEWAY_STATIONS còn DUY NHẤT 1 phần tử chứa cả 8 robot.
"""
import re
import time
import queue

from comms.serial_gateway import SerialGateway
from config.settings import UART_BAUDRATE

# Dòng log KHÔNG được gắn nhãn trạm, vì ui/hardware_dashboard.py::_export_robot_report
# phân loại chiều lên/xuống bằng đúng 2 luật này (neo ở ĐẦU dòng):
#   line.lstrip().startswith("@")      -> frame robot gửi lên
#   re.match(r">>>\s*ESP\d", line)     -> lệnh server gửi xuống
# Thêm tiền tố "[GW1] " vào chúng là làm hỏng báo cáo. Các dòng còn lại (STATS:,
# banner firmware, LOG:...) không mang tên robot nên gắn nhãn được — và RẤT NÊN gắn,
# vì nếu không thì 2 trạm cùng in STATS mà không biết dòng nào của trạm nào.

# Token đầu dòng của một lệnh gửi xuống, VD "ESP4 !B" -> "ESP4".
_RE_TARGET = re.compile(r"^\s*(ESP\d+)\b")


class _NoPort:
    """Vật giữ chỗ cho MultiGateway.ser.

    Lớp cha chỉ TEST TÍNH ĐÚNG/SAI của self.ser (pump_queues, và
    check_collisions_and_brake mở đầu bằng `if not self.ser or not self.connected`)
    chứ không dùng nó để ghi — mọi đường ghi đã được MultiGateway override và định
    tuyến. Nếu còn sót đường nào gọi self.ser.write() thì phải NỔ NGAY, tuyệt đối
    không được im lặng đổ lưu lượng của cả 2 trạm ra một cổng."""

    __slots__ = ()

    def __bool__(self):
        return True

    def __getattr__(self, name):
        raise AttributeError(
            f"MultiGateway.ser là vật giữ chỗ, không phải cổng thật; '{name}' phải "
            f"đi qua send_raw_line()/send_batch() để được định tuyến theo robot.")


_NO_PORT = _NoPort()


class _StationGateway(SerialGateway):
    """MỘT cổng COM = MỘT trạm. CHỈ làm TRUYỀN DẪN: mở/đóng cổng, _read_loop,
    _handle_frame -> event_q, và ghi byte xuống dây.

    Mọi logic đội hình bị CHẶN BẰNG CODE chứ không chỉ bằng ghi chú — xem _forbid.
    """

    def __init__(self, tag, owner):
        self.tag = tag
        self._owner = owner
        super().__init__()

    def _log(self, msg):
        """Chuyển log lên facade (kèm nhãn trạm) thay vì đẩy vào ui_q của chính mình.

        Nếu ghi vào ui_q riêng thì không ai rút → hàng đợi phình vô hạn."""
        self._owner._log_from_station(self.tag, msg)

    def _forbid(self, what):
        raise RuntimeError(
            f"_StationGateway[{self.tag}].{what}() bị cấm — logic đội hình chỉ được "
            f"chạy trên MultiGateway. Chạy ở đây sẽ bơm lệnh của CẢ ĐỘI ra một cổng.")

    def drain_events(self):
        self._forbid("drain_events")

    def _apply_event(self, *a, **kw):
        self._forbid("_apply_event")

    def pump_queues(self):
        self._forbid("pump_queues")

    def check_pending_acks(self):
        self._forbid("check_pending_acks")

    def check_collisions_and_brake(self):
        self._forbid("check_collisions_and_brake")

    def set_pose_all(self, *a, **kw):
        self._forbid("set_pose_all")


class MultiGateway(SerialGateway):
    """Điều phối nhiều trạm, đối ngoại vẫn là một gateway duy nhất."""

    def __init__(self, stations, baudrate=UART_BAUDRATE):
        """stations: list dict {'name', 'port', 'robots': [tên robot]} — GATEWAY_STATIONS."""
        # PHẢI có trước super().__init__() vì property ser/connected đọc nó ngay khi
        # lớp cha gán self.ser = None.
        self._children = []
        self._by_robot = {}
        self._warn_at = {}
        self.default_baudrate = baudrate
        super().__init__()

        self.stations = []          # [{'name','port','robots','gw'}]
        for st in stations:
            child = _StationGateway(st["name"], self)
            # Con KHÔNG cần self.robots: nó chỉ chạy _read_loop -> _handle_frame ->
            # event_q, không đụng trạng thái robot. Để None cho rõ ý đồ.
            child.robots = None
            self._children.append(child)
            self.stations.append({
                "name": st["name"],
                "port": st.get("port", ""),
                "robots": list(st.get("robots", [])),
                "gw": child,
            })
            for name in st.get("robots", []):
                if name in self._by_robot:
                    raise ValueError(
                        f"GATEWAY_STATIONS: {name} được khai ở 2 trạm — mỗi robot "
                        f"chỉ được thuộc đúng một trạm.")
                self._by_robot[name] = child

    # ============================================================
    # TRẠNG THÁI CỔNG — DẪN XUẤT từ các trạm con, không lưu riêng
    # ============================================================
    # Lưu thành thuộc tính thường sẽ bị ôi thiu: một trạm có thể chết giữa lúc
    # connect() và tick đọc nó, mà pump_queues/check_collisions_and_brake đọc cả
    # hai giá trị này mỗi 50ms. Setter để trống nhằm nuốt các phép gán của lớp cha
    # (SerialGateway.__init__ gán self.ser = None, self.connected = False).

    @property
    def ser(self):
        for ch in self._children:
            if ch.connected and ch.ser is not None:
                return _NO_PORT
        return None

    @ser.setter
    def ser(self, _value):
        pass

    @property
    def connected(self):
        return any(ch.connected and ch.ser is not None for ch in self._children)

    @connected.setter
    def connected(self, _value):
        pass

    def is_connected(self):
        """True khi CÓ ÍT NHẤT MỘT trạm đang kết nối.

        Chủ ý cho phép chạy thiếu trạm: robot của trạm chưa lên sẽ không trả POSACK
        nên tự bị SET MAP loại khỏi phiên qua đúng đường có sẵn."""
        return any(ch.is_connected() for ch in self._children)

    def station_status(self):
        """[(tên, cổng, đang_kết_nối)] — cho dashboard hiển thị."""
        return [(st["name"], st["port"], st["gw"].is_connected())
                for st in self.stations]

    def station_of(self, robot_name):
        """Tên trạm phụ trách robot, None nếu không thuộc trạm nào."""
        ch = self._by_robot.get(robot_name)
        return ch.tag if ch else None

    # ============================================================
    # KẾT NỐI
    # ============================================================
    def connect_station(self, index, port, baudrate=None):
        """Kết nối MỘT trạm. Trả True nếu thành công."""
        st = self.stations[index]
        port = (port or "").strip()
        if not port:
            self._log(f">>> [{st['name']}] BỎ QUA (chưa nhập COM) — "
                      f"{', '.join(st['robots'])} sẽ bị gỡ khi SET MAP")
            return False
        ok = st["gw"].connect(port, baudrate or self.default_baudrate)
        if ok:
            st["port"] = port
            self._log(f">>> [{st['name']}] phụ trách {', '.join(st['robots'])}")
        return ok

    def disconnect_station(self, index):
        """Ngắt MỘT trạm."""
        st = self.stations[index]
        if st["gw"].connected or st["gw"].ser is not None:
            st["gw"].disconnect()

    def connect(self, port=None, baudrate=None):
        """Kết nối TẤT CẢ trạm bằng cổng mặc định của từng trạm.

        Giữ chữ ký tương thích SerialGateway.connect(port) nhưng tham số `port` bị
        bỏ qua — mỗi trạm có cổng riêng. Trả True nếu có ÍT NHẤT một trạm lên."""
        any_ok = False
        for i, st in enumerate(self.stations):
            if st["gw"].is_connected():
                any_ok = True
                continue
            if self.connect_station(i, st["port"], baudrate):
                any_ok = True
        return any_ok

    def disconnect(self):
        """Ngắt mọi trạm."""
        for i in range(len(self.stations)):
            self.disconnect_station(i)
        self._clear_event_q()
        self._log(">>> DISCONNECTED (tất cả trạm)")

    # ============================================================
    # ĐỊNH TUYẾN LỆNH GỬI XUỐNG
    # ============================================================
    def _warn_throttled(self, key, msg, period=5.0):
        """Cảnh báo có tiết chế. pump_queues chạy mỗi 50ms nên nếu một trạm chưa
        kết nối thì log sẽ bị ngập nếu in mỗi lần."""
        now = time.time()
        if now - self._warn_at.get(key, 0.0) >= period:
            self._warn_at[key] = now
            self._log(msg)

    def _route(self, robot_name, what):
        """Trả trạm ĐANG MỞ phụ trách robot, hoặc None (đã log lý do)."""
        ch = self._by_robot.get(robot_name)
        if ch is None:
            self._warn_throttled(
                f"noroute:{robot_name}",
                f"ERR ĐỊNH TUYẾN: {robot_name} không thuộc trạm nào — "
                f"kiểm tra GATEWAY_STATIONS ({what})")
            return None
        if not ch.is_connected():
            # Không gọi thẳng child.send_*: nó sẽ in 'ERR: CHƯA KẾT NỐI UART' mỗi tick.
            self._warn_throttled(
                f"down:{ch.tag}",
                f"ERR: trạm {ch.tag} chưa kết nối — bỏ lệnh cho robot của trạm này")
            return None
        return ch

    def send_raw_line(self, cmd):
        """Gửi 1 dòng raw tới ĐÚNG trạm phụ trách robot ghi ở đầu dòng."""
        if not cmd:
            return
        m = _RE_TARGET.match(cmd)
        if not m:
            # Hệ hiện tại không có lệnh broadcast nào; rơi vào đây là bất thường.
            self._log(f"ERR ĐỊNH TUYẾN: lệnh không có đích ESPn, không gửi: {cmd}")
            return
        ch = self._route(m.group(1), cmd)
        if ch is not None:
            ch.send_raw_line(cmd)       # log '>>> {cmd}' y hệt bản 1 cổng

    def send_batch(self, robot_name, commands):
        """Gửi batch tới ĐÚNG trạm phụ trách robot."""
        ch = self._route(robot_name, "BATCH")
        if ch is None:
            return False                # pump_queues sẽ KHÔNG khoá wait_robot
        return ch.send_batch(robot_name, commands)

    # ============================================================
    # HÀNG ĐỢI SỰ KIỆN
    # ============================================================
    def _clear_event_q(self):
        """Dọn hàng đợi của facade LẪN của mọi trạm con.

        Bắt buộc phải lan xuống con: set_robots()/connect()/disconnect() của lớp cha
        đều gọi hàm này để chặn frame phiên cũ rò sang phiên mới."""
        super()._clear_event_q()
        for ch in getattr(self, "_children", ()):
            ch._clear_event_q()

    def drain_events(self):
        """Rút sự kiện của MỌI trạm, gộp theo thời gian, đổ vào event_q của facade
        rồi để LỚP CHA áp dụng.

        Gọi super() thay vì tự viết lại vòng lặp để giữ nguyên: try/except từng
        frame, cảnh báo dồn >500 frame, và giá trị trả về.

        KHÔNG được gọi child.drain_events() — xem điều 3 ở docstring đầu file
        (_StationGateway sẽ ném RuntimeError nếu bị gọi)."""
        merged = []
        for ch in self._children:
            q = ch.event_q
            while True:
                try:
                    merged.append(q.get_nowait())
                except queue.Empty:
                    break
        if merged:
            # sorted() ỔN ĐỊNH + event cùng trạm nằm liền khối => ts trùng nhau vẫn
            # giữ đúng thứ tự frame trong một trạm.
            merged.sort(key=lambda e: e[0])     # e = (ts, kind, target, data)
            for ev in merged:
                try:
                    self.event_q.put_nowait(ev)
                except Exception:
                    pass
        return super().drain_events()

    # ============================================================
    # LOG
    # ============================================================
    def _log_from_station(self, tag, msg):
        """Gắn nhãn trạm cho dòng log của gateway con.

        CHỈ gắn cho dòng KHÔNG mang tên robot. Dòng bắt đầu bằng '@' (frame robot
        gửi lên) và '>>>' (lệnh server gửi xuống) phải giữ NGUYÊN VĂN, vì
        _export_robot_report phân loại chiều bằng line.lstrip().startswith('@') và
        re.match(r'>>>\\s*ESP\\d', line) — thêm tiền tố là hỏng cả hai."""
        s = msg if isinstance(msg, str) else str(msg)
        stripped = s.lstrip()
        if not (stripped.startswith("@") or stripped.startswith(">>>")):
            s = f"[{tag}] {s}"          # STATS:, banner boot, ERR:, !!!
        self._log(s)

    def _read_loop(self, *a, **kw):
        raise RuntimeError(
            "MultiGateway không sở hữu cổng nào — mỗi trạm con tự chạy _read_loop.")
