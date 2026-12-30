# ============================================================
# WATCHDOG LIÊN LẠC | xe mất liên lạc / xe TREO thành vật cản tĩnh
# ============================================================
"""Dùng chung cho mode REAL (main.py + SerialGateway/MultiGateway) và SIMLAB
(simlab.system_ours.SimGateway). Chỉ gọi gateway qua send_raw_line(), _braked,
_pending_ack, _inflight_path — hai gateway đều có.

Phân biệt hai loại xe "không đổi vị trí":
  KẸT  vẫn liên lạc được (trả lời HELLO) -> xử lý như cũ: FleetManager lặp lại
       đường đi / thoát kẹt / hết hardware_busy_timeout thì lập kế hoạch lại.
  TREO không liên lạc được + đứng yên -> VẬT CẢN TĨNH trên bản đồ.

Ba mức theo thời gian im lặng (không nhận được frame nào của xe):
  >= COMM_PROBE_INTERVAL_S  GỌI LẠI xe bằng HELLO, lặp lại mỗi COMM_PROBE_INTERVAL_S.
  >= COMM_SILENT_S          MẤT LIÊN LẠC (r.comm_ok=False): không lập kế hoạch, không
                            gửi batch mới, không hết giờ hardware_busy_timeout (lệnh
                            gửi lúc này sẽ tới xe muộn, chạy theo lịch đã cũ). Tầng
                            phanh luôn bắt xe KHÁC nhường xe này (nó không nhận !B).
  >= DISCONNECT_TIMEOUT_S   và xe đứng yên -> TREO:
      - xe thành vật cản tĩnh: FleetManager.static_obstacles chặn CA* đi vào các ô
        xe có thể đang đứng; tầng phanh phanh xe nào chạy thẳng vào nó;
      - xoá đặt chỗ của xe treo, GIỮ NGUYÊN nhiệm vụ (state, đích, hàng trên xe);
      - xe đang phanh vì xe treo, hoặc batch đang chạy / đường chưa gửi đi xuyên qua
        ô của nó -> gửi !R (huỷ batch, mở phanh) rồi CA* tìm đường mới;
      - tiếp tục gọi lại xe treo. Có frame của nó -> NỐI LẠI ở tick kế tiếp (sau khi
        mọi frame dồn đã được áp dụng): gỡ vật cản, !R nếu xe còn dở batch, rồi
        FleetManager phân lại đường đi cho nó cùng các xe hiện tại.
Robot thật cần firmware hỗ trợ !R (xem ABORT_COMMAND trong config/settings.py).

CHẾ ĐỘ TIẾN ĐỘ (progress_timeout_s, chỉ SIMLAB bật — giao thức chốt an toàn 2 nút {A, B}):
  Robot dừng tại TÂM Ô khi báo cáo thất bại (simlab.robot.interlock). Server không
  biết chiều nào đứt: downlink (batch không tới -> robot vẫn ở A) hay uplink (robot đã
  tới B nhưng báo cáo rơi) -> phải phong toả CẢ HAI.
  - Xe đang chạy batch (không bị phanh) quá progress_timeout_s không có gói tiến độ
    (STEP / TURN / RFID / BATCH_DONE) -> COMM_LOST: comm_ok=False, khoá {A, B} làm vật
    cản cho CA* (A = ô xác nhận gần nhất, B = ô kế tiếp của batch); xe khác có batch
    đang chạy qua {A, B} -> !R + tìm đường mới; đường chưa gửi qua {A, B} -> lập lại.
  - Gọi lại bằng HELLO mỗi probe_s. Có gói trở lại -> !R. Robot gửi lại báo cáo chưa
    ACK (STEP...) rồi trả BATCH_DONE = XÁC NHẬN vị trí thật (A hoặc B) -> gỡ phong toả,
    lập kế hoạch mới từ đúng vị trí đó.
  - COMM_LOST quá timeout_s -> TREO như trên (vật cản = {A, B})."""
import time

from config.settings import (ABORT_COMMAND, COMM_PROBE_INTERVAL_S, COMM_SILENT_S,
                             DISCONNECT_TIMEOUT_S, PROBE_COMMAND)

_DIR = {'N': (0, 1), 'E': (1, 0), 'S': (0, -1), 'W': (-1, 0)}


class CommWatchdog:
    def __init__(self, fleet, gateway, now=None, timeout_s=DISCONNECT_TIMEOUT_S,
                 silent_s=COMM_SILENT_S, probe_s=COMM_PROBE_INTERVAL_S,
                 cells_of=None, stationary=None, log=None, event=None,
                 progress_timeout_s=None):
        """cells_of(name, r) -> tập ô xe treo có thể đang chiếm. Mặc định (mode REAL,
        vị trí server có thể đã cũ): ô server biết + mọi ô còn lại của batch đang chạy;
        ở chế độ tiến độ: {A, B}.
        stationary(name) -> True nếu xe đang đứng yên. Mặc định không biết -> True.
        log(msg), event(kind, robot, **data): móc ghi log / sự kiện replay.
        progress_timeout_s: bật CHẾ ĐỘ TIẾN ĐỘ (xem docstring module); None = mode REAL."""
        self.progress_timeout_s = progress_timeout_s
        self._recovered = set()
        self._awaiting = {}                 # tên -> lúc gửi !R, chờ BATCH_DONE xác nhận vị trí
        self.fleet = fleet
        self.gateway = gateway
        self.now = now or time.time
        self.timeout_s = timeout_s
        self.silent_s = silent_s
        self.probe_s = probe_s
        self.cells_of = cells_of or (self.lock_cells if progress_timeout_s else self._default_cells)
        self.stationary = stationary or (lambda name: True)
        self._log_hook = log
        self._event_hook = event
        self._last_probe = {}
        self._heard = set()
        self.counts = dict(probes=0, comm_lost=0, hung_events=0, rejoins=0, abort_cmd=0)

    # ------------------------------------------------------------------
    def _log(self, message):
        if self._log_hook:
            self._log_hook(message)

    def _event(self, kind, robot, **data):
        if self._event_hook:
            self._event_hook(kind, robot, **data)

    def _robots(self):
        return self.fleet.robots

    # ------------------------------------------------------------------
    # Gateway gọi mỗi khi nhận BẤT KỲ frame nào của xe
    # ------------------------------------------------------------------
    def on_frame(self, name, ts=None):
        r = self._robots().get(name)
        if r is None:
            return
        r.last_seen = self.now() if ts is None else ts
        if r.hung:
            self._heard.add(name)          # nối lại ở tick kế tiếp (sau khi frame dồn đã áp dụng)
        elif not r.comm_ok:
            if self.progress_timeout_s:
                self._recovered.add(name)  # !R ở tick kế tiếp — xem _recover
            else:
                r.comm_ok = True
                self._log(f">>> [LIÊN LẠC] {name} đã trả lời lại.")
                self._event("COMM_OK", name)

    def on_progress(self, name):
        """Gói tiến độ (STEP / TURN / RFID / BATCH_DONE, hoặc vừa gửi batch)."""
        r = self._robots().get(name)
        if r is not None:
            r.last_progress = self.now()

    def on_batch_done(self, name):
        """BATCH_DONE sau !R = robot đã dừng hẳn và báo xong vị trí -> gỡ phong toả."""
        r = self._robots().get(name)
        if r is None or name not in self._awaiting:
            return
        self._awaiting.pop(name)
        self._recovered.discard(name)      # frame cùng tick với BATCH_DONE: không gửi !R lần nữa
        r.comm_ok = True
        r.last_progress = self.now()
        self.fleet.clear_obstacle(name)
        self._replan(name, r)
        self.counts["recovered"] = self.counts.get("recovered", 0) + 1
        self._log(f">>> [LIÊN LẠC] {name} xác nhận đứng tại ({r.x},{r.y},{r.heading}) — "
                  f"gỡ phong toả, lập kế hoạch mới từ vị trí này.")
        self._event("COMM_OK", name, at=[r.x, r.y])

    # ------------------------------------------------------------------
    # Mỗi logic tick
    # ------------------------------------------------------------------
    def tick(self):
        fleet = self.fleet
        now = self.now()
        running = fleet.is_running and not fleet.is_paused
        for name, r in list(self._robots().items()):
            if r.hung:
                if name in self._heard or r.alive:
                    self._rejoin(name, r, now)
                else:
                    self._probe(name, now)
                continue
            if not r.alive:
                continue
            if self.progress_timeout_s:
                self._tick_progress(name, r, now, running)
                continue
            if not running:
                # Dừng / tạm dừng: không ai chờ xe làm gì -> không đếm im lặng.
                r.last_seen = now
                continue
            last = getattr(r, 'last_seen', 0.0)
            if last <= 0:
                r.last_seen = now          # bắt đầu đếm im lặng từ lần kiểm tra đầu tiên
                continue
            silent = now - last
            if silent >= self.probe_s:
                self._probe(name, now)
            if silent >= self.silent_s and r.comm_ok:
                r.comm_ok = False
                self.counts["comm_lost"] += 1
                self._log(f">>> [LIÊN LẠC] {name} im lặng {silent:.1f}s — tạm ngừng lập kế hoạch, "
                          f"xe khác nhường nó, tiếp tục gọi lại.")
                self._event("COMM_SILENT", name)
            if silent >= self.timeout_s and self.stationary(name):
                self._hang(name, r, silent)
        self._heard.clear()
        self._recovered.clear()
        self._release_blocked_by_hung()

    # ------------------------------------------------------------------
    # CHẾ ĐỘ TIẾN ĐỘ — giao thức chốt an toàn 2 nút {A, B}
    # ------------------------------------------------------------------
    def _tick_progress(self, name, r, now, running):
        if name in self._recovered and not r.comm_ok:
            self._recover(name, r, now)
            return
        if not r.comm_ok:
            self._probe(name, now)
            if now - getattr(r, 'lost_since', now) >= self.timeout_s:
                self._hang(name, r, now - r.lost_since)
            return
        if not running or not getattr(r, 'wait_robot', False) \
                or name in getattr(self.gateway, '_braked', {}):
            # Không chờ xe làm gì (dừng hệ / không có batch / server đang phanh nó).
            r.last_progress = now
            return
        last = getattr(r, 'last_progress', None)
        if last is None:
            r.last_progress = now
            return
        if now - last > self.progress_timeout_s:
            self._comm_lost(name, r, now, now - last)

    def lock_cells(self, name, r):
        """{A, B}: A = ô xác nhận gần nhất; B = ô kế tiếp của batch đang chạy (nếu có)."""
        here = (r.x, r.y)
        cells = {here}
        path = getattr(self.gateway, '_inflight_path', {}).get(name) or []
        if getattr(r, 'wait_robot', False) and path:
            if here in path:
                index = path.index(here) + 1
                if index < len(path):
                    cells.add(tuple(path[index]))
            else:
                cells.add(tuple(path[0]))
        return cells

    def _comm_lost(self, name, r, now, silent):
        cells = frozenset(self.lock_cells(name, r))
        r.comm_ok = False
        r.lost_since = now
        r.path_queue = []
        self.fleet.set_obstacle(name, cells)
        self.fleet.coop_manager.clear_reservation(name)
        self.counts["comm_lost"] += 1
        self._log(f">>> [COMM_LOST] {name} quá {silent:.1f}s không có tiến độ — phong toả "
                  f"{sorted(cells)} (A = ô xác nhận, B = ô kế tiếp), gọi lại bằng HELLO.")
        self._event("COMM_SILENT", name, cells=sorted(cells))
        self._protect(name, cells, "phong toả {A, B}")

    def _recover(self, name, r, now):
        """Có gói trở lại từ xe COMM_LOST -> !R; BATCH_DONE sau đó xác nhận vị trí
        (on_batch_done). Gửi lại !R nếu quá probe_s chưa thấy xác nhận (!R có thể rơi)."""
        sent = self._awaiting.get(name)
        if sent is not None and now - sent < self.probe_s:
            return
        self._awaiting[name] = now
        r.wait_robot = True
        r.path_queue = []
        r.hardware_busy_timeout = max(getattr(r, 'hardware_busy_timeout', 0), 200)
        self.gateway.send_raw_line(f"{name} {ABORT_COMMAND}")
        self.counts["abort_cmd"] += 1
        self._log(f">>> [LIÊN LẠC] {name} trả lời lại — gửi {ABORT_COMMAND}, chờ xác nhận vị trí.")
        self._event("ABORT", name)

    def _protect(self, name, cells, why):
        """Xe khác: batch đang chạy / đường chưa gửi đi qua `cells` -> tìm đường mới."""
        gw = self.gateway
        for other, o in self._robots().items():
            if other == name or o.hung or not o.alive or not o.comm_ok:
                continue
            braked_by = getattr(gw, '_braked', {}).get(other, {}).get('blocker')
            if braked_by == name or cells.intersection(self._remaining_inflight(other, o)):
                self._abort(other, o, f"{why} của {name}")
            elif o.path_queue and cells.intersection(self._project(o)):
                self._replan(other, o)

    def _probe(self, name, now):
        if now - self._last_probe.get(name, -1e18) < self.probe_s:
            return
        self._last_probe[name] = now
        self.counts["probes"] += 1
        self.gateway.send_raw_line(f"{name} {PROBE_COMMAND}")

    # ------------------------------------------------------------------
    # TREO
    # ------------------------------------------------------------------
    def _default_cells(self, name, r):
        cells = {(r.x, r.y)}
        cells.update(self._remaining_inflight(name, r))
        return cells

    def _remaining_inflight(self, name, r):
        """Các ô batch đang chạy CÒN sẽ đi vào (sau vị trí server biết)."""
        path = getattr(self.gateway, '_inflight_path', {}).get(name)
        if not path or not getattr(r, 'wait_robot', False):
            return []
        here = (r.x, r.y)
        if here in path:
            return list(path[path.index(here) + 1:])
        return list(path)

    def _hang(self, name, r, silent):
        fleet, gw = self.fleet, self.gateway
        cells = frozenset(self.cells_of(name, r))
        r.hung = True
        r.alive = False
        r.comm_ok = False
        r.path_queue = []                  # kế hoạch cũ đã vô nghĩa; GIỮ state/đích/hàng
        fleet.set_obstacle(name, cells)
        fleet.coop_manager.clear_reservation(name)
        for book in (getattr(gw, '_pending_ack', None), getattr(gw, '_braked', None),
                     getattr(gw, '_braked_ticks', None)):
            if isinstance(book, dict):
                book.pop(name, None)
        self.counts["hung_events"] += 1
        self._log(f">>> [TREO] {name} mất kết nối {silent:.0f}s và đứng yên -> VẬT CẢN TĨNH tại "
                  f"{sorted(cells)}. Giữ nhiệm vụ ({r.state}), tiếp tục gọi lại.")
        self._event("HUNG", name, cells=sorted(cells))

        # Xe khác: batch đang chạy / đường chưa gửi đi xuyên qua vật cản -> tìm đường mới.
        self._protect(name, cells, "xe treo")

    def _project(self, r):
        cells, x, y, h = [], r.x, r.y, r.heading
        left = {'N': 'W', 'W': 'S', 'S': 'E', 'E': 'N'}
        right = {'N': 'E', 'E': 'S', 'S': 'W', 'W': 'N'}
        for c in r.path_queue:
            if c == 'L':
                h = left.get(h, h)
            elif c == 'R':
                h = right.get(h, h)
            elif c == 'F':
                dx, dy = _DIR.get(h, (0, 0))
                x, y = x + dx, y + dy
                cells.append((x, y))
        return cells

    def _replan(self, name, r):
        fleet = self.fleet
        r.path_queue = []
        fleet.coop_manager.clear_reservation(name, fleet.tick_counter, (r.x, r.y))
        fleet.coop_manager.reservations[(r.x, r.y, fleet.tick_counter)] = name
        fleet.coop_manager.reservations[(r.x, r.y, fleet.tick_counter + 1)] = name

    def _abort(self, name, r, why):
        """!R: xe bỏ phần batch còn lại, mở phanh, báo BATCH_DONE -> lập kế hoạch lại."""
        gw = self.gateway
        for book in (getattr(gw, '_braked', None), getattr(gw, '_braked_ticks', None)):
            if isinstance(book, dict):
                book.pop(name, None)
        self._replan(name, r)
        if getattr(r, 'wait_robot', False):
            r.hardware_busy_timeout = max(getattr(r, 'hardware_busy_timeout', 0), 200)
            gw.send_raw_line(f"{name} {ABORT_COMMAND}")
            self.counts["abort_cmd"] += 1
            self._log(f">>> HUỶ BATCH {name} ({ABORT_COMMAND}) — {why}; CA* sẽ tìm đường mới.")
            self._event("ABORT", name)

    def _release_blocked_by_hung(self):
        """Xe bị tầng phanh giữ vì xe treo -> !R + tìm đường mới (chờ là vô ích)."""
        braked = getattr(self.gateway, '_braked', None)
        if not braked:
            return
        robots = self._robots()
        for name in list(braked):
            blocker = robots.get(braked[name].get('blocker'))
            r = robots.get(name)
            if r is not None and blocker is not None and blocker.hung:
                self._abort(name, r, f"bị xe treo {blocker.name} chắn")

    # ------------------------------------------------------------------
    # NỐI LẠI
    # ------------------------------------------------------------------
    def _rejoin(self, name, r, now):
        fleet = self.fleet
        if self.progress_timeout_s:
            # Chế độ tiến độ: giữ phong toả tới khi robot xác nhận vị trí (on_batch_done).
            r.hung = False
            r.alive = True
            r.comm_ok = False
            r.stuck_counter = 0
            self.counts["rejoins"] += 1
            self._log(f">>> [NỐI LẠI] xe treo {name} trả lời lại.")
            self._event("REJOIN", name)
            self._awaiting.pop(name, None)
            self._recover(name, r, now)
            return
        r.hung = False
        r.alive = True
        r.comm_ok = True
        r.last_seen = now
        r.stuck_counter = 0
        fleet.clear_obstacle(name)
        self._replan(name, r)
        self.counts["rejoins"] += 1
        if getattr(r, 'wait_robot', False):
            # Xe còn dở batch cũ (hoặc còn bị khoá phanh) -> huỷ, chờ BATCH_DONE.
            r.hardware_busy_timeout = max(getattr(r, 'hardware_busy_timeout', 0), 200)
            self.gateway.send_raw_line(f"{name} {ABORT_COMMAND}")
            self.counts["abort_cmd"] += 1
        else:
            r.wait_timer = max(getattr(r, 'wait_timer', 0), 2)
        self._log(f">>> [NỐI LẠI] {name} tại ({r.x},{r.y},{r.heading}) — gỡ vật cản, "
                  f"phân lại đường đi (nhiệm vụ: {r.state}).")
        self._event("REJOIN", name)

    # ------------------------------------------------------------------
    def static_points_cm(self, cell_cm):
        """{xe treo: [tâm các ô vật cản (cm)]} cho tầng phanh. Xe mất liên lạc (chưa treo)
        vẫn ở trong positions của tầng phanh nên không lặp lại ở đây."""
        robots = self._robots()
        return {name: [(x * cell_cm, y * cell_cm) for x, y in cells]
                for name, cells in self.fleet.static_obstacles.items()
                if getattr(robots.get(name), 'hung', False)}

    def uncontrollable(self):
        """Xe đang trong phiên nhưng mất liên lạc — không nhận được !B."""
        return {n for n, r in self._robots().items() if r.alive and not r.hung and not r.comm_ok}
