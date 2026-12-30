# ============================================================
# TRÁNH VA CHẠM CỤC BỘ THEO THỜI GIAN THỰC | LocalCollisionAvoidance
# ============================================================
"""Tầng an toàn chạy SAU kế hoạch CA*: mỗi logic tick nhìn tư thế THẬT (cm) và
hướng của mọi xe, quyết định xe nào phải phanh (!B) và xe nào được đi tiếp (!K).

Kế hoạch CA* + PSO đảm bảo hai xe không vào cùng một ô CÙNG LÚC trên bảng không
gian - thời gian. Nhưng bảng đó được tính trước; khi xe chạy trễ (trượt bánh,
chờ thao tác, mất sóng...) thì lịch thực tế lệch khỏi lịch đã đặt và hai xe vẫn
có thể gặp nhau. Tầng này bắt đúng những ca đó bằng hình học tức thời — KHÔNG
đọc path, KHÔNG đọc thứ tự CA*.

Module này là THUẦN THUẬT TOÁN: không biết cổng COM, không gửi gì. Nó nhận ảnh
chụp tư thế, trả về danh sách hành động có thứ tự; nơi gọi (SerialGateway ở mode
REAL, gateway mô phỏng ở SIMLAB) tự gửi lệnh, ghi log và dời lịch đặt chỗ.

-----------------------------------------------------------------
LUẬT PHANH — phanh 1 xe của cặp (a, b) khi ĐỦ cả 3 điều kiện:
  ĐK 1  KHÔNG phải cặp SONG SONG NGƯỢC HƯỚNG KHÁC LÀN (chỉ lướt qua nhau).
  ĐK 2  d < stop_cm (mặc định BRAKE_STOP_CM = 30cm).
  ĐK 3  hai hướng hợp lệ và vuông góc / cùng phương (chốt an toàn dữ liệu hướng).
  và cặp chưa được xử lý (một xe đang nhường chính xe kia), không phải cả 2 đã đứng.

AI NHƯỜNG — theo điểm xung đột P của cặp (xem conflict_point):
  CA 1  P trước mặt CẢ HAI  -> xe xa P hơn nhường. Hoà -> xe đang đứng sẵn được
        ưu tiên; không thì xe VỪA QUAY XONG nhường; không phân định -> ngẫu nhiên.
  CA 2  P trước mặt ĐÚNG MỘT xe -> xe đã qua P được thoát, xe đang lao tới nhường.
  CA 3  P sau lưng CẢ HAI -> không phanh.
  Các cặp đủ điều kiện được xử lý theo khoảng cách TĂNG DẦN (cặp nguy hiểm nhất
  quyết định trước).

NHẢ (!K) — một ngưỡng duy nhất có trễ: d >= release_cm (40 > 30), hoặc cặp đã
  thành song song ngược hướng khác làn, hoặc xe kia rời phiên.
PHÁ DEADLOCK — xe bị phanh >= deadlock_ticks mà xe chặn nó cũng đang bị phanh.

XE MẤT LIÊN LẠC / XE TREO (core/comm_watchdog.py) — hai đầu vào tuỳ chọn của step():
  uncontrollable  xe còn trong phiên nhưng không nhận được lệnh -> không bao giờ là
                  xe nhường. CA 1 (cả 2 cùng lao vào P): xe kia nhường thay, lệnh phanh
                  đánh dấu 'swapped' và được nhả để xét lại ngay khi xe mất liên lạc
                  trả lời trở lại. CA 2 (xe điều khiển được đã qua P): không phanh ai,
                  để nó chạy thoát. Cả 2 mất liên lạc: bỏ qua cặp. Không phá deadlock
                  cho xe mất liên lạc (!K bị giữ trong kênh, tới muộn).
  static          xe treo = vật cản đứng yên (không nằm trong positions): phanh xe
                  nào đang chạy THẲNG vào nó (cùng làn, phía trước, d < stop_cm).
                  Không tự nhả — nơi gọi gửi !R cho xe đó tìm đường mới.
  Bỏ trống cả hai -> quyết định y hệt trước.

Lịch sử và số liệu đo trên log thật của từng luật được giữ ở chú thích tại
đúng chỗ trong step().
"""
import math
import random
from dataclasses import dataclass

from config.settings import ADG_DEADLOCK_TICKS, BRAKE_STOP_CM, CELL_CM, RELEASE_CM

_DIR = {'N': (0, 1), 'E': (1, 0), 'S': (0, -1), 'W': (-1, 0)}

BRAKE, RELEASE = '!B', '!K'


# ============================================================
# HÌNH HỌC — chỉ từ toạ độ (cm) + hướng
# ============================================================
def parallel_opposite(pa, ha, pb, hb):
    """2 xe SONG SONG NGƯỢC HƯỚNG trên 2 LÀN KHÁC NHAU (khác CỘT với N/S, khác
    HÀNG với E/W): chỉ lướt qua nhau rồi xa dần — không bao giờ đâm. Ngược hướng
    mà CÙNG LÀN là đối đầu trực diện -> KHÔNG thuộc ca này."""
    dax, day = _DIR.get(ha, (0, 0))
    dbx, dby = _DIR.get(hb, (0, 0))
    if (dax, day) != (-dbx, -dby) or (dax, day) == (0, 0):
        return False
    if dax != 0:
        return abs(pa[1] - pb[1]) > 1e-9
    return abs(pa[0] - pb[0]) > 1e-9


def conflict_point(pa, ha, pb, hb):
    """ĐIỂM XUNG ĐỘT P của 2 xe.
    - VUÔNG GÓC: giao điểm 2 tia đang chạy.
    - CÙNG hướng (bám đuôi): P = vị trí xe ĐANG Ở TRƯỚC (xe trước cách P = 0).
    - NGƯỢC hướng cùng làn (đối đầu): P = trung điểm."""
    dax, day = _DIR.get(ha, (0, 0))
    dbx, dby = _DIR.get(hb, (0, 0))
    a_horiz, b_horiz = (dax != 0), (dbx != 0)
    if a_horiz != b_horiz:
        return (pb[0], pa[1]) if a_horiz else (pa[0], pb[1])
    if (dax, day) == (dbx, dby):
        ahead_b = (pb[0] - pa[0]) * dax + (pb[1] - pa[1]) * day > 0
        return pb if ahead_b else pa
    return ((pa[0] + pb[0]) / 2.0, (pa[1] + pb[1]) / 2.0)


def signed_ahead(p, h, P):
    """Khoảng cách CÓ DẤU từ xe tới P chiếu lên hướng đi: > 0 P còn ở trước mặt,
    <= 0 xe đang đứng tại / đã vượt qua P."""
    dx, dy = _DIR.get(h, (0, 0))
    return (P[0] - p[0]) * dx + (P[1] - p[1]) * dy


def nearby_indices(names, positions, distance):
    """Lọc thô theo lưới ô vuông cạnh `distance`: chỉ cặp ở ô kề nhau mới có thể
    gần hơn `distance`. Giữ đúng thứ tự cặp (i < j) của vòng duyệt đầy đủ, nên
    quyết định phanh trùng khít bản duyệt mọi cặp."""
    bins = {}
    for index, name in enumerate(names):
        x, y = positions[name]
        bins.setdefault((math.floor(x / distance), math.floor(y / distance)), []).append(index)
    result = {}
    for index, name in enumerate(names):
        x, y = positions[name]
        bx, by = math.floor(x / distance), math.floor(y / distance)
        result[index] = sorted(other for dx in (-1, 0, 1) for dy in (-1, 0, 1)
                               for other in bins.get((bx + dx, by + dy), ()) if other > index)
    return result


# ============================================================
# QUYẾT ĐỊNH
# ============================================================
@dataclass(frozen=True)
class AvoidanceAction:
    """Một lệnh cần gửi. Thứ tự trong danh sách trả về là thứ tự phải gửi.

    reason       'release' (nhả theo khoảng cách / lướt qua / xe kia rời phiên),
                 'deadlock' (phá deadlock) hoặc 'brake'.
    blocker      xe được ưu tiên (brake) / xe từng chặn (release, deadlock).
    braked_ticks số tick xe đã đứng phanh tới lúc nhả — nơi gọi dùng để dời lịch
                 đặt chỗ CA* (CooperativePlanner.shift_reservations). 0 với brake.
    kind         'cross' | 'follow' (loại cặp lúc phanh).
    distance_cm  khoảng cách 2 xe lúc ra quyết định (None nếu không áp dụng).
    message      dòng log mô tả quyết định (đúng văn bản tầng phanh vẫn ghi).
    """
    robot: str
    command: str
    reason: str
    blocker: str = None
    braked_ticks: int = 0
    kind: str = None
    distance_cm: float = None
    point: tuple = None
    message: str = ''
    members: tuple = ()          # các xe trong vòng chờ (chỉ lệnh phá vòng của simlab dùng)


class LocalCollisionAvoidance:
    """Trạng thái phanh của cả đội + luật quyết định.

    braked        {xe: {'blocker', 'point', 'kind'}} — xe đang bị giữ bởi !B.
    braked_ticks  {xe: số tick liên tục đang bị phanh}.
    Nơi gọi được phép đọc/xoá trực tiếp hai sổ này (VD trước khi gửi batch mới
    cho xe còn cờ phanh treo) — đó là sổ cái chung của đội."""

    def __init__(self, stop_cm=BRAKE_STOP_CM, release_cm=RELEASE_CM,
                 deadlock_ticks=ADG_DEADLOCK_TICKS, spatial_index=False, rng=None,
                 lane_half_cm=CELL_CM / 2):
        if release_cm <= stop_cm:
            raise ValueError('Ngưỡng nhả phanh phải lớn hơn ngưỡng phanh.')
        self.stop_cm = stop_cm
        # Nửa bề rộng làn: vật cản tĩnh lệch ngang ít hơn mức này là nằm trên đường đi.
        self.lane_half_cm = lane_half_cm
        self.release_cm = release_cm
        self.deadlock_ticks = deadlock_ticks
        # Lọc cặp theo lưới — bắt buộc khi đội lớn; kết quả trùng khít duyệt đủ.
        self.spatial_index = spatial_index
        # None = module random toàn cục (mode REAL giữ nguyên chuỗi ngẫu nhiên cũ).
        self.rng = rng
        self.braked = {}
        self.braked_ticks = {}

    def reset(self):
        self.braked.clear()
        self.braked_ticks.clear()

    def is_braked(self, name):
        return name in self.braked

    def step(self, positions, headings, last_motion=None, static=None, uncontrollable=()):
        """Một lượt quyết định. positions {xe: (x_cm, y_cm)}, headings {xe: 'N'|'E'|'S'|'W'}
        CHỈ gồm xe đang trong phiên; last_motion {xe: 'TURN'|'STEP'} — loại chuyển
        động gần nhất (dùng phá hoà). static {xe treo: [(x_cm, y_cm), ...]};
        uncontrollable: tập xe mất liên lạc (xem đầu module).
        Trả list[AvoidanceAction] theo thứ tự gửi."""
        pos, hd = positions, headings
        last_motion = last_motion or {}
        static = static or {}
        braked, braked_ticks = self.braked, self.braked_ticks
        actions = []

        # --- 1) NHẢ PHANH: tách xa >= release_cm / lướt qua nhau / xe kia rời phiên ---
        for name in list(braked.keys()):
            info = braked[name]
            other = info.get('blocker')
            if name not in pos:
                braked.pop(name, None)
                braked_ticks.pop(name, None)
                continue
            ok, why = False, ""
            if other not in pos and other in static:
                continue          # vật cản tĩnh không tự đi -> nơi gọi xử lý (!R)
            if info.get('swapped') and other not in uncontrollable:
                # Xe này nhường THAY vì xe kia mất liên lạc; xe kia đã liên lạc lại ->
                # nhả để cặp được xét lại NGAY trong lượt này bằng luật thường
                # (va chạm 18/10, phiên 46: cặp bị coi là "đã xử lý" nên xe vừa nối
                # lại không bị phanh và đâm vào xe đang đứng trong giao lộ).
                ok, why = True, f"{other} đã liên lạc lại — xét lại cặp theo luật thường"
            elif other not in pos:
                ok, why = True, "xe kia đã rời phiên"
            else:
                d = math.dist(pos[name], pos[other])
                # CHỈ MỘT ngưỡng khoảng cách (release_cm). Nhánh "nhả sớm khi xe ưu
                # tiên vượt điểm xung đột > 1 ô" ĐÃ BỎ: nó đo đại lượng khác luật
                # phanh nên có vùng vừa-nhả-vừa-phanh (xe ưu tiên cách P 17.5→25cm
                # <=> d 23→29.2cm). Log serial_20260824_172040: 236/343 lệnh phanh
                # (69%) là phanh-lại-ngay; mỗi lần reset braked_ticks về 0 nên phá
                # deadlock không bao giờ nổ, shift_reservations luôn D=0, và giữa
                # !K/!B xe bò từng nấc. Cặp 30/40 là trễ đúng chuẩn: 0 lần đảo.
                # Giá phải trả: 290 lần nhả sớm phải chờ thêm, trung vị ~1.6 ô,
                # không ca nào kẹt cứng.
                kind = info.get('kind', 'cross')
                thr = self.release_cm
                if parallel_opposite(pos[name], hd[name], pos[other], hd[other]):
                    ok, why = True, "2 xe SONG SONG NGƯỢC HƯỚNG (chỉ lướt qua nhau)"
                elif d >= thr:
                    ok, why = True, (f"{'nối đuôi' if kind == 'follow' else 'vuông góc'}: "
                                     f"đã cách {d:.1f}cm >= {thr:.1f}cm")
                else:
                    extra = self._extra_release(name, info, pos, hd)
                    if extra:
                        ok, why = True, extra
            if ok:
                d_now = math.dist(pos[name], pos[other]) if other in pos else None
                actions.append(AvoidanceAction(
                    robot=name, command=RELEASE, reason='release', blocker=other,
                    braked_ticks=braked_ticks.get(name, 0), kind=info.get('kind'),
                    distance_cm=d_now, point=info.get('point'),
                    message=f">>> CHO {name} ĐI TIẾP (!K) — {why}"))
                braked.pop(name, None)
                braked_ticks.pop(name, None)

        # --- 1b) PHÁ DEADLOCK ---
        self._break_deadlocks(pos, hd, static, uncontrollable, actions)

        # --- 2) PHA A: lọc các cặp ĐỦ ĐIỀU KIỆN PHANH (chưa ra lệnh) ---
        names = sorted(pos.keys())
        near = nearby_indices(names, pos, self.stop_cm) if self.spatial_index else None
        candidates = []
        for i in range(len(names)):
            for j in (near[i] if near is not None else range(i + 1, len(names))):
                a, b = names[i], names[j]
                # ĐK 1
                if parallel_opposite(pos[a], hd[a], pos[b], hd[b]):
                    continue
                # ĐK 2
                d = math.dist(pos[a], pos[b])
                if d >= self.stop_cm:
                    continue
                # ĐK 3 — hướng thiếu/hỏng thì không đủ căn cứ hình học, KHÔNG phanh mò.
                dax, day = _DIR.get(hd[a], (0, 0))
                dbx, dby = _DIR.get(hd[b], (0, 0))
                if (dax, day) == (0, 0) or (dbx, dby) == (0, 0):
                    continue
                if dax * dbx + day * dby not in (0, 1, -1):
                    continue
                # Cặp đã xử lý (một xe đang nhường CHÍNH xe kia). Chỉ loại đúng cặp
                # đó: xe đang nhường xe THỨ BA vẫn là chướng ngại đứng yên với xe
                # còn lại (ESP2 từng đâm ESP3 đang nhường ESP1 tại ô (3,2)).
                if braked.get(a, {}).get('blocker') == b or braked.get(b, {}).get('blocker') == a:
                    continue
                if a in braked and b in braked:
                    continue
                kind = 'follow' if hd[a] == hd[b] else 'cross'
                P = conflict_point(pos[a], hd[a], pos[b], hd[b])
                da, db = math.dist(pos[a], P), math.dist(pos[b], P)
                sa = signed_ahead(pos[a], hd[a], P)
                sb = signed_ahead(pos[b], hd[b], P)
                if sa <= 0 and sb <= 0:           # CA 3
                    continue
                candidates.append((d, a, b, kind, P, da, db, sa, sb))

        # --- PHA B: xử lý theo KHOẢNG CÁCH TĂNG DẦN (cặp nguy hiểm nhất trước) ---
        candidates.sort(key=lambda c: c[0])
        choice = (self.rng or random).choice
        for d, a, b, kind, P, da, db, sa, sb in candidates:
            if braked.get(a, {}).get('blocker') == b or braked.get(b, {}).get('blocker') == a:
                continue
            if a in braked and b in braked:
                continue
            if sa > 0 and sb > 0:
                # CA 1 — cả 2 cùng lao vào P: xe gần P hơn được đi.
                if abs(da - db) < 1e-9:
                    # HOÀ (chỉ có ở ca vuông góc): xe đứng sẵn được ưu tiên; xe VỪA
                    # QUAY XONG nhường (gần như đứng yên, toạ độ góc kém tin cậy nhất).
                    turned_a = last_motion.get(a) == 'TURN'
                    turned_b = last_motion.get(b) == 'TURN'
                    if a in braked:
                        lower, why = b, f"{a} đang đứng sẵn"
                    elif b in braked:
                        lower, why = a, f"{b} đang đứng sẵn"
                    elif turned_a != turned_b:
                        lower = a if turned_a else b
                        why = f"hoà -> {lower} VỪA QUAY XONG, nhường xe đang chạy thẳng"
                    else:
                        lower = choice((a, b))
                        why = ("cả 2 cùng vừa quay" if turned_a else
                               "cả 2 đang chạy thẳng") + " -> chọn ngẫu nhiên"
                else:
                    lower = a if da > db else b
                    why = (f"cách điểm xung đột {max(da, db):.1f}cm "
                           f"> {min(da, db):.1f}cm")
            else:
                # CA 2 — xe đã qua P được thoát; KHÔNG so khoảng cách ở ca này
                # (ESP2 bị phanh nhầm rồi ESP4 húc vào ô (9,1) — log 20260818_010736).
                lower = a if sa > 0 else b
                higher_name = b if sa > 0 else a
                why = (f"{higher_name} ĐÃ QUA điểm xung đột "
                       f"({min(sa, sb):+.1f}cm) -> ưu tiên cho nó thoát")
            higher = b if lower == a else a
            swapped = False
            if lower in uncontrollable:
                if higher in uncontrollable:
                    continue      # cả 2 không nhận lệnh -> không làm gì được
                if not (sa > 0 and sb > 0):
                    # CA 2: xe còn điều khiển được ĐÃ QUA điểm xung đột -> để nó chạy
                    # thoát; phanh nó là dừng ngay trong đường của xe kia.
                    continue
                lower, higher = higher, lower
                swapped = True
                why += f" — nhưng {higher} MẤT LIÊN LẠC (không nhận !B) -> {lower} nhường"
            if lower in braked:
                continue          # đang nhường xe khác -> không ghi đè blocker
            if self._keeps_right_of_way(lower, higher, pos, hd):
                continue
            braked[lower] = {'blocker': higher, 'point': P, 'kind': kind}
            if swapped:
                braked[lower]['swapped'] = True
            braked_ticks[lower] = 0
            actions.append(AvoidanceAction(
                robot=lower, command=BRAKE, reason='brake', blocker=higher, kind=kind,
                distance_cm=d, point=P,
                message=f">>> PHANH {lower} (!B) [{kind}] — d={d:.1f}cm, nhường {higher}: {why}"))

        # --- 3) VẬT CẢN TĨNH (xe treo): phanh xe đang chạy THẲNG vào nó ---
        if static:
            for name in names:
                if name in braked or name in uncontrollable:
                    continue
                dx, dy = _DIR.get(hd[name], (0, 0))
                if (dx, dy) == (0, 0):
                    continue
                px, py = pos[name]
                for owner, points in static.items():
                    hit = None
                    for zx, zy in points:
                        d = math.hypot(zx - px, zy - py)
                        ahead = (zx - px) * dx + (zy - py) * dy
                        lateral = abs((zx - px) * dy - (zy - py) * dx)
                        if d < self.stop_cm and ahead > 0 and lateral < self.lane_half_cm \
                                and self._static_applies(name, owner, (zx, zy)):
                            hit = (d, (zx, zy))
                            break
                    if hit is None:
                        continue
                    d, point = hit
                    braked[name] = {'blocker': owner, 'point': point, 'kind': 'static'}
                    braked_ticks[name] = 0
                    actions.append(AvoidanceAction(
                        robot=name, command=BRAKE, reason='brake', blocker=owner, kind='static',
                        distance_cm=d, point=point,
                        message=f">>> PHANH {name} (!B) [static] — d={d:.1f}cm, phía trước là xe treo {owner}"))
                    break

        # --- 2b) Dọn bộ đếm của xe không còn bị phanh ---
        for name in list(braked_ticks.keys()):
            if name not in braked:
                braked_ticks.pop(name, None)
        return actions

    # ------------------------------------------------------------------
    # ĐIỂM MỞ RỘNG — bản mặc định giữ NGUYÊN hành vi mode REAL; simlab
    # (simlab/deadlock_break.py) thay bằng phá deadlock theo vòng chờ.
    # ------------------------------------------------------------------
    def _keeps_right_of_way(self, lower, higher, pos, hd):
        """True -> `lower` KHÔNG phải nhường `higher` dù luật chọn nó (quyền ưu tiên tạm)."""
        return False

    def _extra_release(self, name, info, pos, hd):
        """Lý do nhả thêm (chuỗi) cho xe đang phanh chưa đủ điều kiện nhả theo khoảng cách."""
        return None

    def _static_applies(self, name, owner, point):
        """False -> bỏ qua vật cản tĩnh `point` (của xe treo `owner`) với xe `name`."""
        return True

    def _break_deadlocks(self, pos, hd, static, uncontrollable, actions):
        """Phanh quá lâu (deadlock_ticks) mà xe chặn nó CŨNG đang phanh -> !K."""
        braked, braked_ticks = self.braked, self.braked_ticks
        for name in list(braked.keys()):
            braked_ticks[name] = braked_ticks.get(name, 0) + 1
            if braked_ticks[name] < self.deadlock_ticks:
                continue
            blocker = braked[name].get('blocker')
            if blocker not in braked:
                continue          # xe chặn vẫn đang chạy -> chờ tiếp
            if name in uncontrollable:
                # !K gửi lúc này bị giữ trong kênh và tới MUỘN — xe tự chạy khi đã đổi
                # tình huống. Chờ xe liên lạc lại rồi mới phá.
                continue
            actions.append(AvoidanceAction(
                robot=name, command=RELEASE, reason='deadlock', blocker=blocker,
                braked_ticks=braked_ticks[name], kind=braked[name].get('kind'),
                point=braked[name].get('point'),
                message=(f">>> PHÁ DEADLOCK: cho {name} đi tiếp "
                         f"(kẹt {braked_ticks[name]} tick, {blocker} cũng đang phanh)")))
            braked.pop(name, None)
            braked_ticks.pop(name, None)
