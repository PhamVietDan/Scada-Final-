# ============================================================
# SIMLAB | Phá deadlock theo VÒNG CHỜ (chỉ mô phỏng)
# ============================================================
"""Thay luật phá deadlock của algorithms.local_avoidance (mode REAL giữ nguyên).

Luật cũ: xe phanh >= 40 s mà xe chặn nó cũng đang phanh -> !K. Hai lỗi:
  1. !K và việc xét lại các cặp nằm trong CÙNG một lượt step(): vị trí + hướng
     chưa đổi nên cặp lại đủ điều kiện, xe nhận !B ngay trong tick đó, bộ đếm về 0
     -> chờ thêm 40 s rồi lặp lại; vòng chờ không bao giờ được giải.
  2. Mọi thành viên của vòng cùng đủ điều kiện -> cùng được nhả; nếu không bị
     phanh lại thì cả vòng cùng chạy vào nhau.

Luật mới (đồ thị chờ: mỗi xe đang phanh -> đúng một xe chặn β):
  PHÁT HIỆN  lần theo β tìm VÒNG. Mọi thành viên đều đang đứng nên chắc chắn
             không ai tự đi -> phá sau confirm_ticks (mặc định 2 s), không chờ 40 s.
             Chuỗi chờ không khép vòng thì không động tới (đầu chuỗi sẽ tự đi).
  ĐƯỜNG ĐI   của một xe = vùng thân xe quét khi chạy thẳng (hình chữ nhật theo kích
             thước thân thật). Xe khác "chắn đường" khi thân nó giao vùng quét (+ biên).
             Lệch ngang theo tâm là không đủ: ở giao lộ 2x2, xe làn bên cạnh lệch
             10-13cm có khi chắn (thân chồng 0.5cm), có khi không (hở 1.9cm).
  CHỌN       đúng MỘT xe của vòng: còn liên lạc, đường đi trống trong release_cm.
             Nhiều xe đủ điều kiện -> xe chờ lâu nhất, rồi theo tên (tất định).
  NHẢ        !K cho xe đó + QUYỀN ƯU TIÊN TẠM: khi luật nhường chọn nó nhường một xe
             ĐANG ĐỨNG PHANH không nằm trên đường đi của nó, nó không phải nhường (xe
             kia vốn đứng yên). Nó vẫn nhường xe đang chạy và xe nằm trên đường đi.
             Các thành viên còn lại giữ phanh, được nhả theo luật thường (>= 40 cm).
  HẾT QUYỀN  khi đã cách mọi thành viên >= release_cm, hoặc sau pass_ticks.
  ĐOÀN XOAY  không xe nào có đường trống nhưng mỗi xe có xe chặn β nằm trên đường đi và
             không ai ngoài vòng chắn đoạn tới đó — VD 4 xe vòng quanh 1 ô (L4 s1), 6 xe
             trên vòng 2 làn ngược chiều (L6 s2): CẢ vòng xoay như đoàn xe. Giữa hai xe
             cùng đoàn bỏ luật 30cm, chỉ giữ khoảng hở THÂN theo hướng đi: phanh khi mũi
             cách thân xe trước < convoy_stop_cm, chạy lại khi >= convoy_resume_cm. Xe
             nào lúc lập đoàn đã sát thân xe trước (góc rẽ, xe trước chưa ra khỏi làn)
             thì giữ phanh, tự chạy khi xe trước đi. Một xe mất liên lạc -> giải tán đoàn.
  TIẾN MỘT Ô không ai đi thoát được và không xoay đoàn được, nhưng có xe tới được TÂM Ô
             KẾ TIẾP mà thân không chạm ai (kể cả vòng quay ở ô đó): cho xe đó tiến một ô,
             quyền ưu tiên chỉ tính tới tâm ô đó. VD giao lộ chéo 89x89/120 xe mức 6 seed 4:
             mũi mỗi xe thò vào làn xe kế tiếp 1-2cm, không ai thoát được 40cm, !R lặp
             210 lần vì CA* lập lại đúng tuyến cũ; ESP28 vẫn tiến được tới tâm ô (70,3).
  DỰ PHÒNG   còn lại -> !R cho một xe (huỷ batch, CA* tìm đường khác). !R cho xe chạy
             nốt ô đang dở, nên chỉ chọn xe mà đoạn tới tâm ô kế tiếp không chạm ai."""
import math

from algorithms.local_avoidance import (_DIR, RELEASE, AvoidanceAction,
                                        LocalCollisionAvoidance)
from config.settings import ABORT_COMMAND


def make_avoidance(p, tick_ms=50):
    """Tầng tránh va chạm cục bộ theo thông số `p` (SimParams) — DÙNG CHUNG cho simlab
    (OurSystem) và mode REAL khi bật REAL_USE_SIMLAB_ALGORITHMS, để hai bên chạy đúng
    một thuật toán. deadlock_policy='legacy' -> luật gốc của mode REAL."""
    common = dict(stop_cm=p.brake_stop_cm, release_cm=p.brake_release_cm,
                  deadlock_ticks=max(1, int(round(p.deadlock_s * 1000 / tick_ms))),
                  spatial_index=True, lane_half_cm=p.cell_cm / 2)
    if p.deadlock_policy != 'cycle':
        return LocalCollisionAvoidance(**common)
    return CycleDeadlockAvoidance(
        confirm_ticks=max(1, int(round(p.deadlock_cycle_s * 1000 / tick_ms))),
        pass_ticks=max(1, int(round(p.deadlock_s * 1000 / tick_ms))),
        cell_cm=p.cell_cm,
        body=(p.vehicle_front_cm, p.localization_from_rear_cm, p.vehicle_width_cm / 2),
        allow_abort=p.deadlock_abort, **common)


class CycleDeadlockAvoidance(LocalCollisionAvoidance):
    """LocalCollisionAvoidance + phá deadlock theo vòng chờ (xem đầu module).

    body  (mũi, đuôi, nửa bề rộng) tính từ điểm định vị, cm — mặc định xe của Toàn:
          dài 10, định vị cách đuôi 3.5, rộng 8.7."""

    def __init__(self, *args, confirm_ticks=40, pass_ticks=400, cell_cm=15.0,
                 body=(6.5, 3.5, 4.35), margin_cm=1.0, allow_abort=True, **kwargs):
        super().__init__(*args, **kwargs)
        self.allow_abort = allow_abort   # False: không dùng nhánh !R (firmware chưa hỗ trợ)
        self.confirm_ticks = confirm_ticks
        self.pass_ticks = pass_ticks
        self.cell_cm = cell_cm
        self.body = body
        self.margin_cm = margin_cm
        # Đoàn xoay vòng giữ khoảng hở THÂN (mũi xe sau -> thân xe trước, theo hướng đi):
        # phanh khi < convoy_stop_cm, chạy lại khi >= convoy_resume_cm. Mỗi tick xe đi
        # 1.25cm và lệnh tới chậm tối đa 1 tick -> dừng hẳn còn hở >= 2.5cm.
        self.convoy_stop_cm = 5.0
        self.convoy_resume_cm = 8.0
        self.passes = {}          # {xe: {'members', 'ticks', 'convoy', 'goal', 'heading'}}
        self._last_hd = {}        # hướng các xe ở lượt step() đang chạy
        # {xe: [ô của batch đang chạy]} — SimGateway gán (_inflight_path). None = luật cũ.
        self.inflight = None
        # {xe: [ô batch sẽ quay tại chỗ + ô cuối]} — SimGateway gán. None/thiếu = coi mọi
        # tâm ô phía trước là chỗ có thể quay.
        self.turns = None
        # Quay tại chỗ quanh điểm định vị: thân quét hình tròn bán kính = góc xa nhất.
        self.turn_radius = math.hypot(max(body[0], body[1]), body[2])

    def reset(self):
        super().reset()
        self.passes.clear()

    # ---------------- hình học ----------------
    def _box(self, p, h, reach=0.0):
        """Hình chữ nhật (x0, x1, y0, y1) của thân xe; reach > 0: kéo dài phía mũi =
        vùng thân quét khi chạy thẳng thêm reach cm. h=None: vật cản không rõ hướng."""
        front, back, half = self.body
        if h not in _DIR:
            r = max(front, back, half)
            return p[0] - r, p[0] + r, p[1] - r, p[1] + r
        f = front + reach               # reach có thể là inf: KHÔNG nhân với 0 (ra nan)
        x, y = p
        if h == 'E':
            return x - back, x + f, y - half, y + half
        if h == 'W':
            return x - f, x + back, y - half, y + half
        if h == 'N':
            return x - half, x + half, y - back, y + f
        return x - half, x + half, y - f, y + back

    def _in_path(self, p, h, q, hq, reach, name=None):
        """Thân xe (q, hq) chạm xe (p, h) khi xe này chạy thẳng `reach` cm (thân giao vùng
        quét) hoặc — nếu biết tên xe — khi nó QUAY TẠI CHỖ ở một ô trên đoạn đó."""
        dx, dy = _DIR.get(h, (0, 0))
        b, m = self._box(q, hq), self.margin_cm
        if (q[0] - p[0]) * dx + (q[1] - p[1]) * dy > 0:
            a = self._box(p, h, reach)
            if a[0] < b[1] + m and b[0] < a[1] + m and a[2] < b[3] + m and b[2] < a[3] + m:
                return True
        if name is None:
            return False
        return any(self._box_dist(c, b) < self.turn_radius + m
                   for _a, c in self._turn_points(name, p, h, reach))

    @staticmethod
    def _box_dist(c, b):
        dx = max(b[0] - c[0], 0.0, c[0] - b[1])
        dy = max(b[2] - c[1], 0.0, c[1] - b[3])
        return math.hypot(dx, dy)

    def _turn_points(self, name, p, h, reach):
        """[(quãng tới, tâm ô cm)] các chỗ xe có thể quay tại chỗ trong `reach` cm tới.
        Va chạm phiên 48 (89x89/120 xe, 19/10): ESP18 được đi trước, đi thẳng thì hở 1cm
        với ESP30 đứng bên cạnh, nhưng tới tâm ô thì QUAY -> góc thân quét 7.8cm, chạm."""
        dx, dy = _DIR.get(h, (0, 0))
        along = p[0] * dx + p[1] * dy
        cell = self.cell_cm
        known = None if self.turns is None else self.turns.get(name)
        if known is None:
            limit = min(reach, self.release_cm)
            first = self._rest_of_cell(p, h)
            points, k = [], 0
            while first + k * cell <= limit + 1e-9:
                a = first + k * cell
                points.append((a, (p[0] + dx * a, p[1] + dy * a)))
                k += 1
            return points
        points = []
        for cx, cy in known:
            c = (cx * cell, cy * cell)
            a = c[0] * dx + c[1] * dy - along
            if -0.5 <= a <= reach and abs((c[0] - p[0]) * dy - (c[1] - p[1]) * dx) < 0.5:
                points.append((max(a, 0.0), c))
        return points

    def _path_clear(self, name, pos, hd, static, reach, ignore=()):
        p, h = pos[name], hd[name]
        if h not in _DIR:
            return False
        if any(o != name and o not in ignore and self._in_path(p, h, q, hd.get(o), reach, name)
               for o, q in pos.items()):
            return False
        return not any(self._in_path(p, h, q, None, reach, name)
                       for points in static.values() for q in points)

    def _front_gap(self, name, pos, hd, others):
        """Khoảng hở từ mũi xe `name` tới thân gần nhất trong `others` nằm trên đường đi
        của nó (inf nếu không ai)."""
        p, h = pos[name], hd[name]
        if h not in _DIR:
            return 0.0
        nose = {'E': p[0], 'W': -p[0], 'N': p[1], 'S': -p[1]}[h] + self.body[0]
        best = math.inf
        turns = self._turn_points(name, p, h, self.release_cm)
        for o in others:
            if o == name or o not in pos:
                continue
            b = self._box(pos[o], hd.get(o))
            if self._in_path(p, h, pos[o], hd.get(o), math.inf):
                near = {'E': b[0], 'W': -b[1], 'N': b[2], 'S': -b[3]}[h]
                best = min(best, near - nose)
            # Chỗ quay phía trước mà thân xe kia nằm trong vòng quay: chỉ đi tới đó.
            for a, c in turns:
                if self._box_dist(c, b) < self.turn_radius + self.margin_cm:
                    best = min(best, a)
        return best

    def _rest_of_cell(self, p, h):
        """Quãng còn lại tới tâm ô kế tiếp theo hướng h (0 nếu đang ở tâm ô)."""
        dx, dy = _DIR.get(h, (0, 0))
        rest = (-(p[0] * dx + p[1] * dy)) % self.cell_cm
        return 0.0 if rest < 0.5 or self.cell_cm - rest < 0.5 else rest

    # ---------------- đồ thị chờ ----------------
    def cycles(self):
        """Các vòng trong đồ thị chờ xe -> β(xe) (chỉ cạnh giữa hai xe đang phanh)."""
        braked = self.braked
        succ = {n: i.get('blocker') for n, i in braked.items()
                if i.get('kind') != 'static' and i.get('blocker') in braked}
        seen, found = set(), []
        for start in succ:
            if start in seen:
                continue
            path, index, n = [], {}, start
            while n in succ and n not in seen and n not in index:
                index[n] = len(path)
                path.append(n)
                n = succ[n]
            if n in index:
                found.append(path[index[n]:])
            seen.update(path)
        return found

    # ---------------- điểm mở rộng ----------------
    def _keeps_right_of_way(self, lower, higher, pos, hd):
        grant = self.passes.get(lower)
        if grant is None:
            return False
        if grant['convoy'] and higher in grant['members']:
            # Trong đoàn: bỏ luật 30cm, chỉ phanh khi mũi xe sắp chạm thân xe trước
            # (xe trước khựng lại, hoặc ở góc rẽ xe trước chưa ra khỏi làn).
            return self._front_gap(lower, pos, hd, (higher,)) >= self.convoy_stop_cm
        if higher not in self.braked:
            return False
        goal = grant.get('goal')
        reach = math.inf if goal is None else max(0.0, goal - self._along(pos[lower], hd[lower]))
        return not self._in_path(pos[lower], hd[lower], pos[higher], hd[higher], reach, lower)

    def _static_applies(self, name, owner, point):
        """Chỉ phanh vì xe treo khi batch ĐANG CHẠY của xe thật sự đi vào ô vật cản.
        Luật cũ phanh mọi xe QUAY MẶT về xe treo trong 30cm: watchdog gửi !R, CA* lập
        đường mới tránh ô đó, nhưng xe vẫn quay mặt về đó -> lại !B, lại !R mỗi tick;
        !R còn mở phanh cho xe bò nốt ô dở (phiên 49: 56 868 !B, 18 633 !R)."""
        if self.inflight is None:
            return True
        cells = self.inflight.get(name)
        if not cells:
            return False                    # không có batch -> xe đứng yên, không cần phanh
        return (round(point[0] / self.cell_cm), round(point[1] / self.cell_cm)) in cells

    def _extra_release(self, name, info, pos, hd):
        grant = self.passes.get(name)
        if not grant or not grant['convoy'] or info.get('blocker') not in grant['members']:
            return None
        gap = self._front_gap(name, pos, hd, pos)
        if gap >= self.convoy_resume_cm:
            return f"đoàn xoay vòng: mũi xe đã hở {gap:.1f}cm tới thân xe trước"
        return None

    def _convoy_ready(self, cycle, pos, hd, static, uncontrollable):
        """Vòng xoay được: mỗi xe có xe chặn β nằm trên đường đi phía trước (thân giao
        vùng quét), không vật cản tĩnh trên đoạn tới đó, và ít nhất một xe đã có khoảng
        hở thân để đi ngay -> cả vòng xoay, mỗi xe đi vào chỗ xe trước vừa rời.
        Xe NGOÀI vòng chắn đường (VD xe xếp hàng nhập vào đúng góc rẽ của vòng — 89x89 s2)
        không làm hỏng đoàn: khoảng hở của mỗi xe tính với MỌI xe, xe bị chắn đứng chờ."""
        for n in cycle:
            if n not in pos or n in uncontrollable or hd[n] not in _DIR:
                return False
            leader = self.braked[n].get('blocker')
            if leader not in pos or not self._in_path(pos[n], hd[n], pos[leader], hd[leader],
                                                       self.release_cm):
                return False
            # Xe chỉ đi tới chỗ xe trước đang đứng rồi rẽ theo nó -> chỉ xét đoạn đó.
            p, q = pos[n], pos[leader]
            dx, dy = _DIR[hd[n]]
            ahead = (q[0] - p[0]) * dx + (q[1] - p[1]) * dy
            if any(self._in_path(p, hd[n], z, None, ahead, n)
                   for points in static.values() for z in points):
                return False
        return any(self._front_gap(n, pos, hd, pos) >= self.convoy_resume_cm for n in cycle)

    def _break_deadlocks(self, pos, hd, static, uncontrollable, actions):
        self._last_hd = hd
        braked, ticks = self.braked, self.braked_ticks
        for name in braked:
            ticks[name] = ticks.get(name, 0) + 1
        self._expire_passes(pos, uncontrollable)
        for cycle in self.cycles():
            if min(ticks.get(n, 0) for n in cycle) < self.confirm_ticks:
                continue
            members = [n for n in cycle if n in pos and n not in uncontrollable]
            order = lambda n: (ticks.get(n, 0), n)        # noqa: E731 — chờ lâu nhất trước
            ready = [n for n in members if self._path_clear(n, pos, hd, static, self.release_cm)]
            if ready:
                winner = max(ready, key=order)
                self._grant(winner, cycle, False, actions,
                            f">>> PHÁ DEADLOCK (vòng {' -> '.join(cycle)}): cho {winner} đi "
                            f"trước, các xe còn lại giữ phanh")
                continue
            if self._convoy_ready(cycle, pos, hd, static, uncontrollable):
                self._grant_convoy(cycle, pos, hd, actions, ticks)
                continue
            # TIẾN MỘT Ô: không ai đi thoát được release_cm nhưng có xe tới được TÂM Ô KẾ TIẾP
            # mà thân không chạm ai (kể cả vòng quay nếu quay ở đó) — vòng giao lộ 89x89 s4.
            creep = [n for n in members if self._path_clear(n, pos, hd, static, self._step_reach(pos[n], hd[n]))]
            if creep:
                winner = max(creep, key=order)
                self._grant(winner, cycle, False, actions,
                            f">>> PHÁ DEADLOCK (vòng {' -> '.join(cycle)}): không ai có đường thoát — "
                            f"cho {winner} tiến một ô, các xe còn lại giữ phanh",
                            goal=self._along(pos[winner], hd[winner]) + self._step_reach(pos[winner], hd[winner]))
                continue
            if not self.allow_abort:
                continue
            safe = [n for n in members
                    if self._path_clear(n, pos, hd, static, self._rest_of_cell(pos[n], hd[n]))]
            if not safe:
                continue
            victim = max(safe, key=order)
            info, waited = braked.pop(victim), ticks.pop(victim, 0)
            actions.append(AvoidanceAction(
                robot=victim, command=ABORT_COMMAND, reason='deadlock_abort',
                blocker=info.get('blocker'), braked_ticks=waited, kind=info.get('kind'),
                point=info.get('point'), members=tuple(cycle),
                message=(f">>> PHÁ DEADLOCK (vòng {' -> '.join(cycle)}): không xe nào có đường "
                         f"trống — huỷ batch {victim} ({ABORT_COMMAND}), CA* tìm đường khác")))

    def _grant_convoy(self, cycle, pos, hd, actions, ticks):
        members = frozenset(cycle)
        for name in sorted(cycle):
            if self._front_gap(name, pos, hd, pos) >= self.convoy_resume_cm:
                self._grant(name, cycle, True, actions,
                            f">>> PHÁ DEADLOCK (vòng {' -> '.join(cycle)}): cả vòng xoay, "
                            f"giữ hở thân >= {self.convoy_stop_cm:.0f}cm — nhả {name}")
            else:
                # Mũi đã sát thân xe trước: giữ phanh, nhả khi xe trước đi (_extra_release).
                self.passes[name] = {'members': members - {name}, 'ticks': 0, 'convoy': True}
                ticks[name] = 0

    @staticmethod
    def _along(p, h):
        dx, dy = _DIR.get(h, (0, 0))
        return p[0] * dx + p[1] * dy

    def _step_reach(self, p, h):
        """Quãng tới tâm ô kế tiếp phía trước (cả một ô nếu đang đứng đúng tâm ô)."""
        rest = self._rest_of_cell(p, h)
        return rest if rest > 0 else self.cell_cm

    def _grant(self, name, cycle, convoy, actions, message, goal=None):
        """goal: toạ độ (theo hướng đi) của tâm ô xe được TIẾN TỚI — quyền ưu tiên chỉ
        tính tới đó và hết khi xe tới nơi hoặc đổi hướng (bậc 'tiến một ô')."""
        info, waited = self.braked.pop(name), self.braked_ticks.pop(name, 0)
        self.passes[name] = {'members': frozenset(cycle) - {name}, 'ticks': 0, 'convoy': convoy,
                             'goal': goal, 'heading': self._last_hd.get(name)}
        actions.append(AvoidanceAction(
            robot=name, command=RELEASE, reason='deadlock', blocker=info.get('blocker'),
            braked_ticks=waited, kind=info.get('kind'), point=info.get('point'),
            message=f"{message} (kẹt {waited} tick)"))

    def _expire_passes(self, pos, uncontrollable=()):
        for name in list(self.passes):
            grant = self.passes.get(name)
            if grant is None:
                continue
            if grant['convoy'] and any(m in uncontrollable for m in grant['members'] | {name}):
                # Một xe của đoàn mất liên lạc (không nhận !B) -> giải tán, về luật thường.
                for m in grant['members'] | {name}:
                    self.passes.pop(m, None)
                continue
            grant['ticks'] += 1
            goal = grant.get('goal')
            if goal is not None and name in pos and name in self._last_hd:
                h = self._last_hd[name]
                if h != grant['heading'] or self._along(pos[name], h) >= goal - 0.5:
                    del self.passes[name]       # tiến một ô: đã tới tâm ô đích (hoặc đã quay)
                    continue
            if (name not in pos or grant['ticks'] > self.pass_ticks
                    or all(m not in pos or math.dist(pos[name], pos[m]) >= self.release_cm
                           for m in grant['members'])):
                del self.passes[name]
