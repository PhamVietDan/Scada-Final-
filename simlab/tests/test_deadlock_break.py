# -*- coding: utf-8 -*-
"""Kiểm chứng phá deadlock theo vòng chờ (simlab/deadlock_break.py).

Mô hình động học tối giản: xe chạy thẳng 25 cm/s, dừng ngay khi nhận !B, chạy lại khi
nhận !K; va chạm = hai hình chữ nhật thân xe chồng nhau. Cấu hình lấy từ dò ngẫu nhiên
trên lưới làn một chiều (cột chẵn N, lẻ S; hàng chẵn E, lẻ W).

1. Luật cũ: !K phá deadlock và !B phanh lại rơi vào CÙNG một tick -> không bao giờ giải.
2. Luật mới: đúng MỘT xe của vòng được nhả, không bị phanh lại, vòng được giải, không va chạm.
3. Không xe nào có đường trống -> !R cho xe chạy nốt ô dở vẫn an toàn.
4. Mặc định mode REAL (LocalCollisionAvoidance) không có quyền ưu tiên tạm.

Chạy: python -m simlab.tests.test_deadlock_break   (cwd = software_v2)."""
import random
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from algorithms.local_avoidance import _DIR, LocalCollisionAvoidance   # noqa: E402
from simlab.deadlock_break import CycleDeadlockAvoidance                # noqa: E402

V = 1.25                      # cm/tick = 25 cm/s × 50 ms

# Vòng 5 xe: luật cũ kẹt mãi, luật mới giải được.
CYCLE_POS = {'A': (0.0, 26.25), 'B': (22.5, 15.0), 'C': (0.0, 3.75), 'D': (18.75, 30.0), 'E': (45.0, 22.5)}
CYCLE_HD = {'A': 'N', 'B': 'W', 'C': 'N', 'D': 'E', 'E': 'S'}
# Vòng mà mọi thành viên đều có xe ngay phía trước -> cần !R.
BLOCKED_POS = {'A': (3.75, 0.0), 'B': (15.0, 22.5), 'C': (30.0, 15.0), 'D': (45.0, 45.0), 'E': (30.0, 0.0)}
BLOCKED_HD = {'A': 'E', 'B': 'S', 'C': 'W', 'D': 'W', 'E': 'N'}


def _box(p, h):
    dx, dy = _DIR[h]
    front, back, half = 6.5, 3.5, 4.35
    xs = [p[0] + dx * front, p[0] - dx * back, p[0] + dy * half, p[0] - dy * half]
    ys = [p[1] + dy * front, p[1] - dy * back, p[1] + dx * half, p[1] - dx * half]
    return min(xs), max(xs), min(ys), max(ys)


def _overlap(a, b):
    return a[0] < b[1] - 1e-9 and b[0] < a[1] - 1e-9 and a[2] < b[3] - 1e-9 and b[2] < a[3] - 1e-9


def _run(av, pos, hd, ticks=400):
    """-> (kết quả, nhật ký [(tick, actions)]). Kết quả: 'resolved' | 'stuck' | 'abort'."""
    pos, start, stopped, log = dict(pos), dict(pos), set(), []
    for t in range(ticks):
        actions = av.step(pos, hd)
        log.append((t, actions))
        for a in actions:
            if a.command == '!B':
                stopped.add(a.robot)
            elif a.command == '!K':
                stopped.discard(a.robot)
            else:
                return 'abort', log
        for n in pos:
            if n not in stopped:
                dx, dy = _DIR[hd[n]]
                pos[n] = (pos[n][0] + dx * V, pos[n][1] + dy * V)
        names = sorted(pos)
        for i, a in enumerate(names):
            for b in names[i + 1:]:
                assert not _overlap(_box(pos[a], hd[a]), _box(pos[b], hd[b])), f"va chạm {a}-{b} tick {t}"
        if all(abs(pos[n][0] - start[n][0]) + abs(pos[n][1] - start[n][1]) > 60 for n in pos):
            return 'resolved', log
    return 'stuck', log


def _new():
    return CycleDeadlockAvoidance(deadlock_ticks=800, confirm_ticks=40, rng=random.Random(0))


def test_cycle_detected():
    av = _new()
    av.step(CYCLE_POS, CYCLE_HD)
    cycles = av.cycles()
    assert len(cycles) == 1 and len(cycles[0]) >= 3, cycles


def test_legacy_rebrakes_in_same_tick():
    outcome, log = _run(LocalCollisionAvoidance(deadlock_ticks=40, rng=random.Random(0)), CYCLE_POS, CYCLE_HD)
    assert outcome == 'stuck', outcome
    pulses = [(t, a.robot) for t, actions in log for a in actions if a.reason == 'deadlock'
              and any(b.robot == a.robot and b.command == '!B' for b in actions)]
    assert pulses, "luật cũ phải phanh lại ngay trong tick phá deadlock"


def test_cycle_policy_resolves_one_at_a_time():
    outcome, log = _run(_new(), CYCLE_POS, CYCLE_HD)
    assert outcome == 'resolved', outcome
    breaks = [(t, actions) for t, actions in log if any(a.reason == 'deadlock' for a in actions)]
    assert breaks
    for t, actions in breaks:
        released = [a.robot for a in actions if a.reason == 'deadlock']
        assert len(released) == 1, (t, released)                       # đúng MỘT xe
        assert not any(a.robot == released[0] and a.command == '!B' for a in actions), t
    assert breaks[0][0] < 60, breaks[0][0]                             # ~2 s, không phải 40 s


def test_fallback_abort():
    outcome, log = _run(_new(), BLOCKED_POS, BLOCKED_HD)
    assert outcome == 'abort', outcome
    aborts = [a for _, actions in log for a in actions if a.reason == 'deadlock_abort']
    assert len(aborts) == 1 and aborts[0].command == '!R', aborts


def test_ring_released_as_convoy():
    """Vòng 4 xe quanh 1 ô, mỗi xe vừa qua góc, cách xe trước ~28cm (ghi từ simlab
    32x32/40 xe, mức 4): không xe nào có đường trống, !R chỉ lặp lại vòng cũ -> nhả cả vòng."""
    pos = {'A': (0.0, 2.1875), 'B': (2.5625, 30.0), 'C': (30.0, 27.8125), 'D': (29.75, 0.0)}
    hd = {'A': 'N', 'B': 'E', 'C': 'S', 'D': 'W'}
    av = _new()
    for tick in range(100):
        actions = av.step(pos, hd)
        released = sorted(a.robot for a in actions if a.reason == 'deadlock')
        if released:
            break
    assert released == ['A', 'B', 'C', 'D'], released
    assert not any(a.command == '!B' for a in actions), actions
    assert not any(a.reason == 'deadlock_abort' for a in actions)
    # B khựng lại -> mũi A sát thân B (hở 3cm < convoy_stop_cm) -> A phanh.
    pos['A'] = (0.0, 30.0 - 4.35 - 6.5 - 3.0)
    assert any(a.robot == 'A' and a.command == '!B' for a in av.step(pos, hd))


def test_dense_ring_staggered_convoy():
    """Vòng 6 xe trên 2 làn ngược chiều (ghi từ simlab L6 s2, toạ độ theo ô): ESP21 đang ở
    góc, mũi chỉ hở 4.15cm tới thân ESP32 -> giữ phanh; 5 xe còn lại chạy. ESP32 đi khỏi
    làn của ESP21 -> ESP21 được nhả."""
    cells = {'ESP27': (23.08, 27, 'E'), 'ESP21': (25, 27, 'N'), 'ESP32': (24.77, 28, 'W'),
             'ESP16': (22.85, 28, 'W'), 'ESP23': (21, 28.69, 'S'), 'ESP20': (21.15, 27, 'E')}
    pos = {n: (x * 15.0, y * 15.0) for n, (x, y, _h) in cells.items()}
    hd = {n: h for n, (_x, _y, h) in cells.items()}
    ring = ['ESP27', 'ESP21', 'ESP32', 'ESP16', 'ESP23', 'ESP20']
    av = _new()
    av.braked = {n: {'blocker': ring[(i + 1) % 6], 'point': (0, 0), 'kind': 'cross'} for i, n in enumerate(ring)}
    av.braked_ticks = {n: 100 for n in ring}
    actions = av.step(pos, hd)
    released = sorted(a.robot for a in actions if a.command == '!K')
    assert released == sorted(set(ring) - {'ESP21'}), actions
    assert not any(a.command in ('!B', '!R') for a in actions), actions
    assert 'ESP21' in av.braked and av.passes['ESP21']['convoy']
    pos['ESP32'] = (pos['ESP32'][0] - 6.0, pos['ESP32'][1])
    actions = av.step(pos, hd)
    assert any(a.robot == 'ESP21' and a.command == '!K' for a in actions), actions


def test_pass_still_yields_to_robot_in_path():
    """Va chạm simlab L0 s1 (19/10): xe có quyền ưu tiên tạm vừa quay vào làn có xe
    đứng phanh ngay phía trước (11.6cm) -> vẫn phải phanh. Lỗi cũ: 0 * inf = nan làm
    phép thử 'nằm trên đường đi' luôn sai."""
    av = CycleDeadlockAvoidance(spatial_index=True)
    pos = {'A': (240.3, 45.0), 'B': (251.85, 45.0), 'K': (271.85, 73.0)}
    hd = {'A': 'E', 'B': 'E', 'K': 'S'}
    av.braked = {'A': {'blocker': 'K', 'point': (0, 0), 'kind': 'cross'},
                 'B': {'blocker': 'K', 'point': (0, 0), 'kind': 'cross'}}
    av.braked_ticks = {'A': 20, 'B': 300}
    av.passes = {'A': {'members': frozenset({'B', 'K'}), 'ticks': 0, 'convoy': False}}
    actions = av.step(pos, hd)
    assert any(a.robot == 'A' and a.command == '!B' and a.blocker == 'B' for a in actions), actions


def test_pass_accounts_for_turning_in_place():
    """Va chạm phiên 48 (89x89/120 xe, mức 6): ESP18 có quyền đi trước, đi thẳng lên tâm ô
    (61,4) thì hở 1cm với ESP30 đứng bên cạnh, nhưng QUAY tại đó -> góc thân quét 7.8cm."""
    def run(turn_cells, bx=61.79, ay=2.21):
        av = CycleDeadlockAvoidance(spatial_index=True)
        av.turns = {'A': turn_cells}
        pos = {'A': (61 * 15.0, ay * 15.0), 'B': (bx * 15.0, 4 * 15.0), 'K': (950.0, 75.0)}
        hd = {'A': 'N', 'B': 'W', 'K': 'S'}
        av.braked = {'B': {'blocker': 'K', 'point': (0, 0), 'kind': 'cross'}}
        av.braked_ticks = {'B': 100}
        av.passes = {'A': {'members': frozenset({'B', 'K'}), 'ticks': 0, 'convoy': False}}
        return [a for a in av.step(pos, hd) if a.robot == 'A' and a.command == '!B']
    assert run([(61, 4)]), "quay tại (61,4) cạnh thân B -> phải phanh"
    # B lùi thêm 1.65cm (A tiến lại cho cặp vẫn < 30cm): đi thẳng hở 2.65cm, quay vẫn chạm.
    assert run([(61, 4)], bx=61.9, ay=2.4), "vòng quay 7.8cm vẫn chạm B"
    assert not run([(61, 6)], bx=61.9, ay=2.4), "chỉ đi thẳng qua cạnh B -> giữ quyền đi trước"


def test_tight_intersection_creeps_one_cell():
    """TN1 89x89/120 xe mức 6 seed 4: vòng 4 xe ở giao lộ, mũi mỗi xe thò vào làn xe kế
    tiếp 1-2cm -> không ai thoát được 40cm, không xoay đoàn được, !R lặp 210 lần. Có xe tới
    được tâm ô kế tiếp -> cho tiến một ô, không !R, không bị phanh lại giữa chừng, không chạm."""
    cells = {'ESP16': (68.23, 3.0, 'E'), 'ESP28': (70.0, 2.21, 'N'),
             'ESP29': (70.85, 4.0, 'W'), 'ESP18': (69.0, 4.0, 'S')}
    pos = {n: (x * 15.0, y * 15.0) for n, (x, y, _h) in cells.items()}
    hd = {n: h for n, (_x, _y, h) in cells.items()}
    ring = ['ESP16', 'ESP28', 'ESP29', 'ESP18']
    av = _new()
    av.braked = {n: {'blocker': ring[(i + 1) % 4], 'point': (0, 0), 'kind': 'cross'} for i, n in enumerate(ring)}
    av.braked_ticks = {n: 100 for n in ring}
    actions = av.step(pos, hd)
    released = [a.robot for a in actions if a.reason == 'deadlock']
    assert len(released) == 1 and released[0] in ('ESP28', 'ESP29'), actions
    assert not any(a.reason == 'deadlock_abort' for a in actions)
    winner = released[0]
    goal = av.passes[winner]['goal']
    dx, dy = _DIR[hd[winner]]
    for _ in range(40):                                  # chạy tới tâm ô đích, 1.25cm/tick
        x, y = pos[winner]
        if x * dx + y * dy >= goal - 0.5:
            break
        pos[winner] = (x + dx * V, y + dy * V)
        acts = av.step(pos, hd)
        arrived = pos[winner][0] * dx + pos[winner][1] * dy >= goal - 0.5
        # Giữa chừng không bị phanh lại; tới tâm ô thì hết quyền, luật thường xét tiếp.
        assert arrived or not any(a.robot == winner and a.command == '!B' for a in acts), acts
        names = sorted(pos)
        for i, a in enumerate(names):
            for b in names[i + 1:]:
                assert not _overlap(_box(pos[a], hd[a]), _box(pos[b], hd[b])), (a, b)
    assert winner not in av.passes                       # tới nơi -> hết quyền ưu tiên


def test_real_mode_default_unchanged():
    av = LocalCollisionAvoidance()
    assert av._keeps_right_of_way('A', 'B', {}, {}) is False
    assert not hasattr(av, 'passes')


def main():
    tests = [(name, fn) for name, fn in sorted(globals().items()) if name.startswith("test_")]
    failed = 0
    for name, fn in tests:
        try:
            fn()
            print(f"OK    {name}")
        except AssertionError as error:
            failed += 1
            print(f"FAIL  {name}: {error}")
    print(f"{len(tests) - failed}/{len(tests)} test đạt")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
