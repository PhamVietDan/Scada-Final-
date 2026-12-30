# -*- coding: utf-8 -*-
"""Mode REAL dùng chung thuật toán với simlab (config.settings.REAL_USE_SIMLAB_ALGORITHMS).

1. build_real_stack dựng ĐÚNG các lớp và thông số OurSystem dựng cho simlab với tn3_params:
   CA* an toàn + lịch động học, PSO tăng tốc, phá deadlock theo vòng chờ không có !R.
2. SerialGateway (không cần cổng serial): gắn tầng tránh va chạm mới; giữ lệnh tới hết
   đoạn ĐỨNG CHỜ của CA*; ghi ô quay tại chỗ; dời lịch đứng chờ khi nhả phanh; không gửi !R.
3. Bộ gốc (CA* gốc, không WaitToken) đi qua các nhánh mới mà không đổi hành vi.

Chạy: python -m simlab.tests.test_real_alignment   (cwd = software_v2)."""
import sys
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from config import settings                                   # noqa: E402

settings.reset_to_default_map()

from algorithms.local_avoidance import AvoidanceAction        # noqa: E402
from algorithms.traffic import TrafficManager                 # noqa: E402
from comms.serial_gateway import SerialGateway                # noqa: E402
from core.robot_proxy import SimulationProxy                  # noqa: E402
from simlab.deadlock_break import CycleDeadlockAvoidance      # noqa: E402
from simlab.real_stack import build_real_stack, tn3_params    # noqa: E402
from simlab.safe_planning import (SafeCooperativePlanner, SafeFleetManager,   # noqa: E402
                                  WaitToken, kinematic_timing)


def _stack():
    traffic = TrafficManager(settings.GRID_N, settings.REMOVE_NODES)
    return build_real_stack(settings.GRID_N, traffic, SimulationProxy(), settings.SUB)


def test_real_stack_matches_simlab():
    planner, fleet, avoidance = _stack()
    p = tn3_params()
    assert isinstance(planner, SafeCooperativePlanner) and isinstance(fleet, SafeFleetManager)
    assert planner.timing == kinematic_timing(p) and planner.action_ticks == p.action_ticks
    assert type(fleet.allocator_class).__name__ != 'NoneType'
    assert isinstance(avoidance, CycleDeadlockAvoidance) and avoidance.allow_abort is False
    assert (avoidance.stop_cm, avoidance.release_cm) == (p.brake_stop_cm, p.brake_release_cm)
    assert p.comm_model == 'hold' and p.deadlock_abort is False

    # Cùng tham số -> OurSystem của simlab dựng cùng lớp / cùng lịch / cùng tầng phanh.
    import contextlib
    import io
    import tempfile
    from simlab.runner import Simulation
    from simlab.worker import prepare_spec
    spec = {"map": {"kind": "standard", "n": 11}, "robot_count": 8, "algorithm": "ca_pso",
            "local_avoidance": True, "safe_planning": True, "seed": 1, "params": p.to_dict(),
            "log_level": "off"}
    with contextlib.redirect_stdout(io.StringIO()):
        spec = prepare_spec(Path(tempfile.mkdtemp(prefix="tn3_")), spec)
    sim = Simulation(spec)
    sp, sf, sa = sim.system.planner, sim.system.fleet, sim.system.gateway.avoidance
    assert type(sp) is type(planner) and type(sf) is type(fleet) and type(sa) is type(avoidance)
    assert sp.timing == planner.timing and sp.action_ticks == planner.action_ticks
    assert sf.allocator_class is fleet.allocator_class
    keys = ("stop_cm", "release_cm", "deadlock_ticks", "confirm_ticks", "pass_ticks", "cell_cm",
            "body", "margin_cm", "allow_abort", "lane_half_cm", "convoy_stop_cm", "convoy_resume_cm")
    assert {k: getattr(sa, k) for k in keys} == {k: getattr(avoidance, k) for k in keys}


class _FakeSer:
    def __bool__(self):
        return True


def _gateway(robots):
    gw = SerialGateway()
    gw.ser, gw.connected = _FakeSer(), True
    gw.sent, gw.lines = [], []
    gw.send_batch = lambda name, cmds: gw.sent.append((name, list(cmds))) or True
    gw.send_raw_line = lambda line: gw.lines.append(line)
    gw.set_robots(robots)
    return gw


def _robot(**kw):
    base = dict(x=2, y=2, heading='N', path_queue=[], wait_robot=False, alive=True, hung=False,
                comm_ok=True, dispatch_tick=0, dispatch_not_before=0, hardware_busy_timeout=0)
    base.update(kw)
    return SimpleNamespace(**base)


def test_gateway_holds_planned_wait_and_records_turns():
    r = _robot(path_queue=['F', 'R', 'F', 'F'], dispatch_tick=100, dispatch_not_before=120)
    gw = _gateway({'A': r})
    gw.pump_queues()
    assert gw.sent == []                                   # chưa hết đoạn đứng chờ
    r.dispatch_tick = 120
    gw.pump_queues()
    assert gw.sent == [('A', ['F', 'R', 'F', 'F'])]
    assert gw._inflight_turns['A'] == [(2, 3), (4, 3)]     # quay tại (2,3); ô cuối (4,3)


def test_gateway_delays_waits_after_release():
    r = _robot(path_queue=[WaitToken(150), 'F'], dispatch_tick=100, dispatch_not_before=130)
    gw = _gateway({'A': r})
    gw.coop = SimpleNamespace(shift_reservations=lambda *a: None)
    gw._extend_after_brake('A', (2, 2), 20)
    assert r.path_queue[0].until == 170 and r.path_queue[0] == 'WAIT'
    assert r.dispatch_not_before == 150
    # CA* gốc: không WaitToken, dispatch_not_before = 0 -> không đổi gì.
    old = _robot(path_queue=['F', 'WAIT', 'F'])
    SerialGateway._delay_planned_waits(old, 20)
    assert old.path_queue == ['F', 'WAIT', 'F'] and old.dispatch_not_before == 0


def test_gateway_uses_new_avoidance_and_skips_abort():
    planner, fleet, avoidance = _stack()
    gw = _gateway({})
    gw.use_local_avoidance(avoidance)
    assert gw._braked is avoidance.braked and gw._braked_ticks is avoidance.braked_ticks
    gw.robots = {'A': _robot(), 'B': _robot(x=3)}
    gw._pos_cm = lambda r: (r.x * 15.0, r.y * 15.0)
    avoidance.step = lambda *a, **k: [AvoidanceAction(robot='A', command='!R', reason='deadlock_abort')]
    gw.check_collisions_and_brake()
    assert gw.lines == []                                  # không gửi !R xuống robot thật
    assert avoidance.inflight is gw._inflight_path and avoidance.turns is gw._inflight_turns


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
