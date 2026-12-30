# ============================================================
# SIMLAB | Chạy từ dòng lệnh (không giao diện) — tiện cho chạy hàng loạt
# ============================================================
"""Ví dụ (cwd = software_v2):
  python -m simlab.cli --map standard --robots 8 --minutes 5
  python -m simlab.cli --map 20 --robots 40 --noise-level 4 --seed 3
  python -m simlab.cli --robots 8 --no-local-avoidance --noise-level 0
  python -m simlab.cli --robots 12 --fm 2 --pc 0.5 --fc 20

Mỗi lần chạy tạo 1 phiên trong sim_runs/ (record + DATA) giống hệt khi chạy từ
giao diện, rồi in tóm tắt KPI."""
import argparse
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from simlab.algorithms import ALGORITHMS, DEFAULT_ALGORITHM          # noqa: E402
from simlab.mapgen import generate_map, load_map_file                 # noqa: E402
from simlab.params import DEFAULT_COMM_FAIL_PCT, SimParams            # noqa: E402
from simlab.storage import create_session                             # noqa: E402


def build_spec(map_arg, robots, algorithm, minutes, seed, params, target_orders=0,
               log_level="events", record_every=1, local_avoidance=True, safe_planning=True,
               slot_pacing=False):
    if map_arg == "standard":
        map_spec, map_data = {"kind": "standard", "n": 11}, None
    elif str(map_arg).isdigit():
        n = int(map_arg)
        map_spec, map_data = {"kind": "generated", "n": n}, generate_map(n)
    else:
        map_data = load_map_file(map_arg)
        map_spec = {"kind": "file", "n": map_data["grid_size"], "source": str(map_arg)}
    spec = {"map": map_spec, "robot_count": int(robots), "algorithm": algorithm,
            "local_avoidance": bool(local_avoidance), "safe_planning": bool(safe_planning),
            "slot_pacing": bool(slot_pacing),
            "duration_s": float(minutes) * 60.0, "seed": int(seed), "params": params.to_dict(),
            "target_orders": int(target_orders), "log_level": log_level, "record_every": int(record_every)}
    return spec, map_data


def run_session(spec, map_data, on_progress=None):
    directory, _ = create_session(spec, map_data)
    process = subprocess.Popen([sys.executable, "-m", "simlab.worker", str(directory)], cwd=str(ROOT),
                               stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, encoding="utf-8")
    final = None
    for line in process.stdout:
        try:
            message = json.loads(line)
        except ValueError:
            continue
        if on_progress:
            on_progress(message)
        if message.get("phase") in ("finished", "error"):
            final = message
    process.wait()
    return final


def params_from_args(args):
    base = SimParams(stop_on_collision=not args.continue_after_collision)
    if args.fm is None and args.pc is None and args.fc is None:
        return SimParams.with_noise_level(args.noise_level, base)
    level = SimParams.with_noise_level(args.noise_level, base)
    data = level.to_dict()
    if args.fm is not None:
        data["motion_delay_pct"] = args.fm
    if args.pc is not None:
        data["comm_fail_pct"] = args.pc
    if args.fc is not None:
        data["comm_recover_pct"] = args.fc
    return SimParams(**data)


def main():
    parser = argparse.ArgumentParser(description="SIMLAB — nền tảng mô phỏng thực nghiệm")
    parser.add_argument("--map", default="standard", help="standard | N (11,14,17,...) | đường dẫn map .json")
    parser.add_argument("--robots", type=int, default=8)
    parser.add_argument("--algorithm", default=DEFAULT_ALGORITHM, choices=sorted(ALGORITHMS))
    parser.add_argument("--no-local-avoidance", action="store_true",
                        help="tắt tránh va chạm cục bộ (chỉ chờ theo bảng đặt chỗ CA*)")
    parser.add_argument("--real-planner", action="store_true",
                        help="dùng CA*/FleetManager mode REAL CHƯA sửa an toàn (mặc định: simlab.safe_planning)")
    parser.add_argument("--slot-pacing", action="store_true",
                        help="gửi từng hành động theo slot CA* (mặc định: gửi trọn đường đi như mode REAL)")
    parser.add_argument("--minutes", type=float, default=5.0)
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--target-orders", type=int, default=0, help="dừng khi giao đủ N đơn (đo makespan)")
    parser.add_argument("--noise-level", type=int, default=0, choices=range(7),
                        help="mức bất định Table I của Liu et al. 2021 (0 = không nhiễu)")
    parser.add_argument("--fm", type=float, help="ghi đè motion delay %% mỗi bước")
    parser.add_argument("--pc", type=float, help=f"ghi đè %% mất kết nối mỗi bước mỗi xe "
                                                 f"(mặc định mức 1-6: {DEFAULT_COMM_FAIL_PCT:.4f})")
    parser.add_argument("--fc", type=float, help="ghi đè %% nối lại mỗi bước")
    parser.add_argument("--continue-after-collision", action="store_true",
                        help="không dừng phiên ở va chạm đầu tiên (chỉ để gỡ lỗi)")
    parser.add_argument("--log", default="events", choices=("off", "events", "full"))
    args = parser.parse_args()
    params = params_from_args(args)
    spec, map_data = build_spec(args.map, args.robots, args.algorithm, args.minutes, args.seed, params,
                                args.target_orders, args.log, local_avoidance=not args.no_local_avoidance,
                                safe_planning=not args.real_planner, slot_pacing=args.slot_pacing)

    def show(message):
        if message.get("phase") == "compute" and "tick" in message:
            print(f"\r  {message['sim_s']:7.1f}s mô phỏng | giao {message['delivered']:4d} | "
                  f"phanh {message['brakes']:4d} | mất kết nối {message['comm_lost']:3d} | "
                  f"{message['k']:5.1f}x thời gian thực", end="", flush=True)
        elif message.get("phase") == "error":
            print("\nLỖI:", message.get("message"))
            print(message.get("trace", ""))

    final = run_session(spec, map_data, show)
    print()
    if final and final.get("phase") == "finished":
        print(json.dumps(final["result"], ensure_ascii=False, indent=2))
        return 0
    return 1


if __name__ == "__main__":
    sys.exit(main())
