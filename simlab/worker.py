# ============================================================
# SIMLAB | Tiến trình tính toán riêng (giao thức minimal_worker của HETHONG)
# ============================================================
"""python -m simlab.worker <thư_mục_phiên>     (cwd = software_v2)

Chạy trong TIẾN TRÌNH RIÊNG nên giao diện không bao giờ bị treo dù mô phỏng
nặng tới đâu. Giao thức:
  stdin  : mỗi dòng 1 lệnh — pause | resume | stop
  stdout : mỗi dòng 1 JSON — {"phase": "setup"|"setmap"|"compute"|"paused"|"finished"|"error", ...}
Mọi print() khác (của code server) bị chuyển vào log.txt của phiên để không
làm bẩn kênh giao thức."""
import contextlib
import json
import os
import queue
import sys
import threading
import traceback
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))


def prepare_spec(directory, spec):
    """Nạp map của phiên vào settings; sinh vị trí xuất phát nếu spec chưa có."""
    kind = spec["map"]["kind"]
    if kind == "standard":
        os.environ.pop("AGV_CUSTOM_MAP_PATH", None)
    else:
        os.environ["AGV_CUSTOM_MAP_PATH"] = str(directory / "map.json")
    from simlab.mapgen import apply_map
    settings = apply_map(kind, str(directory / "map.json"))
    if not spec.get("robots"):
        from algorithms.traffic import TrafficManager
        from algorithms.coop_astar import CooperativePlanner
        from simlab.spawn import start_poses
        planner = CooperativePlanner(settings.GRID_N, TrafficManager(settings.GRID_N, settings.REMOVE_NODES))
        spec["robots"] = start_poses(planner, int(spec["robot_count"]), kind == "standard")
    return spec


def main():
    directory = Path(sys.argv[1]).resolve()
    protocol = sys.stdout

    def report(message):
        protocol.write(json.dumps(message, ensure_ascii=True, default=str) + "\n")
        protocol.flush()

    commands = queue.Queue()

    def listen():
        for line in sys.stdin:
            command = line.strip()
            if command in ("pause", "resume", "stop"):
                commands.put(command)

    def drain():
        out = []
        while True:
            try:
                out.append(commands.get_nowait())
            except queue.Empty:
                return out

    threading.Thread(target=listen, daemon=True).start()
    log_path = directory / "log.txt"
    try:
        with log_path.open("a", encoding="utf-8") as log, contextlib.redirect_stdout(log):
            report({"phase": "setup"})
            spec = json.loads((directory / "input.json").read_text(encoding="utf-8"))
            spec = prepare_spec(directory, spec)
            from simlab.storage import write_json, export_data
            write_json(directory / "input.json", spec)
            from simlab.runner import Simulation
            simulation = Simulation(spec, log_stream=log)
            result = simulation.run(float(spec["duration_s"]), directory / "motion.jsonl.gz",
                                    commands=drain, progress=report,
                                    target_orders=int(spec.get("target_orders") or 0),
                                    record_every=max(1, int(spec.get("record_every", 1))))
            result["session"] = spec.get("session_name", directory.name)
            result["record_directory"] = str(directory)
            result["data_directory"] = export_data(directory, result["statistics"], result)
            write_json(directory / "result.json", result)
        summary = {k: v for k, v in result.items() if k not in ("statistics", "robots_final")}
        report({"phase": "finished", "result": summary, "directory": str(directory)})
        return 0
    except Exception as error:
        detail = traceback.format_exc()
        try:
            with log_path.open("a", encoding="utf-8") as log:
                log.write(detail)
        except OSError:
            pass
        report({"phase": "error", "message": str(error), "trace": detail[-3000:]})
        return 1


if __name__ == "__main__":
    sys.exit(main())
