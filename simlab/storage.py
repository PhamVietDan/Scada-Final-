# ============================================================
# SIMLAB | Lưu phiên (cấu trúc thư mục của HETHONG/Toàn)
# ============================================================
"""software_v2/sim_runs/
     record/<stt>_<dd_mm_yyyy>/   input.json, map.json, motion.jsonl.gz, result.json, log.txt
     DATA/<stt>_<dd_mm_yyyy>/     statistics.json, summary.csv, robots.csv, stations.csv,
                                  density.csv, trips.csv, robot_states.csv, gateway_stats.csv,
                                  result.json
Số thứ tự tăng chung cho mọi phiên; ngày theo giờ Việt Nam. CSV là UTF-8 có BOM
để Excel đọc đúng tiếng Việt."""
import csv
import json
from datetime import datetime, timedelta, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1] / "sim_runs"


def ensure_folders(root=ROOT):
    root = Path(root)
    for name in ("DATA", "record"):
        (root / name).mkdir(parents=True, exist_ok=True)
    return root


def write_json(path, data):
    path = Path(path)
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(data, ensure_ascii=False, indent=2, default=_jsonable), encoding="utf-8")
    temporary.replace(path)


def _jsonable(value):
    if isinstance(value, (set, frozenset, tuple)):
        return list(value)
    return str(value)


def write_csv(path, fields, rows):
    with Path(path).open("w", newline="", encoding="utf-8-sig") as stream:
        writer = csv.DictWriter(stream, fields, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(rows)


def create_session(specification, map_data, root=ROOT):
    root = ensure_folders(root)
    indices = [int(path.name.split("_")[0]) for path in (root / "record").iterdir()
               if path.is_dir() and path.name.split("_")[0].isdigit()]
    number = max(indices, default=0) + 1
    started = datetime.now(timezone(timedelta(hours=7)))
    date = started.strftime("%d_%m_%Y")
    while True:
        name = f"{number}_{date}"
        directory = root / "record" / name
        try:
            directory.mkdir()
            break
        except FileExistsError:
            number += 1
    spec = dict(specification, session_name=name, started_at=started.isoformat(),
                storage_root=str(root.resolve()))
    if map_data is not None:
        write_json(directory / "map.json", map_data)
    write_json(directory / "input.json", spec)
    return directory, spec


def list_sessions(root=ROOT):
    root = Path(root) / "record"
    if not root.exists():
        return []
    sessions = [p for p in root.iterdir() if p.is_dir() and (p / "motion.jsonl.gz").exists()]
    return sorted(sessions, key=lambda p: p.stat().st_mtime, reverse=True)


def export_data(directory, statistics, result):
    directory = Path(directory)
    spec = json.loads((directory / "input.json").read_text(encoding="utf-8"))
    root = ensure_folders(spec.get("storage_root", ROOT))
    destination = root / "DATA" / spec.get("session_name", directory.name)
    destination.mkdir(parents=True, exist_ok=True)
    write_json(destination / "statistics.json", statistics)
    summary = [dict(row, value=json.dumps(row["value"], ensure_ascii=False) if isinstance(row["value"], dict) else row["value"])
               for row in statistics["metrics"]]
    write_csv(destination / "summary.csv", ("key", "name", "value", "unit", "note"), summary)
    write_csv(destination / "robots.csv", ("name", "delivered_orders", "distance_cm", "empty_distance_cm",
              "average_trip_cm", "stretch_factor", "replans", "failed"), statistics["robots"])
    write_csv(destination / "stations.csv", ("kind", "x", "y", "busy_s", "utilization_pct"), statistics["stations"])
    write_csv(destination / "density.csv", ("region", "robot_seconds", "average_robots", "share_pct"), statistics["density"])
    write_csv(destination / "trips.csv", ("robot", "origin", "pickup", "destination", "expected_code", "actual_code",
              "wait_s", "response_s", "distance_cm", "shortest_cm", "success", "delivered_correct", "fault",
              "order_id", "created_s", "assigned_s", "finished_s", "queue_s", "execution_s"), statistics["trips"])
    devices = statistics.get("devices", {})
    write_csv(destination / "robot_states.csv", ("name", "state", "seconds"), devices.get("robot_states", []))
    write_csv(destination / "gateway_stats.csv", ("name", "gateway_tx", "step_compensated", "note"), devices.get("gateways", []))
    write_json(destination / "result.json", result)
    return str(destination.resolve())
