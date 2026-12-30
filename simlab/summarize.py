# ============================================================
# SIMLAB | Bảng so sánh các phiên đã chạy
# ============================================================
"""python -m simlab.summarize [số_phiên_gần_nhất]   (cwd = software_v2)"""
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1] / "sim_runs" / "record"


def rows(limit=None):
    sessions = [p for p in ROOT.iterdir() if (p / "result.json").exists()] if ROOT.exists() else []
    sessions.sort(key=lambda p: int(p.name.split("_")[0]))
    if limit:
        sessions = sessions[-limit:]
    for path in sessions:
        r = json.loads((path / "result.json").read_text(encoding="utf-8"))
        if "noise_label" not in r:               # phiên của engine cũ (firmware số)
            continue
        yield path.name, r


def main():
    limit = int(sys.argv[1]) if len(sys.argv) > 1 else None
    head = (f"{'phiên':<14}{'map':>5}{'xe':>4}{'thuật toán':>16}{'TVCCB':>6}{'nhiễu':>9}{'giây':>8}"
            f"{'giao':>6}{'đơn/h':>7}{'va chạm @s':>12}{'phanh':>7}{'TB chờ':>8}{'TB xong':>8}")
    print(head)
    print("-" * len(head))
    for name, r in rows(limit):
        collision = f"{r['collision']['time_s']:.1f}" if r.get("collision") else "—"
        wait = "—" if r.get("ave_task_wait_s") is None else f"{r['ave_task_wait_s']:.1f}"
        accom = "—" if r.get("ave_task_accom_s") is None else f"{r['ave_task_accom_s']:.1f}"
        print(f"{name:<14}{r['grid_n']:>5}{r['robots']:>4}{r['algorithm']:>16}"
              f"{'có' if r['local_avoidance'] else 'không':>6}{r['noise_label'][:9]:>9}{r['sim_s']:>8.1f}"
              f"{r['delivered']:>6}{r['throughput_per_h']:>7.0f}{collision:>12}{r['brake_decisions']:>7}"
              f"{wait:>8}{accom:>8}")


if __name__ == "__main__":
    main()
