# ============================================================
# SIMLAB | Thực nghiệm 1 — Vai trò của tránh va chạm cục bộ
# ============================================================
"""Hai cấu hình trên CÙNG nền tảng, CÙNG seed (cùng dòng đơn, cùng nhiễu):

  A  PSO + CA* (lập kế hoạch an toàn) — tránh va chạm chỉ bằng CHỜ theo bảng
     đặt chỗ không gian - thời gian của CA*
  B  A + tránh va chạm cục bộ theo thời gian thực (!B/!K)
  L  (TN2) hệ đối chuẩn Liu et al. 2021 — algorithms/ieee2021_framework.py +
     simlab/ieee2021_fleet.py. CÙNG nền tảng, cùng thông số mô phỏng, cùng seed với A/B;
     chỉ khác thuật toán. TN2 = L so với B của TN1:
       python -m simlab.tn1 --configs L --levels 6 --runs 5 --robots 120 --map 89 \
           --hours 0.5 --out sim_runs/TN2/<thư_mục>

Mỗi ô (cấu hình × mức nhiễu) chạy N lần, mỗi lần tối đa T giờ mô phỏng. Va
chạm = hỏng: dừng hệ, sang lần chạy kế tiếp. Lần chạy thứ i của mọi ô dùng
seed = i (ghép cặp A/B).

Chạy (cwd = software_v2):
  python -m simlab.tn1                        # 8 xe, map chuẩn, 10 lần × 1 giờ, mức 0-6
  python -m simlab.tn1 --runs 3 --hours 0.1   # thử nhanh
  python -m simlab.tn1 --workers 8            # số tiến trình song song
  python -m simlab.tn1 --report-only --out sim_runs/TN1/<thư_mục>   # chỉ tổng hợp lại

Bị dừng giữa chừng thì chạy lại ĐÚNG lệnh cũ với --out <thư mục cũ>: các lần
đã xong được giữ, chỉ chạy phần còn thiếu.

Kết quả trong sim_runs/TN1/<tên>/:
  runs/*.json       kết quả từng lần chạy (để chạy tiếp)
  traces/*.gz       dữ liệu replay từng lần chạy (mở bằng tab Replay)
  runs.csv          mỗi lần chạy một dòng
  summary.csv       mỗi ô một dòng — bảng chính cho bài
  *.png             biểu đồ"""
import argparse
import csv
import json
import math
import multiprocessing
import os
import sys
import tempfile
import time
from datetime import datetime, timedelta, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

CONFIGS = {
    "A": dict(local_avoidance=False, label="A — PSO + CA* (chỉ chờ theo bảng đặt chỗ)"),
    "B": dict(local_avoidance=True, label="B — PSO + CA* + tránh va chạm cục bộ"),
    # Hệ Liu điều phối từng bước theo slot (bản chất thuật toán, không phải thông số nền tảng).
    "L": dict(local_avoidance=False, algorithm="ieee2021", slot_pacing=True,
              label="L — Liu et al. 2021 (FTEN + CA* cục bộ + K-step)"),
    # L+: L + cảm biến trên xe cho K-step (giả định của bài báo) + ràng buộc thân xe khi quay
    # (giới hạn vật lý chung của nền tảng).
    "LP": dict(local_avoidance=False, algorithm="ieee2021_plus", slot_pacing=True,
               label="L+ — Liu et al. 2021 + cảm biến K-step + ràng buộc quay"),
    # Luật giao thông của MAP áp cho CẢ HAI hệ: vòng giao lộ 4 ô tối đa 3 xe.
    "BC": dict(local_avoidance=True, algorithm="ca_pso_cap",
               label="B + luật giao lộ ≤ 3 xe"),
    "LPC": dict(local_avoidance=False, algorithm="ieee2021_plus_cap", slot_pacing=True,
                label="L+ + luật giao lộ ≤ 3 xe"),
}
COLORS = {"A": "#2a78d6", "B": "#eb6834", "L": "#1baf7a", "LP": "#8e5ad6", "BC": "#b4401a",
          "LPC": "#5b2fa8"}


# ------------------------------------------------------------------
# Một lần chạy (chạy trong tiến trình con)
# ------------------------------------------------------------------
def _job_name(config, level, seed):
    return f"{config}_L{level}_s{seed:03d}"


def run_job(job):
    """Chạy MỘT lần trong tiến trình riêng; ghi runs/<tên>.json. Trả về dict tóm tắt."""
    out = Path(job["out"])
    name = _job_name(job["config"], job["level"], job["seed"])
    import contextlib
    import io
    from simlab.params import SimParams
    from simlab.worker import prepare_spec
    directory = Path(tempfile.mkdtemp(prefix="tn1_"))
    if job["map_n"] != 11:
        from simlab.mapgen import generate_map
        from simlab.storage import write_json
        write_json(directory / "map.json", generate_map(job["map_n"]))
    config = CONFIGS[job["config"]]
    spec = {"map": {"kind": "standard" if job["map_n"] == 11 else "generated", "n": job["map_n"]},
            "robot_count": job["robots"], "algorithm": config.get("algorithm", "ca_pso"),
            "local_avoidance": config["local_avoidance"], "safe_planning": True,
            "slot_pacing": config.get("slot_pacing", job.get("slot_pacing", False)),
            "seed": job["seed"], "params": SimParams.with_noise_level(job["level"]).to_dict(),
            "log_level": "off"}
    with contextlib.redirect_stdout(io.StringIO()):
        spec = prepare_spec(directory, spec)
        from simlab.runner import Simulation
        trace = out / "traces" / f"{name}.jsonl.gz"
        result = Simulation(spec).run(job["hours"] * 3600, trace, record_every=job["record_every"])
    collision = result["collision"]
    row = {
        "run": name, "config": job["config"], "level": job["level"], "seed": job["seed"],
        "robots": job["robots"], "map_n": job["map_n"], "hours_limit": job["hours"],
        "operating_s": result["sim_s"], "reason": result["reason"],
        "collided": collision is not None,
        "collision_s": collision["time_s"] if collision else None,
        "collision_robots": "-".join(collision["robots"]) if collision else "",
        "collision_at": json.dumps(collision["at"]) if collision else "",
        "collision_states": "-".join(collision["states"]) if collision else "",
        "collision_any_delayed": any(collision["delayed"]) if collision else None,
        "collision_any_comm_lost": any(collision["comm_lost"]) if collision else None,
        "collision_any_braked": any(collision["braked"]) if collision else None,
        "delivered": result["delivered"],
        "throughput_per_h": result["throughput_per_h"],
        "ave_task_wait_s": result["ave_task_wait_s"],
        "ave_task_accom_s": result["ave_task_accom_s"],
        "trips": len([t for t in result["statistics"]["trips"] if t["delivered_correct"]]),
        "brake_decisions": result["brake_decisions"], "releases": result["distance_releases"],
        "deadlock_breaks": result["deadlock_breaks"],
        "deadlock_aborts": result.get("deadlock_aborts", 0),
        "motion_delay_events": result["motion_delay_events"],
        "ave_mo_delay_n": result["ave_mo_delay_n"], "max_mo_delay_n": result["max_mo_delay_n"],
        "comm_disconnects": result["disconnect_events"],
        "ave_comm_lost_n": result["ave_comm_lost_n"], "max_comm_lost_n": result["max_comm_lost_n"],
        "max_comm_lost_steps": result["max_comm_lost_steps"],
        "comm_silent_events": result.get("comm_lost"), "hung_events": result.get("hung_events"),
        "rejoins": result.get("rejoins"), "abort_cmd": result.get("abort_cmd"),
        "perfect_localization": result.get("perfect_localization"),
        # Chỉ số riêng của hệ Liu (None với hệ của nhóm).
        "kstep_moves": result.get("kstep_moves"), "kstep_sensor_stops": result.get("kstep_sensor_stops"),
        "entrance_waits": result.get("entrance_waits"),
        "ave_ave_heat": result.get("ave_ave_heat"), "max_stall_s": result.get("max_stall_s"),
        "stalled_60s": result.get("stalled_60s"),
        "compute_ms_per_tick": result["compute_ms_per_tick"],
        "wall_s": round(result["wall_s"], 1),
    }
    # Số liệu đầy đủ (15 thông số, từng robot, trạm, mật độ) cho tab DATA của SIMLAB.
    (out / "stats").mkdir(exist_ok=True)
    stats_tmp = out / "stats" / f"{name}.json.tmp"
    stats_tmp.write_text(json.dumps(result["statistics"], ensure_ascii=False, default=str), encoding="utf-8")
    stats_tmp.replace(out / "stats" / f"{name}.json")
    temporary = out / "runs" / f"{name}.json.tmp"
    temporary.write_text(json.dumps(row, ensure_ascii=False, indent=1), encoding="utf-8")
    temporary.replace(out / "runs" / f"{name}.json")
    return row


# ------------------------------------------------------------------
# Tổng hợp
# ------------------------------------------------------------------
def _mean_std(values):
    values = [v for v in values if v is not None]
    if not values:
        return None, None
    mean = sum(values) / len(values)
    std = math.sqrt(sum((v - mean) ** 2 for v in values) / (len(values) - 1)) if len(values) > 1 else 0.0
    return mean, std


def summarize(rows):
    cells = {}
    for row in rows:
        cells.setdefault((row["config"], row["level"]), []).append(row)
    summary = []
    for (config, level), runs in sorted(cells.items(), key=lambda kv: (kv[0][1], kv[0][0])):
        runs.sort(key=lambda r: r["seed"])
        n = len(runs)
        collisions = sum(r["collided"] for r in runs)
        operating = sum(r["operating_s"] for r in runs)
        delivered = sum(r["delivered"] for r in runs)
        full = sum(1 for r in runs if r["reason"] == "duration")
        tput_mean, tput_std = _mean_std([r["throughput_per_h"] for r in runs])
        wait_mean, wait_std = _mean_std([r["ave_task_wait_s"] for r in runs])
        accom_mean, accom_std = _mean_std([r["ave_task_accom_s"] for r in runs])
        ttc_mean, ttc_std = _mean_std([r["collision_s"] for r in runs if r["collided"]])
        summary.append({
            "config": config, "level": level, "runs": n,
            "collisions": collisions, "collision_rate_pct": 100.0 * collisions / n if n else None,
            "full_runs": full,
            "total_operating_h": operating / 3600.0,
            # Thời gian vận hành trung bình giữa hai lần hỏng (kiểu MTBF): tổng giờ vận hành / số va chạm.
            "operating_h_per_collision": (operating / 3600.0 / collisions) if collisions else None,
            "mean_time_to_collision_min": ttc_mean / 60 if ttc_mean is not None else None,
            "std_time_to_collision_min": ttc_std / 60 if ttc_std is not None else None,
            "total_delivered": delivered,
            # Thông lượng = tổng hàng / tổng thời gian vận hành (đơn/giờ).
            "throughput_per_h": delivered / (operating / 3600.0) if operating else None,
            "throughput_run_mean": tput_mean, "throughput_run_std": tput_std,
            "ave_task_wait_s": wait_mean, "ave_task_wait_std": wait_std,
            "ave_task_accom_s": accom_mean, "ave_task_accom_std": accom_std,
            "brake_decisions_per_h": sum(r["brake_decisions"] for r in runs) / (operating / 3600.0) if operating else None,
            "collisions_with_delayed_robot": sum(1 for r in runs if r["collided"] and r["collision_any_delayed"]),
            "collisions_with_comm_lost_robot": sum(1 for r in runs if r["collided"] and r["collision_any_comm_lost"]),
            "ave_mo_delay_n": _mean_std([r["ave_mo_delay_n"] for r in runs])[0],
            "max_mo_delay_n": max(r["max_mo_delay_n"] for r in runs),
            "ave_comm_lost_n": _mean_std([r["ave_comm_lost_n"] for r in runs])[0],
            "max_comm_lost_n": max(r["max_comm_lost_n"] for r in runs),
            "max_comm_lost_steps": max(r["max_comm_lost_steps"] for r in runs),
        })
    return summary


def write_csv(path, rows):
    if not rows:
        return
    with Path(path).open("w", newline="", encoding="utf-8-sig") as stream:
        writer = csv.DictWriter(stream, list(rows[0].keys()))
        writer.writeheader()
        for row in rows:
            writer.writerow({k: (round(v, 4) if isinstance(v, float) else v) for k, v in row.items()})


def plot(out, rows, summary, hours):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    ink, muted, grid = "#1E293B", "#64748B", "#E2E8F0"
    levels = sorted({s["level"] for s in summary})

    def style(ax, title, ylabel):
        ax.set_title(title, fontsize=11, color=ink, loc="left")
        ax.set_ylabel(ylabel, fontsize=9, color=muted)
        ax.set_xlabel("Mức nhiễu (Liu et al. 2021, Table I)", fontsize=9, color=muted)
        ax.set_xticks(levels)
        ax.grid(axis="y", color=grid, lw=0.8)
        ax.set_axisbelow(True)
        for side in ("top", "right"):
            ax.spines[side].set_visible(False)
        for side in ("left", "bottom"):
            ax.spines[side].set_color(grid)
        ax.tick_params(colors=muted, labelsize=8)

    def series(key, config):
        pts = [(s["level"], s[key]) for s in summary if s["config"] == config and s[key] is not None]
        return [p[0] for p in pts], [p[1] for p in pts]

    def line_chart(key, title, ylabel, name, errkey=None, ymin0=True):
        fig, ax = plt.subplots(figsize=(7.2, 4.2))
        for config in CONFIGS:
            xs, ys = series(key, config)
            if not xs:
                continue
            if errkey:
                errs = [s[errkey] or 0 for s in summary if s["config"] == config and s[key] is not None]
                ax.fill_between(xs, [y - e for y, e in zip(ys, errs)], [y + e for y, e in zip(ys, errs)],
                                color=COLORS[config], alpha=0.12, lw=0)
            ax.plot(xs, ys, color=COLORS[config], lw=2, marker="o", markersize=6,
                    markeredgecolor="white", markeredgewidth=1.2, label=CONFIGS[config]["label"])
            ax.annotate(f"{config}", (xs[-1], ys[-1]), xytext=(6, 0), textcoords="offset points",
                        va="center", fontsize=9, color=ink)
        if ymin0:
            ax.set_ylim(bottom=0)
        style(ax, title, ylabel)
        ax.legend(frameon=False, fontsize=8, loc="best")
        fig.tight_layout()
        fig.savefig(out / name, dpi=150)
        plt.close(fig)

    line_chart("collision_rate_pct", "Tỉ lệ lần chạy bị va chạm", "% lần chạy", "1_ti_le_va_cham.png")
    line_chart("throughput_per_h", "Thông lượng = tổng hàng / tổng thời gian vận hành", "đơn / giờ",
               "3_thong_luong.png")
    line_chart("ave_task_accom_s", "AveTaskAccomT — đơn xuất hiện → giao xong (TB ± độ lệch chuẩn)", "giây",
               "4_ave_task_accom.png", errkey="ave_task_accom_std")

    # 2. Tổng thời gian vận hành (giờ) — cột ghép, trần = N × hours
    fig, ax = plt.subplots(figsize=(7.2, 4.2))
    width = 0.38
    for offset, config in ((-width / 2 - 0.01, "A"), (width / 2 + 0.01, "B")):
        xs, ys = series("total_operating_h", config)
        ax.bar([x + offset for x in xs], ys, width=width, color=COLORS[config], label=CONFIGS[config]["label"])
    cap = max((s["runs"] for s in summary), default=0) * hours
    ax.axhline(cap, color=muted, lw=1, ls="--")
    ax.annotate(f"tối đa {cap:g} giờ", (levels[-1] + 0.45, cap), va="bottom", ha="right", fontsize=8, color=muted)
    style(ax, "Tổng thời gian vận hành trước khi hỏng (va chạm)", "giờ mô phỏng")
    ax.legend(frameon=False, fontsize=8, loc="lower left")
    fig.tight_layout()
    fig.savefig(out / "2_thoi_gian_van_hanh.png", dpi=150)
    plt.close(fig)

    # 5. Đường "còn sống" của từng cấu hình theo mức nhiễu
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.2), sharey=True)
    for ax, config in zip(axes, CONFIGS):
        base = matplotlib.colormaps["Blues" if config == "A" else "Oranges"]
        for level in levels:
            runs = [r for r in rows if r["config"] == config and r["level"] == level]
            if not runs:
                continue
            times = sorted(r["collision_s"] / 60 for r in runs if r["collided"])
            xs, ys, alive = [0], [100.0], len(runs)
            for t in times:
                xs += [t, t]
                ys += [100.0 * alive / len(runs), 100.0 * (alive - 1) / len(runs)]
                alive -= 1
            xs.append(hours * 60)
            ys.append(100.0 * alive / len(runs))
            ax.plot(xs, ys, lw=1.8, color=base(0.35 + 0.6 * level / max(1, levels[-1])), label=f"mức {level}")
        ax.set_xlim(0, hours * 60)
        ax.set_ylim(-3, 103)
        ax.set_title(f"{CONFIGS[config]['label']}", fontsize=10, color=ink, loc="left")
        ax.set_xlabel("phút mô phỏng", fontsize=9, color=muted)
        ax.grid(color=grid, lw=0.8)
        ax.set_axisbelow(True)
        for side in ("top", "right"):
            ax.spines[side].set_visible(False)
        ax.tick_params(colors=muted, labelsize=8)
        ax.legend(frameon=False, fontsize=7, ncol=2, loc="lower left")
    axes[0].set_ylabel("% lần chạy chưa va chạm", fontsize=9, color=muted)
    fig.suptitle("Đường \"còn sống\": phần trăm lần chạy chưa va chạm theo thời gian", fontsize=11, color=ink, x=0.01,
                 ha="left")
    fig.tight_layout()
    fig.savefig(out / "5_duong_con_song.png", dpi=150)
    plt.close(fig)

    # 6. Nguyên nhân va chạm (cấu hình có va chạm)
    collided = [r for r in rows if r["collided"]]
    if collided:
        fig, ax = plt.subplots(figsize=(7.2, 4.2))
        cats = [("chỉ trễ chuyển động", lambda r: r["collision_any_delayed"] and not r["collision_any_comm_lost"], "#2a78d6"),
                ("chỉ mất kết nối", lambda r: r["collision_any_comm_lost"] and not r["collision_any_delayed"], "#1baf7a"),
                ("cả hai", lambda r: r["collision_any_comm_lost"] and r["collision_any_delayed"], "#eda100"),
                ("không xe nào đang chịu nhiễu", lambda r: not r["collision_any_comm_lost"] and not r["collision_any_delayed"], "#94A3B8")]
        groups = [(c, l) for l in levels for c in CONFIGS if any(r["config"] == c and r["level"] == l for r in collided)]
        bottoms = [0] * len(groups)
        for label, test, color in cats:
            heights = [sum(1 for r in collided if r["config"] == c and r["level"] == l and test(r)) for c, l in groups]
            ax.bar(range(len(groups)), heights, bottom=bottoms, color=color, label=label, width=0.7,
                   edgecolor="white", linewidth=2)
            bottoms = [b + h for b, h in zip(bottoms, heights)]
        ax.set_xticks(range(len(groups)))
        ax.set_xticklabels([f"{c}\nmức {l}" for c, l in groups], fontsize=8)
        ax.set_title("Lúc va chạm, xe trong cặp có đang chịu nhiễu không?", fontsize=11, color=ink, loc="left")
        ax.set_ylabel("số lần va chạm", fontsize=9, color=muted)
        ax.grid(axis="y", color=grid, lw=0.8)
        ax.set_axisbelow(True)
        for side in ("top", "right"):
            ax.spines[side].set_visible(False)
        ax.tick_params(colors=muted, labelsize=8)
        ax.legend(frameon=False, fontsize=8)
        fig.tight_layout()
        fig.savefig(out / "6_nguyen_nhan_va_cham.png", dpi=150)
        plt.close(fig)


def report(out, hours):
    rows = [json.loads(p.read_text(encoding="utf-8")) for p in sorted((out / "runs").glob("*.json"))]
    rows.sort(key=lambda r: (r["level"], r["config"], r["seed"]))
    summary = summarize(rows)
    write_csv(out / "runs.csv", rows)
    write_csv(out / "summary.csv", summary)
    plot(out, rows, summary, hours)
    return rows, summary


def print_summary(summary):
    head = f"{'ô':<8}{'lần':>5}{'va chạm':>9}{'giờ v.hành':>12}{'giờ/va chạm':>13}{'đơn/giờ':>9}{'AccomT s':>10}{'phanh/giờ':>11}"
    print(head)
    print("-" * len(head))
    for s in summary:
        per = f"{s['operating_h_per_collision']:.2f}" if s["operating_h_per_collision"] else "—"
        accom = f"{s['ave_task_accom_s']:.1f}" if s["ave_task_accom_s"] is not None else "—"
        print(f"{s['config'] + ' mức ' + str(s['level']):<8}{s['runs']:>5}{s['collisions']:>9}"
              f"{s['total_operating_h']:>12.2f}{per:>13}{(s['throughput_per_h'] or 0):>9.0f}{accom:>10}"
              f"{(s['brake_decisions_per_h'] or 0):>11.0f}")


# ------------------------------------------------------------------
def main():
    parser = argparse.ArgumentParser(description="TN1 — vai trò của tránh va chạm cục bộ")
    parser.add_argument("--robots", type=int, default=8)
    parser.add_argument("--map", type=int, default=11, help="11 = map chuẩn; N (3k+2) = map sinh")
    parser.add_argument("--runs", type=int, default=10, help="số lần chạy mỗi ô (seed 1..N)")
    parser.add_argument("--hours", type=float, default=1.0, help="thời gian mô phỏng tối đa mỗi lần (giờ)")
    parser.add_argument("--levels", default="0-6", help="mức nhiễu, VD 0-6 hoặc 0,3,6")
    parser.add_argument("--configs", default="A,B")
    parser.add_argument("--workers", type=int, default=max(1, min(12, (os.cpu_count() or 2) - 2)))
    parser.add_argument("--record-every", type=int, default=2, help="ghi frame replay mỗi N tick (1 tick = 50ms)")
    parser.add_argument("--slot-pacing", action="store_true",
                        help="gửi từng hành động theo slot CA* (mặc định: trọn đường đi như mode REAL)")
    parser.add_argument("--out", help="thư mục kết quả (mặc định sim_runs/TN1/<thời điểm>)")
    parser.add_argument("--report-only", action="store_true")
    args = parser.parse_args()

    if "-" in args.levels:
        lo, hi = map(int, args.levels.split("-"))
        levels = list(range(lo, hi + 1))
    else:
        levels = [int(v) for v in args.levels.split(",")]
    configs = [c.strip() for c in args.configs.split(",")]
    stamp = datetime.now(timezone(timedelta(hours=7))).strftime("%Y%m%d_%H%M")
    out = Path(args.out) if args.out else ROOT / "sim_runs" / "TN1" / f"{stamp}_{args.robots}xe_map{args.map}"
    (out / "runs").mkdir(parents=True, exist_ok=True)
    (out / "traces").mkdir(exist_ok=True)

    if not args.report_only:
        (out / "config.json").write_text(json.dumps(vars(args), ensure_ascii=False, indent=1), encoding="utf-8")
        jobs = [dict(config=c, level=l, seed=s, robots=args.robots, map_n=args.map, hours=args.hours,
                     record_every=args.record_every, slot_pacing=args.slot_pacing, out=str(out))
                for l in levels for s in range(1, args.runs + 1) for c in configs]
        done = {p.stem for p in (out / "runs").glob("*.json")}
        todo = [j for j in jobs if _job_name(j["config"], j["level"], j["seed"]) not in done]
        print(f"TN1 → {out}")
        print(f"{len(jobs)} lần chạy ({len(configs)} cấu hình × {len(levels)} mức × {args.runs} lần), "
              f"đã có {len(jobs) - len(todo)}, còn {len(todo)} — {args.workers} tiến trình song song", flush=True)
        started = time.perf_counter()
        finished = 0
        with multiprocessing.get_context("spawn").Pool(args.workers, maxtasksperchild=1) as pool:
            for row in pool.imap_unordered(run_job, todo):
                finished += 1
                elapsed = time.perf_counter() - started
                eta = elapsed / finished * (len(todo) - finished)
                what = (f"VA CHẠM sau {row['collision_s'] / 60:.1f} phút ({row['collision_robots']})"
                        if row["collided"] else f"chạy đủ {row['operating_s'] / 3600:.2f} giờ")
                print(f"[{finished:>3}/{len(todo)}] {row['run']:<12} {what:<38} giao {row['delivered']:>4} "
                      f"| máy {row['wall_s']:>6.1f}s | còn ~{eta / 60:.0f} phút", flush=True)

    rows, summary = report(out, args.hours)
    print()
    print_summary(summary)
    print(f"\nĐã ghi: {out / 'summary.csv'}, {out / 'runs.csv'} và các biểu đồ *.png")


if __name__ == "__main__":
    main()
