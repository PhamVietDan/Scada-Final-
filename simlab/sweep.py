# ============================================================
# SIMLAB | Chạy so sánh theo lô: số xe × chiến lược phân lệnh × kịch bản × seed
# ============================================================
"""Đánh giá ảnh hưởng của SỐ LƯỢNG XE và CHIẾN LƯỢC PHÂN LỆNH tới năng suất logistics
(yêu cầu đề tài), chạy không giao diện, song song nhiều tiến trình.

Ví dụ (cwd = software_v2):
  python -m simlab.sweep                                   # lưới mặc định
  python -m simlab.sweep --robots 2,4,6,8 --seeds 1,2 --minutes 3 --jobs 6
  python -m simlab.sweep --scenarios normal,outage --noise-level 3
  python -m simlab.sweep --report-only sim_runs/sweep/20261218_101500   # vẽ lại báo cáo

Kết quả trong sim_runs/sweep/<thời điểm>/:
  raw.csv          mỗi phiên một dòng (Excel đọc được, UTF-8 BOM)
  kpi_summary.csv  trung bình ± độ lệch chuẩn theo (kịch bản, chiến lược, số xe)
  report.html      biểu đồ + bảng KPI, mở bằng trình duyệt
  record/, DATA/   dữ liệu chi tiết từng phiên (cùng cấu trúc simlab)

Kịch bản:
  normal  vận hành bình thường
  outage  mất liên lạc 1 xe từ giây 10 đến giây 30 (simlab demo_outage)
Hai kịch bản 'tăng lượng lệnh' và 'chặn tuyến' chạy trên HMI chính (tab SCADA), vì
sổ đơn của simlab luôn giữ mỗi trạm nhận đúng 1 đơn chờ (tải bão hoà)."""
import argparse
import csv
import html
import json
import math
import statistics
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor, as_completed
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from simlab.cli import build_spec                     # noqa: E402
from simlab.params import SimParams                   # noqa: E402
from simlab.storage import create_session             # noqa: E402

STRATEGIES = {
    "ca_pso": "PSO cải tiến",
    "ca_pso_distance": "PSO theo khoảng cách",
    "ca_hungarian": "Hungarian",
    "a_pso": "A* + PSO (không CA*)",
}
SCENARIOS = {"normal": "Bình thường", "outage": "Mất 1 xe (giây 10–30)"}

RAW_FIELDS = ["scenario", "algorithm", "strategy", "robots", "seed", "noise_level", "duration_s", "sim_s",
              "status", "delivered", "throughput_per_h", "throughput_per_robot_h", "completion_pct",
              "ave_task_wait_s", "ave_task_accom_s", "dispatch_wait_s", "execution_s",
              "collided", "time_to_collision_s", "total_distance_m", "brake_decisions",
              "deadlock_breaks", "last_delivery_s", "gridlock", "compute_ms_per_tick", "wall_s", "session"]
TEXT_FIELDS = {"scenario", "algorithm", "strategy", "status", "session"}   # float("1_18_12") hợp lệ!
GRIDLOCK_SILENCE_S = 60.0   # không giao được đơn nào trong 60 s cuối phiên -> kẹt cứng

# KPI tổng hợp: (khóa, tên hiển thị, đơn vị, càng lớn càng tốt?)
KPIS = [
    ("throughput_per_h", "Thông lượng", "đơn/giờ", True),
    ("throughput_per_robot_h", "Năng suất mỗi xe", "đơn/giờ/xe", True),
    ("ave_task_wait_s", "Thời gian chờ TB (đơn xuất hiện → lấy hàng)", "s", False),
    ("ave_task_accom_s", "Thời gian hoàn thành TB (đơn xuất hiện → giao xong)", "s", False),
    ("completion_pct", "Tỷ lệ hoàn thành trên đơn đã phát", "%", True),
]


# ------------------------------------------------------------------
# Chạy
# ------------------------------------------------------------------
def run_one(out_dir, job):
    scenario, algorithm, robots, seed, noise, minutes = job
    params = SimParams.with_noise_level(noise, SimParams())
    spec, map_data = build_spec("standard", robots, algorithm, minutes, seed, params,
                                log_level="off", record_every=20)
    spec["demo_outage"] = scenario == "outage"
    directory, _ = create_session(spec, map_data, root=out_dir)
    process = subprocess.run([sys.executable, "-m", "simlab.worker", str(directory)], cwd=str(ROOT),
                             stdin=subprocess.DEVNULL, capture_output=True, text=True, encoding="utf-8")
    final = None
    for line in process.stdout.splitlines():
        try:
            message = json.loads(line)
        except ValueError:
            continue
        if message.get("phase") in ("finished", "error"):
            final = message
    row = dict(scenario=scenario, algorithm=algorithm, strategy=STRATEGIES.get(algorithm, algorithm),
               robots=robots, seed=seed, noise_level=noise, duration_s=minutes * 60, session=directory.name)
    if not final or final.get("phase") != "finished":
        row["status"] = "error: " + (final or {}).get("message", process.stderr[-300:] or "không rõ")
        return row
    r = final["result"]
    row.update({k: r.get(k) for k in RAW_FIELDS if k in r and k not in row})
    row["status"] = "collision" if r.get("collided") else "ok"
    if r.get("throughput_per_h") is not None and robots:
        row["throughput_per_robot_h"] = r["throughput_per_h"] / robots
    return enrich(out_dir, row)


def enrich(out_dir, row):
    """Thời điểm giao đơn cuối cùng (từ trips.csv) và cờ kẹt cứng của phiên."""
    if row.get("last_delivery_s") in (None, ""):
        trips = Path(out_dir) / "DATA" / str(row["session"]) / "trips.csv"
        finished = []
        if trips.exists():
            with trips.open(encoding="utf-8-sig", newline="") as stream:
                for trip in csv.DictReader(stream):
                    try:
                        finished.append(float(trip["finished_s"]))
                    except (TypeError, ValueError, KeyError):
                        pass
        row["last_delivery_s"] = max(finished, default=0.0)
    sim_s = float(row.get("sim_s") or 0)
    row["gridlock"] = int(row["status"] == "ok" and sim_s - float(row["last_delivery_s"]) >= GRIDLOCK_SILENCE_S)
    return row


def run_sweep(args, out_dir):
    jobs = [(sc, alg, n, seed, args.noise_level, args.minutes)
            for sc in args.scenarios for alg in args.algorithms for n in args.robots for seed in args.seeds]
    print(f"{len(jobs)} phiên · {args.jobs} tiến trình song song · lưu tại {out_dir}")
    raw_path = out_dir / "raw.csv"
    rows, started = [], time.time()
    with raw_path.open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.DictWriter(stream, RAW_FIELDS, extrasaction="ignore")
        writer.writeheader()
        with ThreadPoolExecutor(max_workers=args.jobs) as pool:
            futures = {pool.submit(run_one, out_dir, job): job for job in jobs}
            for index, future in enumerate(as_completed(futures), 1):
                row = future.result()
                rows.append(row)
                writer.writerow(row)
                stream.flush()
                print(f"  [{index:3d}/{len(jobs)}] {row['scenario']:<7} {row['strategy']:<22} "
                      f"{row['robots']:>3} xe seed {row['seed']:<3} -> {row['status']:<10} "
                      f"{row.get('throughput_per_h') or 0:7.0f} đơn/h  ({time.time() - started:.0f}s)",
                      flush=True)
    return rows


# ------------------------------------------------------------------
# Tổng hợp
# ------------------------------------------------------------------
def load_raw(path):
    out_dir = Path(path).parent
    with Path(path).open(encoding="utf-8-sig", newline="") as stream:
        rows = list(csv.DictReader(stream))
    for row in rows:
        for key in RAW_FIELDS:
            value = row.get(key)
            if key in TEXT_FIELDS:
                continue
            if value in (None, "", "None"):
                row[key] = None
                continue
            try:
                row[key] = int(value) if key in ("robots", "seed", "noise_level") else float(value)
            except ValueError:
                pass
        enrich(out_dir, row)
    return rows


def summarize(rows):
    groups = {}
    for row in rows:
        groups.setdefault((row["scenario"], row["algorithm"], int(row["robots"])), []).append(row)
    out = []
    for (scenario, algorithm, robots), items in sorted(groups.items(), key=lambda kv: (
            list(SCENARIOS).index(kv[0][0]) if kv[0][0] in SCENARIOS else 9,
            list(STRATEGIES).index(kv[0][1]) if kv[0][1] in STRATEGIES else 9, kv[0][2])):
        ok = [r for r in items if r["status"] == "ok"]
        entry = dict(scenario=scenario, scenario_label=SCENARIOS.get(scenario, scenario), algorithm=algorithm,
                     strategy=STRATEGIES.get(algorithm, algorithm), robots=robots, runs=len(items),
                     ok_runs=len(ok), collisions=sum(r["status"] == "collision" for r in items),
                     errors=sum(str(r["status"]).startswith("error") for r in items),
                     gridlocks=sum(int(r.get("gridlock") or 0) for r in items))
        entry["gridlock_pct"] = 100.0 * entry["gridlocks"] / len(items)
        entry["gridlock_pct_sd"] = 0.0
        for key, *_ in KPIS:
            values = [float(r[key]) for r in ok if isinstance(r.get(key), (int, float))]
            entry[key] = statistics.fmean(values) if values else None
            entry[key + "_sd"] = statistics.stdev(values) if len(values) > 1 else 0.0 if values else None
        out.append(entry)
    return out


def write_summary(summary, path):
    fields = ["scenario_label", "strategy", "robots", "runs", "ok_runs", "collisions", "errors",
              "gridlocks", "gridlock_pct"]
    for key, *_ in KPIS:
        fields += [key, key + "_sd"]
    with Path(path).open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.DictWriter(stream, fields, extrasaction="ignore")
        writer.writeheader()
        for row in summary:
            writer.writerow({k: (round(v, 2) if isinstance(v, float) else v) for k, v in row.items()})


# ------------------------------------------------------------------
# Báo cáo HTML (SVG tự vẽ — không cần matplotlib)
# ------------------------------------------------------------------
def nice_axis(value, ticks=4):
    """-> (đỉnh trục, bước chia) với bước tròn 1/2/5×10^k."""
    if not value or value <= 0:
        return 1.0, 0.25
    raw = value / ticks
    exponent = 10 ** math.floor(math.log10(raw))
    step = next(m * exponent for m in (1, 2, 5, 10) if raw <= m * exponent)
    return math.ceil(value / step) * step, step


def line_chart(summary, scenario, key, unit, algorithms):
    """Đường theo số xe, một đường mỗi chiến lược, thanh sai số ±1 SD."""
    W, H, L, R, T, B = 560, 310, 56, 150, 30, 44
    data = {a: [(e["robots"], e[key], e[key + "_sd"]) for e in summary
                if e["scenario"] == scenario and e["algorithm"] == a and e[key] is not None] for a in algorithms}
    xs = sorted({x for series in data.values() for x, _, _ in series})
    if not xs:
        return "<p class='muted'>Không có dữ liệu.</p>"
    peak = max(y + (sd or 0) for series in data.values() for _, y, sd in series)
    if unit == "%":
        peak = min(peak, 100.0)                     # tỷ lệ không vượt 100%
    top, step = nice_axis(peak)
    x0, x1 = min(xs), max(xs)

    def px(x):
        return L + (W - L - R) * ((x - x0) / (x1 - x0) if x1 > x0 else 0.5)

    def py(y):
        return T + (H - T - B) * (1 - y / top)

    parts = [f"<svg viewBox='0 0 {W} {H}' role='img' class='chart'>"]
    for i in range(int(round(top / step)) + 1):
        value = step * i
        y = py(value)
        parts.append(f"<line x1='{L}' x2='{W - R}' y1='{y:.1f}' y2='{y:.1f}' class='grid'/>"
                     f"<text x='{L - 8}' y='{y + 4:.1f}' class='tick' text-anchor='end'>{value:g}</text>")
    for x in xs:
        parts.append(f"<text x='{px(x):.1f}' y='{H - B + 18}' class='tick' text-anchor='middle'>{x}</text>")
    parts.append(f"<text x='{(L + W - R) / 2:.1f}' y='{H - 6}' class='axis' text-anchor='middle'>Số xe</text>"
                 f"<text x='4' y='12' class='axis'>{html.escape(unit)}</text>")
    label_y = []
    for slot, algorithm in enumerate(algorithms, 1):
        series = data[algorithm]
        if not series:
            continue
        name = html.escape(STRATEGIES.get(algorithm, algorithm))
        points = " ".join(f"{px(x):.1f},{py(y):.1f}" for x, y, _ in series)
        parts.append(f"<polyline points='{points}' class='line' style='stroke:var(--series-{slot})'/>")
        for x, y, sd in series:
            if sd:
                parts.append(f"<line x1='{px(x):.1f}' x2='{px(x):.1f}' y1='{py(min(top, y + sd)):.1f}' "
                             f"y2='{py(max(0, y - sd)):.1f}' class='err' style='stroke:var(--series-{slot})'/>")
            tip = html.escape(f"{STRATEGIES.get(algorithm, algorithm)} · {x} xe: {y:.1f} ± {sd or 0:.1f} {unit}")
            parts.append(f"<circle cx='{px(x):.1f}' cy='{py(y):.1f}' r='4.5' class='dot' "
                         f"style='fill:var(--series-{slot})' data-tip='{tip}'/>"
                         f"<circle cx='{px(x):.1f}' cy='{py(y):.1f}' r='12' class='hit' data-tip='{tip}'/>")
        # nhãn trực tiếp ở cuối đường, đẩy xa nhau tối thiểu 14px
        end_y = py(series[-1][1])
        for used in sorted(label_y):
            if abs(end_y - used) < 14:
                end_y = used + 14
        label_y.append(end_y)
        parts.append(f"<text x='{W - R + 8}' y='{end_y + 4:.1f}' class='label'>"
                     f"<tspan style='fill:var(--series-{slot})'>●</tspan> {name}</text>")
    parts.append("</svg>")
    return "".join(parts)


def outage_chart(summary, algorithms):
    """Bảng % thay đổi thông lượng khi mất 1 xe so với bình thường."""
    base = {(e["algorithm"], e["robots"]): e["throughput_per_h"] for e in summary if e["scenario"] == "normal"}
    rows = []
    for e in summary:
        if e["scenario"] != "outage" or e["throughput_per_h"] is None:
            continue
        b = base.get((e["algorithm"], e["robots"]))
        if b:
            rows.append((e["strategy"], e["robots"], b, e["throughput_per_h"], 100 * (e["throughput_per_h"] - b) / b))
    if not rows:
        return ""
    body = "".join(f"<tr><td>{html.escape(s)}</td><td>{n}</td><td>{b:.0f}</td><td>{o:.0f}</td>"
                   f"<td class='{'neg' if d < 0 else ''}'>{d:+.1f}%</td></tr>" for s, n, b, o, d in rows)
    return ("<h2>Khả năng điều phối khi mất một xe</h2><p class='muted'>Thông lượng (đơn/giờ) của kịch bản "
            "mất liên lạc 1 xe trong 20 s so với vận hành bình thường, cùng seed và cùng dòng đơn.</p>"
            "<table><thead><tr><th>Chiến lược</th><th>Số xe</th><th>Bình thường</th><th>Mất 1 xe</th>"
            f"<th>Thay đổi</th></tr></thead><tbody>{body}</tbody></table>")


def findings(summary, algorithms):
    notes = []
    normal = [e for e in summary if e["scenario"] == "normal" and e["throughput_per_h"] is not None]
    for algorithm in algorithms:
        series = sorted((e["robots"], e["throughput_per_h"]) for e in normal if e["algorithm"] == algorithm)
        if len(series) < 2:
            continue
        best = max(series, key=lambda p: p[1])
        knee = None
        for (n0, t0), (n1, t1) in zip(series, series[1:]):
            gain = (t1 - t0) / t0 * 100 if t0 else 0
            per_vehicle = (gain / 100) / ((n1 - n0) / n0) if n0 else 0
            if per_vehicle < 0.5 and knee is None:      # thêm xe chỉ còn < 50% hiệu quả biên
                knee = (n0, n1, gain)
        text = (f"<b>{html.escape(STRATEGIES.get(algorithm, algorithm))}</b>: thông lượng cao nhất "
                f"{best[1]:.0f} đơn/giờ với {best[0]} xe")
        if knee:
            text += (f"; từ {knee[0]} → {knee[1]} xe thông lượng {'chỉ tăng' if knee[2] >= 0 else 'giảm'} "
                     f"{abs(knee[2]):.1f}% "
                     f"(hiệu quả biên mỗi xe thêm vào &lt; 50%) — điểm bão hoà của bản đồ")
        notes.append(text + ".")
    by_robots = {}
    for e in normal:
        by_robots.setdefault(e["robots"], []).append(e)
    wins = {}
    for items in by_robots.values():
        top = max(items, key=lambda e: e["throughput_per_h"])
        wins[top["strategy"]] = wins.get(top["strategy"], 0) + 1
    locked = {}
    for e in normal:
        if e["gridlocks"]:
            locked.setdefault(e["robots"], []).append(e)
    if locked:
        first = min(locked)

        def share(n):
            group = by_robots[n]
            return f"{sum(e['gridlocks'] for e in group)}/{sum(e['runs'] for e in group)}"
        notes.append(f"Kẹt cứng bắt đầu xuất hiện từ <b>{first} xe</b> "
                     f"({share(first)} phiên, mọi chiến lược); ở {max(locked)} xe là {share(max(locked))} phiên. Độ lệch chuẩn lớn ở mật độ cao chủ yếu "
                     "do phiên kẹt cứng (thông lượng gần 0) lẫn với phiên chạy bình thường.")
    if wins:
        notes.append("Chiến lược cho thông lượng cao nhất theo từng mức số xe: " +
                     ", ".join(f"{html.escape(k)} ({v}/{len(by_robots)} mức)" for k, v in
                               sorted(wins.items(), key=lambda kv: -kv[1])) + ".")
    return "".join(f"<li>{n}</li>" for n in notes)


def write_report(rows, summary, path, meta):
    algorithms = [a for a in STRATEGIES if any(e["algorithm"] == a for e in summary)]
    scenarios = [s for s in SCENARIOS if any(e["scenario"] == s for e in summary)]
    total = len(rows)
    ok = sum(r["status"] == "ok" for r in rows)
    collided = sum(r["status"] == "collision" for r in rows)
    errors = total - ok - collided
    charts = []
    for scenario in scenarios:
        charts.append(f"<h2>Kịch bản: {html.escape(SCENARIOS[scenario])}</h2><div class='grid2'>")
        for key, name, unit, better_high in KPIS:
            hint = "cao hơn là tốt" if better_high else "thấp hơn là tốt"
            charts.append(f"<figure><figcaption>{html.escape(name)} theo số xe "
                          f"<span class='muted'>({hint}; trung bình ± 1 SD)</span></figcaption>"
                          f"{line_chart(summary, scenario, key, unit, algorithms)}</figure>")
        charts.append("<figure><figcaption>Tỷ lệ phiên kẹt cứng theo số xe <span class='muted'>(thấp hơn "
                      f"là tốt; không giao được đơn nào trong {GRIDLOCK_SILENCE_S:g} s cuối)</span></figcaption>"
                      f"{line_chart(summary, scenario, 'gridlock_pct', '%', algorithms)}</figure>")
        charts.append("</div>")
    head = ("<tr><th>Kịch bản</th><th>Chiến lược</th><th>Số xe</th><th>Phiên OK</th><th>Kẹt cứng</th>" +
            "".join(f"<th>{html.escape(n)} ({html.escape(u)})</th>" for _, n, u, _ in KPIS) + "</tr>")

    def cell(e, key):
        return "—" if e[key] is None else f"{e[key]:.1f} ± {e[key + '_sd']:.1f}"
    body = "".join(
        f"<tr><td>{html.escape(e['scenario_label'])}</td><td>{html.escape(e['strategy'])}</td><td>{e['robots']}</td>"
        f"<td>{e['ok_runs']}/{e['runs']}{' ⚠' if e['collisions'] or e['errors'] else ''}</td>"
        f"<td>{e['gridlocks']}/{e['runs']}</td>" +
        "".join(f"<td>{cell(e, k)}</td>" for k, *_ in KPIS) + "</tr>" for e in summary)
    page = f"""<!DOCTYPE html>
<html lang="vi"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Bảng KPI logistics — số xe × chiến lược phân lệnh</title>
<style>
.viz-root{{color-scheme:light;--surface-1:#fff;--surface-2:#f5f5f4;--text-primary:#191919;--text-secondary:#666;
 --grid:#e5e5e5;--series-1:#257de0;--series-2:#f47230;--series-3:#00b894;--series-4:#f2a600;--neg:#c62828}}
@media (prefers-color-scheme:dark){{.viz-root{{color-scheme:dark;--surface-1:#191919;--surface-2:#232323;
 --text-primary:#efefef;--text-secondary:#9c9c9c;--grid:#333;--series-1:#338ced;--series-2:#e76624;
 --series-3:#00a888;--series-4:#d28e05;--neg:#ef7a7a}}}}
body{{margin:0}}
.viz-root{{background:var(--surface-1);color:var(--text-primary);font:14px/1.5 system-ui,"Segoe UI",sans-serif;
 padding:24px;max-width:1240px;margin:auto}}
h1{{font-size:22px;margin:0 0 4px}} h2{{font-size:17px;margin:28px 0 8px}}
.muted{{color:var(--text-secondary)}} .grid2{{display:grid;grid-template-columns:repeat(auto-fit,minmax(520px,1fr));gap:16px}}
figure{{margin:0;background:var(--surface-2);border-radius:8px;padding:12px}} figcaption{{font-weight:600;margin-bottom:6px}}
.chart{{width:100%;height:auto}} .grid{{stroke:var(--grid);stroke-width:1}}
.tick,.axis,.label{{fill:var(--text-secondary);font-size:11px}} .label{{fill:var(--text-primary)}}
.line{{fill:none;stroke-width:2}} .err{{stroke-width:1.5;opacity:.55}}
.dot{{stroke:var(--surface-2);stroke-width:2}} .hit{{fill:transparent;cursor:pointer}}
table{{border-collapse:collapse;width:100%;font-size:13px}} th,td{{padding:6px 8px;border-bottom:1px solid var(--grid);text-align:right}}
th:nth-child(-n+2),td:nth-child(-n+2){{text-align:left}} th{{color:var(--text-secondary);font-weight:600}}
td.neg{{color:var(--neg)}} .kpis{{display:flex;gap:24px;flex-wrap:wrap;margin:12px 0}}
.kpis div{{background:var(--surface-2);border-radius:8px;padding:10px 16px}} .kpis b{{font-size:20px;display:block}}
#tip{{position:fixed;pointer-events:none;background:var(--text-primary);color:var(--surface-1);padding:4px 8px;
 border-radius:4px;font-size:12px;display:none;z-index:9}}
</style></head><body><div class="viz-root">
<h1>Ảnh hưởng của số lượng xe và chiến lược phân lệnh tới năng suất logistics</h1>
<p class="muted">Mô phỏng SIMLAB · bản đồ chuẩn 11×11 · {meta['minutes']:g} phút mỗi phiên · mức nhiễu {meta['noise_level']}
 · seed {html.escape(', '.join(map(str, meta['seeds'])))} · tạo lúc {html.escape(meta['created'])}</p>
<div class="kpis"><div><b>{total}</b>phiên</div><div><b>{ok}</b>hoàn tất</div>
<div><b>{collided}</b>dừng do va chạm</div><div><b>{errors}</b>lỗi</div></div>
<h2>Nhận xét tự động</h2><ul>{findings(summary, algorithms)}</ul>
{''.join(charts)}
{outage_chart(summary, algorithms)}
<h2>Bảng KPI logistics (trung bình ± độ lệch chuẩn)</h2>
<p class="muted">Phiên va chạm hoặc lỗi không được tính vào trung bình (đánh dấu ⚠). Phiên kẹt cứng VẪN được tính
 (đó là hiệu năng thật của hệ). Dữ liệu gốc: raw.csv, kpi_summary.csv.</p>
<table><thead>{head}</thead><tbody>{body}</tbody></table>
<div id="tip"></div></div>
<script>
const tip=document.getElementById('tip');
document.querySelectorAll('[data-tip]').forEach(el=>{{
 el.addEventListener('mousemove',e=>{{tip.textContent=el.dataset.tip;tip.style.display='block';
  tip.style.left=(e.clientX+12)+'px';tip.style.top=(e.clientY+12)+'px';}});
 el.addEventListener('mouseleave',()=>tip.style.display='none');}});
</script></body></html>"""
    Path(path).write_text(page, encoding="utf-8")


def build_outputs(out_dir, rows, meta):
    summary = summarize(rows)
    write_summary(summary, out_dir / "kpi_summary.csv")
    write_report(rows, summary, out_dir / "report.html", meta)
    (out_dir / "sweep.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")


def csv_list(cast):
    return lambda text: [cast(x.strip()) for x in text.split(",") if x.strip()]


def main():
    parser = argparse.ArgumentParser(description="SIMLAB — chạy so sánh theo lô")
    parser.add_argument("--robots", type=csv_list(int), default=[2, 4, 6, 8, 10, 12])
    parser.add_argument("--algorithms", type=csv_list(str), default=["ca_pso", "ca_pso_distance", "ca_hungarian"],
                        help="khóa trong simlab.algorithms: " + ", ".join(STRATEGIES))
    parser.add_argument("--scenarios", type=csv_list(str), default=["normal", "outage"])
    parser.add_argument("--seeds", type=csv_list(int), default=[1, 2, 3])
    parser.add_argument("--minutes", type=float, default=5.0)
    parser.add_argument("--noise-level", type=int, default=0, choices=range(7))
    parser.add_argument("--jobs", type=int, default=4)
    parser.add_argument("--out", help="thư mục kết quả (mặc định sim_runs/sweep/<thời điểm>)")
    parser.add_argument("--report-only", metavar="DIR", help="chỉ dựng lại báo cáo từ DIR/raw.csv")
    args = parser.parse_args()

    if args.report_only:
        out_dir = Path(args.report_only)
        meta_path = out_dir / "sweep.json"
        meta = json.loads(meta_path.read_text(encoding="utf-8")) if meta_path.exists() else dict(
            minutes=args.minutes, noise_level=args.noise_level, seeds=args.seeds, created="—")
        build_outputs(out_dir, load_raw(out_dir / "raw.csv"), meta)
        print(f"Đã dựng lại {out_dir / 'report.html'}")
        return 0

    for name in args.scenarios:
        if name not in SCENARIOS:
            parser.error(f"kịch bản không hợp lệ: {name} (chọn trong {', '.join(SCENARIOS)})")
    for name in args.algorithms:
        if name not in STRATEGIES:
            parser.error(f"chiến lược không hợp lệ: {name} (chọn trong {', '.join(STRATEGIES)})")
    created = datetime.now()
    out_dir = Path(args.out) if args.out else ROOT / "sim_runs" / "sweep" / created.strftime("%Y%m%d_%H%M%S")
    out_dir.mkdir(parents=True, exist_ok=True)
    meta = dict(created=created.isoformat(timespec="seconds"), robots=args.robots, algorithms=args.algorithms,
                scenarios=args.scenarios, seeds=args.seeds, minutes=args.minutes, noise_level=args.noise_level)
    rows = run_sweep(args, out_dir)
    build_outputs(out_dir, load_raw(out_dir / "raw.csv"), meta)
    print(f"\nXong. Báo cáo: {out_dir / 'report.html'}")
    print(f"       Bảng KPI: {out_dir / 'kpi_summary.csv'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
