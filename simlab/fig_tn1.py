# ============================================================
# SIMLAB | Hình TN1 cho bài báo: (a) đường sống sót, (b) thông lượng
# ============================================================
"""Bộ đôi biểu đồ 1x2 (khổ hai cột IEEE) từ kết quả TN1.

  (a) Đường sống sót Kaplan-Meier: % lần chạy chưa va chạm theo thời gian, cấu hình A
      và B ở các mức nhiễu tiêu biểu. Mỗi lần chạy hoặc va chạm, hoặc chạy đủ thời
      lượng (kiểm duyệt phải tại cuối phiên), nên KM = tỉ lệ chưa va chạm.
  (b) Thông lượng theo mức bất định, TB ± độ lệch chuẩn giữa các lần chạy.
      --throughput effective (mặc định): đơn giao / thời lượng phiên đã định. Va chạm
          dừng hệ nên sau đó sản lượng = 0 -> phản ánh sản lượng thật của cả phiên.
      --throughput operating: cột throughput_per_h = đơn giao / thời gian đã chạy
          trước va chạm (tốc độ giao khi còn chạy, KHÔNG phạt việc dừng sớm).

Chạy (cwd = software_v2):
  python -m simlab.fig_tn1                                    # sim_runs/TN1/tn1_8xe_map11
  python -m simlab.fig_tn1 --run-dir sim_runs/TN1/<thư mục> --levels 1,3,6
Xuất: fig_tn1_survival_throughput.png (300 DPI) và .pdf trong thư mục kết quả."""
import argparse
import csv
import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
BLUE, ORANGE = "#2A78D6", "#EB6834"
A_SHADES = ["#93C5FD", "#3B82F6", "#1D4ED8"]
B_SHADES = ["#F6B08F", "#EB6834", "#B4401A"]
INK, MUTED, GRID = "#1E293B", "#475569", "#E2E8F0"


def load(run_dir):
    with (run_dir / "runs.csv").open(encoding="utf-8-sig") as stream:
        rows = list(csv.DictReader(stream))
    for r in rows:
        r["level"] = int(r["level"])
        r["seed"] = int(r["seed"])
        r["collided"] = r["collided"] == "True"
        r["collision_s"] = float(r["collision_s"]) if r["collision_s"] else None
        r["operating_s"] = float(r["operating_s"])
        r["hours_limit"] = float(r["hours_limit"])
        r["delivered"] = int(r["delivered"])
        r["throughput_per_h"] = float(r["throughput_per_h"])
    return rows


def mean_std(values):
    if not values:
        return None, None
    m = sum(values) / len(values)
    s = math.sqrt(sum((v - m) ** 2 for v in values) / (len(values) - 1)) if len(values) > 1 else 0.0
    return m, s


def km_curve(runs, horizon_min):
    """Kaplan-Meier: biến cố = va chạm; lần chạy đủ giờ bị kiểm duyệt tại cuối phiên."""
    events = sorted(r["collision_s"] / 60 for r in runs if r["collided"])
    at_risk, surv = len(runs), 1.0
    xs, ys = [0.0], [100.0]
    for t in events:
        xs += [t, t]
        ys += [surv * 100, surv * (at_risk - 1) / at_risk * 100]
        surv *= (at_risk - 1) / at_risk
        at_risk -= 1
    xs.append(horizon_min)
    ys.append(surv * 100)
    return xs, ys


def style(ax):
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color("#94A3B8")
    ax.grid(axis="y", color=GRID, linestyle="--", alpha=0.7, lw=0.8)
    ax.set_axisbelow(True)
    ax.tick_params(labelsize=9, colors=INK)


def main():
    parser = argparse.ArgumentParser(description="Hình TN1: đường sống sót + thông lượng")
    parser.add_argument("--run-dir", default="sim_runs/TN1/tn1_8xe_map11")
    parser.add_argument("--levels", default="1,3,6", help="mức nhiễu vẽ ở hình (a)")
    parser.add_argument("--throughput", choices=("effective", "operating"), default="effective")
    parser.add_argument("--name", default="fig_tn1_survival_throughput")
    parser.add_argument("--xlog", action="store_true",
                        help="(a) trục thời gian log (giây) — khi A va chạm ngay trong vài giây đầu")
    args = parser.parse_args()

    run_dir = Path(args.run_dir)
    if not run_dir.is_absolute():
        run_dir = ROOT / run_dir
    rows = load(run_dir)
    horizon = max(r["hours_limit"] for r in rows) * 60
    levels = sorted({r["level"] for r in rows})
    show = [int(v) for v in args.levels.split(",")]

    plt.rcParams.update({"font.family": "sans-serif", "font.sans-serif": ["Arial", "Helvetica", "DejaVu Sans"],
                         "pdf.fonttype": 42, "ps.fonttype": 42})
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.5, 4.2))

    # ---------- (a) Kaplan-Meier ----------
    # B thường trùng nhau ở 100% -> phân biệt bằng kiểu nét (chấm / gạch / liền).
    single = len(show) == 1                  # một mức: màu chính, nét liền
    for config, shades, styles in (("A", [BLUE] if single else A_SHADES, ("-", "-", "-")),
                                   ("B", [ORANGE] if single else B_SHADES, ("-",) if single else (":", "--", "-"))):
        for shade, level, ls in zip(shades, show, styles):
            runs = [r for r in rows if r["config"] == config and r["level"] == level]
            if not runs:
                continue
            xs, ys = km_curve(runs, horizon)
            if args.xlog:
                xs = [max(1.0, x * 60) for x in xs]
            n_col = sum(r["collided"] for r in runs)
            label = f"{config} · mức {level} ({len(runs) - n_col}/{len(runs)} chạy đủ)"
            ax1.plot(xs, ys, color=shade, lw=2.0 if config == "B" else 1.8, ls=ls, label=label,
                     drawstyle="default", solid_joinstyle="miter")
    if args.xlog:
        ax1.set_xscale("log")
        ax1.set_xlim(1, horizon * 60)
        ticks = [t for t in (1, 10, 60, 300, 600, 1800, 3600) if t <= horizon * 60]
        ax1.set_xticks(ticks)
        ax1.set_xticklabels([f"{t} s" if t < 60 else f"{t // 60} phút" for t in ticks])
        ax1.set_xlabel("Thời gian mô phỏng (thang log)", fontsize=10, color=INK)
    else:
        ax1.set_xlim(0, horizon)
        ax1.set_xlabel("Thời gian mô phỏng (phút)", fontsize=10, color=INK)
    ax1.set_ylim(0, 105)
    ax1.set_ylabel("Lần chạy chưa va chạm (%)", fontsize=10, color=INK)
    ax1.set_title("(a) Tỷ lệ sống sót của hệ thống theo thời gian vận hành", fontsize=11,
                  fontweight="bold", color=INK, loc="left")
    style(ax1)
    ax1.legend(frameon=False, fontsize=8.5, loc="center right", ncol=1)

    # ---------- (b) Thông lượng ----------
    def per_run(runs):
        if args.throughput == "effective":
            return [r["delivered"] / r["hours_limit"] for r in runs]
        return [r["throughput_per_h"] for r in runs]

    if len(levels) == 1:
        # Một mức nhiễu: cột A / B (TB ± độ lệch chuẩn) + chấm từng lần chạy.
        level = levels[0]
        for i, (config, color, hatch, label) in enumerate((("A", BLUE, "", "A: PSO + CA*"),
                                                           ("B", ORANGE, "//", "B: + tránh va chạm cục bộ"))):
            vals = per_run([r for r in rows if r["config"] == config and r["level"] == level])
            if not vals:
                continue
            m, s = mean_std(vals)
            ax2.bar(i, m, width=0.55, color=color, alpha=0.85, hatch=hatch, edgecolor="white", lw=0,
                    label=label)
            ax2.errorbar(i, m, yerr=s, color=INK, capsize=6, lw=1.4)
            ax2.scatter([i + (k - (len(vals) - 1) / 2) * 0.07 for k in range(len(vals))], vals,
                        s=22, color="white", edgecolor=INK, lw=1, zorder=3)
            ax2.annotate(f"{m:,.0f}".replace(",", " "), (i, max(m + s, max(vals))), xytext=(0, 8),
                         textcoords="offset points",
                         ha="center", fontsize=9, color=INK, fontweight="bold")
        ax2.set_xticks([0, 1])
        ax2.set_xticklabels(["A: PSO + CA*", "B: + tránh va chạm cục bộ"])
        ax2.set_xlim(-0.6, 1.6)
        ax2.set_xlabel(f"Mức bất định {level} (Table I, Liu et al. 2021)", fontsize=10, color=INK)
    for config, color, marker, label in (() if len(levels) == 1 else
                                         (("A", BLUE, "o", "A: PSO + CA*"),
                                          ("B", ORANGE, "s", "B: PSO + CA* + tránh va chạm cục bộ"))):
        xs, ms, ss = [], [], []
        for level in levels:
            runs = [r for r in rows if r["config"] == config and r["level"] == level]
            if not runs:
                continue
            vals = per_run(runs)
            m, s = mean_std(vals)
            xs.append(level)
            ms.append(m)
            ss.append(s)
        ax2.fill_between(xs, [max(0.0, m - s) for m, s in zip(ms, ss)], [m + s for m, s in zip(ms, ss)],
                         color=color, alpha=0.13, lw=0)
        ax2.plot(xs, ms, color=color, lw=2, marker=marker, markersize=6.5, markeredgecolor="white",
                 markeredgewidth=1.2, label=label)
    if len(levels) > 1:
        ax2.set_xticks(levels)
        ax2.set_xticklabels([f"Mức {lv}" for lv in levels])
        ax2.set_xlabel("Mức bất định (Table I, Liu et al. 2021)", fontsize=10, color=INK)
    ax2.set_ylim(bottom=0)
    ylabel = ("Thông lượng hiệu dụng (đơn / giờ của phiên)" if args.throughput == "effective"
              else "Thông lượng khi còn vận hành (đơn / giờ)")
    ax2.set_ylabel(ylabel, fontsize=10, color=INK)
    ax2.set_title("(b) Thông lượng giao hàng thực tế theo mức bất định", fontsize=11,
                  fontweight="bold", color=INK, loc="left")
    style(ax2)
    ax2.legend(frameon=False, fontsize=8.5, loc="best")

    fig.tight_layout(w_pad=3)
    for ext in ("png", "pdf"):
        path = run_dir / f"{args.name}.{ext}"
        fig.savefig(path, dpi=300, bbox_inches="tight")
        print("Đã ghi", path)


if __name__ == "__main__":
    main()
