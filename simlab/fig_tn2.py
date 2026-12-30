# ============================================================
# SIMLAB | Hình + bảng TN2: hệ của nhóm (B của TN1) so với Liu et al. 2021 (L)
# ============================================================
"""TN2 dùng lại 5 phiên cấu hình B của TN1 (PSO + CA* + tránh va chạm cục bộ) và 5 phiên
hệ đối chuẩn Liu et al. 2021 (cấu hình L) chạy trên CÙNG nền tảng, cùng thông số mô phỏng,
cùng seed 1..5 (cùng dòng đơn, cùng nhiễu): mức bất định 6, map 89x89, 120 xe, 0,5 giờ.

  (a) Thông lượng hiệu dụng (đơn / giờ của phiên) — TB ± độ lệch chuẩn + từng seed
  (b) AveTaskWaitT và AveTaskAccomT (Table II của Liu et al.) — TB ± độ lệch chuẩn
  (c) Thời gian tính toán của thuật toán mỗi tick logic (ms)

Chạy (cwd = software_v2):
  python -m simlab.fig_tn2
  python -m simlab.fig_tn2 --tn1 sim_runs/TN1/<thư mục> --tn2 sim_runs/TN2/<thư mục>
Xuất vào thư mục TN2: fig_tn2_ours_vs_liu.png (300 DPI) + .pdf, tn2_so_sanh.csv."""
import argparse
import csv
import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
SYSTEMS = (("B", "Hệ của\nnhóm", "#EB6834", "//"),
           ("L", "Liu\n(gốc)", "#1BAF7A", ""),
           ("LP", "Liu +\ncảm biến\n+ quay", "#8E5AD6", ".."),
           ("LPC", "Liu + cảm biến\n+ quay + luật\ngiao lộ", "#5B2FA8", "xx"))
INK, GRID = "#1E293B", "#E2E8F0"


def _number(value):
    try:
        return float(value)
    except (TypeError, ValueError):
        return None


def load(run_dir, config):
    with (run_dir / "runs.csv").open(encoding="utf-8-sig") as stream:
        rows = [r for r in csv.DictReader(stream) if r["config"] == config]
    for r in rows:
        r["seed"] = int(r["seed"])
        r["collided"] = r["collided"] == "True"
        for key in ("hours_limit", "delivered", "ave_task_wait_s", "ave_task_accom_s",
                    "compute_ms_per_tick", "operating_s", "wall_s"):
            r[key] = _number(r.get(key))
    return sorted(rows, key=lambda r: r["seed"])


def mean_std(values):
    values = [v for v in values if v is not None]
    if not values:
        return None, None
    m = sum(values) / len(values)
    s = math.sqrt(sum((v - m) ** 2 for v in values) / (len(values) - 1)) if len(values) > 1 else 0.0
    return m, s


def style(ax):
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color("#94A3B8")
    ax.grid(axis="y", color=GRID, linestyle="--", alpha=0.7, lw=0.8)
    ax.set_axisbelow(True)
    ax.tick_params(labelsize=8.5, colors=INK)


def bars(ax, x, values, color, hatch, label=None, width=0.55):
    m, s = mean_std(values)
    if m is None:
        return None
    ax.bar(x, m, width=width, color=color, alpha=0.85, hatch=hatch, edgecolor="white", lw=0, label=label)
    ax.errorbar(x, m, yerr=s, color=INK, capsize=5, lw=1.3)
    ax.scatter([x + (k - (len(values) - 1) / 2) * width * 0.13 for k in range(len(values))], values,
               s=18, color="white", edgecolor=INK, lw=0.9, zorder=3)
    return m, s


def main():
    parser = argparse.ArgumentParser(description="Hình TN2: hệ của nhóm so với Liu et al. 2021")
    parser.add_argument("--tn1", default="sim_runs/TN1/TN1_muc6_89x89_120xe_10phien")
    parser.add_argument("--tn2", default="sim_runs/TN2/tn2_liu_120xe_map89_L6")
    parser.add_argument("--tn2plus", default="sim_runs/TN2/tn2_liuplus_120xe_map89_L6")
    parser.add_argument("--tn2cap", default="sim_runs/TN2/tn2_cap_120xe_map89_L6")
    parser.add_argument("--name", default="fig_tn2_ours_vs_liu")
    args = parser.parse_args()
    tn1, tn2, plus, cap = (Path(p) if Path(p).is_absolute() else ROOT / p
                           for p in (args.tn1, args.tn2, args.tn2plus, args.tn2cap))
    data = {"B": load(tn1, "B"), "L": load(tn2, "L"), "LP": load(plus, "LP") if plus.exists() else [],
            "LPC": load(cap, "LPC") if cap.exists() else []}

    plt.rcParams.update({"font.family": "sans-serif", "font.sans-serif": ["Arial", "Helvetica", "DejaVu Sans"],
                         "pdf.fonttype": 42, "ps.fonttype": 42})
    fig, (ax1, ax2, ax3) = plt.subplots(1, 3, figsize=(14, 4.3), gridspec_kw={"width_ratios": [1.2, 1.35, 1.2]})

    # (a) thông lượng hiệu dụng = đơn giao / thời lượng phiên đã định
    for i, (config, label, color, hatch) in enumerate(SYSTEMS):
        rows = data[config]
        values = [r["delivered"] / r["hours_limit"] for r in rows]
        result = bars(ax1, i, values, color, hatch)
        if result:
            m, s = result
            ax1.annotate(f"{m:,.0f}".replace(",", " "), (i, max(m + s, max(values))), xytext=(0, 6),
                         textcoords="offset points", ha="center", fontsize=9, color=INK, fontweight="bold")
    ax1.set_xticks(range(len(SYSTEMS)))
    ax1.set_xticklabels([s[1] for s in SYSTEMS], fontsize=8)
    ax1.set_xlim(-0.6, len(SYSTEMS) - 0.4)
    ax1.set_ylim(bottom=0)
    ax1.set_ylabel("Thông lượng hiệu dụng (đơn / giờ)", fontsize=9.5, color=INK)
    ax1.set_title("(a) Thông lượng giao hàng", fontsize=10.5, fontweight="bold", color=INK, loc="left")
    style(ax1)

    # (b) AveTaskWaitT / AveTaskAccomT
    width = 0.2
    for i, (config, label, color, hatch) in enumerate(SYSTEMS):
        rows = data[config]
        offset = (i - (len(SYSTEMS) - 1) / 2) * (width + 0.03)
        for j, key in enumerate(("ave_task_wait_s", "ave_task_accom_s")):
            bars(ax2, j + offset, [r[key] for r in rows], color, hatch, label=label.replace("\n", " ") if j == 0 else None,
                 width=width)
    ax2.set_xticks([0, 1])
    ax2.set_xticklabels(["AveTaskWaitT\n(đơn xuất hiện → lấy hàng)", "AveTaskAccomT\n(đơn xuất hiện → giao xong)"],
                        fontsize=8)
    ax2.set_ylim(bottom=0)
    ax2.set_ylabel("giây", fontsize=9.5, color=INK)
    ax2.set_title("(b) Thời gian thực hiện đơn (Table II, Liu et al.)", fontsize=10.5, fontweight="bold",
                  color=INK, loc="left")
    ax2.legend(frameon=False, fontsize=8, loc="upper left")
    style(ax2)

    # (c) thời gian tính toán của thuật toán
    for i, (config, label, color, hatch) in enumerate(SYSTEMS):
        bars(ax3, i, [r["compute_ms_per_tick"] for r in data[config]], color, hatch)
    ax3.set_xticks(range(len(SYSTEMS)))
    ax3.set_xticklabels([s[1] for s in SYSTEMS], fontsize=8)
    ax3.set_xlim(-0.6, len(SYSTEMS) - 0.4)
    ax3.set_ylim(bottom=0)
    ax3.set_ylabel("ms / tick logic (50 ms)", fontsize=9.5, color=INK)
    ax3.set_title("(c) Thời gian tính toán", fontsize=10.5, fontweight="bold", color=INK, loc="left")
    style(ax3)

    fig.tight_layout(w_pad=2.5)
    for ext in ("png", "pdf"):
        path = tn2 / f"{args.name}.{ext}"
        fig.savefig(path, dpi=300, bbox_inches="tight")
        print("Đã ghi", path)

    # Bảng so sánh: từng seed + TB ± độ lệch chuẩn.
    keys = ("delivered", "throughput_eff_per_h", "ave_task_wait_s", "ave_task_accom_s", "collided",
            "compute_ms_per_tick", "wall_s")
    out = []
    for config, label, _color, _hatch in SYSTEMS:
        for r in data[config]:
            out.append({"system": config, "seed": r["seed"], "delivered": r["delivered"],
                        "throughput_eff_per_h": r["delivered"] / r["hours_limit"],
                        "ave_task_wait_s": r["ave_task_wait_s"], "ave_task_accom_s": r["ave_task_accom_s"],
                        "collided": r["collided"], "compute_ms_per_tick": r["compute_ms_per_tick"],
                        "wall_s": r["wall_s"]})
        rows = [o for o in out if o["system"] == config]
        for stat, pick in (("mean", 0), ("std", 1)):
            out.append({"system": config, "seed": stat,
                        **{k: (mean_std([o[k] for o in rows])[pick] if k != "collided"
                               else sum(o["collided"] for o in rows)) for k in keys}})
    path = tn2 / "tn2_so_sanh.csv"
    with path.open("w", newline="", encoding="utf-8-sig") as stream:
        writer = csv.DictWriter(stream, ["system", "seed", *keys])
        writer.writeheader()
        for row in out:
            writer.writerow({k: (round(v, 3) if isinstance(v, float) else v) for k, v in row.items()})
    print("Đã ghi", path)


if __name__ == "__main__":
    main()
