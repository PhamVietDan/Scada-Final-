# ============================================================
# SIMLAB | Hình TN2 khổ IEEE 2 cột: hệ của nhóm (B) so với Liu et al. 2021 (L+)
# ============================================================
"""Mọi số liệu tính lại từ file replay (traces/*.jsonl.gz), cùng một cách cho cả hai hệ:

  (a) Số đơn giao tích luỹ theo thời gian mô phỏng: TB 5 seed ± độ lệch chuẩn.
  (b) Thông lượng hiệu dụng (đơn/giờ, TB ± ĐLC + từng seed) và số AGV kẹt lúc kết thúc
      phiên: xe đang có nhiệm vụ (TO_PICKUP / TO_DELIVERY) mà không đổi ô >= 60 s.

Màu tông lạnh (xanh navy / xám thép), thêm kiểu nét, marker, hoa văn để in đen trắng vẫn
tách được. Rộng 7,16 in (hai cột IEEE).

Chạy (cwd = software_v2):  python -m simlab.fig_tn2_ieee            # tiếng Việt
                           python -m simlab.fig_tn2_ieee --lang en  # tiếng Anh (hậu tố _en)
Xuất: sim_runs/TN2/fig_tn2_ieee[_en].png (600 DPI) + .pdf, tn2_ieee_so_lieu.csv"""
import argparse
import csv
import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

from simlab.recording import STATES, TraceReader  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "sim_runs" / "TN2"
SYSTEMS = (
    ("B", "Hệ đề xuất (B)", ROOT / "sim_runs/TN1/TN1_muc6_89x89_120xe_10phien/traces", "B_L6_s{:03d}",
     "#1B2F4E", "-", "o", "///"),
    ("LP", "Liu et al. 2021 (L+)", OUT / "TN2_LiuPlus_camBien_quay_muc6_89x89_120xe_5phien/traces",
     "LP_L6_s{:03d}", "#7F8FA3", "--", "^", "..."),
)
SEEDS = range(1, 6)
STEP_S = 30.0                       # lấy mẫu đường tích luỹ mỗi 30 s
STALL_S = 60.0
MOVING = {STATES.index(s) for s in ("TO_PICKUP", "TO_DELIVERY")}
INK, MUTED, GRID = "#1E293B", "#475569", "#E2E8F0"
TEXT = {
    "vi": dict(B="Hệ đề xuất (B)", LP="Liu et al. 2021 (L+)", xlabel="Thời gian mô phỏng (phút)",
               ylabel_a="Số đơn đã giao", title_a="(a) Số đơn giao tích lũy theo thời gian",
               ylabel_b="Thông lượng (đơn/giờ)", title_b="(b) Thông lượng hiệu dụng", sep=" ", suffix=""),
    "en": dict(B="Proposed (B)", LP="Liu et al. 2021 (L+)", xlabel="Simulation time (min)",
               ylabel_a="Delivered orders", title_a="(a) Cumulative delivered orders",
               ylabel_b="Throughput (orders/h)", title_b="(b) Effective throughput", sep=",", suffix="_en"),
}


def analyse(path):
    """-> (thời điểm [s], đơn tích luỹ), số xe kẹt lúc kết thúc, tổng đơn, thời lượng."""
    tr = TraceReader(path)
    frame_s = tr.header["frame_ms"] / 1000.0
    times, delivered = [0.0], [0]
    last_cell, since = {}, {}
    next_sample = STEP_S
    t = 0.0
    frame = None
    for i in range(len(tr)):
        frame = tr.frame(i)
        t = frame["t"] * tr.header["tick_ms"] / 1000.0
        for k, r in enumerate(frame["r"]):
            cell = (round(r[0]), round(r[1]))
            if last_cell.get(k) != cell:
                last_cell[k], since[k] = cell, t
        while t >= next_sample:
            times.append(next_sample)
            delivered.append(frame["d"])
            next_sample += STEP_S
    stalled = sum(1 for k, r in enumerate(frame["r"]) if r[3] in MOVING and t - since[k] >= STALL_S)
    return (times, delivered), stalled, frame["d"], t, frame_s


def mean_std(values):
    m = sum(values) / len(values)
    s = math.sqrt(sum((v - m) ** 2 for v in values) / (len(values) - 1)) if len(values) > 1 else 0.0
    return m, s


def main():
    parser = argparse.ArgumentParser(description="Hình TN2 khổ IEEE")
    parser.add_argument("--lang", choices=("vi", "en"), default="vi")
    tx = TEXT[parser.parse_args().lang]
    fmt = lambda v: f"{v:,.0f}".replace(",", tx["sep"])        # noqa: E731
    data = {}
    rows = []
    for key, label, folder, pattern, *_ in SYSTEMS:
        runs = []
        for seed in SEEDS:
            (times, cum), stalled, total, t_end, _ = analyse(folder / (pattern.format(seed) + ".jsonl.gz"))
            runs.append(dict(times=times, cum=cum, stalled=stalled, total=total, tput=total / (t_end / 3600)))
            rows.append(dict(system=key, seed=seed, delivered=total, throughput_per_h=round(total / (t_end / 3600), 1),
                             stalled_60s_end=stalled, end_s=t_end))
            print(f"{key} seed {seed}: giao {total}, kẹt >=60 s lúc kết thúc {stalled}")
        data[key] = runs

    plt.rcParams.update({"font.family": "serif", "font.serif": ["Times New Roman", "DejaVu Serif"],
                         "font.size": 8, "pdf.fonttype": 42, "ps.fonttype": 42,
                         "axes.linewidth": 0.6, "xtick.major.width": 0.6, "ytick.major.width": 0.6})
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(7.16, 2.7), gridspec_kw={"width_ratios": [1.6, 1]})

    # (a) đơn tích luỹ
    for key, label, _f, _p, color, ls, marker, _h in SYSTEMS:
        runs = data[key]
        n = min(len(r["times"]) for r in runs)
        xs = [runs[0]["times"][i] / 60 for i in range(n)]
        stats = [mean_std([r["cum"][i] for r in runs]) for i in range(n)]
        ms = [m for m, _ in stats]
        ax1.fill_between(xs, [m - s for m, s in stats], [m + s for m, s in stats], color=color, alpha=0.15, lw=0)
        ax1.plot(xs, ms, color=color, ls=ls, lw=1.4, marker=marker, markersize=3.6, markevery=6,
                 markerfacecolor="white", markeredgewidth=0.9, label=tx[key])
        ax1.annotate(fmt(ms[-1]), (xs[-1], ms[-1]), xytext=(3, 0),
                     textcoords="offset points", va="center", fontsize=7, color=INK)
    ax1.set_xlim(0, 32)
    ax1.set_ylim(bottom=0)
    ax1.set_xlabel(tx["xlabel"])
    ax1.set_ylabel(tx["ylabel_a"])
    ax1.set_title(tx["title_a"], fontsize=8.5, loc="left")
    ax1.legend(frameon=False, fontsize=7, loc="upper left")

    # (b) thông lượng hiệu dụng: TB ± ĐLC + từng seed
    for i, (key, label, _f, _p, color, _ls, _m, hatch) in enumerate(SYSTEMS):
        values = [r["tput"] for r in data[key]]
        m, s = mean_std(values)
        ax2.bar(i, m, width=0.55, color=color, hatch=hatch, edgecolor="white", lw=0)
        ax2.errorbar(i, m, yerr=s, color=INK, capsize=4, lw=0.8)
        ax2.scatter([i + (k - 2) * 0.07 for k in range(len(values))], values, s=11, color="white",
                    edgecolor=INK, lw=0.6, zorder=3)
        ax2.annotate(fmt(m), (i, max(m + s, max(values))), xytext=(0, 3),
                     textcoords="offset points", ha="center", fontsize=7.5, color=INK)
    ax2.set_xticks([0, 1])
    ax2.set_xticklabels([tx[s[0]] for s in SYSTEMS])
    ax2.set_xlim(-0.6, 1.6)
    ax2.set_ylim(bottom=0)
    ax2.set_ylabel(tx["ylabel_b"])
    ax2.set_title(tx["title_b"], fontsize=8.5, loc="left")

    for ax in (ax1, ax2):
        for side in ("top", "right"):
            ax.spines[side].set_visible(False)
        ax.grid(axis="y", color=GRID, lw=0.5)
        ax.set_axisbelow(True)
    fig.tight_layout(w_pad=1.5)
    for ext in ("png", "pdf"):
        path = OUT / f"fig_tn2_ieee{tx['suffix']}.{ext}"
        fig.savefig(path, dpi=600, bbox_inches="tight")
        print("Đã ghi", path)
    with (OUT / "tn2_ieee_so_lieu.csv").open("w", newline="", encoding="utf-8-sig") as stream:
        writer = csv.DictWriter(stream, list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


if __name__ == "__main__":
    main()
