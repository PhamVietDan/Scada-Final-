# ============================================================
# SIMLAB | Điểm khởi chạy giao diện mô phỏng quy mô lớn
# ============================================================
"""python sim_lab.py        (từ thư mục software_v2)

Mô phỏng headless sát mode REAL: chọn map / số xe / thuật toán / thông số, chạy
trong tiến trình riêng, lưu record + DATA, xem lại bằng Replay. Xem simlab/__init__.py."""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
os.chdir(HERE)

from simlab.ui import main  # noqa: E402

if __name__ == "__main__":
    main()
