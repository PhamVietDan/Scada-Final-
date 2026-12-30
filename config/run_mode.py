# ============================================================
# CƠ CHẾ CHUYỂN ĐỔI REAL <-> SIMULATION (qua file hệ thống)
# ============================================================
import json
import os

_MODE_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "run_mode.json")
_VALID_MODES = ("real", "simulation")
_DEFAULT_MODE = "simulation"


def get_mode():
    """Đọc mode hiện tại từ run_mode.json. Mặc định 'simulation' nếu file
    thiếu/lỗi/giá trị không hợp lệ (an toàn — không tự ý điều khiển robot thật)."""
    try:
        with open(_MODE_FILE, "r", encoding="utf-8") as f:
            data = json.load(f)
        mode = data.get("mode", _DEFAULT_MODE)
        if mode not in _VALID_MODES:
            return _DEFAULT_MODE
        return mode
    except Exception:
        return _DEFAULT_MODE


def set_mode(mode):
    """Ghi mode mới vào run_mode.json. Có hiệu lực từ lần khởi động kế tiếp."""
    if mode not in _VALID_MODES:
        raise ValueError(f"mode phải là 'real' hoặc 'simulation', nhận '{mode}'")
    with open(_MODE_FILE, "w", encoding="utf-8") as f:
        json.dump({"mode": mode}, f, ensure_ascii=False, indent=4)
        f.write("\n")


def other_mode(mode):
    """Trả mode đối lập — dùng cho nút 'Đổi chế độ' trên UI."""
    return "simulation" if mode == "real" else "real"
