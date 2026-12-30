# ============================================================
# PROTOCOL | Định nghĩa gói tin giao tiếp
# ============================================================
import re


def parse_master_line(line):
    s = line.strip()
    if not s:
        return "SYS", ""

    if s.startswith("@"):
        try:
            head, payload = s[1:].split(",", 1)
            rid = int(head)
            if rid <= 0:
                return "SYS", payload.strip()
            return f"ESP{rid}", payload.strip()
        except:
            return "SYS", s

    m = re.match(r'^([A-Za-z]{1,3})\s*(\d+)\s*[:\s,|-]*\s*(.*)$', s)
    if m:
        prefix = m.group(1).upper()
        rid = int(m.group(2))
        payload = m.group(3).strip()

        if prefix in {"E", "C", "ESP"}:
            if rid <= 0:
                return "SYS", payload
            return f"ESP{rid}", payload

    return "SYS", s


def build_command(robot_name, commands):
    cmd_str = "".join(commands)
    return f"{robot_name} {cmd_str}\n"


def build_set_pose(robot_name, x, y, heading):
    return f"{robot_name} POS,{x},{y},{heading}\n"
