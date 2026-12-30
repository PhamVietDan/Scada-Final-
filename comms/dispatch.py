# ============================================================
# Step Dispatcher | Cấp phép di chuyển theo NẤC (per-cell dispatch)
# Dùng CHUNG cho SerialGateway (robot thật) và VirtualGateway (robot ảo)
# ============================================================
import threading

_DIR = {'N': (0, 1), 'E': (1, 0), 'S': (0, -1), 'W': (-1, 0)}
_LEFT = {'N': 'W', 'W': 'S', 'S': 'E', 'E': 'N'}
_RIGHT = {'N': 'E', 'E': 'S', 'S': 'W', 'W': 'N'}


class StepDispatcher:
    def __init__(self, timeout_for, warn=None):
        self.timeout_for = timeout_for
        self.warn = warn
        self._in_flight = {}
        self._lock = threading.Lock()
        self._stall_warned = set()
        self.denied_count = 0
        self.granted_count = 0

    @staticmethod
    def cut_segment(path_queue, x, y, heading):
        cmds = []
        h = heading
        for c in path_queue:
            if c == 'L':
                h = _LEFT[h]
                cmds.append('L')
            elif c == 'R':
                h = _RIGHT[h]
                cmds.append('R')
            elif c == 'F':
                dx, dy = _DIR[h]
                cmds.append('F')
                return cmds, (x + dx, y + dy)
            else:
                break
        return cmds, None

    def _who_holds(self, robots, cell, exclude):
        for name, r in robots.items():
            if name != exclude and (r.x, r.y) == cell:
                return name
        for name, c in self._in_flight.items():
            if name != exclude and c == cell:
                return name
        return None

    def pump(self, robots, send_batch, allow=None):
        if not robots:
            return
        with self._lock:
            for name, r in robots.items():
                if getattr(r, 'wait_robot', False):
                    continue
                if not getattr(r, 'alive', True):
                    continue
                if not r.path_queue:
                    continue
                if allow is not None and not allow(r):
                    continue

                granted = self._in_flight.get(name)
                if granted is not None and granted == (r.x, r.y):
                    del self._in_flight[name]
                    self._stall_warned.discard(name)
                    granted = None
                if granted is not None:
                    if self.warn and name not in self._stall_warned:
                        self._stall_warned.add(name)
                        self.warn(f"!!! {name} có nấc chưa xác nhận tại {granted} "
                                  f"(vị trí server: {(r.x, r.y)}) — cần resync vị trí")
                    continue

                cmds, target = self.cut_segment(r.path_queue, r.x, r.y, r.heading)
                if not cmds:
                    continue

                if target is not None:
                    holder = self._who_holds(robots, target, exclude=name)
                    if holder is not None:
                        self.denied_count += 1
                        continue

                if send_batch(name, cmds):
                    if target is not None:
                        self._in_flight[name] = target
                    self.granted_count += 1
                    r.wait_robot = True
                    r.hardware_busy_timeout = self.timeout_for(cmds)
                    r.path_queue = r.path_queue[len(cmds):]

    def force_release(self, name):
        with self._lock:
            self._in_flight.pop(name, None)
            self._stall_warned.discard(name)

    def reset(self):
        with self._lock:
            self._in_flight.clear()
            self._stall_warned.clear()

    def snapshot(self):
        with self._lock:
            return dict(self._in_flight)
