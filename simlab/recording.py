# ============================================================
# SIMLAB | Ghi & đọc dữ liệu chuyển động (replay)
# ============================================================
"""motion.jsonl.gz — JSON Lines nén gzip (định dạng record của HETHONG/Toàn):

  dòng 1      HEADER  {"type":"HEADER", "names":[...], "map":{...}, "frame_ms":50, ...}
  dòng 2..N   FRAME   {"t":tick, "d":đã_giao, "r":[[x, y, góc, trạng_thái, cờ], ...],
                       "e":[sự_kiện, ...]}           (x, y theo ĐƠN VỊ Ô, vị trí THẬT)
  dòng cuối   SUMMARY {"type":"SUMMARY", ...}

trạng_thái: chỉ số trong STATES. cờ (bit): 1 đang bị phanh (server), 2 mang hàng,
4 server đã gỡ xe, 8 mất kết nối, 16 đang trễ chuyển động (nhiễu), 32 va chạm.

Đọc LƯỜI: TraceReader giữ các dòng thô và chỉ parse frame khi cần vẽ."""
import gzip
import json

STATES = ['IDLE', 'TO_PICKUP', 'PICKING', 'TO_DELIVERY', 'DROPPING', 'WAIT', 'OFFLINE']
STATE_INDEX = {name: index for index, name in enumerate(STATES)}
FLAG_BRAKED, FLAG_CARGO, FLAG_REMOVED = 1, 2, 4
FLAG_COMM_LOST, FLAG_DELAYED, FLAG_COLLIDED = 8, 16, 32


class TraceWriter:
    def __init__(self, path, header):
        self._stream = gzip.open(path, 'wt', encoding='utf-8', compresslevel=1)
        self.write(dict(header, type='HEADER'))
        self.frames = 0

    def write(self, value):
        self._stream.write(json.dumps(value, separators=(',', ':'), ensure_ascii=False) + '\n')

    def frame(self, value):
        self.frames += 1
        self.write(value)

    def close(self, summary=None):
        if summary is not None:
            self.write(dict(type='SUMMARY', **summary))      # "type" ĐẦU dòng — TraceReader nhận ra
        self._stream.close()


class TraceReader:
    def __init__(self, path):
        self.path = path
        self.header, self.summary = None, None
        self._lines = []
        with gzip.open(path, 'rt', encoding='utf-8') as stream:
            for line in stream:
                if not line.strip():
                    continue
                if self.header is None:
                    self.header = json.loads(line)
                    continue
                # Dòng tổng kết: file mới ghi "type" ở đầu dòng; file cũ ghi ở cuối dòng
                # (khi đó nó KHÔNG có khoá "r" của frame) — nhận cả hai.
                if line.startswith('{"type":"SUMMARY"') or ('"type":"SUMMARY"' in line and '"r":[' not in line):
                    self.summary = json.loads(line)
                    continue
                self._lines.append(line)
        self._cache = {}

    def __len__(self):
        return len(self._lines)

    def frame(self, index):
        cached = self._cache.get(index)
        if cached is None:
            cached = json.loads(self._lines[index])
            if len(self._cache) > 256:
                self._cache.clear()
            self._cache[index] = cached
        return cached
