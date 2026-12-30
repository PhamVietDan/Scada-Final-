"""Còi báo lỗi nặng: âm hú lên xuống, lặp tới khi dừng. Chỉ có tiếng trên Windows."""
import math
import struct
import tempfile
import wave
from pathlib import Path

try:
    import winsound
except ImportError:             # không phải Windows: chỉ nháy màn hình
    winsound = None

RATE, SECONDS, LOW, HIGH, VOLUME = 22050, 1.2, 650, 1150, 0.4


def write_siren(path, volume=VOLUME):
    """Một chu kỳ hú, đầu và cuối khớp pha nên lặp không bị lụp bụp."""
    count = int(RATE * SECONDS)
    phases, phase = [], 0.0
    for i in range(count):
        phases.append(phase)
        phase += (LOW + HIGH) / 2 / RATE - (HIGH - LOW) / 2 / RATE * math.cos(2 * math.pi * i / count)
    fit = round(phase) / phase              # số chu kỳ nguyên
    with wave.open(str(path), "wb") as out:
        out.setnchannels(1)
        out.setsampwidth(2)
        out.setframerate(RATE)
        out.writeframes(b"".join(struct.pack("<h", int(32767 * volume * math.sin(2 * math.pi * p * fit))) for p in phases))


class Siren:
    def __init__(self):
        self.on, self.path = False, None

    def set(self, on):
        """Bật / tắt; gọi lại cùng trạng thái không có tác dụng. Lỗi âm thanh không được làm dừng HMI."""
        if on == self.on:
            return
        self.on = on
        if winsound is None:
            return
        try:
            if not on:
                winsound.PlaySound(None, winsound.SND_PURGE)
                return
            if self.path is None:
                self.path = Path(tempfile.gettempdir()) / "agv_scada_coi_bao.wav"
                write_siren(self.path)
            winsound.PlaySound(str(self.path), winsound.SND_FILENAME | winsound.SND_ASYNC | winsound.SND_LOOP
                               | winsound.SND_NODEFAULT)
        except (OSError, RuntimeError):
            pass
