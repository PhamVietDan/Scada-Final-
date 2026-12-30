# ============================================================
# SIMLAB | Nền tảng mô phỏng thực nghiệm (headless)
# ============================================================
"""Mô phỏng KHÔNG hiển thị để đánh giá hiệu quả THUẬT TOÁN (không nhằm tái tạo
hệ thật). Nền tảng theo HETHONG/Toàn:

  server    kiến trúc mode REAL của software_v2 — FleetManager + PSO + CA*,
            gửi trọn batch, vị trí chỉ cập nhật từ phản hồi robot
            + tránh va chạm cục bộ (algorithms/local_avoidance.py, bật/tắt)
  robot     robot ảo của Toàn (robot.py), BỎ chốt tự chờ ô trống
  định vị   như Toàn: server biết tư thế thật (khi còn kết nối)
  kênh      lý tưởng, cộng nhiễu mất kết nối (channel.py)
  nhiễu     motion delay + communication theo Liu et al., IEEE T-ASE 2021
  va chạm   chồng lấn thân xe -> mặc định kết thúc phiên

Chạy: python sim_lab.py (giao diện) hoặc python -m simlab.cli (dòng lệnh).
"""
