# SIMLAB — Nền tảng mô phỏng thực nghiệm

Mục đích: đánh giá **hiệu quả thuật toán**, không tái tạo hệ thật. Dùng cho:
- **TN1:** vai trò của tránh va chạm cục bộ.
- **TN2:** so sánh với thuật toán của Liu et al., IEEE T-ASE 2021.

## Chạy

```powershell
cd software_v2
.\run_sim_lab.bat                                   # giao diện (Cấu hình & chạy / Replay)
python -m simlab.cli --robots 8 --minutes 5 --noise-level 3 --seed 2
python -m simlab.cli --robots 8 --no-local-avoidance --noise-level 0
python -m simlab.cli --map 20 --robots 40 --target-orders 100    # đo makespan cho 100 đơn
python -m simlab.summarize                          # bảng so sánh các phiên
python -m simlab.sweep                              # so sánh theo lô: số xe × chiến lược × kịch bản × seed
python -m simlab.sweep --robots 2,4,8 --seeds 1,2 --minutes 3 --jobs 6
python -m simlab.sweep --report-only sim_runs/sweep/<thư_mục>   # dựng lại báo cáo từ raw.csv
python -m simlab.tests.test_platform                # 8 test kiểm chứng nền tảng
```

Mỗi phiên lưu ở `software_v2/sim_runs/`:

| Thư mục | Nội dung |
|---|---|
| `record/<stt>_<ngày>/` | `input.json`, `map.json`, `motion.jsonl.gz` (replay 20 frame/s), `result.json`, `log.txt` |
| `DATA/<stt>_<ngày>/` | `statistics.json`, `summary.csv`, `robots.csv`, `trips.csv` (có `wait_s`, `response_s`), ... |

`simlab.sweep` lưu ở `sim_runs/sweep/<thời_điểm>/`: `raw.csv` (mỗi phiên 1 dòng), `kpi_summary.csv`
(trung bình ± SD theo kịch bản × chiến lược × số xe) và `report.html` (biểu đồ, nhận xét, bảng KPI logistics).
Kịch bản: `normal` và `outage` (mất liên lạc 1 xe từ giây 10–30). Tăng lượng lệnh / chặn tuyến chạy trên HMI chính.

## Nền tảng

| Thành phần | Cách làm |
|---|---|
| Logic server | Kiến trúc mode REAL của software_v2: `FleetManager` + PSO + CA*, gửi trọn batch, vị trí chỉ cập nhật từ phản hồi STEP/TURN (`system_ours.py`) |
| Tránh va chạm cục bộ | `algorithms/local_avoidance.py`. **Cùng module mà `SerialGateway` mode REAL dùng**; bật/tắt được |
| Robot | Robot ảo của Toàn (`robot.py`), trùng từng tick với `VirtualRobotSim` khi nhận batch. **Bỏ chốt tự chờ ô trống**: va chạm được phép xảy ra để đo |
| Định vị | Như Toàn: server biết tư thế thật — khi còn kết nối |
| Truyền thông | Lý tưởng; khi mất kết nối, lệnh xuống và phản hồi lên bị **giữ lại** tới lúc nối lại (`channel.py`) |
| Va chạm | Thân xe 10 × 8,7 cm (điểm định vị cách đuôi 3,5 cm) chồng lấn nhau thì **kết thúc phiên**; ghi lại xe, vị trí, thời điểm, trạng thái phanh/nhiễu |

## Nhiễu (Liu et al. 2021, Table I)

**1 bước thời gian** = thời gian CA* dành cho 1 hành động (`action_ticks`; mặc định 20 tick = 1 s).

| Mức | 0 | 1 | 2 | 3 | 4 | 5 | 6 |
|---|---|---|---|---|---|---|---|
| Motion delay `fm` | 0 | 0,5% | 1% | 1,5% | 2% | 2,5% | 3% |
| Nối lại `fc` | — | 35% | 30% | 25% | 20% | 15% | 10% |

- **Motion delay:** ở đầu mỗi hành động (mỗi ô, mỗi lần quay), xe có xác suất `fm` đứng thêm 1 bước.
- **Mất kết nối:** mỗi bước, mỗi xe đang nối có xác suất `pc = 1/1008` bị mất kết nối (cùng tỉ lệ theo từng xe như bài báo); mỗi xe đang mất kết nối có xác suất `fc` được nối lại.

## So sánh công bằng giữa các thuật toán

| Nguồn ngẫu nhiên | Tách riêng để |
|---|---|
| Sổ đơn (`orders.py`) | Đơn thứ k của mỗi trạm giống nhau ở mọi thuật toán |
| Motion delay | Mỗi xe một dòng riêng: lần rút thăm thứ k của xe X giống nhau ở mọi thuật toán |
| Mất kết nối | Lịch chỉ phụ thuộc thời gian nên giống hệt nhau |
| `random` toàn cục | Dành cho thuật toán (PSO, phá hoà phanh) |

## Chỉ số (theo Table II của bài báo)

| Chỉ số | Ý nghĩa |
|---|---|
| Thời điểm và chi tiết va chạm | Phiên dừng ở va chạm đầu tiên |
| Số đơn giao, thông lượng | — |
| `makespan_s` | Khi đặt `--target-orders` |
| `ave_task_wait_s` (AveTaskWaitT) | Từ lúc đơn xuất hiện tới lúc lấy hàng |
| `ave_task_accom_s` (AveTaskAccomT) | Từ lúc đơn xuất hiện tới lúc giao xong |
| `ave/max_mo_delay_n`, `ave/max_comm_lost_n`, `max_comm_lost_steps` | Số xe bị trễ / mất kết nối và thời gian mất kết nối dài nhất |
| Phanh, nhả, phá deadlock | Số lần mỗi loại |
| `compute_ms_per_tick` | Thời gian tính toán trung bình mỗi chu kỳ |
