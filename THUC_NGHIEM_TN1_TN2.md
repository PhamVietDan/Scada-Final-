# Thực nghiệm TN1 / TN2 — Nền tảng mô phỏng SIMLAB

> Tài liệu bàn giao cho thành viên cùng làm. Cập nhật: 17/10/2026.
> Phạm vi mã nguồn: chỉ sửa trong `D:\Multi_robot_system\software_v2`. Thư mục `Toàn/HETHONG`, `New_System/...` và `prototype3` chỉ để tham khảo.

---

## 1. Bối cảnh

Dự án NCKH 2026: hệ đa robot AGV trong kho.

- **Robot:** ESP32, đi theo lưới ô 15 cm, thẻ RFID ở ô giao hàng.
- **Gateway:** ESP32 (GW1 phụ trách ESP1–4, GW2 phụ trách ESP5–8), nối với PC qua UART.
- **Server:** Python/PyQt6 (`software_v2`). Gồm:
  - phân nhiệm bằng **PSO**;
  - lập đường bằng **Cooperative A\* (CA\*)** với bảng đặt chỗ không gian – thời gian;
  - **tránh va chạm cục bộ theo thời gian thực**: lệnh phanh `!B` và nhả `!K` dựa trên khoảng cách thật giữa các xe.

## 2. Mục tiêu trước mắt

Lấy số liệu cho bài nghiên cứu bằng **hai thực nghiệm mô phỏng**. Mục đích là đánh giá **hiệu quả thuật toán**, không phải tái tạo y hệt hệ thật.

### TN1 — Vai trò của thuật toán tránh va chạm cục bộ

So sánh hai cấu hình trên cùng điều kiện:

| Cấu hình | Mô tả |
|---|---|
| A | PSO + CA\*: chỉ tránh va chạm bằng cách **chờ** theo bảng không gian – thời gian của CA\* |
| B | PSO + CA\* + **tránh va chạm cục bộ** |

Ý tưởng: kế hoạch CA\* được tính trước (offline). Khi có nhiễu bên ngoài, lịch thực tế lệch khỏi kế hoạch và có thể xảy ra va chạm; tầng tránh va chạm cục bộ xử lý đúng những ca đó. Hai loại nhiễu đưa vào là **motion delay** và **communication delay**, lấy theo bài báo dùng ở TN2.

### TN2 — So sánh với thuật toán của nhóm Liu Zhe

Bài báo: Z. Liu et al., *"Prediction, Planning, and Coordination of Thousand-Warehousing-Robot Networks With Motion and Communication Uncertainties"*, IEEE T-ASE, vol. 18, no. 4, 2021. File PDF: `D:\Multi_robot_system\IEEE2021_liuzhe2021tase_bản này vip (1).pdf`.

So sánh **tổ hợp thuật toán của nhóm** (PSO + CA\* + tránh va chạm cục bộ) với **thuật toán của Liu** trên **cùng nền tảng**: cùng bản đồ, cùng số xe, cùng dòng đơn hàng, cùng mức nhiễu.

### Thứ tự công việc

1. Xây nền tảng mô phỏng phù hợp — **đã xong** (mục 4).
2. Xây kịch bản TN1 — **tiếp theo** (đã chọn hướng (b) ở mục 6.1, đã sửa trong mô phỏng — mục 8).
3. Cài thuật toán Liu và xây kịch bản TN2 — **chưa bắt đầu**.

## 3. Các quyết định đã chốt

| Hạng mục | Quyết định |
|---|---|
| Nền tảng | Lấy engine mô phỏng của Toàn (`Toàn/HETHONG`) làm nền, thay cho SIMLAB cũ (bản mô phỏng firmware/gateway, đã xoá) |
| Logic server | Kiến trúc mode REAL của software_v2: `FleetManager` + PSO + CA\*, gửi trọn batch lệnh, vị trí server chỉ cập nhật từ phản hồi robot |
| Tránh va chạm cục bộ | Tách thành module riêng, dùng chung cho mode REAL và mô phỏng |
| Robot | Mô hình robot ảo của Toàn |
| Định vị | Như Toàn: server biết tư thế thật của xe |
| Chặn va chạm | **Không** chặn ở tầng robot. Việc hai xe không vào cùng một ô là trách nhiệm của thuật toán; khi nhiễu làm lệch kế hoạch, va chạm phải xảy ra được để đo |
| Xử lý va chạm | Va chạm đầu tiên **kết thúc phiên** |
| Truyền thông | Khác Toàn: kênh lý tưởng, cộng nhiễu mất kết nối |
| Nhiễu mất kết nối | Giữ **tỉ lệ theo từng xe** như bài báo (bài báo: 1 xe mất kết nối mỗi bước với đội 1008 xe → `pc = 1/1008` mỗi xe mỗi bước) |
| Thuật toán Liu | Cài **đầy đủ framework, không thêm không bớt**, kể cả cách giao đơn cho xe rảnh gần nhất |
| TN1 — 3 nguyên nhân va chạm khi không nhiễu | Chọn hướng (b): sửa để PSO + CA\* tự an toàn khi lý tưởng — **CHỈ sửa trong mô phỏng**, mode REAL giữ nguyên (mục 8) |

## 4. Những gì đã làm được

### 4.1 Tách thuật toán tránh va chạm cục bộ thành module riêng

- **Module mới:** `algorithms/local_avoidance.py` (`LocalCollisionAvoidance`). Thuần thuật toán: nhận tư thế (cm) và hướng của các xe, trả về danh sách hành động `!B`/`!K` có thứ tự. Gồm luật phanh 3 điều kiện, 3 ca ưu tiên theo điểm xung đột, nhả theo ngưỡng có trễ 30/40 cm, và phá deadlock.
- **Mode REAL:** `comms/serial_gateway.py` giờ chỉ chụp tư thế, gửi lệnh mà module quyết định, rồi dời lịch đặt chỗ CA\*. Tên `_braked` / `_braked_ticks` vẫn giữ (là sổ của module) nên `pump_queues`, `MultiGateway` và dashboard không phải đổi.
- **Chứng minh không đổi hành vi:** chạy song song bản cũ và bản mới trên 180 kịch bản ngẫu nhiên. Mọi dòng gửi ra cổng, log, trạng thái phanh, lệnh dời lịch CA\* và trạng thái bộ sinh ngẫu nhiên **khớp tuyệt đối** từng tick.

### 4.2 Nền tảng mô phỏng SIMLAB (`software_v2/simlab/`)

| File | Vai trò |
|---|---|
| `params.py` | Thông số: vật lý robot (của Toàn), ngưỡng phanh, nhiễu, các mức nhiễu của Table I |
| `robot.py` | Robot ảo của Toàn. Bỏ phần tự chờ ô trống; thêm khả năng nối lệnh F khi đang chạy (cần cho thuật toán gửi từng bước như của Liu) và điểm móc nhiễu motion delay |
| `channel.py` | Kênh truyền: lý tưởng khi còn kết nối; khi mất kết nối, lệnh xuống và phản hồi lên bị giữ lại, tới khi nối lại mới giao đúng thứ tự |
| `noise.py` | Nhiễu motion delay |
| `orders.py` | Sổ đơn hàng: đơn thứ k của mỗi trạm cố định theo seed, giống nhau ở mọi thuật toán |
| `system_ours.py` | Hệ của nhóm trên nền tảng: `FleetManager` v2 (nhánh mode REAL) + gateway mô phỏng + tránh va chạm cục bộ (bật/tắt) |
| `runner.py` | Vòng mô phỏng 50 ms/tick, phát hiện va chạm, ghi replay, tính chỉ số |
| `statistics.py` | 15 chỉ số thống kê (theo Toàn), thêm thời gian chờ và thời gian hoàn thành đơn |
| `worker.py`, `cli.py`, `ui.py` | Chạy trong tiến trình riêng: dòng lệnh, hoặc giao diện có tab "Cấu hình & chạy" và tab "Replay" |
| `tests/test_platform.py` | 8 test kiểm chứng nền tảng (**8/8 đạt**) |

**Thứ tự xử lý trong mỗi tick 50 ms:**
1. Server: `update_tick`, rồi `pump_queues`, rồi tránh va chạm cục bộ.
2. Kênh: tung xác suất mất / nối lại kết nối.
3. Robot: tiến một tick; phản hồi STEP / TURN / BATCH_DONE / RFID đi lên qua kênh.
4. Gửi tư thế (telemetry) lên server.
5. Kiểm tra va chạm.
6. Ghi thống kê và frame replay.

**Mô hình nhiễu** (Liu et al., Table I). "1 bước thời gian" bằng thời gian CA\* dành cho 1 hành động: 20 tick = 1 s.

| Mức | 0 | 1 | 2 | 3 | 4 | 5 | 6 |
|---|---|---|---|---|---|---|---|
| Motion delay `fm` | 0 | 0,5% | 1% | 1,5% | 2% | 2,5% | 3% |
| Xác suất nối lại `fc` | — | 35% | 30% | 25% | 20% | 15% | 10% |

- **Motion delay:** ở đầu mỗi hành động (mỗi ô, mỗi lần quay), xe có xác suất `fm` đứng yên thêm 1 bước.
- **Mất kết nối:** mỗi bước, mỗi xe đang kết nối có xác suất `pc = 1/1008` bị mất kết nối; mỗi xe đang mất kết nối có xác suất `fc` được nối lại. Trong lúc mất kết nối, xe chạy nốt lệnh đã nhận; server không biết vị trí mới của xe.

**Va chạm:** thân xe 10 × 8,7 cm, điểm định vị cách đuôi 3,5 cm. Hai thân xe chồng lên nhau là va chạm, và phiên dừng ngay. Hệ ghi lại hai xe nào, ở đâu, lúc nào, và lúc đó mỗi xe có đang bị phanh / mất kết nối / bị trễ không.

**So sánh công bằng:**
- Sổ đơn, nhiễu chuyển động (mỗi xe một dòng ngẫu nhiên riêng) và lịch mất kết nối đều tách khỏi nguồn ngẫu nhiên của thuật toán.
- Hai thuật toán chạy cùng seed sẽ nhận cùng dòng đơn và cùng nhiễu.

**Chỉ số đầu ra** (theo Table II của bài báo):

| Nhóm | Chỉ số |
|---|---|
| An toàn | Thời điểm và chi tiết va chạm |
| Hiệu quả | Số đơn giao, thông lượng, makespan (khi đặt số đơn mục tiêu) |
| Thời gian đơn | AveTaskWaitT (đơn xuất hiện → lấy hàng), AveTaskAccomT (đơn xuất hiện → giao xong) |
| Nhiễu | Số xe bị trễ / mất kết nối trung bình và lớn nhất, thời gian mất kết nối dài nhất |
| Tránh va chạm cục bộ | Số lần phanh, nhả, phá deadlock |
| Tính toán | Thời gian tính trung bình mỗi chu kỳ |

**Kiểm chứng đã có:**
- Robot nhận batch cho thời điểm từng sự kiện **trùng từng tick** với robot ảo của Toàn.
- Biên dạng vận tốc trùng công thức của Toàn.
- Kênh giữ và giao gói đúng thứ tự.
- Lọc cặp xe theo lưới cho kết quả trùng với duyệt mọi cặp.
- Sổ đơn độc lập với nguồn ngẫu nhiên của thuật toán.
- Va chạm được phát hiện và dừng phiên.

**Hiệu năng:**

| Quy mô | Tốc độ |
|---|---|
| 8 xe, map 11×11 | ~110 lần thời gian thực |
| 40 xe, map 20×20 | ~9 lần thời gian thực |

### 4.3 Cách chạy (trong thư mục `software_v2`)

```powershell
.\run_sim_lab.bat                                              # giao diện
python -m simlab.cli --robots 8 --minutes 5 --noise-level 3 --seed 2
python -m simlab.cli --robots 8 --no-local-avoidance --noise-level 0
python -m simlab.cli --map 20 --robots 40 --target-orders 100  # đo makespan
python -m simlab.cli --robots 8 --fm 2 --pc 0.5 --fc 20        # nhiễu tuỳ chỉnh
python -m simlab.summarize                                     # bảng so sánh các phiên
python -m simlab.tests.test_platform                           # test nền tảng
```

Mỗi phiên tạo hai thư mục:
- `sim_runs/record/<stt>_<ngày>/`: cấu hình, bản đồ, file replay `motion.jsonl.gz`, kết quả, log.
- `sim_runs/DATA/<stt>_<ngày>/`: các file CSV/JSON thống kê.

## 5. Kết quả chạy thử ban đầu

Map 11×11, 8 xe, PSO + CA\*.

| Cấu hình | Nhiễu | Kết quả |
|---|---|---|
| Có tránh va chạm cục bộ | Mức 0 | 3 phút, 57 đơn, **0 va chạm**, 99 lần phanh |
| Có tránh va chạm cục bộ | Mức 6 | 3 phút, 60 đơn, **0 va chạm**, 76 lần phanh |
| **Không** tránh va chạm cục bộ | Mức 0 | **Va chạm sau 16,1 s** (seed 1) và **sau 36,0 s** (seed 2) |
| **Không** tránh va chạm cục bộ | Mức 6 | **Va chạm sau 16,1 s** (seed 1) |

Map 20×20, 40 xe, mức 3, có tránh va chạm cục bộ: 5 phút, 44 đơn, 0 va chạm, 467 lần phanh, **235 lần phá deadlock**.

## 6. Các vấn đề cần giải quyết

### 6.1 [Đã xử lý — xem mục 8] Không nhiễu vẫn va chạm khi tắt tránh va chạm cục bộ

Thiết kế TN1 giả định rằng ở điều kiện lý tưởng, PSO + CA\* tự nó không va chạm. Mô phỏng cho thấy **giả định này không đúng với hệ hiện tại**. Đã lần ra 3 nguyên nhân; cả 3 là tính chất thật của server, mode REAL cũng mắc:

1. **Xe chạy nhanh hơn lịch CA\*.**
   - CA\* tính mỗi hành động mất 20 tick (1 s), nhưng server gửi trọn batch và xe chạy hết tốc lực. Chuỗi F liên tiếp chỉ mất khoảng 12 tick/ô.
   - Xe đến ô sớm hơn lịch đã đặt. Ví dụ seed 1: ESP8 tới sớm khoảng 50 tick và húc đuôi ESP4 đang quay tại ô (10,4).
2. **CA\* cho phép "bám góc".**
   - Với `CA_FOLLOW_GAP_CELLS = 1`, xe A vừa rời một ô theo hướng ngang thì xe B có thể vào ngay ô đó từ hướng vuông góc.
   - Trên lưới thì hợp lệ, nhưng thân xe dài 10 cm trong ô 15 cm và điểm định vị lệch về đuôi, nên giữa chừng đầu xe B chạm đuôi xe A.
   - Đã kiểm tra: chỉnh vật lý để thời gian khớp đúng kế hoạch thì vẫn va chạm.
3. **`FleetManager._attempt_escape` (thoát kẹt) đặt chỗ sai đơn vị thời gian.**
   - Hàm này ghi đặt chỗ theo "1 tick mỗi hành động" (di sản của chế độ mô phỏng cũ, khi `action_ticks = 1`) và chỉ kiểm tra 2–3 tick tới.
   - Ở mode REAL mỗi hành động là 20–30 tick, nên xe được cho thoát kẹt có thể lao vào ô xe khác đã đặt.
   - Đã kiểm tra: thêm khoảng cách bám đuôi 2 ô vẫn va chạm vì nguyên nhân này.

**Hai hướng đi (đã chọn (b), áp dụng CHỈ trong mô phỏng — mục 8):**

- **(a) Giữ nguyên hệ.**
  - TN1 cho kết luận: tránh va chạm cục bộ là bắt buộc ngay cả khi không nhiễu, và nhiễu làm tình hình xấu hơn.
  - Vì cấu hình A va chạm rất sớm, chỉ số chính của A sẽ là **thời gian tới va chạm đầu tiên**.
- **(b) Sửa 3 nguyên nhân để PSO + CA\* tự an toàn khi lý tưởng**, rồi làm TN1 như thiết kế ban đầu.
  - Cách sửa: đồng bộ thời gian thực thi với kế hoạch hoặc hiệu chỉnh thời lượng từng loại hành động; cấm bám vào ô vừa rời; sửa đơn vị thời gian của thoát kẹt.
  - Nếu sửa vào code dùng chung thì **mode REAL cũng đổi**; vì vậy bản sửa được đặt riêng trong `simlab/safe_planning.py`.

### 6.2 [Chưa làm] Cài thuật toán Liu et al. 2021 cho TN2

Phải cài đầy đủ, đúng như bài báo:

| Thành phần | Nội dung |
|---|---|
| Chia sector | Mỗi sector đúng 1 giao lộ; giữa hai sector kề nhau có đúng 1 lối vào và 1 lối ra một chiều (tiêu chí C6–C8). Map 11×11 chia tự nhiên được thành 16 sector 3×3 |
| Dự báo lưu lượng | Phương trình (1)–(4): xác suất vị trí từng xe, số xe mỗi sector, xác suất trễ của sector |
| Độ nóng sector | Phương trình (5) và trọng số cạnh (6) |
| Đường cấp sector | A\* trên đồ thị thời gian mở rộng FTEN (Algorithm 1). Lập lại khi số sector đông `> β·Ns` |
| Lập đường trong sector | CA\* cục bộ (kết hợp tìm kiếm theo xung đột CBS), lập lại liên tục, mỗi lần xe đi 1 bước. Ràng buộc `q(k) ≠ q'(k)` và `q(k+1) ≠ q'(k)` (không bám vào ô xe khác vừa rời) |
| Lối vào sector | Hệ đặt chỗ lối vào giữa các sector |
| Mất kết nối | Cơ chế K-step: xe mất kết nối đi tiếp tối đa K bước theo kế hoạch cũ; vùng K bước bị đóng với xe khác |
| Giao đơn | Cho xe rảnh gần nhất |
| Tham số | ε = 0,5, H = 40, α = β = 0,3, K = 3 |

Các điểm cần thống nhất khi chuyển bài báo sang nền tảng của mình (bài báo dùng mô hình rời rạc: mỗi bước mọi xe đi 1 ô, không tính thời gian quay):

- Map của mình đặt trạm nhận / ô giao **ngay trên làn đường**, nên tiêu chí C8 (luôn có đường không đi qua trạm) không thỏa hoàn toàn.
- Xe của mình phải quay đầu (L/R mất 1 s), nên CA\* cục bộ của Liu cần trạng thái có hướng xe.
- Thực thi "mỗi bước 1 ô" trên nền tảng liên tục: lập lại kế hoạch khi xe sắp xong bước hiện tại. Robot đã hỗ trợ nối lệnh F khi đang chạy, để Liu không bị chậm oan.
- Thời điểm đơn mới xuất hiện ở mỗi trạm phải giống hệ của nhóm (dùng chung `orders.py`).

### 6.3 [Cần thiết kế] Kịch bản chi tiết cho TN1 và TN2

| Hạng mục | Câu hỏi cần chốt |
|---|---|
| Quy mô | Kích thước map, số xe (ví dụ 8 / 16 / 24 / 40), thời lượng mỗi phiên |
| Lặp lại | Số seed mỗi cấu hình (bài báo dùng 5 lần lặp, báo trung bình và độ lệch chuẩn) |
| Đơn vị đo | Đo theo thời gian cố định, hay theo số đơn cố định (makespan) |
| Phiên dừng sớm | Phiên dừng ở va chạm đầu tiên thì so sánh thế nào giữa phiên dừng sớm và phiên chạy đủ |
| Tự động hoá | Cần viết script chạy hàng loạt (cấu hình × mức nhiễu × seed) và tổng hợp ra bảng/biểu đồ |

### 6.4 [Ghi nhận] Nghẽn ở mật độ cao

40 xe trên map 20×20: chỉ 44 đơn trong 5 phút, 235 lần phá deadlock. Đây là hành vi của thuật toán hiện tại ở mật độ cao. Cần cân nhắc dải số xe cho thực nghiệm; có thể là một điểm so sánh với Liu, vì thuật toán của họ hướng tới cân bằng lưu lượng.

### 6.5 [Ghi nhận] Giới hạn của nền tảng

- Thông số vật lý lấy theo Toàn (25 cm/s, gia tốc 200 cm/s², quay 90°/s), **không phải** thông số firmware thật (quay 300°/s, gia tốc 150 cm/s²). Phù hợp mục tiêu so sánh thuật toán, nhưng không dùng để khẳng định thời gian tuyệt đối của hệ thật.
- Khi nhận `!B`, xe dừng ngay tại chỗ (như Toàn); sau `!K` xe tăng tốc lại từ 0.
- Motion delay được áp ở đầu mỗi hành động (mỗi ô / mỗi lần quay), tương ứng "mỗi bước thời gian" của bài báo.
- Không mô phỏng gateway, ESP-NOW hay mất gói lẻ; chỉ có mất kết nối theo mô hình của bài báo.

## 7. Lưu ý cho người cùng làm

- **File dùng chung đã sửa ngoài `simlab/`:**
  - `algorithms/local_avoidance.py` (mới);
  - `comms/serial_gateway.py` (ủy quyền cho module mới, đã chứng minh tương đương);
  - `core/fleet_manager.py`, `algorithms/coop_astar.py`, `algorithms/pso_allocator.py`: chỉ các móc thống kê và tối ưu cho map lớn, đã chứng minh tương đương với bản gốc.
- **Không sửa code dùng chung (`core/`, `algorithms/`, `comms/`, `config/`) để phục vụ mô phỏng.** Mọi thay đổi chỉ dành cho mô phỏng đặt trong `simlab/`: lớp con (`safe_planning.py`) hoặc thay trên đối tượng khi chạy (`orders.py`, `system_ours.py`).
- **Trước khi đổi logic**, chạy lại `python -m simlab.tests.test_platform` và `python -m simlab.tests.test_planning_safety`, rồi so kết quả trước/sau trên cùng seed.
- **Ngoài phạm vi mô phỏng:** bản vá firmware cho lỗi xe trôi khi nhận `!B` ở đầu lệnh F (robot đang chạy chuỗi F) vẫn chưa nạp lên robot thật.

## 8. Cập nhật 17/10/2026 — Sửa an toàn CA\* cho TN1 (chỉ trong mô phỏng)

Đã chọn hướng (b) ở mục 6.1. Bản sửa ban đầu được viết thẳng vào code dùng chung, làm **mode REAL cũng đổi** (đáng chú ý: `SerialGateway.pump_queues` gửi từng lệnh một). Theo yêu cầu "chỉ đổi trên mô phỏng, không động vào mode REAL", bản sửa đã được **chuyển nguyên văn** sang `simlab/`, còn code dùng chung trả về như trước.

### 8.1 Nội dung bản sửa (`simlab/safe_planning.py` + `simlab/system_ours.py`)

| Nguyên nhân (mục 6.1) | Cách sửa trong mô phỏng |
|---|---|
| 1. Xe chạy nhanh hơn lịch CA\* | Gateway mô phỏng gửi **từng hành động** F/L/R; hành động kế chỉ gửi khi đã hết slot `action_ticks` kể từ lần gửi trước (`dispatch_not_before`). `FleetManager` không xử lý xe trước thời điểm đó. Vật lý robot không đổi |
| 2. Bám góc vào ô vừa rời | Khoảng cách bám đuôi = 2 ô; CA\* giữ cả **ô xuất phát** suốt thời gian di chuyển; giữ **ô đích cuối đường** (`terminal_holds`) tới khi xe được lập kế hoạch mới; không nhận đích còn đặt chỗ tương lai của xe khác |
| 3. Thoát kẹt đặt chỗ 1 tick/lệnh | `_attempt_escape` dùng chính `find_path_space_time` + `reserve_path`; không huỷ đường đã cam kết; chỉ thoát kẹt khi xe không còn lệnh |
| Thêm | Dọn đặt chỗ thuần theo thời gian, không xoá lượt quay lại một ô trong tương lai |

- **Cài đặt:** `SafeCooperativePlanner(CooperativePlanner)` và `SafeFleetManager(FleetManager)`. Các phương thức được chép nguyên văn từ bản sửa; code mode REAL không đổi.
- **Bật / tắt:** mặc định **bật** (`safe_planning = true`).
  - Dòng lệnh: `--real-planner` để chạy CA\* mode REAL chưa sửa (đối chứng).
  - Giao diện: ô chọn "Lập kế hoạch an toàn".

### 8.2 Kiểm chứng

| Kiểm tra | Kết quả |
|---|---|
| Bản tách sang `simlab` so với bản sửa ban đầu, 9 kịch bản (seed 1–5 không nhiễu; mức 3 và 6, có/không tránh va chạm cục bộ) | **Từng frame replay giống hệt** |
| Mode REAL: `FleetManager`/CA\* so với bản gốc v2, 5 kịch bản PSO/Hungarian/greedy | Khớp tuyệt đối từng tick |
| Mode REAL: tầng phanh so với bản trước khi tách module, 180 kịch bản | Khớp tuyệt đối |
| Mode REAL: `SerialGateway.pump_queues` | Giống hệt từng dòng bản gốc (gửi trọn batch) |
| `config/settings.py` | `CA_FOLLOW_GAP_CELLS = 1` như cũ |
| `test_planning_safety` | 7/7 đạt (thêm 1 test khẳng định CA\* mode REAL không đổi) |
| `test_platform` | 8/8 đạt |

### 8.3 Kết quả sau khi sửa

Map 11×11, 8 xe, PSO + CA\* an toàn.

| Cấu hình | Nhiễu | Seed | Thời lượng | Đơn giao | Va chạm |
|---|---|---|---|---|---|
| Không tránh va chạm cục bộ | Mức 0 | 1 / 2 / 3 / 4 / 5 | 300 s | 79 / 85 / 87 / 85 / 80 | Không |
| Không tránh va chạm cục bộ | Mức 3 | 1 | 120 s | 32 | Không |
| Không tránh va chạm cục bộ | Mức 6 | 2 | — | 10 | **Có**, tại 32,9 s (ESP1 ↔ ESP2) |
| Có tránh va chạm cục bộ | Mức 3 | 1 | 120 s | 29 | Không (28 lần phanh) |
| Có tránh va chạm cục bộ | Mức 6 | 3 | 120 s | 30 | Không (40 lần phanh) |

Đây đúng là bức tranh TN1 cần: **lý tưởng thì CA\* tự an toàn; có nhiễu thì cần tránh va chạm cục bộ**.

Đối chứng: CA\* mode REAL chưa sửa (`--real-planner`), không tránh va chạm cục bộ, mức 0, seed 1 → va chạm tại 16,1 s, giống mục 5.

### 8.4 Lưu ý

- Bản sửa chưa được đưa vào mode REAL và chưa kiểm chứng trên robot thật. Muốn đưa vào hệ thật thì phải quyết riêng; khi đó cần đo lại thông lượng, vì gửi từng lệnh làm xe dừng ở mỗi ô.
- Khi có nhiễu hoặc thời gian thực thi vượt slot, kế hoạch vẫn có thể lệch. Đó chính là đối tượng đánh giá của TN1, không phải cam kết an toàn tuyệt đối.
- Các phiên gỡ lỗi trong `sim_runs/` từ ngày 17/10 trở về trước chỉ để tham khảo, **không dùng làm số liệu chính thức**.
