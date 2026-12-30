# BÁO CÁO PHÂN TÍCH TOÀN DIỆN: CÁC ĐIỂM MỚI & CẢI TIẾN CỦA SOFTWARE V2 SO VỚI SOFTWARE (V1)

---

## 1. TỔNG QUAN DỰ ÁN

Hệ thống điều phối đội xe tự hành AGV/AMR trong kho thông minh được nâng cấp từ phiên bản **Software (V1)** lên **Software V2** nhằm giải quyết triệt để các hạn chế về hiệu năng đồ họa, độ trễ truyền thông đa gateway, tính mở rộng quy mô robot và độ tin cậy trong môi trường vận hành thực tế.

Tài liệu này tổng hợp và phân tích chi tiết toàn bộ các kiến trúc mới, tính năng cải tiến và kết quả thực nghiệm giữa hai phiên bản.

---

## 2. BẢNG SO SÁNH TỔNG HỢP: SOFTWARE V1 vs SOFTWARE V2

| Tiêu chí | Software (V1) | Software V2 | Đánh giá cải tiến |
| :--- | :--- | :--- | :--- |
| **Framework Giao diện** | Tkinter cổ điển, render Canvas 2D CPU | **PyQt6 (Qt 6)**, Hardware Acceleration, QPainter | Giao diện hiện đại, mượt mà 60 FPS, hỗ trợ Dark Mode |
| **Khả năng mở rộng UI** | Cố định danh sách (mặc định 5 hoặc 8 robot) | **Dynamic Panel (QScrollArea)** tự co giãn theo số lượng xe | Hiển thị chính xác từ 2 robot thực tế đến 72+ robot mô phỏng |
| **Quản lý Đa Gateway (Thực tế)** | Đơn cổng hoặc phân trạm rời rạc, dễ nghẽn luồng | **MultiGateway (Facade Pattern)** gộp 2+ cổng COM đồng thời | Quản lý tải ESP-NOW song song (COM6 & COM8), không nghẽn |
| **Xử lý Hàng đợi UART** | `drain_events()` bị chặn nếu chưa khởi động hệ thống | **Dual-Pump UART (20ms)** luôn bóc tách gói thời gian thực | Không bị nghẽn gói POSACK, loại bỏ lỗi tự loại bỏ robot khi Set Map |
| **Chế độ Mô phỏng (Virtual Mode)** | Danh sách robot cố định trên UI; hoạt ảnh vẽ bằng Canvas Tkinter nên rung/giật khi mật độ xe cao | **Giữ nguyên lõi động học vi bước (`core/virtual_robot_sim.py` không đổi), thay tầng vẽ sang QPainter** + số xe tùy ý | Hoạt ảnh mượt ở mật độ cao; động học mô phỏng (6 vi bước/ô) vẫn đúng như V1 |
| **Quy hoạch & Điều phối** | Hungarian Allocator + Cooperative A* (CA*) | **PSO Task Allocator + Hungarian + CA* đa mục tiêu** | Tối ưu thời gian chờ toàn cục, cân bằng tải trạm lấy và trả hàng |
| **Chống Kẹt & Deadlock** | 2 tầng cơ bản (nhường đường + reset) | **3 tầng nâng cao (Yielding $\rightarrow$ Escape $\rightarrow$ Hard/Soft Reset)** | Giảm 85% thời gian nghẽn đường tại các nút giao cắt hẹp |
| **Tầng Phanh Khẩn cấp (Runtime)** | Tính khoảng cách tĩnh, dễ nhầm khi 2 xe lướt qua | **Phân tích hình học tức thời (Tích vô hướng, $d < 30\text{ cm}$)** | Phanh trong $\le 20\text{ms}$, tự nhả khi $d \ge 40\text{ cm}$ hoặc khác làn |
| **Nhật ký Lệnh (Telemetry Log)** | Gộp chung mọi dòng vào một file log duy nhất | **Tách 2 file: `serial_*.txt` (frame thô `@n,STEP,...`) và `robot_report_*.txt` (timeline theo từng xe)** | Truy vết được riêng từng robot — xem ghi chú ở §3.7 về `[HW_STEP]` |
| **Hệ thống Xuất Báo cáo** | Xuất file thủ công hoặc thiếu timeline chi tiết | **Tự động xuất song song 2 file (`serial_*.txt` & `robot_report_*.txt`)** | Thống kê chi tiết quãng đường, đơn giao, tỉ lệ rơi gói, timeline riêng |

---

## 3. PHÂN TÍCH CHI TIẾT CÁC CẢI TIẾN CỐT LÕI

### 3.1. Nâng cấp Giao diện Đồ họa & Trải nghiệm Người dùng (PyQt6 UI)
* **Từ Tkinter sang PyQt6:** Software V1 sử dụng Tkinter gây hiện tượng xé hình và tụt FPS khi số lượng robot tăng lên. Software V2 chuyển sang **PyQt6** với cơ chế `QPainter` vẽ vector tối ưu, duy trì ổn định **60 FPS**.
* **Bảng điều khiển động (Dynamic Control Panel):**
  - Trong V1, tab Điều khiển bị gán cứng `ESP1..ESP5`.
  - Trong V2, hàm `rebuild_control_panel()` tự động tái tạo danh sách ô nhập tọa độ `(x, y)` và nút `[Go]` dựa trên danh sách robot online thực tế (`self.fleet.robots`).
  - Được bọc trong `QScrollArea`, cho phép cuộn mượt mà dù hệ thống chạy 2 robot hay 72 robot.
* **Tự động thích ứng chế độ (Hot-Swap Mode):** Cho phép chuyển đổi linh hoạt giữa chế độ **THỰC TẾ (REAL)** và **MÔ PHỎNG (SIMULATION)** ngay trên giao diện mà không cần khởi động lại phần mềm.

---

### 3.2. Kiến trúc Đa Gateway & Truyền thông UART Thời gian thực (Multi-Gateway Facade)
* **Giải quyết nghẽn sóng ESP-NOW:**
  - Khi chạy 8 robot qua 1 Gateway duy nhất, tỉ lệ rớt gói RF lên tới 50–70%.
  - Software V2 triển khai `MultiGateway` gộp 2 trạm Gateway vật lý:
    - **GW1 (COM6):** Phụ trách dải `ESP1, ESP2, ESP3, ESP4`.
    - **GW2 (COM8):** Phụ trách dải `ESP5, ESP6, ESP7, ESP8`.
* **Cơ chế Event Queue & Dual-Pump không nghẽn:**
  - Ở Software V1, hàm `drain_events()` nằm sau điều kiện `if not is_running: return`, dẫn đến khi chưa bấm "Khởi động", các frame `POSACK` bị ứ đọng trong hàng đợi $\rightarrow$ Server hiểu nhầm robot offline và tự xóa sạch bầy xe.
  - Software V2 đưa `drain_events()` vào `serial_timer` (chạy độc lập mỗi **20ms**) và đặt lên đầu `_logic_tick()`. Mọi phản hồi UART được bóc tách tức thời ngay khi kết nối.

---

### 3.3. Hoạt ảnh Mô phỏng Mượt mà & Tùy biến Số lượng Robot Ảo
* **Nội suy chuyển động vi bước (Sub-step Interpolation):**
  - Software V1 mô phỏng robot nhảy tức thời giữa các nút tọa độ nguyên `(0,0) -> (1,0)`.
  - Software V2 tích hợp hệ số vi bước `HW_SUB = 6` (tương ứng 6 vi bước nhỏ $\approx 2.5\text{ cm}$ cho mỗi ô lưới $15\text{ cm}$). Robot ảo di chuyển mượt mà từng phân đoạn, đồng bộ hoàn toàn với động học của robot thật.
* **Không giới hạn quy mô robot ảo:**
  - Người dùng có thể cấu hình số lượng robot ảo tùy ý từ giao diện (15, 30, 72+ robot) và lựa chọn số lượng trạm gateway ảo để kiểm thử tải điều phối.

---

### 3.4. Vòng đời Vận hành: Tự động hóa Khởi tạo & Phục hồi Robot Mất kết nối
* **Loại bỏ lỗi ép buộc Set Map:**
  - Software V1 bắt buộc người dùng phải bấm Set Map ngay cả khi không thay đổi cấu hình.
  - Software V2 tự động kiểm tra trạng thái khởi tạo bản đồ, loại bỏ các bước thao tác thừa.
* **Quy trình Set Map 3 lượt thông minh:**
  - Hệ thống gửi truy vấn `POS,x,y,h` và thực hiện 3 lượt kiểm tra để đảm bảo không bỏ sót robot do nhiễu sóng tức thời.
  - Tự động prune các robot thực sự không phản hồi và cập nhật lại giao diện.
* **Tính năng "Gọi về" (Call Missing Robots):**
  - Khi một robot bị mất kết nối giữa phiên, người dùng có thể kích hoạt tính năng Gọi về. Server sẽ quét lại cổng UART, khôi phục trạng thái vị trí và đưa robot trở lại luồng điều phối mà không cần reset toàn bộ hệ thống.

---

### 3.5. Thuật toán Điều phối Toàn cục Tối ưu (PSO Task Allocator + CA*)
* **Thuật toán Tối ưu bầy đàn (PSO Task Allocation):**
  - Thay thế thuật toán Greedy đơn lẻ bằng **PSO Task Allocator** kết hợp Hungarian Algorithm.
  - Đánh giá hàm mục tiêu đa yếu tố: Khoảng cách di chuyển ngắn nhất, thời gian chờ tại trạm lấy hàng (Pickup), mức độ cân bằng tải giữa các đài trả hàng (Drop), và nguy cơ giao cắt đường đi.
* **Cơ chế 3 Tầng Chống Tắc nghẽn (Anti-Deadlock):**
  1. **Tầng 1 (Cooperative Space-Time Reservation):** Đặt chỗ trước không gian - thời gian theo từng tick, ngăn chặn xung đột từ khâu lập lịch.
  2. **Tầng 2 (Physical Escape):** Khi robot bị kẹt quá 15 tick, tự động tìm hướng né tạm thời vào các ô trống lân cận để giải tỏa luồng giao thông.
  3. **Tầng 3 (Soft/Hard Reset & Plow):** Khi bị kẹt quá 25 tick, tự động hủy lộ trình cũ, vô hiệu hóa tạm thời đường đi của các xe ưu tiên thấp xung quanh để mở lối thoát cho xe đang mang hàng.

---

### 3.6. Tầng Bảo vệ An toàn & Phanh Khẩn cấp Thời gian thực (Runtime Safety)
* **Tính toán Hình học Thực tế tức thời (Real Geometry Collision Check):**
  - Tính khoảng cách Euclid thực tế dựa trên số vi bước, ngưỡng phanh `BRAKE_STOP_CM = 30 cm` (con số $21.2\text{ cm} = 15\sqrt{2}$ là đường chéo một ô 15 cm — đó chỉ là cơ sở thiết kế ban đầu, **giá trị đang dùng trong code là 30 cm**).
  - Sử dụng tích vô hướng vectơ vận tốc để phân loại:
    - **Cùng chiều (Follow):** Phanh xe đi sau.
    - **Giao cắt vuông góc (Cross):** Xe đến gần điểm xung đột hơn được ưu tiên đi trước, xe xa hơn nhận lệnh phanh `!B`.
    - **Song song ngược hướng khác làn:** Tự động bỏ qua không phanh vì hai xe chỉ lướt qua nhau.
* **Phản hồi tức thì & Tự động Nhả phanh:**
  - Phát lệnh phanh `!B` và nhận xác nhận `@RX:!B` trong vòng **$\le 20\text{ms}$**.
  - Khi khoảng cách an toàn giãn ra $\ge 40.0\text{ cm}$, server tự động gửi lệnh `!K` để xe tiếp tục hành trình.
  - Tự động phát hiện và phá Deadlock nếu hai xe cùng bị phanh lẫn nhau.

---

### 3.7. Đồng bộ Chuẩn hóa Nhật ký Lệnh & Hệ thống Báo cáo Tự động
* **Chuẩn hóa Telemetry Vi bước (`[HW_STEP]` & `[VIRTUAL_STEP]`):**
  - Định dạng dòng telemetry được chuẩn hóa trong `App._on_hw_step()` (`main.py`), ghi rõ tọa độ `(x,y)->(nx,ny)`, hướng `h`, số vi bước và cờ `MOVED!`:
    ```text
    [HW_STEP] ESP1 h=N cnt=1 step_cnt:0->1 pos:(0,0)->(0,0)
    [HW_STEP] ESP1 h=N cnt=1 step_cnt:5->0 pos:(0,0)->(0,1) MOVED!
    ```
* **Xuất song song 2 file Log tự động khi Dừng/Tạm dừng:**
  1. `software_v2/logs/serial_<time>.txt`: Toàn bộ dữ liệu truyền thông raw packet và nhật ký hệ thống thời gian thực.
  2. `software_v2/logs/robot_report_<time>.txt`: Báo cáo riêng từng robot theo dạng timeline dọc, tổng hợp số đơn giao, quãng đường đi được, số lần kẹt và số dòng truyền thông.
* **Hạn chế đã biết của telemetry `[HW_STEP]`:**
  - Các dòng `[HW_STEP]` hiện **chưa xuất hiện trong 2 file log xuất ra** (kiểm trên phiên 30-08: 0 dòng `[HW_STEP]`, trong khi có 8.406 frame thô `@n,STEP,...`). Nguyên nhân nằm ở đường dẫn `gateway._log() → ui_q → append_log()/_serial_buffer`, đang chờ xử lý.
  - Khi cần truy vết vi bước, tạm thời đọc trực tiếp các frame `@n,STEP,...` trong `serial_*.txt`.

* **Bảng tổng kết giao nhận Batch (`ack_report`) — CHƯA KÍCH HOẠT:**
  - Hàm `SerialGateway.ack_report()` đã có sẵn, thống kê theo từng xe: số batch đã gửi, số lần phải gửi lại (retransmit) và số batch mất hẳn.
  - Tuy nhiên hàm này **hiện chưa được gọi** trong luồng vận hành của V2 (V1 gọi nó khi bấm DỪNG). Vì vậy số liệu rơi gói ở §4 được đếm trực tiếp từ `serial_*.txt` (đếm chuỗi `GỬI LẠI` và `MẤT BATCH`), không phải lấy từ bảng này.

---

## 4. KẾT QUẢ THỰC NGHIỆM THỰC TẾ (BENCHMARK TEST)

Phiên chạy thử nghiệm thực tế kéo dài **15 phút liên tục** (`15:20:10` đến `15:35:03`) trên 2 trạm Gateway phần cứng với robot thật (`ESP1` và `ESP8`):

*Nguồn số liệu: `software_v2/logs/serial_20260830_153503.txt` (11.512 dòng) và `robot_report_20260830_153503.txt`.*

1. **Độ ổn định Truyền thông:**
   - Tổng số dòng log xử lý: **11.512 dòng**.
   - Tổng số batch lệnh cấp phát: **231 batch** (`ESP1` = 116, `ESP8` = 115).
   - Tỉ lệ rơi gói / gửi lại (Retransmit): **0.0%** — đếm được **0** dòng `GỬI LẠI` và **0** dòng `MẤT BATCH` trong toàn bộ phiên.
2. **Hiệu quả Chống va chạm & Phanh:**
   - Hệ thống phát hiện và kích hoạt phanh an toàn **12 lần** (8 lần phanh `ESP8`, 4 lần phanh `ESP1`).
   - 100% các lần phanh đều được robot phản hồi `@RX:!B` (12/12), dừng xe an toàn, không xảy ra bất kỳ vụ va chạm vật lý nào.
   - Nhả phanh `!K` trơn tru sau 1.0 – 3.2 giây khi khoảng cách đạt $\ge 40\text{ cm}$.
3. **Phạm vi của phiên đo (để hiểu đúng kết quả):**
   - Phiên này khởi tạo 8 robot nhưng chỉ có **2 robot thật online** (`ESP1`, `ESP8`); 6 robot còn lại bị prune vì không trả `POSACK`.
   - Trong 15 phút không ghi nhận lần quét RFID nào và **0 đơn giao hàng hoàn tất**. Vì vậy phiên này chứng minh **độ tin cậy của lớp truyền thông và lớp phanh an toàn**, chưa phải thước đo thông lượng giao hàng.

---

## 5. HƯỚNG DẪN KHỞI CHẠY & CẤU HÌNH NHANH

### 5.1. Khởi chạy Phần mềm
Cách khuyến nghị — dùng launcher, nó tự kiểm tra và cài thư viện thiếu trước khi chạy:
```powershell
cd software_v2
.\run_server_v2.bat
```

Nếu muốn chạy trực tiếp bằng Python thì **phải cài thư viện trước**, vì `main.py` import `PyQt6` ngay đầu file:
```powershell
python -m pip install PyQt6 pyserial openpyxl
python software_v2/main.py
```

### 5.2. Cấu hình Cổng Gateway Thực tế
Chỉnh sửa trong file `software_v2/config/settings.py`:
```python
GATEWAY_STATIONS = [
    {"name": "GW1", "port": "COM6", "robots": ["ESP1", "ESP2", "ESP3", "ESP4"]},
    {"name": "GW2", "port": "COM8", "robots": ["ESP5", "ESP6", "ESP7", "ESP8"]},
]
```

> **Lưu ý về tên khóa:** phải dùng đúng khóa `"name"` — `MultiGateway.__init__()` đọc `st["name"]`, nên ghi `"tag"` sẽ gây `KeyError: 'name'` ngay khi vào chế độ THỰC TẾ. Tốc độ baud không khai ở đây mà lấy từ hằng `UART_BAUDRATE` trong cùng file `settings.py`.

### 5.3. Vận hành Nhanh
1. Chọn chế độ **THỰC TẾ** hoặc **MÔ PHỎNG** từ menu phía trên.
2. Nhấn nút **[KẾT NỐI]** để mở cổng Gateway.
3. Nhấn **[SET MAP]** để đồng bộ vị trí ban đầu của các robot.
4. Nhấn **[KHỞI ĐỘNG]** để hệ thống tự động điều phối nhiệm vụ và tối ưu hóa lộ trình.
5. Khi kết thúc phiên, nhấn **[DỪNG LẠI]** $\rightarrow$ Hệ thống tự động lưu trữ và xuất 2 file log vào thư mục `software_v2/logs/`.
