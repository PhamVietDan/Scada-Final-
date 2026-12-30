# Hệ thống điều phối đội xe AGV trong kho

Phần mềm giám sát và điều phối nhiều robot AGV lấy hàng từ kho và giao đến trạm sản xuất: phân nhiệm vụ bằng PSO, tìm đường bằng Cooperative A\*, tránh va chạm và xử lý kẹt xe. Có thể chạy với robot ảo, robot trong Gazebo hoặc robot thật.

![Giao diện điều phối](docs/dashboard.png)

![Kho hàng trong Gazebo](docs/gazebo.png)

## Chọn cách chạy

| Cách chạy | Hệ điều hành | Cần thêm |
|---|---|---|
| [Phần mềm điều phối](#1-phần-mềm-điều-phối) | Windows, Ubuntu | Python 3 |
| [Mô phỏng Gazebo](#2-mô-phỏng-gazebo) | Ubuntu 24.04 | ROS 2 Jazzy, Gazebo Harmonic |
| [SimLab](#3-simlab) (thực nghiệm thuật toán) | Windows, Ubuntu | Python 3 |

Đã chạy thử với Python 3.12 trên Ubuntu 24.04.

## 1. Phần mềm điều phối

### Ubuntu

```bash
sudo apt update
sudo apt install -y git python3-venv libxcb-cursor0

git clone https://github.com/PhamVietDan/Scada-Final-.git
cd Scada-Final-
python3 -m venv .venv-linux
.venv-linux/bin/pip install -r requirements.txt

.venv-linux/bin/python main.py
```

Giữ đúng tên thư mục `.venv-linux`, vì phần Gazebo tìm PyQt6 ở đó.

### Windows

Cài [Python](https://www.python.org/downloads/) (chọn **Add python.exe to PATH**), sau đó:

```powershell
git clone https://github.com/PhamVietDan/Scada-Final-.git
cd Scada-Final-
python -m pip install -r requirements.txt
python main.py
```

Hoặc bấm đúp `run_server_v2.bat`.

### Sử dụng

1. Phần mềm mở ở chế độ **Ảo** với bản đồ `map scada.json` và 8 robot.
2. Bấm **Khởi động** để bắt đầu điều phối.
3. **Dừng Khẩn Cấp** dừng cả đội; bấm lần nữa để chạy tiếp.
4. **Thiết kế bản đồ** mở trình vẽ bản đồ: đường đi, trạm nhận, ô trả, trạm sạc, vùng cấm.

Nhật ký và KPI của mỗi phiên được lưu trong `logs/`.

### Robot thật

Khai báo cổng nối tiếp của từng gateway ESP32 ở `GATEWAY_STATIONS` trong `config/settings.py` (ví dụ `COM6` trên Windows, `/dev/ttyUSB0` trên Ubuntu), rồi chuyển sang chế độ **Thực** trên giao diện. Mã nguồn firmware của robot không nằm trong repo này.

## 2. Mô phỏng Gazebo

Giao diện điều phối ở trên điều khiển robot trong Gazebo thay cho robot ảo. Robot nhận thùng từ kệ, chở đi và đặt xuống trạm trả.

**Bước 1.** Làm xong phần cài đặt Ubuntu ở [mục 1](#ubuntu).

**Bước 2.** Cài ROS 2 Jazzy theo [hướng dẫn chính thức](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html), rồi cài Gazebo và công cụ build:

```bash
sudo apt install -y ros-jazzy-ros-gz python3-colcon-common-extensions
```

**Bước 3.** Chạy. Script tự build ở mỗi lần chạy:

```bash
./run_gazebo.sh
```

Chờ terminal báo `8 robot đã vào vị trí`, rồi bấm **Khởi động** trên giao diện. Nhấn `Ctrl+C` để tắt.

### Tham số

Ví dụ: `./run_gazebo.sh robot_count:=4 autostart:=true`

| Tham số | Mặc định | Ý nghĩa |
|---|---|---|
| `robot_count` | `8` | Số robot, từ 1 đến 20 |
| `map` | `map scada.json` | File bản đồ |
| `autostart` | `false` | Tự khởi động khi robot sẵn sàng |
| `gui` | `true` | Mở cửa sổ Gazebo; đặt `false` cho máy yếu |
| `sim` | `gazebo` | Đặt `kinematic` để chạy không cần Gazebo |
| `linear_speed` | `0.6` | Tốc độ tối đa (m/s) |
| `lidar` | `false` | Gắn LiDAR 2D cho robot |
| `domain_id` | `77` | `ROS_DOMAIN_ID` riêng của mô phỏng |

### Xem topic ROS 2

Mô phỏng dùng ROS domain riêng để không gửi nhầm lệnh sang robot thật cùng mạng. Trong terminal khác, đặt cùng cấu hình trước khi dùng lệnh `ros2`:

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=77 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset CYCLONEDDS_URI
ros2 topic list
```

## 3. SimLab

Nền tảng mô phỏng để so sánh các thuật toán, có giao diện và dòng lệnh. Trên Ubuntu:

```bash
.venv-linux/bin/python sim_lab.py
.venv-linux/bin/python -m simlab.cli --robots 8 --minutes 5 --seed 2
```

Trên Windows, thay `.venv-linux/bin/python` bằng `python`. Kết quả lưu trong `sim_runs/`. Xem thêm [simlab/README.md](simlab/README.md).

## Lỗi thường gặp

| Hiện tượng | Cách xử lý |
|---|---|
| `ensurepip is not available` khi tạo venv | `sudo apt install python3-venv`, xóa `.venv-linux` rồi tạo lại |
| `Could not load the Qt platform plugin "xcb"` | `sudo apt install libxcb-cursor0` |
| `Thiếu PyQt6` khi chạy `run_gazebo.sh` | Tạo `.venv-linux` theo mục 1 |
| `/opt/ros/jazzy/setup.bash: No such file` | Chưa cài ROS 2 Jazzy |
| Gazebo giật hoặc chậm | Thêm `gui:=false`, hoặc `sim:=kinematic` |
| Không nghe còi báo động trên Ubuntu | Còi chỉ phát tiếng trên Windows; Ubuntu chỉ nháy màn hình |

## Cấu trúc thư mục

| Đường dẫn | Nội dung |
|---|---|
| `main.py` | Điểm khởi chạy phần mềm điều phối |
| `core/` | Quản lý đội xe, pin, hàng đợi lệnh, lỗi trạm |
| `algorithms/` | PSO, Hungarian, Cooperative A\*, tránh va chạm |
| `comms/` | Giao tiếp với robot thật và robot ảo |
| `ui/`, `map_editor.py` | Giao diện và trình vẽ bản đồ |
| `config/` | Thông số hệ thống |
| `simlab/`, `sim_runs/` | Nền tảng thực nghiệm và kết quả |
| `ros2_ws/src/agv_gazebo/` | Package ROS 2 cho Gazebo |

## Tài liệu khác

- [Updated_sumary.md](Updated_sumary.md): các cải tiến so với phiên bản 1
- [THUC_NGHIEM_TN1_TN2.md](THUC_NGHIEM_TN1_TN2.md): thực nghiệm thuật toán
- [HUONG_DAN_BUILD_GAZEBO.md](HUONG_DAN_BUILD_GAZEBO.md): cách đưa một phần mềm Python lên ROS 2 và Gazebo
