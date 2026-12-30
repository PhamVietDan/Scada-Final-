# Hướng dẫn: đưa một phần mềm Python có sẵn lên ROS 2 + Gazebo (digital twin)

Tài liệu này ghi lại **cách dự án này được dựng lên Gazebo**: phần mềm điều phối `HETHONG/`
được bọc thành package ROS 2 `fms_digital_twin` và chạy trên **ROS 2 Jazzy + Gazebo Harmonic**.
Mục đích là để bạn **làm lại y hệt với một thư mục khác**.

Quy ước trong tài liệu:

| Ký hiệu | Trong dự án này | Khi bạn làm với thư mục khác |
|---|---|---|
| `<GOC>` | thư mục chứa `HETHONG/`, `ros2_ws/` | thư mục gốc dự án mới |
| `<APP>` | `HETHONG` (phần mềm gốc, **không sửa**) | thư mục phần mềm của bạn, ví dụ `MYAPP` |
| `<PKG>` | `fms_digital_twin` | tên package mới, ví dụ `myapp_twin` (chữ thường, dấu `_`) |
| `<NS>` | `tb1`, `tb2`, … | namespace của từng robot |

---

## 0. Ý tưởng tổng thể

Không viết lại phần mềm gốc. Chỉ **thay tầng giao tiếp với robot**:

```
Trước:  Phần mềm gốc ──(Serial / ESP-NOW)──> xe thật (firmware ESP32)
Sau:    Phần mềm gốc ──(Gateway ROS 2)──> topic ROS 2 ──> "firmware số" ──> Gazebo
```

Bốn khối cần viết, mỗi khối là 1 file Python trong package:

| Khối | File trong dự án này | Việc nó làm |
|---|---|---|
| Cấu hình chung | `twin_config.py` | Tìm thư mục `<APP>`, đọc bản đồ, quy đổi ô lưới ↔ mét, danh sách robot |
| Sinh thế giới | `world_gen.py` | Từ file bản đồ JSON → file `.sdf` cho Gazebo (sàn, vạch, kệ, tường, robot) |
| Firmware số | `agv_controller.py` | Chạy 1 bản cho mỗi robot: nhận lệnh `F/L/R`, đọc `odom`, xuất `cmd_vel` |
| Gateway + server | `ros2_gateway.py`, `fms_server.py` | Kế thừa gateway gốc của `<APP>`, chạy lõi điều phối trong 1 node ROS 2 |
| Launch | `launch/digital_twin.launch.py` | Sinh world → mở Gazebo → mở cầu nối → mở các node |

Luồng dữ liệu:

```
fms_server ──/<NS>/fms/cmd──> agv_controller ──/<NS>/cmd_vel──> ros_gz_bridge ──> Gazebo (DiffDrive)
fms_server <─/<NS>/fms/event─ agv_controller <─/<NS>/odom──── ros_gz_bridge <── Gazebo (OdometryPublisher)
```

---

## 1. Chuẩn bị máy (làm 1 lần)

Yêu cầu: **Ubuntu 24.04**. Windows thì dùng WSL2 + Ubuntu 24.04.

```bash
# ROS 2 Jazzy (xem đầy đủ: https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
sudo apt install -y software-properties-common curl
sudo add-apt-repository universe
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo $VERSION_CODENAME)_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
sudo apt update
sudo apt install -y ros-jazzy-desktop python3-colcon-common-extensions

# Gazebo Harmonic + cầu nối ROS <-> Gazebo
sudo apt install -y ros-jazzy-ros-gz
```

Kiểm tra:

```bash
source /opt/ros/jazzy/setup.bash
gz sim --versions          # phải ra 8.x (Harmonic)
ros2 pkg prefix ros_gz_sim # phải ra /opt/ros/jazzy
```

---

## 2. Bước 1: phân tích phần mềm gốc trước khi code

Đây là bước quan trọng nhất. Bạn cần tìm ra ba thứ trong `<APP>`:

1. **Điểm vào lõi**: các lớp tạo nên vòng điều phối. Trong `HETHONG`: `FleetManager`,
   planner, allocator (`config/algorithm.py` → `make_algorithm`), vòng lặp mẫu ở
   `core/minimal_runner.py`.
2. **Ranh giới gateway**: lớp gửi lệnh xuống xe và nhận phản hồi. Trong `HETHONG` là
   `comms/virtual_gateway.py` → `VirtualGateway`. Lớp này dùng robot ảo `VirtualRobotSim`.
   Đây là chỗ để **cắm ROS 2 vào**.
3. **Giao thức lệnh/phản hồi**: xe nhận gì và trả lời gì. Trong `HETHONG`: lệnh `F` (tiến 1 ô),
   `L`/`R` (quay 90°), `!B`/`!K` (phanh/nhả), phản hồi `STEP`, `TURN`, `BATCH_DONE`, `ONLINE`.

Ghi các câu trả lời ra giấy. Mọi bước sau đều dựa vào chúng.

> Nguyên tắc: **không sửa một file nào trong `<APP>`**. Chỉ import nó qua `sys.path` và kế thừa lớp.
> Nhờ vậy phần mềm gốc vẫn chạy độc lập trên Windows như trước.

Cũng cần xem **file bản đồ** có những khóa gì. `HETHONG/map/Macdinh.json` có:
`grid_width`, `grid_height`, `cell_cm`, `pickup_nodes`, `delivery_nodes`,
`directed_edges` (`{"from":[x,y],"to":[x,y]}`), `start_poses` (`{"ESP01":[x,y,"N"]}`).

---

## 3. Bước 2: tạo workspace và package

```bash
cd <GOC>
mkdir -p ros2_ws/src && cd ros2_ws/src
source /opt/ros/jazzy/setup.bash
ros2 pkg create <PKG> --build-type ament_python \
  --dependencies rclpy std_msgs geometry_msgs nav_msgs sensor_msgs
cd <PKG>
mkdir -p launch web
rm -rf test        # tuỳ chọn: bỏ test mẫu flake8/pep257
```

Lưu ý: tên package phải đứng **trước** `--dependencies`, nếu không lệnh báo thiếu `package_name`.

Cấu trúc đích, giống hệt dự án này:

```
<GOC>/
├── <APP>/                       # phần mềm gốc, không sửa
├── run_digital_twin.sh          # script 1 lệnh (Bước 9)
└── ros2_ws/
    └── src/<PKG>/
        ├── package.xml
        ├── setup.py
        ├── setup.cfg
        ├── resource/<PKG>       # file rỗng, bắt buộc
        ├── launch/digital_twin.launch.py
        ├── web/index.html       # tuỳ chọn: dashboard
        └── <PKG>/
            ├── __init__.py
            ├── twin_config.py
            ├── world_gen.py
            ├── agv_controller.py
            ├── ros2_gateway.py
            └── fms_server.py
```

### 3.1. `package.xml`

Thêm đủ các phụ thuộc lúc chạy, nhất là `ros_gz_sim` và `ros_gz_bridge`:

```xml
<?xml version="1.0"?>
<package format="3">
  <name><PKG></name>
  <version>0.1.0</version>
  <description>Digital twin cho <APP> tren ROS 2 Jazzy + Gazebo Harmonic</description>
  <maintainer email="you@example.com">you</maintainer>
  <license>MIT</license>

  <exec_depend>rclpy</exec_depend>
  <exec_depend>std_msgs</exec_depend>
  <exec_depend>geometry_msgs</exec_depend>
  <exec_depend>nav_msgs</exec_depend>
  <exec_depend>sensor_msgs</exec_depend>
  <exec_depend>launch</exec_depend>
  <exec_depend>launch_ros</exec_depend>
  <exec_depend>ament_index_python</exec_depend>
  <exec_depend>ros_gz_sim</exec_depend>
  <exec_depend>ros_gz_bridge</exec_depend>

  <export>
    <build_type>ament_python</build_type>
  </export>
</package>
```

### 3.2. `setup.py`

Hai chỗ hay quên: `data_files` phải cài **launch** và **web**, còn `entry_points` phải khai báo
từng node.

```python
from glob import glob
from setuptools import setup

package_name = '<PKG>'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/web', glob('web/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={
        'console_scripts': [
            'fms_server = <PKG>.fms_server:main',
            'agv_controller = <PKG>.agv_controller:main',
            'world_gen = <PKG>.world_gen:main',
        ],
    },
)
```

### 3.3. `setup.cfg`

`ros2 pkg create` tạo sẵn file này. Giữ nguyên: thiếu nó thì `ros2 run` báo *No executable found*.

```ini
[develop]
script_dir=$base/lib/<PKG>
[install]
install_scripts=$base/lib/<PKG>
```

---

## 4. Bước 3: `twin_config.py` (cấu hình dùng chung)

Gồm năm việc, xem bản đầy đủ ở `ros2_ws/src/fms_digital_twin/fms_digital_twin/twin_config.py`:

1. **Tìm thư mục `<APP>`** theo thứ tự: tham số launch → biến môi trường → đi ngược lên các thư mục cha.
   Nhận diện bằng một file chắc chắn có, ví dụ `core/fleet_manager.py`.
2. **Đọc bản đồ**: tên file tương đối thì tìm trong `<APP>/map/`.
3. **Danh sách robot** từ `start_poses`: mỗi robot gán namespace `tb1..tbN` và một màu.
4. **Quy đổi toạ độ**: ô `(gx, gy)` → mét `(gx*cell_m, gy*cell_m)`; hướng `N=+Y, E=+X`;
   yaw ROS (rad, 0 = +X, ngược chiều kim đồng hồ) ↔ góc la bàn (0 = N, 90 = E).
5. **`import_hethong()`**: chèn `<APP>` vào `sys.path` để import được các module gốc.

Phần cần đổi khi làm với thư mục khác:

```python
def find_app(explicit=None):
    candidates = []
    if explicit:
        candidates.append(Path(explicit))
    if os.environ.get('MYAPP_PATH'):                      # đổi tên biến
        candidates.append(Path(os.environ['MYAPP_PATH']))
    here = Path(__file__).resolve()
    for parent in [here, *here.parents]:
        candidates.append(parent / 'MYAPP')               # đổi tên thư mục
    for c in candidates:
        if (c / 'core' / 'fleet_manager.py').is_file():   # đổi file nhận diện
            return c.resolve()
    raise FileNotFoundError('Không tìm thấy MYAPP. Đặt MYAPP_PATH hoặc app_path:=...')
```

Tìm bằng cách đi ngược lên thư mục cha hoạt động được vì `colcon build` mặc định **copy**
file Python vào `ros2_ws/install/...`, vẫn nằm bên trong `<GOC>`. Nếu tách `<APP>` ra chỗ
khác thì phải đặt biến môi trường.

---

## 5. Bước 4: `world_gen.py` (sinh world Gazebo từ bản đồ)

Thay vì vẽ world bằng tay, dự án sinh file **SDF 1.9** từ JSON mỗi lần launch, lưu vào
`~/.ros/<PKG>/<tên_bản_đồ>_<số_robot>.sdf`. Đổi bản đồ thì world tự đổi theo.

### 5.1. Khung world (bắt buộc có 3 plugin)

```xml
<sdf version="1.9">
<world name="fms_warehouse">
  <physics name="1ms" type="ignored"><max_step_size>0.002</max_step_size><real_time_factor>1.0</real_time_factor></physics>
  <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
  <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
  <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
  <!-- chỉ khi có LiDAR/camera: -->
  <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
  <light type="directional" name="sun">...</light>
  <model name="ground">... plane ...</model>
  <model name="warehouse_floor"> ... sàn + vạch + kệ + tường ... </model>
  <model name="tb1"> ... robot ... </model>
</world>
</sdf>
```

### 5.2. Sàn kho từ bản đồ

Mỗi phần tử là một `<visual>` hình hộp mỏng trong **một model tĩnh** (`<static>true</static>`):

| Thành phần bản đồ | Hình trong Gazebo |
|---|---|
| `directed_edges` | dải băng đen 3 cm nối tâm 2 ô (gộp 2 chiều thành 1 dải) |
| các nút của cạnh | ô vuông trắng 7 cm (mốc RFID) |
| `pickup_nodes` | ô xanh + kệ hàng có `<collision>` ở mép ngoài |
| `delivery_nodes` | ô cam |
| biên bản đồ | 4 bức tường có `<collision>` |

Chỉ vật cần va chạm (kệ, tường) mới có `<collision>`. Vạch sơn chỉ là `<visual>`, nên robot không vấp.

### 5.3. Robot vi sai (kiểu TurtleBot 4)

Robot có thân trụ Ø34 cm, 2 bánh chủ động (khớp `revolute` trục Y), 2 bánh tự lựa ma sát 0.
Hai plugin quyết định robot chạy được:

```xml
<plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive">
  <left_joint>left_wheel_joint</left_joint><right_joint>right_wheel_joint</right_joint>
  <wheel_separation>0.233</wheel_separation><wheel_radius>0.036</wheel_radius>
  <topic>/tb1/cmd_vel</topic>                 <!-- nhận vận tốc -->
  <odom_topic>/tb1/wheel_odom</odom_topic>
  <frame_id>tb1/odom</frame_id><child_frame_id>tb1/base_link</child_frame_id>
</plugin>
<plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
  <odom_frame>world</odom_frame><robot_base_frame>tb1/base_link</robot_base_frame>
  <odom_topic>/tb1/odom</odom_topic><dimensions>2</dimensions>   <!-- pose thật trong hệ world -->
</plugin>
```

Topic Gazebo đặt **trùng tên** topic ROS (`/tb1/cmd_vel`, `/tb1/odom`) để cầu nối chỉ cần
ánh xạ 1-1. Dùng `OdometryPublisher` (pose thật) thay cho odom bánh xe để controller bám ô
chính xác.

LiDAR tuỳ chọn: thẻ `<sensor type="gpu_lidar">` gắn vào `base_link`, `<topic>/tb1/scan</topic>`.
Thẻ này cần plugin `Sensors` ở mức world và GPU/driver render ổn.

### 5.4. Kiểm tra world độc lập

```bash
ros2 run <PKG> world_gen --map Macdinh.json --robots 3 --out /tmp/w.sdf
gz sdf -k /tmp/w.sdf       # phải in "Valid." (cảnh báo gz_frame_id là bình thường)
gz sim -r /tmp/w.sdf       # mở thử
```

---

## 6. Bước 5: `agv_controller.py` ("firmware số" trên mỗi xe)

Mỗi robot chạy 1 node này trong namespace riêng. Chép lại hành vi của firmware thật:

| Hướng | Topic (tương đối, namespace tự thêm) | Nội dung |
|---|---|---|
| vào | `fms/cmd` (String) | `F`, `L`, `R`, chuỗi `FFLF`, `!B`, `!K`, `POS,x,y,h`, `CLEAR` |
| ra | `fms/event` (String) | `ONLINE` (1 Hz, làm heartbeat), `DONE,<cmd>,x,y,h`, `POSACK,…` |
| vào | `odom` (Odometry) | pose thật từ Gazebo |
| ra | `cmd_vel` (Twist) | vận tốc gửi Gazebo |

Vòng điều khiển 50 Hz:

- **`F`**: chạy tới tâm ô kế tiếp, có profile tăng/giảm tốc `v = min(vmax, sqrt(2·a·quãng_còn_lại))`.
  Bám vạch bằng `w = 3·sai_hướng − 4·lệch_ngang`. Nếu sau đó còn `F` thì nối tiếp, không dừng.
- **`L`/`R`**: quay tới hướng mới với `w = 3·sai_góc`. Coi là xong khi sai số < 0.02 rad trong 3 chu kỳ liên tiếp.
- **`!B`**: xuất vận tốc 0 cho tới khi nhận `!K`.

Có thêm chế độ `mode:=kinematic`: node tự tích phân mô hình vi sai lý tưởng và tự phát `odom`.
Chế độ này chạy được **không cần Gazebo**, rất tiện để thử thuật toán.

Khi đổi sang phần mềm khác, chỉ cần sửa `_on_cmd()` cho đúng giao thức lệnh của bạn
và sửa `_forward()`/`_turn()` nếu kiểu chuyển động khác.

---

## 7. Bước 6: `ros2_gateway.py` (cắm ROS 2 vào phần mềm gốc)

Đây là khối duy nhất "chạm" vào `<APP>`, và chạm bằng **kế thừa**:

```python
from comms.virtual_gateway import VirtualGateway   # import từ <APP> (đã vào sys.path)

class Ros2Gateway(VirtualGateway):
    def set_robots(self, robots_dict):      # tạo RobotLink thay cho VirtualRobotSim
    def connect(self, port=None, baudrate=None):  # không mở cổng COM, chỉ báo connected
    def send_raw_line(self, cmd):           # 'ESP01 !B' -> publish '!B' lên /tb1/fms/cmd
    def set_pose(self, target, x, y, h):    # gửi 'POS,x,y,h'
    def tick(self, now_tick):               # đọc event từ ROS -> gọi callback _on_step/_on_turn/...
    def _pos_cm(self, robot):               # pose thật (cm) cho tầng phanh runtime
```

`RobotLink` (1 cái cho mỗi xe) giữ **cùng "hợp đồng"** với `VirtualRobotSim`: có
`accept_batch()`, `tick()`, `visual_pose()`, `emergency_locked`, `x/y/heading`. Nhờ vậy mọi
logic chờ ô, giành ô và phanh của gateway gốc chạy nguyên bản. Hai điểm thêm vào:

- Mỗi xe được gửi trước tối đa `LOOKAHEAD = 2` lệnh chưa có `DONE`, để chuyển động liền mạch.
- Trước khi gửi `F`, xe phải **giành được ô đích**, nếu không thì chờ. Chờ quá
  `blocked_timeout_s` thì huỷ lệnh để lõi lập lại kế hoạch.

Cách tìm lớp cần kế thừa trong phần mềm khác: lần theo nơi phần mềm gọi `serial.write(...)`
hoặc robot ảo. Lớp bọc quanh lời gọi đó chính là gateway.

---

## 8. Bước 7: `fms_server.py` (chạy lõi trong 1 node ROS 2)

Thứ tự trong `__init__` **rất quan trọng**:

1. Đọc tham số ROS (`map`, `robot_count`, `algorithm`, `cell_m`, …).
2. `tc.import_hethong(path)`, rồi nạp bản đồ (`settings.load_custom_map(...)`).
   Chỉ **sau đó** mới `import` các module đọc hằng số bản đồ (`FleetManager`, `TrafficManager`, …).
   Import sớm hơn thì chúng giữ bản đồ cũ.
3. Quy đổi thông số vật lý theo tỉ lệ ô mới, ví dụ ô thật 15 cm → Gazebo 0.5 m: nhân ngưỡng
   phanh theo `cell_m*100/cell_cm` để giữ nguyên hành vi.
4. Dựng lõi giống `core/minimal_runner.py`: `TrafficManager`, `make_algorithm`,
   `FleetManager`, `RobotState` cho từng xe. Lúc đầu đặt `alive=False`, chỉ bật khi xe báo `ONLINE`.
5. Tạo `Ros2Gateway`, gán các callback, rồi `connect()`.
6. `create_timer(LOGIC_INTERVAL_MS)` gọi vòng logic. Vòng này làm đúng những việc mà vòng lặp
   UI cũ làm: `update_tick()` → `pump_queues()` → `check_collisions_and_brake()` → `gateway.tick()`.
   Bọc trong `try/except` để một lỗi không làm sập cả hệ thống.
7. Tuỳ chọn: phát `/fms/state` (JSON 5 Hz) và mở HTTP server (`ThreadingHTTPServer` ở luồng riêng)
   phục vụ `web/index.html` cùng các API `/api/state`, `/api/map`, `/api/cmd/start|pause|resume|estop|release`.
   File web lấy qua `get_package_share_directory('<PKG>')/web`, nên `setup.py` phải cài `web/*`.

Lệnh từ web không gọi thẳng vào lõi mà đưa vào `queue.Queue`. Vòng logic sẽ lấy ra xử lý.
Như vậy mọi thao tác lên lõi đều chạy trên cùng một luồng.

---

## 9. Bước 8: file launch

`launch/digital_twin.launch.py` dùng `OpaqueFunction` vì phải **đọc bản đồ lúc launch**
để biết có bao nhiêu robot và sinh world tương ứng:

```python
def _setup(context):
    get = lambda k: LaunchConfiguration(k).perform(context)
    het  = tc.find_hethong(get('hethong_path') or None)
    data = tc.load_map(tc.resolve_map(het, get('map')))
    robots = tc.robot_list(data, int(get('robot_count')))
    world = write_world(data, robots, cell, Path.home()/'.ros'/'<PKG>'/'w.sdf', lidar)

    actions = [ExecuteProcess(cmd=['gz', 'sim', '-r', str(world)])]   # thêm '-s' nếu gui:=false

    bridge = ['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']
    for r in robots:
        ns = r['ns']
        bridge += [f'/{ns}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',       # ROS -> Gazebo
                   f'/{ns}/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',        # Gazebo -> ROS
                   f'/{ns}/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan']   # Gazebo -> ROS
    actions.append(Node(package='ros_gz_bridge', executable='parameter_bridge', arguments=bridge))

    for r in robots:
        actions.append(Node(package='<PKG>', executable='agv_controller', namespace=r['ns'],
                            parameters=[{'mode': 'gazebo', 'start_x': r['x'], 'start_y': r['y'],
                                         'start_heading': 'NESW'.index(r['heading'])}]))
    actions.append(Node(package='<PKG>', executable='fms_server', parameters=[{...}]))
    return actions

def generate_launch_description():
    decl = [DeclareLaunchArgument(k, default_value=v) for k, (v, _) in ARGS.items()]
    return LaunchDescription(decl + [OpaqueFunction(function=_setup)])
```

Cú pháp cầu nối `ros_gz_bridge`: `topic@kiểu_ROS<dấu>kiểu_Gazebo`:

| Dấu | Chiều |
|---|---|
| `[` | Gazebo → ROS (cảm biến, odom, clock) |
| `]` | ROS → Gazebo (lệnh vận tốc) |
| `@` | hai chiều |

Với `sim:=kinematic`, launch bỏ qua `gz sim` và bridge, chỉ chạy controller và server.

---

## 10. Bước 9: build và chạy

```bash
cd <GOC>/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install      # symlink: sửa .py không cần build lại (trừ khi thêm file/entry point)
source install/setup.bash

ros2 launch <PKG> digital_twin.launch.py
# hoặc không cần Gazebo:
ros2 launch <PKG> digital_twin.launch.py sim:=kinematic
```

Mỗi terminal mới phải `source` lại cả hai file. Có thể thêm vào `~/.bashrc`:

```bash
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
echo "source <GOC>/ros2_ws/install/setup.bash" >> ~/.bashrc
```

### Script chạy 1 lệnh (`run_digital_twin.sh` ở `<GOC>`)

Script hiện có trong dự án làm đủ: kiểm tra ROS → cài `ros-jazzy-ros-gz` và `colcon` nếu thiếu →
`colcon build` → `source` → đặt biến tìm `<APP>` → `ros2 launch`, rồi chuyển mọi tham số phía sau
cho launch. Khi làm với thư mục khác, chỉ cần sửa 3 dòng:

```bash
colcon build --packages-select <PKG>
export MYAPP_PATH="${MYAPP_PATH:-$ROOT/MYAPP}"
exec ros2 launch <PKG> digital_twin.launch.py "$@"
```

```bash
chmod +x run_digital_twin.sh
./run_digital_twin.sh robot_count:=3
```

---

## 11. Bước 10: kiểm tra từng tầng

Kiểm tra **từ dưới lên**. Tầng dưới chưa chạy thì đừng gỡ lỗi tầng trên.

```bash
# 1. Gazebo có phát topic chưa?
gz topic -l | grep tb1                 # /tb1/cmd_vel, /tb1/odom, /tb1/scan

# 2. Cầu nối có đưa sang ROS chưa?
ros2 topic list                        # /tb1/odom, /tb1/cmd_vel, /fms/state ...
ros2 topic hz /tb1/odom                # ~50 Hz

# 3. Robot có chạy khi gửi vận tốc thẳng không? (bỏ qua controller)
ros2 topic pub --once /tb1/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}"

# 4. Firmware số có nhận lệnh lưới không?
ros2 topic echo /tb1/fms/event         # thấy ONLINE mỗi giây
ros2 topic pub --once /tb1/fms/cmd std_msgs/String "data: 'FFR'"

# 5. Lõi điều phối: mở http://localhost:8080, bấm "Khởi động"
```

---

## 12. Checklist khi làm với thư mục khác

| # | Việc | Chỗ sửa |
|---|---|---|
| 1 | Tạo `ros2_ws/src/<PKG>` bằng `ros2 pkg create` | Bước 2 |
| 2 | Đổi tên package trong `package.xml`, `setup.py`, `setup.cfg`, `resource/<PKG>` | Bước 2 |
| 3 | Đổi tên thư mục, biến môi trường và file nhận diện `<APP>` | `twin_config.py` |
| 4 | Đổi các khóa đọc từ file bản đồ nếu định dạng khác | `twin_config.py`, `world_gen.py` |
| 5 | Đổi kích thước robot và màu, có LiDAR hay không | `world_gen.py` |
| 6 | Đổi giao thức lệnh/phản hồi | `agv_controller.py` |
| 7 | Kế thừa đúng lớp gateway của `<APP>` | `ros2_gateway.py` |
| 8 | Dựng lõi theo đúng vòng lặp gốc, import **sau** khi nạp bản đồ | `fms_server.py` |
| 9 | Sửa danh sách tham số `ARGS` và tên package trong launch | `launch/*.launch.py` |
| 10 | Đổi tên package/biến trong script chạy | `run_digital_twin.sh` |
| 11 | Thêm `ros2_ws/build/`, `install/`, `log/` vào `.gitignore` | `<GOC>/.gitignore` |

---

## 13. Lỗi thường gặp

| Hiện tượng | Nguyên nhân / cách xử lý |
|---|---|
| `Package '<PKG>' not found` | Chưa `source ros2_ws/install/setup.bash` sau khi build. |
| `No executable found` | Thiếu `setup.cfg`, hoặc chưa khai báo node trong `entry_points`. Sửa xong phải build lại. |
| `file 'xxx.launch.py' was not found in the share directory` | `data_files` trong `setup.py` chưa cài `launch/*.launch.py`. |
| Dashboard trả 404 / lỗi đọc `index.html` | `data_files` chưa cài `web/*`. |
| Sửa code mà chạy vẫn như cũ | Build không có `--symlink-install` thì phải `colcon build` lại sau mỗi lần sửa. |
| `Không tìm thấy thư mục HETHONG` | Đặt `FMS_HETHONG_PATH=/đường/dẫn/HETHONG` hoặc `hethong_path:=...`. |
| Robot quay sai hướng ban đầu | Tham số `'N'` bị YAML hiểu thành `False`. Truyền hướng dạng **số** 0..3 (`'NESW'.index(h)`), như dự án đang làm. |
| Lõi chạy theo bản đồ cũ | Đã import `FleetManager`/`TrafficManager` **trước** khi `load_custom_map`. Đổi thứ tự. |
| Robot đứng im, `/tbN/odom` không có dữ liệu | Tên topic trong SDF không khớp với chuỗi bridge, hoặc sai dấu `[`/`]`. Dùng `gz topic -l` để so. |
| `gz: command not found` / thiếu `ros_gz_sim` | `sudo apt install ros-jazzy-ros-gz`. |
| Gazebo đen màn hình, crash khi render (WSL, máy ảo) | `lidar:=false`, hoặc `export LIBGL_ALWAYS_SOFTWARE=1`, hoặc `gui:=false`. |
| Máy yếu, Gazebo giật | `sim:=kinematic`. |
| Cổng 8080 bị chiếm | `http_port:=8081`. |
| Thấy topic của máy khác cùng mạng LAN | Đặt `export ROS_DOMAIN_ID=<số riêng>` hoặc `export ROS_LOCALHOST_ONLY=1`. |

---

## 14. Tuỳ chọn: dùng Zenoh làm middleware

Code không cần sửa, chỉ đổi biến môi trường:

```bash
sudo apt install -y ros-jazzy-rmw-zenoh-cpp
# Terminal 1
ros2 run rmw_zenoh_cpp rmw_zenohd
# Terminal 2 (và mọi terminal dùng lệnh ros2)
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
./run_digital_twin.sh
```

Đây là `rmw_zenoh` cho mô phỏng chạy trên một máy. Nó **khác** với cấu hình TurtleBot 4 thật ở
`~/ros2_ws/turtlebot4_zenoh_setup`: bên đó dùng CycloneDDS cộng `zenoh-bridge-ros2dds`, lệnh `tb`.
Đừng đặt `RMW_IMPLEMENTATION=rmw_zenoh_cpp` trong terminal đang điều khiển robot thật.

---

## 15. Tham khảo mã nguồn mẫu trong dự án này

| File | Số dòng |
|---|---|
| `ros2_ws/src/fms_digital_twin/fms_digital_twin/twin_config.py` | 96 |
| `ros2_ws/src/fms_digital_twin/fms_digital_twin/world_gen.py` | 215 |
| `ros2_ws/src/fms_digital_twin/fms_digital_twin/agv_controller.py` | 219 |
| `ros2_ws/src/fms_digital_twin/fms_digital_twin/ros2_gateway.py` | 254 |
| `ros2_ws/src/fms_digital_twin/fms_digital_twin/fms_server.py` | 320 |
| `ros2_ws/src/fms_digital_twin/launch/digital_twin.launch.py` | 85 |
| `ros2_ws/src/fms_digital_twin/web/index.html` | 355 |
| `run_digital_twin.sh` | 42 |

Cách nhanh nhất khi làm với thư mục mới: **copy nguyên `ros2_ws/src/fms_digital_twin`**, đổi tên
theo checklist ở mục 12, rồi sửa dần từ dưới lên: `world_gen` → `agv_controller` → gateway → server.
Sau mỗi bước, kiểm tra theo mục 11.
