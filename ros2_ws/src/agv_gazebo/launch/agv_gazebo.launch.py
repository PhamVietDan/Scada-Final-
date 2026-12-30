"""ros2 launch agv_gazebo agv_gazebo.launch.py [robot_count:=8] [gui:=false] [sim:=kinematic] ..."""
import os
import re
from pathlib import Path

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from agv_gazebo import twin_config as tc
from agv_gazebo.world_gen import make_robots, write_world

ARGS = {
    'sim': ('gazebo', 'gazebo | kinematic (không cần Gazebo)'),
    'map': ('', 'File bản đồ trong thư mục phần mềm hoặc đường dẫn tuyệt đối (trống: "map scada.json")'),
    'robot_count': ('8', 'Số robot trong world (1-20)'),
    'cell_m': ('0.5', 'Kích thước một ô (m), không nhỏ hơn 0.45'),
    'linear_speed': ('0.6', 'Tốc độ tiến tối đa (m/s)'),
    'angular_speed': ('2.5', 'Tốc độ quay tối đa (rad/s)'),
    'gui': ('true', 'Mở cửa sổ Gazebo'),
    'dashboard': ('true', 'Hiện cửa sổ phần mềm điều phối'),
    'lidar': ('false', 'Gắn LiDAR 2D (/tbN/scan)'),
    'autostart': ('false', 'Tự bấm Khởi động khi robot sẵn sàng'),
    'app_path': ('', 'Thư mục phần mềm (trống: tự tìm)'),
    'domain_id': ('77', 'ROS_DOMAIN_ID riêng cho mô phỏng, tách khỏi robot thật'),
}


def isolate(domain):
    """Tách mô phỏng khỏi mạng robot thật: domain riêng, chỉ trong máy này."""
    os.environ.update(ROS_DOMAIN_ID=domain, RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
                      ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST', GZ_PARTITION=f'agv_gazebo_{domain}', GZ_IP='127.0.0.1')
    for name in ('CYCLONEDDS_URI', 'ROS_LOCALHOST_ONLY', 'ROS_STATIC_PEERS', 'ROS_DISCOVERY_SERVER'):
        os.environ.pop(name, None)


def gui_config(data, cell, out):
    """Cấu hình giao diện mặc định của Gazebo, chỉ đổi góc camera để thấy cả kho."""
    vendor = Path(get_package_prefix('gz_sim_vendor')) / 'opt' / 'gz_sim_vendor'
    default = next(iter(vendor.glob('share/gz/gz-sim*/gui/gui.config')), None)
    if default is None:
        return []
    w, h = (n * cell for n in tc.grid_size(data))
    height = max(w, h)
    pose = f'{w / 2:.2f} {h / 2 - 0.75 * height:.2f} {height:.2f} 0 0.93 1.5708'
    out.write_text(re.sub(r'<camera_pose>.*?</camera_pose>', f'<camera_pose>{pose}</camera_pose>',
                          default.read_text()))
    return ['--gui-config', str(out)]


def setup(context):
    def get(name):
        return LaunchConfiguration(name).perform(context)

    def flag(name):
        return get(name).lower() == 'true'

    isolate(get('domain_id'))
    app = tc.find_app(get('app_path'))
    map_path = tc.resolve_map(app, get('map'))
    count = int(get('robot_count'))
    cell = float(get('cell_m'))
    if not 1 <= count <= 20 or cell < 0.45:
        raise ValueError('robot_count phải từ 1 đến 20 và cell_m không nhỏ hơn 0.45')
    gazebo = get('sim') != 'kinematic'
    mode = 'gazebo' if gazebo else 'kinematic'
    robots = make_robots(count)
    actions = []

    if gazebo:
        data = tc.load_map(map_path)
        folder = Path.home() / '.ros' / 'agv_gazebo'
        world = write_world(data, robots, cell, folder / f'world_{count}.sdf', flag('lidar'))
        view = gui_config(data, cell, folder / 'gui.config') if flag('gui') else ['-s']
        actions.append(ExecuteProcess(cmd=['gz', 'sim', '-r', str(world), *view],
                                      output='screen', on_exit=Shutdown(reason='Gazebo đã đóng')))
        bridge = ['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                  f'/world/{tc.WORLD}/set_pose@ros_gz_interfaces/srv/SetEntityPose']
        for r in robots:
            ns = r['ns']
            bridge += [f'/{ns}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                       f'/{ns}/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                       f'/{ns}/cargo/attach@std_msgs/msg/Empty]gz.msgs.Empty',
                       f'/{ns}/cargo/detach@std_msgs/msg/Empty]gz.msgs.Empty',
                       f'/{ns}/cargo/state@std_msgs/msg/String[gz.msgs.StringMsg']
            if flag('lidar'):
                bridge.append(f'/{ns}/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan')
        actions.append(Node(package='ros_gz_bridge', executable='parameter_bridge', name='gz_bridge',
                            arguments=bridge, output='log'))

    for r in robots:
        actions.append(Node(package='agv_gazebo', executable='agv_controller', name='agv_controller',
                            namespace=r['ns'], output='screen',
                            parameters=[{'mode': mode, 'cell_m': cell, 'linear_speed': float(get('linear_speed')),
                                         'angular_speed': float(get('angular_speed'))}]))

    # PyQt6 và libxcb-cursor nằm trong .venv-linux; đặt CUỐI đường dẫn để ROS vẫn dùng thư viện hệ thống.
    venv = app / '.venv-linux'
    packages = [str(d) for d in venv.glob('lib/python3*/site-packages')]
    env = {'PYTHONPATH': os.pathsep.join([os.environ.get('PYTHONPATH', ''), *packages]).strip(os.pathsep),
           'LD_LIBRARY_PATH': os.pathsep.join([os.environ.get('LD_LIBRARY_PATH', ''),
                                               str(venv / 'qtlibs')]).strip(os.pathsep),
           'PYTHONUNBUFFERED': '1'}
    if not flag('dashboard'):
        env['QT_QPA_PLATFORM'] = 'offscreen'
    actions.append(Node(package='agv_gazebo', executable='fms_server', name='fms_server', output='screen',
                        additional_env=env, on_exit=Shutdown(reason='Phần mềm điều phối đã đóng'),
                        parameters=[{'app_path': ParameterValue(str(app), value_type=str),
                                     'map': ParameterValue(str(map_path), value_type=str),
                                     'robot_count': count, 'cell_m': cell, 'mode': mode,
                                     'autostart': flag('autostart')}]))
    return actions


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v, description=d) for k, (v, d) in ARGS.items()]
                             + [OpaqueFunction(function=setup)])
