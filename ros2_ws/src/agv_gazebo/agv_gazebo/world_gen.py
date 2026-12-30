"""Sinh world Gazebo (SDF 1.9) từ bản đồ JSON của phần mềm.

Vạch đen = đường đi, ô xanh dương = trạm nhận + kệ, ô cam = ô trả, xanh lá = trạm sạc,
vàng = vùng đệm, sọc chéo vàng-đen = vùng cấm. Robot vi sai Ø34 cm, ban đầu đỗ ngoài tường; phần mềm
đặt chúng vào vị trí xuất phát khi khởi động.

    ros2 run agv_gazebo world_gen --robots 8 --out /tmp/w.sdf
"""
import argparse
import math
from pathlib import Path

from agv_gazebo import twin_config as tc

# Kích thước kiểu TurtleBot 4 (m)
BASE_R = 0.171
WHEEL_R = 0.036
WHEEL_W = 0.018
WHEEL_SEP = 0.233
FORBIDDEN_SIZE = 0.9        # cạnh vùng màu so với cạnh ô

# Cùng màu với xe trên màn hình giám sát (COLOR_POOL và bảng dự phòng trong ui/pyqt_dashboard.py)
COLORS = ['#008000', '#ff0000', '#ffa500', '#800080', '#00ffff', '#ff00ff', '#a52a2a', '#006400']
MORE_COLORS = ['#2563EB', '#DC2626', '#D97706', '#7C3AED', '#059669', '#DB2777', '#4F46E5', '#0891B2']


def robot_color(i):
    return COLORS[i] if i < len(COLORS) else MORE_COLORS[i % len(MORE_COLORS)]


def _rgb(hex_color, a=1.0):
    h = hex_color.lstrip('#')
    r, g, b = (int(h[i:i + 2], 16) / 255 for i in (0, 2, 4))
    return f'{r:.3f} {g:.3f} {b:.3f} {a}'


def _mat(color, emissive=False):
    em = f'<emissive>{_rgb(color)}</emissive>' if emissive else ''
    return (f'<material><ambient>{_rgb(color)}</ambient><diffuse>{_rgb(color)}</diffuse>'
            f'<specular>0.1 0.1 0.1 1</specular>{em}</material>')


def _box_visual(name, x, y, z, sx, sy, sz, color, yaw=0.0, collision=False):
    geo = f'<geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>'
    pose = f'<pose>{x:.4f} {y:.4f} {z:.4f} 0 0 {yaw:.4f}</pose>'
    out = f'<visual name="{name}">{pose}{geo}{_mat(color)}</visual>'
    if collision:
        out += f'<collision name="{name}_c">{pose}{geo}</collision>'
    return out


def diagonal_stripes(side, bands=4):
    """Các sọc nghiêng 45 độ, đã cắt gọn trong hình vuông cạnh `side` tâm (0, 0)."""
    def cut(polygon, limit, sign):          # giữ phần sign * (x + y) <= sign * limit
        out = []
        for (ax, ay), (bx, by) in zip(polygon, polygon[1:] + polygon[:1]):
            da, db = sign * (ax + ay - limit), sign * (bx + by - limit)
            if da <= 0:
                out.append((ax, ay))
            if da * db < 0:
                t = da / (da - db)
                out.append((ax + (bx - ax) * t, ay + (by - ay) * t))
        return out

    h, width = side / 2, side / bands
    square = [(-h, -h), (h, -h), (h, h), (-h, h)]
    for k in range(bands):
        low = -side + (2 * k + 0.5) * width
        yield cut(cut(square, low + width, 1), low, -1)


def floor_model(map_data, cell):
    w, h = tc.grid_size(map_data)
    parts = []
    # Nền khu vận hành
    parts.append(_box_visual('area', (w - 1) * cell / 2, (h - 1) * cell / 2, 0.0005,
                             w * cell + cell, h * cell + cell, 0.001, '#d9dee4'))
    # Vạch dẫn đường: gộp 2 chiều của cùng 1 cạnh thành 1 dải băng
    seen = set()
    for i, e in enumerate(map_data.get('directed_edges', [])):
        a, b = tuple(e['from']), tuple(e['to'])
        key = tuple(sorted((a, b)))
        if key in seen:
            continue
        seen.add(key)
        (x1, y1), (x2, y2) = a, b
        cx, cy = (x1 + x2) / 2 * cell, (y1 + y2) / 2 * cell
        length = math.hypot(x2 - x1, y2 - y1) * cell + 0.03
        yaw = math.atan2(y2 - y1, x2 - x1)
        parts.append(_box_visual(f'tape_{i}', cx, cy, 0.0015, length, 0.03, 0.001, '#1f2328', yaw))
    # Nút giao (mốc RFID)
    nodes = set()
    for e in map_data.get('directed_edges', []):
        nodes.add(tuple(e['from']))
        nodes.add(tuple(e['to']))
    for i, (x, y) in enumerate(sorted(nodes)):
        parts.append(_box_visual(f'node_{i}', x * cell, y * cell, 0.002, 0.07, 0.07, 0.001, '#f5f5f5'))
    for key, color in (('charging_nodes', '#2e9e5b'), ('waiting_nodes', '#e8c84a')):
        for i, (x, y) in enumerate(map_data.get(key, [])):
            parts.append(_box_visual(f'{key}_{i}', x * cell, y * cell, 0.0012, cell * 0.7, cell * 0.7, 0.001, color))
    # Vùng cấm: chỉ là màu trên sàn, sọc chéo vàng-đen
    for i, (x, y) in enumerate(map_data.get('forbidden_nodes', [])):
        parts.append(_box_visual(f'forbidden_{i}', x * cell, y * cell, 0.0014, cell * FORBIDDEN_SIZE,
                                 cell * FORBIDDEN_SIZE, 0.001, '#ffcc00'))
        for k, polygon in enumerate(diagonal_stripes(cell * FORBIDDEN_SIZE)):
            points = ''.join(f'<point>{px:.4f} {py:.4f}</point>' for px, py in polygon)
            parts.append(f'<visual name="forbidden_{i}_{k}"><pose>{x * cell:.4f} {y * cell:.4f} 0.002 0 0 0</pose>'
                         f'<geometry><polyline>{points}<height>0.001</height></polyline></geometry>'
                         f'{_mat("#1a1a1a")}</visual>')
    # Ô giao hàng
    for i, item in enumerate(map_data.get('delivery_nodes', [])):
        x, y = item[0], item[1]
        parts.append(_box_visual(f'drop_{i}', x * cell, y * cell, 0.0018, cell * 0.62, cell * 0.62,
                                 0.001, '#f47230'))
    # Ô lấy hàng + kệ hàng ngoài mép
    for i, (x, y) in enumerate(map_data.get('pickup_nodes', [])):
        parts.append(_box_visual(f'pick_{i}', x * cell, y * cell, 0.0018, cell * 0.7, cell * 0.7,
                                 0.001, '#257de0'))
        out = (0, -1) if y == 0 else (0, 1) if y == h - 1 else (-1, 0) if x == 0 else (1, 0) if x == w - 1 else None
        if out:
            sx = cell * 0.8 if out[1] else 0.25
            sy = 0.25 if out[1] else cell * 0.8
            px, py = x * cell + out[0] * cell * 0.72, y * cell + out[1] * cell * 0.72
            parts.append(_box_visual(f'shelf_{i}', px, py, 0.3, sx, sy, 0.6, '#3b5b7a', collision=True))
            parts.append(_box_visual(f'cargo_{i}', px, py, 0.66, sx * 0.6, sy * 0.8, 0.12, '#c8a26b'))
    # Tường bao
    m = cell * 1.2
    x0, y0, x1, y1 = -m, -m, (w - 1) * cell + m, (h - 1) * cell + m
    for name, cx, cy, sx, sy in (('wall_s', (x0 + x1) / 2, y0, x1 - x0, 0.05),
                                 ('wall_n', (x0 + x1) / 2, y1, x1 - x0, 0.05),
                                 ('wall_w', x0, (y0 + y1) / 2, 0.05, y1 - y0),
                                 ('wall_e', x1, (y0 + y1) / 2, 0.05, y1 - y0)):
        parts.append(_box_visual(name, cx, cy, 0.15, sx, sy, 0.3, '#8b949e', collision=True))
    return (f'<model name="warehouse_floor"><static>true</static><link name="floor">'
            f'{"".join(parts)}</link></model>')


def _inertial(mass, ixx, iyy, izz, z=0.0):
    return (f'<inertial><pose>0 0 {z} 0 0 0</pose><mass>{mass}</mass><inertia>'
            f'<ixx>{ixx}</ixx><iyy>{iyy}</iyy><izz>{izz}</izz>'
            f'<ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>')


def robot_model(spec, cell, lidar=False):
    ns, color = spec['ns'], spec['color']
    x, y = tc.parking_pose(spec['index'], cell)
    yaw = tc.HEADING_YAW['N']
    cyl = lambda r, l: f'<geometry><cylinder><radius>{r}</radius><length>{l}</length></cylinder></geometry>'
    base = (
        f'<link name="base_link">{_inertial(3.3, 0.026, 0.026, 0.048, 0.06)}'
        f'<collision name="body_c"><pose>0 0 0.06 0 0 0</pose>{cyl(BASE_R, 0.09)}</collision>'
        f'<visual name="body"><pose>0 0 0.06 0 0 0</pose>{cyl(BASE_R, 0.09)}{_mat("#2b2f36")}</visual>'
        f'<visual name="light_ring"><pose>0 0 0.108 0 0 0</pose>{cyl(BASE_R + 0.001, 0.012)}{_mat(color, True)}</visual>'
        f'<visual name="bumper_mark"><pose>0.155 0 0.06 0 0 0</pose>'
        f'<geometry><box><size>0.03 0.12 0.03</size></box></geometry>{_mat("#f5f5f5")}</visual>'
        f'<visual name="lidar_v"><pose>0 0 0.135 0 0 0</pose>{cyl(0.035, 0.04)}{_mat("#111111")}</visual>'
        + ''.join(f'<visual name="post_{i}"><pose>{px} {py} 0.17 0 0 0</pose>{cyl(0.008, 0.11)}{_mat("#9aa0a6")}</visual>'
                  for i, (px, py) in enumerate(((0.09, 0.09), (0.09, -0.09), (-0.09, 0.09), (-0.09, -0.09))))
        + f'<visual name="tray"><pose>0 0 0.228 0 0 0</pose>{cyl(0.15, 0.006)}{_mat(color)}</visual>'
        # bánh tự lựa trước/sau (ma sát 0)
        + ''.join(f'<collision name="caster_{n}"><pose>{cx} 0 0.012 0 0 0</pose>'
                  f'<geometry><sphere><radius>0.012</radius></sphere></geometry>'
                  f'<surface><friction><ode><mu>0</mu><mu2>0</mu2></ode></friction></surface></collision>'
                  for n, cx in (('f', 0.13), ('b', -0.13)))
    )
    if lidar:
        base += (f'<sensor name="lidar" type="gpu_lidar"><pose>0 0 0.16 0 0 0</pose>'
                 f'<topic>/{ns}/scan</topic><gz_frame_id>{ns}/base_link</gz_frame_id>'
                 f'<update_rate>5</update_rate><always_on>1</always_on><visualize>false</visualize>'
                 f'<lidar><scan><horizontal><samples>360</samples><resolution>1</resolution>'
                 f'<min_angle>-3.14159</min_angle><max_angle>3.14159</max_angle></horizontal></scan>'
                 f'<range><min>0.2</min><max>8.0</max><resolution>0.01</resolution></range></lidar></sensor>')
    base += '</link>'
    wheels, joints = '', ''
    for side, wy in (('left', WHEEL_SEP / 2), ('right', -WHEEL_SEP / 2)):
        geo = f'<pose>0 0 0 1.5708 0 0</pose>{cyl(WHEEL_R, WHEEL_W)}'
        wheels += (f'<link name="{side}_wheel"><pose>0 {wy} {WHEEL_R} 0 0 0</pose>'
                   f'{_inertial(0.15, 6e-5, 9e-5, 6e-5)}'
                   f'<collision name="c">{geo}<surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode>'
                   f'</friction></surface></collision><visual name="v">{geo}{_mat("#111111")}</visual></link>')
        joints += (f'<joint name="{side}_wheel_joint" type="revolute"><parent>base_link</parent>'
                   f'<child>{side}_wheel</child><axis><xyz>0 1 0</xyz>'
                   f'<limit><lower>-1e16</lower><upper>1e16</upper></limit></axis></joint>')
    plugins = (
        f'<plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive">'
        f'<left_joint>left_wheel_joint</left_joint><right_joint>right_wheel_joint</right_joint>'
        f'<wheel_separation>{WHEEL_SEP}</wheel_separation><wheel_radius>{WHEEL_R}</wheel_radius>'
        f'<max_linear_acceleration>3.0</max_linear_acceleration>'
        f'<max_angular_acceleration>12.0</max_angular_acceleration>'
        f'<topic>/{ns}/cmd_vel</topic><odom_topic>/{ns}/wheel_odom</odom_topic>'
        f'<tf_topic>/{ns}/wheel_tf</tf_topic><frame_id>{ns}/odom</frame_id>'
        f'<child_frame_id>{ns}/base_link</child_frame_id><odom_publish_frequency>30</odom_publish_frequency>'
        f'</plugin>'
        f'<plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">'
        f'<odom_frame>world</odom_frame><robot_base_frame>{ns}/base_link</robot_base_frame>'
        f'<odom_topic>/{ns}/odom</odom_topic><dimensions>2</dimensions>'
        f'<odom_publish_frequency>50</odom_publish_frequency></plugin>'
        f'<plugin filename="gz-sim-detachable-joint-system" name="gz::sim::systems::DetachableJoint">'
        f'<parent_link>base_link</parent_link><child_model>cargo_{ns}</child_model><child_link>box</child_link>'
        f'<attach_topic>/{ns}/cargo/attach</attach_topic><detach_topic>/{ns}/cargo/detach</detach_topic>'
        f'<output_topic>/{ns}/cargo/state</output_topic></plugin>')
    return (f'<model name="{ns}"><pose>{x:.4f} {y:.4f} 0.001 0 0 {yaw:.5f}</pose>'
            f'{base}{wheels}{joints}{plugins}</model>')


def cargo_model(spec, cell):
    """Thùng hàng không trọng lực, không va chạm; phần mềm di chuyển nó, khớp giữ nó trên robot."""
    x, y = tc.parking_pose(spec['index'], cell)
    c = tc.CARGO_SIZE
    return (f'<model name="cargo_{spec["ns"]}"><pose>{x:.4f} {y:.4f} -1 0 0 0</pose><link name="box">'
            f'<gravity>false</gravity>{_inertial(0.1, 4e-4, 4e-4, 4e-4)}'
            f'{_box_visual("carton", 0, 0, 0, c, c, c, "#c8a26b")}'
            f'{_box_visual("tape", 0, 0, 0, c + 0.002, 0.03, c + 0.002, "#7a4e1d")}</link></model>')


def build_world(map_data, robots, cell, lidar=False):
    w, h = tc.grid_size(map_data)
    cx, cy = (w - 1) * cell / 2, (h - 1) * cell / 2
    sensors = ('<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">'
               '<render_engine>ogre2</render_engine></plugin>') if lidar else ''
    return f'''<?xml version="1.0"?>
<sdf version="1.9">
<world name="{tc.WORLD}">
  <physics name="1ms" type="ignored"><max_step_size>0.002</max_step_size><real_time_factor>1.0</real_time_factor></physics>
  <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
  <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
  <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
  {sensors}
  <scene><ambient>0.6 0.6 0.6 1</ambient><background>0.82 0.86 0.9 1</background><grid>false</grid></scene>
  <light type="directional" name="sun"><cast_shadows>true</cast_shadows><pose>{cx} {cy} 10 0 0 0</pose>
    <diffuse>0.9 0.9 0.9 1</diffuse><specular>0.2 0.2 0.2 1</specular><direction>-0.4 0.3 -1</direction></light>
  <model name="ground"><static>true</static><link name="l">
    <collision name="c"><geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry></collision>
    <visual name="v"><geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry>
      <material><ambient>0.55 0.57 0.6 1</ambient><diffuse>0.55 0.57 0.6 1</diffuse></material></visual>
  </link></model>
  {floor_model(map_data, cell)}
  {"".join(cargo_model(r, cell) + robot_model(r, cell, lidar) for r in robots)}
</world>
</sdf>
'''


def write_world(map_data, robots, cell, out_path, lidar=False):
    out = Path(out_path)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(build_world(map_data, robots, cell, lidar), encoding='utf-8')
    return out


def make_robots(count):
    return [{'ns': f'tb{i + 1}', 'index': i, 'color': robot_color(i)} for i in range(count)]


def main():
    ap = argparse.ArgumentParser(description='Sinh world Gazebo từ bản đồ JSON')
    ap.add_argument('--map', default=tc.DEFAULT_MAP)
    ap.add_argument('--robots', type=int, default=8)
    ap.add_argument('--cell', type=float, default=0.5)
    ap.add_argument('--app', default=None)
    ap.add_argument('--lidar', action='store_true')
    ap.add_argument('--out', default='agv_warehouse.sdf')
    a = ap.parse_args()
    data = tc.load_map(tc.resolve_map(tc.find_app(a.app), a.map))
    print(write_world(data, make_robots(a.robots), a.cell, a.out, a.lidar))


if __name__ == '__main__':
    main()
