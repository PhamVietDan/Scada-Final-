"""Chạy phần mềm điều phối gốc (giao diện PyQt6 đầy đủ) với robot Gazebo thay robot ảo.

Không sửa file nào của phần mềm: chỉ thay lớp VirtualGateway lúc chạy.
"""
import math
import os
import signal
import sys
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

from agv_gazebo import twin_config as tc


def spin(executor):
    try:
        executor.spin()
    except ExternalShutdownException:
        pass


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node('fms_server')
    p = node.declare_parameter
    app_dir = tc.find_app(p('app_path', '').value)
    map_path = tc.resolve_map(app_dir, p('map', '').value)
    count = p('robot_count', 8).value
    cell = p('cell_m', 0.5).value
    gazebo = p('mode', 'gazebo').value == 'gazebo'
    autostart = p('autostart', False).value

    # Phải nạp bản đồ TRƯỚC khi import các module đọc hằng số bản đồ.
    sys.path.insert(0, str(app_dir))
    from config import run_mode, settings
    if not settings.load_custom_map(str(map_path)):
        raise RuntimeError(f'Phần mềm không nạp được bản đồ {map_path}')
    settings.DEFAULT_ROBOT_COUNT = count
    run_mode.get_mode = lambda: 'simulation'        # không bao giờ mở cổng COM của xe thật

    import comms.virtual_gateway as virtual_gateway
    from agv_gazebo.ros2_gateway import Ros2Gateway
    gateway = Ros2Gateway(node, count, cell, gazebo)
    virtual_gateway.VirtualGateway = lambda: gateway

    from core.fleet_manager import FleetManager
    setup_robots = FleetManager.setup_robots

    def limited_setup(fleet, wanted):
        if wanted > count:
            gateway._log(f'[Gazebo] World chỉ có {count} robot. Muốn {wanted} xe: chạy lại với robot_count:={wanted}')
        setup_robots(fleet, min(wanted, count))
    FleetManager.setup_robots = limited_setup

    import main as app_main
    from PyQt6.QtCore import QTimer
    from PyQt6.QtWidgets import QApplication, QMessageBox

    class GazeboController(app_main.AppController):
        def switch_mode(self, new_mode):
            QMessageBox.information(self.win, 'Gazebo', 'Đang chạy với Gazebo. Muốn dùng xe thật, hãy mở main.py.')
            self.dashboard._refresh_mode_toggle()

        def apply_custom_map(self, map_path):
            QMessageBox.information(self.win, 'Gazebo', 'World Gazebo được dựng theo bản đồ lúc khởi động.\n'
                                    f'Hãy chạy lại với:  map:="{map_path}"')

    executor = SingleThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=spin, args=(executor,), daemon=True).start()

    app = QApplication(sys.argv[:1])
    controller = GazeboController()
    controller.win.setWindowTitle('SOFTWARE V2 — Gazebo')
    app.aboutToQuit.connect(lambda: controller.dashboard.scada.finish())
    controller.win.show()
    started = time.monotonic()
    state = {'ready': False, 'autostart': autostart, 'report': started, 'warned': False}

    def service():
        fleet = controller.fleet
        gateway.service(hold=not fleet.is_running or fleet.is_paused)
        now = time.monotonic()
        ready = gateway.ready()
        if ready and not state['ready']:
            node.get_logger().info(f'{len(gateway._sims)} robot đã vào vị trí. Bấm "Khởi động" trên giao diện.')
            gateway._log('[Gazebo] Robot đã vào vị trí, sẵn sàng khởi động')
            if state['autostart']:
                state['autostart'] = False
                controller.dashboard.toggle_system_start()
        elif not ready and not state['ready'] and not state['warned'] and now - started > 40:
            state['warned'] = True
            node.get_logger().warning('Robot chưa sẵn sàng sau 40 giây: kiểm tra cửa sổ Gazebo và log ros_gz_bridge.')
        state['ready'] = ready
        if fleet.is_running and now - state['report'] >= 10:
            state['report'] = now
            robots = fleet.robots.values()
            gap = f'{gateway.min_gap:.2f} m' if math.isfinite(gateway.min_gap) else '—'
            node.get_logger().info(
                f'tick={fleet.tick_counter} đã giao={sum(r.delivered_count for r in robots)} '
                f'online={sum(r.alive for r in robots)}/{len(robots)} khoảng cách nhỏ nhất={gap} '
                f'thùng đã lấy/trả={sum(c.loaded for c in gateway.cargos)}/{sum(c.delivered for c in gateway.cargos)}')

    timer = QTimer()
    timer.timeout.connect(service)
    timer.start(20)
    signals = (signal.SIGINT, signal.SIGTERM)

    def stop(*_):
        for sig in signals:             # Ctrl+C tới hai lần (terminal và launch): chỉ thoát một lần
            signal.signal(sig, signal.SIG_IGN)
        QTimer.singleShot(0, app.quit)
    for sig in signals:
        signal.signal(sig, stop)
    code = app.exec()
    timer.stop()
    executor.shutdown(timeout_sec=1.0)
    rclpy.try_shutdown()
    sys.stdout.flush()
    os._exit(code)          # bỏ qua thứ tự huỷ Qt/rclpy lúc thoát; dữ liệu phiên đã lưu ở aboutToQuit
