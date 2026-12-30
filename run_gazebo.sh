#!/usr/bin/env bash
# Build và chạy SOFTWARE V2 trên Gazebo. Tham số được chuyển cho ros2 launch:
#   ./run_gazebo.sh                    ./run_gazebo.sh robot_count:=4 autostart:=true
#   ./run_gazebo.sh gui:=false         ./run_gazebo.sh sim:=kinematic
set -e
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/jazzy/setup.bash
if [ ! -d "$ROOT/.venv-linux" ] && ! python3 -c 'import PyQt6' 2>/dev/null; then
  echo "[!] Thiếu PyQt6: cần thư mục $ROOT/.venv-linux" >&2
  exit 1
fi
cd "$ROOT/ros2_ws"
colcon build --symlink-install --packages-select agv_gazebo
source install/setup.bash
export AGV_APP_PATH="$ROOT"
exec ros2 launch agv_gazebo agv_gazebo.launch.py "$@"
