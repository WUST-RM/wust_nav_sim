#!/usr/bin/env bash
set -euo pipefail

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$WS_DIR"

# 剔除 conda PATH，避免与系统 ROS 2 Python 环境冲突
export PATH="$(echo "$PATH" | tr ':' '\n' | grep -v -E 'conda|miniconda|anaconda' | paste -sd ':')"
unset CONDA_PREFIX CONDA_DEFAULT_ENV CONDA_EXE PYTHONPATH

set +u
source /opt/ros/humble/setup.bash
set -u

colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release "$@"

echo ""
echo "Build complete. Run:"
echo "  source $WS_DIR/install/setup.bash"
echo "  ros2 launch cs_robot_description sim.launch.py"
