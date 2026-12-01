#!/usr/bin/env bash
# 启动红绿灯 / stop sign 检测。
#
# 用法：
#   bash scripts/start.sh
#   bash scripts/start.sh --preset strict
#   bash scripts/start.sh --self-test --image test.jpg
set -euo pipefail

cd "$(dirname "$0")/.."

if [ -z "${ROS_DISTRO:-}" ]; then
  echo "提示: 没有检测到 ROS_DISTRO。"
  echo "      ROS 节点需要先 source /opt/ros/<distro>/setup.bash；"
  echo "      只跑 --self-test 则不需要 ROS。"
fi

exec python3 run.py "$@"
