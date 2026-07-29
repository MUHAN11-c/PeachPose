#!/bin/bash
# PeachPose 桃姿 Inspector — 独立 Demo
cd "$(dirname "$0")"
export PYTHONPATH=".:$PYTHONPATH"

# 优先使用本地 venv, 否则用系统 python
if [ -f venv/bin/activate ]; then
    source venv/bin/activate
fi

python3 -m peach_pose.inspector.main_window "$@"
