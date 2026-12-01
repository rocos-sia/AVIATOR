#!/usr/bin/env bash
set -Eeuo pipefail
ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
for arg in "$@"; do
    case "$arg" in
        -h|--help)
            echo '用法: ./scripts/start_wheel_sine_ui.sh [--fake-hand | --simulation] [--headless] [--logger] [--tts] [--dry-run]'
            echo '正弦跟随测试 UI：幅值、频率、周期数、实时曲线、CSV 与相位滞后。'
            echo '抓握来源遵循 config/robot.yaml 的 grasp_wheel.source。'
            echo '--fake-hand 只模拟双手，机械臂仍真实运动；--simulation 使用 MuJoCo。'
            echo '依赖：UI_PYTHON（默认 /usr/bin/python3）含 tkinter、numpy、PyYAML。'
            echo '构建：cmake --build build --target flight_gateway aviator_core_managed -j4'
            echo '关闭窗口或 Ctrl+C 有序停止本次启动节点。部署版 CSV 默认在 /opt/aviator-data/logs/wheel_sine/；源码运行在 output/wheel_sine/。'
            exit 0 ;;
        --fake-hand|--simulation|--headless|--logger|--tts|--dry-run) ;;
        *) echo "未知参数: $arg" >&2; exit 2 ;;
    esac
done
exec "$ROOT/scripts/start_aviator.sh" --wheel-sine "$@"
