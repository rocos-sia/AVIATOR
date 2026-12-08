# 方向盘 AprilTag 标定与验证

此工具接收 `nodes/camera` 发布的 `camera.detection`。相机消息中的位姿约定为：

```text
T_camera_tag = target_to_camera
p_camera = R * p_tag + t
```

位置单位是米，四元数顺序是 `(qx, qy, qz, qw)`。两次检测得到的相对变换为：

```text
T_relative = T_current @ inverse(T_zero)
```

标定程序从 `T_relative` 的旋转部分得到方向盘运动轴；平移向量投影到该轴得到轴向平移，
同时输出垂直分量。若存在旋转，还会估计轴线上离相机原点最近的一点。

相机节点现在还在 `camera.detection.steering_wheel` 中发布相对零位的
`theta_rad`（rad）和 `translation_along_axis_m`（m），复用本目录的几何计算与标定加载器。
原始 `pose` 保持不变；本目录的标定和验证程序继续从它采样和独立计算，
不依赖派生字段是否有效。首次标定时没有有效 YAML 也不影响相机发布码位姿。
`calibrate.py` 写入新结果后，相机在约 1 秒内自动加载；验证程序仍在启动时加载 YAML，
重新标定后应重新启动验证程序。

## 标定

### 一键图形界面

```bash
./scripts/start_steering_wheel_calibration_ui.sh
# 仅预览命令，不启动节点、不打开窗口、不写文件
./scripts/start_steering_wheel_calibration_ui.sh --dry-run
```

先停止已经运行的 Bus 和 Camera。脚本自动启动 `build/bin/aviator_bus`、相机
（`--show --print-pose`）和原生标定窗口，不启动机械臂或 Core。操作流程：

1. 等待界面出现 `TRACKING`，方向盘保持零位，点击“采集第一个点（零位）”。
2. 第一组采集完成后，将方向盘转到明显不同的角度，保持稳定，点击“采集第二个点并保存”。
3. 第二组采集完成后自动备份已有 YAML（`.bak.时间戳`）并写入
   `config/steering_wheel_calibration.yaml`；相机约 1 秒自动重载。
4. 界面实时显示当前已保存标定下的角度（度）和纵深（mm）。纵深是相对零位沿标定轴的
   有符号位移，不是相机测得的绝对距离，也不包含 Core 的负号和 −0.080 m 偏移。
5. 点击“停止相机和 Bus”、关闭窗口或在终端按 Ctrl+C，均会清理本次启动的子进程。

每点默认取 20 帧、帧间至少 20 ms，只接收点击后本次相机会话的新鲜检测。
数据超过 500 ms 或检测失效时清空读数；15 秒未采满则取消本次采样，不写文件。
可点击“取消采样”重试；重新采集第一点会清除本轮两点进度，已保存标定仍用于实时显示，
直至第二点采集成功并保存。轴方向偏差超过 5° 时界面给出提示。

UI 默认使用 `python3`，需要 Tkinter、NumPy、PyYAML、pyzmq；相机默认使用
`~/miniconda3/envs/apriltag_realsense/bin/python`。推荐系统 Python 运行窗口，以使用
系统中文字体；Ubuntu 缺少依赖时可安装 `python3-tk python3-numpy python3-yaml python3-zmq`。
`UI_PYTHON`、`CAMERA_PYTHON`、`CONDA_ROOT`、`AVIATOR_BIN` 可覆盖对应路径。
若出现 `No module named 'zmq'`，缺少的是 UI 解释器中的 `pyzmq`，仅在相机环境中
安装并不能解决。默认系统 Python 可执行 `sudo apt-get install python3-zmq`；
自定义环境则用该解释器执行 `-m pip install pyzmq`。项目的
`scripts/install_dependencies.sh` 已包含上述 UI 系统依赖。
相机 Conda 环境需另行准备；若默认路径不存在，可创建环境并安装项目部署清单中的相机依赖：

```bash
conda create -n apriltag_realsense python=3.10 pip -y
conda run -n apriltag_realsense python -m pip install \
  numpy==1.26.4 PyYAML==6.0.2 pyzmq==26.4.0 \
  opencv-contrib-python==4.11.0.86 pyrealsense2==2.58.1.10581 apriltag==0.0.16
```

也可用 `CAMERA_PYTHON=/实际环境/bin/python` 指定已有环境。启动前会检查 Bus 和相机解释器
是否存在且可执行；路径错误时不会启动节点。
例如：

```bash
AVIATOR_BIN="$PWD/build/release/bin" ./scripts/start_steering_wheel_calibration_ui.sh
./scripts/start_steering_wheel_calibration_ui.sh --samples 30 --capture-timeout-s 20
./scripts/start_steering_wheel_calibration_ui.sh --no-show  # 只关相机视频，保留标定窗口
```

`--system-config`、`--camera-config`、`--recording-config`、`--output` 可选择其他配置，
输出路径也会传给相机的 `--steering-wheel-calibration`，保证使用同一份结果。
`--camera-id`、`--tag-id` 过滤标定输入；检测器实际使用的标签 ID 仍由相机 YAML 配置。
脚本可从任意目录调用，显式相对路径以调用目录为准；`--help` 列出所有参数。
运行日志及独立 session 位于终端 / 窗口显示的 `$AVIATOR_LOG_ROOT/aviator-wheel-calibration-*`（部署默认 `/opt/aviator-data/logs`，源码默认项目 `logs`），
不改写 `/tmp/aviator_session.uuid`。相机沿用所给命令的 recording 配置，但此入口不启动
Logger；如需生成 MCAP，请另行启动 Logger。与主启动脚本共用启动锁，Bus 端口冲突时报错退出。

离线回归（模拟位姿和子进程，不连接真实相机）：

```bash
python3 -m unittest discover -s tools/steering_wheel_calibration -p 'test_*.py'
```

### 命令行

先启动 `aviator_bus` 和 AprilTag 相机节点，然后运行：

```bash
python3 tools/steering_wheel_calibration/calibrate.py \
  --output config/steering_wheel_calibration.yaml \
  --camera-id cockpit --tag-id 0
```

程序会等待两次回车：

1. 方向盘处于零位时记录第一组有效帧。该组位置做分量平均，姿态使用 Markley 四元数平均，
   结果写入 `zero.pose`，并定义 `theta_rad=0`、`translation_along_axis_m=0`。
2. 将方向盘移动到第二个稳定位置后记录第二组有效帧，用相同方法得到第二个平均位姿，再计算轴方向。

默认每组采集 20 帧、帧间至少间隔 20 ms；可用 `--samples` 和 `--sample-interval-ms` 调整。
姿态不能直接平均欧拉角或旋转矩阵，程序会先转为四元数，再用 Markley 特征向量法处理
四元数的 `q/-q` 符号等价性。

默认从 `tcp://127.0.0.1:5556` 订阅；`--bind` 可用于相机 `--bind` 的直连测试。建议第二个
位置包含明确的旋转，若只做纯平移，程序会用平移方向作为轴，无法确定旋转轴上一点。

生成的配置包括：

- `zero.pose.T_camera_tag`：零位多帧平均后的 4×4 齐次矩阵；
- `second.pose.T_camera_tag`：第二个标定位姿多帧平均后的 4×4 齐次矩阵；
- `zero.pose.sample_count` / `second.pose.sample_count`：参与平均的有效帧数及采样范围；
- `motion.axis_direction`：相机坐标系中的单位轴向量；
- 两帧之间的旋转角、轴向平移、完整平移向量和垂直分量。

## 验证

标定完成后持续接收检测结果并打印相对零位的角度、完整三维平移和沿轴平移。每帧还会从
当前测试点与零位的相对变换重新估计轴向量，与 YAML 中存储的 `motion.axis_direction`
比较，并输出夹角及 `axis_match`（JSON 中同时提供 `axis_consistent`，默认允许误差 5°，
可用 `--axis-tolerance-deg` 调整）：

默认完整旋转角至少为 3° 时才估计轴，可用 `--min-axis-rotation-deg` 调整。
这是抑制小角度姿态噪声的阈值，不是相机精度保证；应根据静止时的姿态抖动调整。
零位附近或只有平移时，输出 `axis_measured=unknown axis_match=unknown`，JSON 对应字段为
`null`。轴线比较使用 `acos(abs(dot(u_measured, u_stored)))`，范围为 0–90°；显示的
测量轴会与存储轴对齐符号，因为 `u` 和 `-u` 表示同一条轴线。

```bash
python3 tools/steering_wheel_calibration/validate.py \
  --config config/steering_wheel_calibration.yaml

# 输出机器可读 JSON，处理 20 帧后退出
python3 tools/steering_wheel_calibration/validate.py \
  --config config/steering_wheel_calibration.yaml --json --max-msgs 20
```

输出的 `theta_rad/theta_deg` 在运动轴与标定轴一致时是绕标定轴的带符号旋转。
轴不一致时，这个依赖标定轴计算的值不能作为真实转角。
`rotation_magnitude_deg` 是当前姿态相对零位的完整旋转角（0–180°），不依赖存储轴，
用于判断是否有足够旋转量来验证轴。`translation_along_axis_m` 是沿轴的
带符号平移，`translation_vector_m` 是相机坐标系下的完整平移向量。`axis_match=false` 表示
当前帧重新估计的轴与存储轴偏差超过阈值；没有足够旋转时会显示为 `unknown`。

`translation_vector_m` 是相对刚体变换中的平移项，不是标签中心的位置差。
`translation_perpendicular_norm_m` 是该平移项的垂直分量大小，不是轴模型的拟合残差。
绕不经过相机原点的固定轴旋转也会产生非零垂直分量：若轴上一点为 `p`，则
`t = (I - R) p + d * u`。因此不能单凭这个数值大就判定标定失败。
若在明显旋转且保持稳定的位姿仍持续出现较大轴夹角，应检查 AprilTag 固定情况、
相机是否移动以及检测位姿的稳定性。
