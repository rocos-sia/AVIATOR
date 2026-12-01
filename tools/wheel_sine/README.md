# 轮盘正弦跟随测试 UI

```bash
./scripts/start_wheel_sine_ui.sh --fake-hand
./scripts/start_wheel_sine_ui.sh                     # 真实机械臂与真实双手
./scripts/start_wheel_sine_ui.sh --simulation --headless
./scripts/start_wheel_sine_ui.sh --fake-hand --dry-run
```

使用 `scripts/start_aviator.sh` 的节点启动、互斥锁、就绪检查和有序退出。
`--fake-hand` 只模拟双手，机械臂仍真实运动，不能与 `--simulation` 同用。
`--headless` 仅隐藏 MuJoCo 窗口，测试 UI 仍需要桌面显示。
依赖 `UI_PYTHON`（默认 `/usr/bin/python3`）提供 tkinter、numpy 和 PyYAML。
网关/Core 需要现有 test-ui 与 wheel_joint_measurement 支持：

```bash
cmake --build build --target flight_gateway aviator_core_managed -j4
```

## 使用流程

1. 在 `config/robot.yaml` 设置 `grasp_wheel.source: camera` 或 `wheel_initial`。
   工具不覆盖此配置。真机 camera 模式由启动器启动相机并预热；仿真由仿真节点提供相机数据。
   修改配置后应重新启动工具；运行结果保存启动时读取的配置快照。
2. 启动窗口，依次点击 **Home → 抓握**，等待 FOLLOWING 且刚度切换完成。
3. 设置运动轴、峰值幅值、频率、稳定周期、测量周期、反馈通道和 CSV 目录。
4. 点击 **开始正弦测试**。中心采用此刻 Core 的抓握位置参考，另一轴保持不变。
   先进入 CONTROL 保持中心，然后按一周期平滑渐入、设定稳定周期、设定测量周期、一周期渐出执行。
5. 完成后退出 CONTROL，保持抓握；可更换参数重复测试，或点击松手。
   中途停止保留部分 CSV，但不输出完整测试相位。关闭窗口 / Ctrl+C 按启动器既有流程停机。

范围：滚转峰值 `(0,10]°`，推拉峰值 `(0,30]mm`，频率 `0.05～1 Hz`；
稳定周期 `0～20`，测量周期 `2～100`，总时长最多 1800 秒。
中心 ± 幅值须满足现有接口 ±50°、绝对位移 −150～0 mm 的范围，否则拒绝启动。
这些范围是工具输入限制，不保证特定负载的跟随性能。测试经过现有 Servo/Ruckig/IK 控制链路。

## 反馈与相位含义

真机默认 **关节 FK 估计**：使用 Core 的 `wheel_joint_measurement`，来自真实机械臂关节反馈，
包括 fake-hand 模式。它依赖抓握几何假设，不能证明真实手夹紧、轮盘无滑动或轮盘实际运动。
MuJoCo 默认 **轮盘实测 / 仿真**：使用设备明确提供的 `wheel_measurement`。
不提供该通道的真机不能选用它。抓握来源 camera 不意味着此通道是相机反馈。

内部 `wheel_reference` 只画灰色诊断曲线，不参与相位计算。不会自动切换反馈来源。
所选反馈无效、超过 100 ms、Core 不就绪、指令确认超时或测试事件循环停顿超过 100 ms 时中止。
目标以约 50 Hz 提交，等待上一条确认后才提交下一条；不会补发积压的轨迹点。
退出控制三秒内未确认则断开输入租约，由既有网关/Core 看门狗处理。

稳定测量段使用原始反馈单调时钟；按发送时间查找当时最近发送的目标，进行
`a*sin(2πft)+b*cos(2πft)+c` 最小二乘拟合，输出幅值比及相位滞后。
**滞后为正、超前为负**，范围 `[-180°,180°)`；等效延迟 `lag/(360*f)` 秒。
单频相位存在整周期歧义，不能用于确定多周期绝对传输延迟。
重复反馈时间戳不重复计样。覆盖不足、每周期少于 20 点、较大采样间断、幅值过小或
拟合残差超过幅值 25% 时显示无法可靠计算，不填入貌似有效的数值。

## 输出

源码运行默认 `output/wheel_sine/<日期时间>/`；部署版默认
`/opt/aviator-data/logs/wheel_sine/<日期时间>/`，使用部署器创建的可写日志目录，
不写入 `/opt/aviator` 的程序目录。设置 `AVIATOR_RECORDING_DIR` 时优先使用该目录下的
`wheel_sine/`。也可在界面中选择其他当前用户可写的目录。每次单独目录：

- `samples.csv`：反馈采样/接收时间、相对时间、是否测量段、对应已发送目标、反馈、反馈减目标误差、
  内部参考、单位、轴、峰值幅值、频率、反馈来源、运行模式和抓握来源。
- `commands.csv`：所有正弦目标发送时间、指令 ID、滚转 rad、位移 m。
- `run.json`：参数、中心位置、系统/机器人配置快照、运行模式、完成状态及分析结果。
- `summary.csv`：相位滞后、等效延迟、幅值比、拟合残差与有效性；无效结果附原因。

CSV 逐行写入，停止后可以回溯原始数据。曲线显示当前整次测试，绘图抽点不影响 CSV 或相位计算。

## 验证

```bash
/usr/bin/python3 -m unittest discover -s tools/wheel_sine -p 'test_*.py' -v
/usr/bin/python3 tests/wheel_sine_process_test.py \
  "$PWD/build/bin/aviator_bus" "$PWD/build/bin/simulation" \
  "$PWD/build/bin/aviator_core_managed" "$PWD/build/bin/flight_gateway" "$PWD"
```

进程测试使用隔离端口和临时配置，验证完整采集、相位、CSV、中途停止和松手；不连接真实设备。
此测试的临时配置使用 wheel_initial，实际启动脚本始终保留用户的抓握来源。
