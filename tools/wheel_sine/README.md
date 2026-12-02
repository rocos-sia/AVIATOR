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

范围：滚转峰值 `(0,10]°`，推拉峰值 `(0,30]mm`，频率 `0.05～6 Hz`；
稳定周期 `0～20`，测量周期 `2～100`，总时长最多 1800 秒。
中心 ± 幅值须满足现有接口 ±50°、绝对位移 −150～0 mm 的范围，否则拒绝启动。
这些范围是工具输入限制，不保证特定负载的跟随性能。测试经过现有 Servo/Ruckig/IK 控制链路。
高频时可减小幅值并增加稳定、测量周期；例如 6 Hz 的 2 个稳定周期只有 0.33 秒，
启动暂态可能尚未消失。测试完成表示已完成激励与采集，是否能报告相位还取决于实际反馈质量。

## 反馈与相位含义

真机默认 **关节 FK 估计**：使用 Core 的 `wheel_joint_measurement`，来自真实机械臂关节反馈，
包括 fake-hand 模式。它依赖抓握几何假设，不能证明真实手夹紧、轮盘无滑动或轮盘实际运动。
MuJoCo 默认 **轮盘实测 / 仿真**：使用设备明确提供的 `wheel_measurement`。
不提供该通道的真机不能选用它。抓握来源 camera 不意味着此通道是相机反馈。

内部 `wheel_reference` 只画灰色诊断曲线，不参与相位计算。不会自动切换反馈来源。
所选反馈无效、超过 100 ms、Core 不就绪、指令确认超时或测试事件循环停顿超过 100 ms 时中止。
目标以约 50 Hz 提交，等待上一条确认后才提交下一条；不会补发积压的轨迹点。
发送按固定时间槽调度，确认延迟不会逐次累积为发送节拍漂移。
UI 每 5 ms 轮询采集，控件约 20 Hz 刷新、曲线约 10 Hz 刷新；实际反馈率由原始样本时间戳计算。
退出控制三秒内未确认则断开输入租约，由既有网关/Core 看门狗处理。

稳定测量段使用原始反馈单调时钟，对反馈进行
`a*sin(2πft)+b*cos(2πft)+c` 最小二乘拟合。输入基波使用完整 `commands.csv` 中的发送时间，
将每条目标视为保持到下一条发送的阶梯信号，在完整测量周期内积分计算，
避免仅在反馈采样时刻抽取阶梯目标引入相位偏差。传输及 Servo 链路的延迟仍属于测得的响应。
曲线和 `samples.csv` 中的目标仍是该反馈时刻最近发送的目标。
**滞后为正、超前为负**，范围 `[-180°,180°)`；等效延迟 `lag/(360*f)` 秒。
单频相位存在整周期歧义，不能用于确定多周期绝对传输延迟。
50 Hz 链路在 6 Hz 下约有 8.3 点/周期，因此使用已知频率的基波估计，
要求反馈至少 12 点，且目标与反馈各自平均每周期至少 6 点、最大间隔不超过 1/4 周期；
测量段首尾也须有样本覆盖（边缘缺口不超过中位采样间隔的 1.5 倍或 1/4 周期，取较小值）。
这些条件用于单频拟合，不代表能恢复高频谐波或辨识整套系统带宽。
重复反馈时间戳不重复计样。覆盖不足、发送或反馈采样不足、幅值过小或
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
- `summary.csv`：相位滞后、等效延迟、幅值比、输入/反馈残差、实际发送/反馈率、每周期采样点数与有效性；无效结果附原因。

CSV 通过有界队列在后台逐行写入，磁盘短暂阻塞不会卡住采集或输入租约。
写入失败或积压达到队列上限时中止测试；后台线程不会发送指令或续约。
停止后界面显示“正在保存 CSV”，保存完成后才允许下一次测试；写入失败会显示原因，
`run.json` 在仍能写入时附带 `recording_error`。关闭窗口先断开输入租约，最多等待 3 秒完成文件保存。
曲线显示当前整次测试，绘图抽点不影响 CSV 或相位计算。

## 验证

```bash
/usr/bin/python3 -m unittest discover -s tools/wheel_sine -p 'test_*.py' -v
/usr/bin/python3 tests/wheel_sine_process_test.py \
  "$PWD/build/bin/aviator_bus" "$PWD/build/bin/simulation" \
  "$PWD/build/bin/aviator_core_managed" "$PWD/build/bin/flight_gateway" "$PWD"
```

离线测试覆盖 6 Hz 边界、2 周期采样、阶梯输入相位、已知一阶响应、缺样/失真拒绝，
以及磁盘阻塞、写入失败和队列积压时的停止与保存行为。
进程测试使用隔离端口和临时配置，验证低频与 6 Hz 双轴采集、相位质量检查、CSV、中途停止和松手；不连接真实设备。
此测试的临时配置使用 wheel_initial，实际启动脚本始终保留用户的抓握来源。
