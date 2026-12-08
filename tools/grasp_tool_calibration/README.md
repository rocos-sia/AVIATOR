# 双手静态抓握工具校准

真机后端使用 `third_party/xCoreSDK-0.7.1` 中 AR 专用的 `rokae::ArRobot`（七轴），头文件和静态库取自同一 SDK 目录。

先手动示教，让双手握住轮盘把手并保持静止。工具读取双臂实测关节角，按 Core 使用的
URDF 做正运动学，再结合轮盘的实际角度、推拉位移，反算 `grasp.json` 中
`tool.left` 和 `tool.right` 的 `position`、`quaternion`。可使用下面的图形界面完成
节点管理、机械手控制和双臂拖动，也保留原有命令行方式。计算结果先预览，明确执行写回后
才会备份并更新文件。

## 图形界面

在仓库根目录构建：

```bash
cmake -S . -B build
cmake --build build --target aviator_grasp_tool_session aviator_bus -j2
```

界面服务需要 Python 3、NumPy、PyYAML、pyzmq；真实相机仍使用已有的
`apriltag_realsense` 环境及相机依赖。真机连接需要构建时启用 `AVIATOR_BUILD_XCORE_SDK`。
使用新脚本启动，原有启动脚本不需要修改：

```bash
./scripts/start_grasp_calibration_ui.sh
```

默认界面地址为 `http://127.0.0.1:8766`，启动后自动打开本机浏览器。界面服务只监听
localhost，打开页面不会立即连接硬件。`--no-browser` 可关闭自动打开，`--port` 可修改
本地端口；完整选项使用 `./scripts/start_grasp_calibration_ui.sh --help` 查看。

启动脚本默认使用 `python3` 运行 UI；可通过 `UI_PYTHON` 指向安装了上述 Python 依赖
的解释器。手控制在 native session 内运行，无需机械手 Python 环境。相机默认使用
`~/miniconda3/envs/apriltag_realsense/bin/python`，不存在时回退到 UI 解释器，可通过
`--camera-python` 覆盖。例如：

```bash
UI_PYTHON=~/miniconda3/envs/apriltag_realsense/bin/python \
  ./scripts/start_grasp_calibration_ui.sh \
  --camera-python ~/miniconda3/envs/apriltag_realsense/bin/python
```

配置文件可通过 `--robot-config`、`--system-config`、`--hand-config`、`--camera-config`
指定；页面会显示实际路径和机械臂地址。原生程序默认从 `build/bin` 查找，可通过
`AVIATOR_BIN` 指定整个目录，或分别设置 `--session-helper`、`--bus-helper`。
节点与 SDK 日志优先保存到 `logs/grasp_calibration_ui/时间戳-PID/`；若仓库日志目录不可写，
自动改用 `${XDG_STATE_HOME:-~/.local/state}/aviator/logs/aviator-grasp-calibration-ui-*`，重启后保留。
部署默认日志根目录为 `/opt/aviator-data/logs`；`AVIATOR_LOG_ROOT` 可统一覆盖默认根目录。
启动时会打印实际日志目录，采样报告也写入同一目录。每个机械臂 helper 在该目录下
使用独立的 `arms-时间戳/` 工作目录，SDK 自身的日志位于其中的 `logs/`；
`arms-时间戳.log` 首行会记录该工作目录，避免 SDK 写入仓库内无权限的 `logs/` 时中止。
可用 `--log-dir` 指定持久保存位置；
显式指定 `--log-dir` 或 `AVIATOR_LOG_ROOT` 后，目录不可写时会报错，不会自动换位置。

使用普通用户启动即可。不要为日志权限问题改用 `sudo`：它可能切换 Python 环境，
导致普通用户已安装的 NumPy、PyYAML、pyzmq 无法导入。也可直接指定可写目录：

```bash
./scripts/start_grasp_calibration_ui.sh --log-dir "$HOME/aviator-logs/grasp"
```

可先检查模拟流程：

```bash
./scripts/start_grasp_calibration_ui.sh --dry-run
```

模拟模式不连接真实机械臂、机械手或相机，也不启动这些设备节点；机械臂使用模拟关节
角执行相同的 FK，轮盘和机械手反馈为模拟数据。可以演示拖动状态、采样和预览，但禁止
写回 `grasp.json`，不能用模拟结果做真实标定。

### 界面操作顺序

1. 退出 Core、Manipulator、已有机械手节点和其他机械臂控制程序。选择“相机实时测量”
   或“手动填写”，点击“准备环境 · 在线手张开”。工具创建自己的 Bus 和 native 标定会话；
   相机模式同时启动 Camera，手动模式不启动 Camera。已有节点或端口冲突会报错，
   工具不会接管或终止外部节点。
2. 根据需要开启左臂、右臂或双臂拖动，手动将双手放到轮盘把手处。拖动通过 SDK 切换
   **手动模式 → 下电 → 关节空间自由拖动**，使用
   `enableDrag(DragParameter::jointSpace, DragParameter::freely, ec, false)`。
   最后一个参数为 `false`，保留机械臂末端拖动按钮的要求。
   拖动按所选机械臂的连接和运行状态检查，不要求机械手反馈或指令确认；
   任一侧或双侧机械手未连接、禁用或正在恢复时，已连接的机械臂仍可拖动和标定。
   双臂仍必须连接，并现场确认两侧均已摆到对应标定位置；缺少机械手时也须对准预期工具位姿。
3. 使用张开/握紧按钮调整左手、右手或双手，观察实际抓握状态。目标读取
   `config/system.yaml` 的 `core_hand.open` / `core_hand.close`；当前默认值如下。
4. 结束双臂拖动，让双臂和轮盘保持静止。网口手节点独立于机械臂 SDK 运行。
   相机模式确认页面上换算后的角度、位移有效；手动模式直接输入 Core 坐标中的
   实际角度（度）和推拉位移（米）。
5. 点击“保持静止并采样预览”，查看两侧新旧工具位姿、变化量、静止波动和重建残差。
   采样与拖动使用同一组持续连接的机械臂会话，采样不会临时创建另一套 SDK 连接。
6. 点击“备份并写回 grasp.json”。界面保存刚才预览的结果，不重新采样；若配置在此期间
   已被修改，写回会被拒绝。后续手部操作、拖动或新采样会使旧预览失效。
7. 完成后点击“结束会话 · 结束拖动并张开双手”。工具先结束自己开启的拖动、
   下电并断开机械臂 SDK，再停止手部消息线程及节点，由手节点按反馈健康状态执行安全张开。

```yaml
core_hand:
  open:
    left: [0.5, 1, 1, 1, 1, 1]
    right: [0.5, 1, 1, 1, 1, 1]
  close:
    left: [0.5, 0, 0, 0, 0, 0]
    right: [0.5, 0, 0, 0, 0, 0]
```

六个通道依次为拇指旋转、拇指弯曲、食指、中指、无名指、小指。界面持续发送当前手部
目标，避免只发一次命令后触发机械手命令超时；单手按钮保持另一只手的目标不变。
“指令已确认”表示当前开合请求的速度、力阈值、角度写入均收到设备应答，且仍有新鲜反馈；
不能证明实际已握住轮盘。持续发布同一请求仅维持会话，正常情况下不会重复写入角度。

页面关闭会请求结束会话；若页面心跳失联约 10 秒，仍在运行的界面服务也会结束自有
拖动并张开双手。终端 Ctrl+C 同样执行退出清理。**退出会张开双手**，应先确保轮盘
及机械臂无需依靠手指抓握保持位置。SDK 断连操作本身会停止机械臂运动。
此清理依赖服务和设备通信仍可工作；进程被强制杀死、断电或网络故障时不能保证执行。
进程冲突检查仅覆盖本机同一用户；SDK 必须建立连接后才能查询机械臂运行状态，
拒绝外部控制后断开 SDK 也可能停止那台机械臂。因此准备前仍须退出所有其他控制与示教程序，
不能把准备按钮当作对其他控制器无影响的状态探测。

相机仍使用下面介绍的转换：`angle = -theta`、`displacement = -translation - 0.080`，
合法位移范围为 `[-0.150, 0] m`。相机数据超范围时拒绝，不自动限幅。界面采样复用
原工具的同主机时钟检查、数据时效检查、相机时间配对和静止性检查。手动输入不再转换。

### 轮盘位移静止检查失败

`wheel displacement is not static: span 0.00318575 m` 表示本次采样位移的最大值减最小值
为 **3.18575 mm**，超过默认 **3 mm** 阈值；这不是轮盘绝对位移，也不代表部署依赖缺失。
新版提示会直接显示毫米单位的采样范围与阈值。

先结束双臂拖动，确认双臂和轮盘停稳后重新采样；若仍失败，检查相机与标记是否固定、
标记是否被遮挡以及测量值是否抖动。仅凭范围值无法区分实际运动与视觉噪声。
确认实物静止且校准精度允许后，可在界面 **03 / 采样 → 轮盘位移静止阈值 / mm**
直接修改容差（例如 4），然后点击“保持静止并采样预览”，无需重启服务。
输入必须为有限正数，操作期间输入框禁用。修改阈值后需重新采样才能写回，
预览会同时显示本次位移波动与实际使用的阈值。

界面初始值默认为 3 mm，也可以用启动参数指定：

```bash
./scripts/start_grasp_calibration_ui.sh --max-wheel-displacement-span-mm 4
# 已部署的工控机（需先更新到支持此参数的版本）
/opt/aviator/share/aviator/scripts/start_grasp_calibration_ui.sh --max-wheel-displacement-span-mm 4
```

每次采样提交的阈值在当前服务中保留，刷新页面后仍会显示；重启服务恢复启动值。
实际使用的阈值记录在成功预览报告的 `limits` 中。增大阈值会接受更大的测量波动，
不能提高相机精度。若已有独立、可靠的轮盘实际角度与位移，也可选择“手动填写”；
手动值必须使用 Core 坐标约定，不能为避开检查随意填写零值。

## 命令行工具：准备

在仓库根目录构建采样程序：

```bash
cmake -S . -B build
cmake --build build --target aviator_grasp_tool_state -j2
```

Python 入口使用相机的 Conda 环境，需要 NumPy、PyYAML；相机模式还需要 pyzmq。默认从仓库
`build/bin`、`build/release/bin` 依次寻找 `aviator_grasp_tool_state`，也可以用
`--state-helper /绝对路径/aviator_grasp_tool_state` 指定其他构建目录。
真机采样需要该程序构建时启用 `AVIATOR_BUILD_XCORE_SDK`。

运行前退出 Core 和 Manipulator，不要启动 `start_aviator.sh` 或相机随动 Core。
完成拖动后结束示教运动，确认双臂和轮盘保持静止。工具不使能、不切换自动/实时模式、
不修改 SDK 工具参数、不发送轨迹；但 **SDK 断连操作本身会停止机械臂运动**，因此不能
在其他控制程序或运动仍运行时使用。机械手应已保持合适的抓握状态，**命令行采样工具**
不会控制手指；前面介绍的 UI 则包含明确的手部与拖动控制。

默认读取仓库 `config/robot.yaml`，可用 `--robot-config PATH` 覆盖；URDF、姿态配置
和待更新的抓取文件路径均按该 YAML 所在目录解析。真机地址来自其中的
`rokae.left_ip`、`rokae.right_ip`。

## 使用相机测量轮盘

只启动 Bus 和相机，不启动 Core、Manipulator 或 Gateway。在不同终端执行：

```bash
./build/bin/aviator_bus --config config/system.yaml
```

相机继续使用已有命令；需保证 `/tmp/aviator_session.uuid` 中有有效 session UUID。
如果是独立校准的新会话且文件不存在，可先运行
`~/miniconda3/envs/apriltag_realsense/bin/python -c 'import uuid; print(uuid.uuid4())' > /tmp/aviator_session.uuid`。

```bash
~/miniconda3/envs/apriltag_realsense/bin/python nodes/camera/main.py \
  --config config/camera.yaml --recording-config config/recording.yaml \
  --camera-id cockpit --session "$(cat /tmp/aviator_session.uuid)" \
  --show --print-pose
```

预览校准结果，同时保存采样和结果报告：

```bash
~/miniconda3/envs/apriltag_realsense/bin/python tools/grasp_tool_calibration/calibrate.py \
  --wheel-source camera --camera-id cockpit \
  --report /tmp/grasp-tool-preview.json
```

确认预览结果后，保持当前姿态，再执行一次采样并写回：

```bash
~/miniconda3/envs/apriltag_realsense/bin/python tools/grasp_tool_calibration/calibrate.py \
  --wheel-source camera --camera-id cockpit --write \
  --report /tmp/grasp-tool-written.json
```

相机输入使用 `camera.detection.steering_wheel`，按 Monitor 的约定转换：

```text
angle_rad      = -theta_rad
displacement_m = -translation_along_axis_m - 0.080
```

相机轴向平移 `-0.080 / 0 / +0.070 m` 分别对应 Core 位移 `0 / -0.080 / -0.150 m`。
相机与工具须运行在同一主机，使用相同的单调时钟。默认连接 `tcp://127.0.0.1:5556`，
可用 `--endpoint` 覆盖。相机输入会检查有效性、时效、时钟、session 和标定标识连续性，
并与关节采样按时间配对；采样期间不要重启相机或更新相机标定。
超出模型位置范围时拒绝校准，不通过限幅隐藏错误。相机轮盘零位、轴向标定应事先完成。

## 手动指定轮盘位形

手动模式仍读取真实机械臂关节角，但不需要 Bus 和相机。角度、位移直接使用
**Core 坐标约定**，不会再次进行上述相机转换。角度可以用 `--angle-deg` 或
`--angle-rad` 指定，二者只选一个。角度范围为 `[-0.87266, 0.87266] rad`（约 ±50°）；
位移单位为米，范围为 `[-0.150, 0]`。输入超限会拒绝，不会自动限幅。

```bash
~/miniconda3/envs/apriltag_realsense/bin/python tools/grasp_tool_calibration/calibrate.py \
  --wheel-source manual --angle-deg 0 --displacement-m -0.080 \
  --report /tmp/grasp-tool-manual.json
```

需要写回时加 `--write`。手动值必须描述采样时的真实轮盘姿态；程序无法验证输入值
是否与轮盘实际位置相符。

## 输出与计算约定

默认采集 20 组关节数据，采样间隔为 50 ms，可用 `--samples` 和 `--interval-ms` 调整。
Python 校准入口接受 3～500 组样本。
`--timeout-s` 默认为 20 秒，必须大于总采样跨度。采样期间检查静止程度，相关选项如下：

| 参数 | 默认值 | 检查内容 |
| --- | ---: | --- |
| `--max-joint-span-deg` | 0.2 | 每个关节采样期间的最大值减最小值，度 |
| `--max-position-span-mm` | 2 | 同侧法兰任意两帧的位置距离，mm |
| `--max-rotation-span-deg` | 0.5 | 同侧法兰任意两帧的姿态差，度 |
| `--max-wheel-angle-span-deg` | 0.5 | 轮盘角度采样范围，度 |
| `--max-wheel-displacement-span-mm` | 3 | 轮盘推拉位移采样范围，mm |

默认 `--max-age-ms 250` 限制关节/相机样本接收年龄，`--max-sync-ms 100` 限制
相机采样与双臂读取起止时刻的最大差；相机最低置信度为 `--min-confidence 0.5`。
这些阈值可按静止噪声调整，增大阈值也会放宽对运动和测量误差的拒绝条件。

程序分别显示左右工具的新旧参数、平移变化量（mm）、旋转变化量（度）和同姿态重建残差。
`--report PATH` 保存采样、轮盘测量和计算结果，便于复查。报告在写回 `grasp.json`
之前生成，其中的 `write_requested` 仅表示请求了写回，不代表写回成功。是否写回成功及
原文件的实际备份路径，以控制台输出为准。

每侧计算使用同一坐标关系：

```text
T_aircraft_flange = FK(实测关节角)
T_aircraft_grasp  = wheel_origin × SE3(Rz(angle), [0, 0, displacement]) × grasp[side]
T_flange_tool     = inverse(T_aircraft_flange) × T_aircraft_grasp
```

`grasp[side]` 是 `grasp.json` 顶层的 `left` / `right` 抓取位姿。
正运动学计算法兰位姿，不依赖旧的 `tool`。保存的位置单位为米，四元数顺序为
**`[w, x, y, z]`**。写回仅更新两侧工具位姿；保留其他配置字段，先备份原文件字节，
再原子替换目标文件。控制程序下次启动时加载新值。

单个静态姿态会把 `wheel_origin`、把手模型、相机标定等误差一并吸收到 `tool` 中。
同姿态重建残差验证的是这次反算关系，不是独立的精度测量。建议校准后换一个轮盘
角度或位移，重新手动摆好双手，只运行预览，比较反算出的工具参数是否一致。

## 离线检查

`--joints-file` 可替代 SDK 采样。文件为 JSON 对象，左右各 7 个关节角，按 J1～J7
排列，单位为弧度。例如下面的零关节姿态仅用于检查计算流程，不代表正确抓握位置：

```json
{"left": [0, 0, 0, 0, 0, 0, 0], "right": [0, 0, 0, 0, 0, 0, 0]}
```

将其保存为 `/tmp/grasp-joints.json`，运行：

```bash
~/miniconda3/envs/apriltag_realsense/bin/python tools/grasp_tool_calibration/calibrate.py \
  --joints-file /tmp/grasp-joints.json \
  --wheel-source manual --angle-rad 0 --displacement-m -0.080 \
  --report /tmp/grasp-tool-offline.json
```

这个组合不连接机械臂，也不需要 Bus 或相机。也可只检查原生程序的法兰 FK 输出：

```bash
./build/bin/aviator_grasp_tool_state --robot-config config/robot.yaml \
  --joints-file /tmp/grasp-joints.json --samples 3 --interval-ms 1
```

静态文件模式只能验证计算和文件格式，不能验证实机稳定性或轮盘测量误差。


### 独立 Modbus TCP 手控制

真实标定会话启动独立 `rh56ftp_hand/launch.py` 手节点，机械臂继续由 native helper 管理。
手节点直接连接 `rh56ftp_hand.yaml` 中的左右手 IP，默认端口 6000。
`start_grasp_calibration_ui.sh --fake-hand` 仅模拟双手；`--dry-run` 仍为完整离线 UI。
手参数来自 `--hand-config`，总线和发布者身份来自 `--system-config`；
其中 `xcore_sdk_hand.enabled` 必须为 `false`。
`--hand-python` / `HAND_PYTHON` 指定含 PyYAML、pyzmq、pymodbus==3.11.4 的 Python，
启动前检查依赖，失败时不会连接机械臂。

手节点启用且 `photoelectric_emergency.enabled=true` 时，准备环境会先校验光电配置，
再按 Bus → 光电采集 → 手节点的顺序启动；退出时先停手节点，再停光电和 Bus。
光电进程异常退出会触发会话清理。首次有效 X1=1 前手部禁写，X1=0 或输入失效后
锁存禁写；界面显示等待信号或急停提示，恢复信号后须结束并重新准备环境。
`--photoelectric-config`（或 `PHOTOELECTRIC_CONFIG`）可指定采集配置，默认位于
所选 system 配置同目录；`--photoelectric-helper` 可指定采集程序，默认来自 `AVIATOR_BIN`。
采集配置的总线发布地址和发布者必须匹配 system 配置。光电日志保存在本次会话的
`photoelectric-*.log`。`--dry-run`、禁用双手或关闭光电联锁时不启动采集节点。

### 负载与电源切换

UI native 会话连接每台机械臂并确认空闲后，使用与 `nodes/manipulator/rokae_sdk.cpp`
相同的负载：质量 `0.71 kg`、重心 `[0.02134, -0.02368, 0.11188] m`、惯量
`[0, 0, 0] kg·m²`。先更新 `Toolset::load` 并保留已有工具／工件坐标系，再临时进入
`RtCommand`，通过 `getRtMotionController()->setLoad()` 设置负载，最后返回 `Idle`。
这是 SDK 获取 RT 控制器的前置条件；该步骤不启动实时运动循环、不发送机械臂运动目标。
任一步失败会报告并清理连接；负载设置成功会在 native 日志输出参数。
独立命令行采样程序仍仅读取关节，不设置负载或电源。

网口手节点不调用机械臂 SDK，也不设置末端供电。自由拖动仍由 native helper 执行
手动模式 → 下电 → `enableDrag(jointSpace, freely, ec, false)`，需要按住末端拖动按钮。

### 手控制与反馈

开合目标来自 `system.yaml` 的 `core_hand`，UI 持续发布当前目标。
速度、力阈值、逐通道保持和故障处理均复用 [rh56ftp_hand 节点](../../nodes/rh56ftp_hand/README.md)。
`state_period_ms` 控制读取和发布周期；`position_write_hz`、`position_read_hz`、
`telemetry_read_hz`、`rs485_timeout_ms` 为 SDK 参数，网口节点不使用。
退出时停止机械臂会话，再停止手部消息线程和节点；手节点根据反馈健康状态执行安全张开。

手部在线状态、指令确认不影响静态标定；机械手掉线不会清除已有预览。
手部按钮仍要求对应侧反馈有效，采样、保存仍要求双臂静止及测量有效。
浏览器失联、显式结束及设备会话退出仍执行会话清理。

### 缺少机械手时标定

直接使用原启动脚本，无需 `--fake-hand`。准备不再等待双手反馈或 ACK；双臂连接、结束拖动
并保持静止，视觉测量有效且通过新鲜度、时间同步和稳定性检查后，即可采样和写回两侧工具参数。
手动轮盘位形模式同样不要求机械手在线。此模式仍同时计算 `tool.left` 和 `tool.right`，
不能只摆好一侧而让另一侧停在任意位置。

可在 `rh56ftp_hand.yaml` 中将缺失侧的 `left_enabled` 或 `right_enabled` 设为 `false`，
该侧不会启动手部通信；两侧均禁用时跳过手节点，仍保留机械臂和相机连接。
机械手指令操作仍要求对应侧反馈有效；实际抓握／对准情况由操作者现场确认，视觉仅测量轮盘位形。
