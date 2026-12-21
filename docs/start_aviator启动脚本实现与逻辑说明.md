# start_aviator.sh 实现与逻辑说明

更新日期：2026-12-17
说明对象：`scripts/start_aviator.sh`，以及它直接调用的环境初始化、配置检查和设备就绪接口。  
代码基线：当前工作区实现（项目版本字段24.0.0，包含待机直接控制、刚度切换开关及空闲状态自动恢复使能；本次未升级版本）；启动脚本共 538 行。本文以当前文件内容为准，行号仅辅助定位，关键文件校验值见第16节。

## 1. 脚本职责与整体结构

`start_aviator.sh` 是 AVIATOR 的多进程启动、监督和退出编排入口。无参数时选择真机系统配置，启动 Rokae 机械臂和独立 RH56FTP 手节点；配置中也可将手节点设为模拟手。脚本负责把系统配置、设备进程、控制进程、可视化和记录功能组织成一次运行。

主要职责如下：

1. 确定源码或部署目录，加载环境默认值，解析参数并检查组合是否合法。
2. 选择系统与输入网关配置，判断真实相机是否需要启动。
3. 检查依赖、配置、录制目录、单实例锁与 sudo 认证条件。
4. 按依赖顺序启动节点，等待设备 READY、相机预热及 Monitor HTTP 就绪。
5. 持续检查本次创建的进程，区分必需节点、可选 TTS 和测试窗口退出。
6. 在正常关闭、故障或信号到达时，先停止 Core，再停止手节点，最后清理其余进程。

运动规划、抓握算法、通信协议解析和 X1 联锁判断由对应节点实现。脚本组织这些节点，但不直接发送机械臂运动指令，也不在 Bash 中实现业务状态机。脚本打印“所有节点已启动”只说明启动编排完成，不能据此认定机器人已完成初始化或回位。当前生产 Core 默认在初始化使能后确认双手张开，再自动回 Home 至 STANDBY；该流程由 Core 执行，脚本没有等待 STANDBY 的额外关卡。

### 1.1 源码阅读索引

| 行号 | 内容 | 阅读重点 |
| --- | --- | --- |
| 1-23 | 严格模式、环境加载、状态初值 | 路径来源和远程开关校验 |
| 24-65 | 参数解析与互斥检查 | 参数只设置布尔状态，随后统一组合判断 |
| 66-142 | 配置、程序路径、相机判定、超时校验 | 配置优先级和提前失败 |
| 143-196 | 运行状态、进程组信号、回收函数 | PID、进程组及 sudo 会话的区别 |
| 197-259 | cleanup、check_nodes | 有序退出和故障传播 |
| 260-311 | start、wait_device_ready | 通用启动封装和 READY 门槛 |
| 313-418 | 浏览器发现、预检查、锁、trap、会话 | 真正启动设备之前的准备 |
| 420-501 | 按条件启动节点 | 真机、仿真及附加功能分支 |
| 503-538 | HTTP 就绪、浏览器、Logger、监督循环 | 启动完成条件和持续运行 |

### 1.2 主流程

```text
加载 runtime_env.sh，定位 ROOT 并切换工作目录
  -> 解析参数，校验互斥和远程模式
  -> 选择配置，解析真机相机条件，检查基础环境值
  -> 非 dry-run：依赖/配置检查、锁、认证、日志与 trap
  -> Bus
  -> 真机：Photoelectric -> Manipulator -> READY -> Hand
     仿真：Simulation -> READY
  -> Gateway -> [轮盘测试 UI] -> [TTS]
  -> [真实 Camera -> 预热 5 秒]
  -> Managed Core（内部执行：X1许可 -> 初始化保持原位 -> 双手确认 -> Home -> STANDBY）
  -> Monitor -> HTTP 就绪（不等待 Core 回位完成）
  -> [浏览器] -> [Logger]
  -> 每秒检查进程
  -> 退出事件 -> Core -> Hand -> 其余节点 -> 回收与报告
```

方括号表示按条件执行。dry-run 仍执行参数、路径和部分配置逻辑，但在启动函数中只打印命令。

## 2. Shell 执行方式与路径解析

### 2.1 严格模式

脚本使用 `#!/usr/bin/env bash` 和 `set -Eeuo pipefail`，需要 Bash，不能使用 `sh scripts/start_aviator.sh` 代替。

| 选项 | 作用 | 在本脚本中的意义 |
| --- | --- | --- |
| `-e` | 普通未处理命令失败时退出 | 准备或启动步骤失败时结束执行；条件判断等上下文有例外 |
| `-E` | ERR trap 可向函数等上下文继承 | 当前没有定义 ERR trap，实际清理由 EXIT trap 承担 |
| `-u` | 引用未定义变量时报错 | 可选环境值使用 `${VAR:-默认值}`，数组提前初始化 |
| `pipefail` | 管道中失败命令影响整体状态 | 避免只看管道末尾命令而掩盖失败 |

布尔变量保存的是字符串 `true`、`false`，通过 `$SIMULATION` 等形式执行对应命令判断。命令参数使用 Bash 数组和 `"${array[@]}"` 展开，保留带空格路径的参数边界；没有通过 `eval` 拼接执行启动命令。

### 2.2 ROOT 与部署识别

脚本通过 `BASH_SOURCE[0]` 找到自身目录，取上一级为 `ROOT`，随后 `cd "$ROOT"`。因此从其他当前目录调用脚本时，内部的 `config/...`、`nodes/...`、`tools/...` 仍按资源根目录解释。

| 场景 | ROOT | 默认二进制目录 |
| --- | --- | --- |
| 源码目录 | 仓库根目录 | `$ROOT/build/bin` |
| 安装目录 | `<prefix>/share/aviator` | `<prefix>/bin` |
| 显式覆盖 | ROOT 仍由脚本位置决定 | 环境变量 `AVIATOR_BIN` |

安装识别条件是 `$ROOT/../../release-version.json` 存在。当前脚本不会自动搜索 `build/release/bin`、`build/debug/bin`，也不会编译缺失的二进制文件。其他构建目录应通过 `AVIATOR_BIN` 指定。

### 2.3 runtime_env.sh 的优先级

同目录存在 `runtime_env.sh` 时，先 source 再执行主脚本默认值计算。当前辅助脚本在识别到安装目录后：

1. 为未设置的 `AVIATOR_BIN` 选择安装包 `bin`。
2. 设置 `PYTHONDONTWRITEBYTECODE=1`。
3. 若 `<prefix>/cache/python/bin/python` 可执行，为未设置的 CAMERA、HAND、UI 等 Python 变量选择该解释器。

安装目录识别分支结束后，源码与部署两种场景都设置未指定的 `AVIATOR_RECORDING_DIR`：优先使用非空 `AVIATOR_LOG_ROOT`，否则为 `$ROOT/logs`。辅助脚本不会主动设置 `AVIATOR_LOG_ROOT`；未设置时由 `log_paths.py` 选择 `$ROOT/logs`，部署安装器将该目录链接到 `/opt/aviator-data/logs`。

默认表达式使用 `${VAR:-value}`，因此显式设置且非空的环境变量优先，空字符串也会回退到默认值。源码场景中，该辅助脚本不自动替换 Python 环境。真机的抓握相机配置解析始终调用 `/usr/bin/python3`，不受 `CAMERA_PYTHON` 覆盖。

手节点入口优先是 `$ROOT/nodes/rh56ftp_hand/launch.py`；若 `$ROOT/rh56ftp_hand` 目录存在，则改用该目录下的 `launch.py`。切换依据是目录存在，不是两个文件择优探测。

## 3. 命令行参数与组合规则

### 3.1 全部参数

| 参数 | 实现效果 | 关键说明 |
| --- | --- | --- |
| 无参数 | 真机配置、正常手节点入口 | 手的真实/模拟行为仍受 system 配置影响 |
| `--dry-run` | 打印计划命令并结束 | 不启动节点，不执行完整运行前检查 |
| `--simulation` | 使用单个 Simulation 替代真机设备链 | 不启动光电、Manipulator、独立 Hand 和真实 Camera |
| `--rs422` | 选择 RS422 system 与 flight 配置 | 真机强制启用真实相机；仿真使用临时反馈配置 |
| `--fake-hand` | 给手节点入口追加同名参数 | 机械臂仍是真机，不代表整机仿真 |
| `--headless` | 给 Simulation 追加同名参数 | 仅仿真可用；不会自动关闭浏览器或测试 UI |
| `--no-browser` | 跳过自动打开浏览器 | Monitor 仍启动并接受 HTTP 就绪检查 |
| `--logger` | 启用 Logger 和采集端 recording 配置 | 记录内容仍受 recording.yaml 和实际相机启动条件约束 |
| `--tts` | 启动离线语音节点 | 准备失败阻止启动；运行时退出只告警 |
| `--wheel-test` | 启动五点精度测试 UI | 经独立 Unix socket 接入 Gateway |
| `--wheel-sine` | 启动正弦跟随测试 UI | 同时设置 WHEEL_TEST 和 WHEEL_SINE |
| `-h`、`--help` | 输出帮助，退出 0 | 在参数循环内立即返回 |

未知参数退出 2。所有选项都是开关，没有 `--config 路径` 这样的通用配置参数，也不支持 `--simulation=true`。重复开关通常只重复赋值；同时传 `--wheel-test --wheel-sine` 不报错，最终选择正弦 UI，与两者顺序无关。

### 3.2 必须满足的组合约束

| 组合或环境条件 | 结果 |
| --- | --- |
| `--fake-hand` 与 `--simulation` | 拒绝，退出 2 |
| `--headless` 但没有 `--simulation` | 拒绝，退出 2 |
| 任一轮盘测试模式与 `--rs422` | 拒绝，退出 2 |
| REMOTE_UI 或 REMOTE_KEYBOARD 不是精确的 0/1 | 拒绝，退出 2 |
| REMOTE_KEYBOARD=1，REMOTE_UI 不为 1 | 拒绝，退出 2 |
| REMOTE_KEYBOARD=1，同时启用 RS422 或轮盘测试 | 拒绝，退出 2 |
| REMOTE_KEYBOARD=1，实际运行时 DISPLAY 为空 | 拒绝，退出 2；dry-run 跳过此检查 |

远程开关校验先于参数循环，因此无效的远程环境变量也会使 `--help` 失败。帮助参数会立即退出，后续参数及循环后的组合校验不会执行。

### 3.3 system 与 flight 配置矩阵

以下文件均位于 `config/`。`--fake-hand` 本身不切换 system 文件。

| 设备模式 | 输入模式 | SYSTEM_CONFIG | Gateway 配置 |
| --- | --- | --- | --- |
| 真机 | 默认 | system.yaml | flight.yaml |
| 真机 | RS422 | system-rs422.yaml | flight-rs422.yaml |
| 仿真 | 默认 | system-simulation.yaml | flight.yaml |
| 仿真 | RS422 | system-simulation-rs422.yaml | 日志目录中的 flight-simulation.yaml |

两个 RS422 system 配置均设置 `flight_source: FLIGHT`。普通 `flight.yaml` 当前为 `source: joystick`；具体键盘、摇杆或串口输入的处理由 Gateway 实现。

## 4. 环境变量和默认值

### 4.1 程序与配置路径

| 变量 | 默认值或来源 | 使用位置 |
| --- | --- | --- |
| `AVIATOR_BIN` | 源码 build/bin 或安装包 bin | 大多数 C++ 节点路径 |
| `CONDA_ROOT` | `$HOME/miniconda3` | 源码模式的 Python 默认路径 |
| `HAND_PYTHON` | `$CONDA_ROOT/envs/rh56-pendant/bin/python` | 手节点配置检查和启动 |
| `CAMERA_PYTHON` | `$CONDA_ROOT/envs/apriltag_realsense/bin/python` | 真实相机启动 |
| `UI_PYTHON` | `/usr/bin/python3` | 轮盘测试 UI 及 GUI 依赖检查 |
| `MONITOR_BIN` | `$AVIATOR_BIN/aviator_monitor` | Monitor 启动 |
| `TTS_CONFIG` | `$ROOT/config/tts.yaml` | TTS 检查与启动 |
| `PHOTOELECTRIC_CONFIG` | `$ROOT/config/photoelectric.yaml` | 光电检查与启动 |

安装包 runtime_env 可提前提供表中 Python 路径。用户传入的相对路径在脚本切换到 ROOT 后解释；system 内部 `robot` 的相对路径则相对于所选 system 文件所在目录。

### 4.2 时序、输出及显示环境

| 变量 | 默认值 | 校验或行为 |
| --- | --- | --- |
| `START_DELAY` | 2 秒 | 非负十进制数字；接受 0、0.5，不接受 .5、负值或科学计数法 |
| `DEVICE_READY_TIMEOUT` | 60 秒 | 1..3600 的整数，无前导零 |
| `AVIATOR_RECORDING_DIR` | 非空 `$AVIATOR_LOG_ROOT`，否则 `$ROOT/logs` | 必须为绝对路径；即使未开 Logger 也检查路径形式 |
| `AVIATOR_REMOTE_UI` | 0 | 1 时改变本机窗口、Gateway 视频驱动和录制输出参数 |
| `AVIATOR_REMOTE_KEYBOARD` | 0 | 1 时使用 X11 Gateway 窗口，要求远程 UI 模式 |
| `DISPLAY` | 继承环境 | 远程键盘实际运行要求非空；测试 UI 还会真实创建 Tk 窗口验证 |
| `XDG_RUNTIME_DIR` | 未设置时用 /tmp | 放置当前 UID 的启动锁 |
| `AVIATOR_LOG_ROOT` | `$ROOT/logs`，部署时链接到 `/opt/aviator-data/logs` | 持久化节点日志及工具日志，必须为绝对路径 |
| `PATH` | 继承环境 | 查找工具与浏览器；启动 Camera 时前置其 Python 所在目录 |

录制文件名中的时间显式使用 `TZ=Asia/Shanghai`，不受机器默认时区影响。

## 5. 相机选择与配置解析

### 5.1 真机的配置读取链

设备启动前，系统 `/usr/bin/python3` 加载 PyYAML，读取所选 system YAML 的 `robot` 字段。绝对路径直接使用，相对路径拼接 system 所在目录。随后读取 robot YAML：

1. `grasp_wheel` 省略时按空字典处理；存在时必须是映射。
2. `grasp_wheel.source` 省略时按 `wheel_initial` 处理。
3. 只允许 `wheel_initial` 或 `camera`。
4. Python 输出来源值和 robot 路径，Bash 按换行拆分为两个变量。

读取失败、YAML 解析失败、字段类型错误或来源值非法时，返回“无法读取抓握相机配置，未启动设备”，主脚本退出 2。此步骤也在真机 dry-run 中执行，因此预览真机命令仍需要系统 Python、PyYAML 和可读配置。

### 5.2 相机决策表

| 模式 | 来源 | 独立真实 Camera | 5 秒预热 |
| --- | --- | --- | --- |
| 真机、非 RS422 | camera | 启动 | 执行 |
| 真机、非 RS422 | wheel_initial 或省略 | 跳过 | 跳过 |
| 真机、RS422 | 两种合法来源之一 | 启动，用于视觉位置反馈 | 执行 |
| 仿真 | 不在此处解析来源 | 不启动独立真实 Camera | 不执行 |

逻辑可写为：`START_CAMERA = 非仿真 AND (RS422 OR 来源为 camera)`。RS422 不会绕过来源合法性校验。当前仓库 `config/robot.yaml` 使用 `source: camera`，所以默认真机路径会启动相机。

真实相机默认附带 `--show --print-pose`；远程 UI 模式改为 `--no-show --print-pose`。启动相机时仅对该次 `start` 函数调用临时设置 `START_DELAY=0`，随后单独等待 5 秒并检查进程，避免普通启动间隔和专门预热时间重复叠加。

这 5 秒是固定等待，脚本没有验证相机是否已经产生有效帧、识别到目标或发布新鲜位姿。仿真始终传入 `config/camera.yaml` 和 `--camera-id cockpit`，由 Simulation 内部提供虚拟相机；`--headless` 不等于禁用虚拟相机。

## 6. 运行前检查、锁与会话准备

### 6.1 检查顺序

非 dry-run 路径依次执行以下步骤，完成后才调用第一个 `start bus`：

1. 拒绝 EUID=0，要求普通用户启动，仅机械臂启动及其清理使用 sudo。
2. 按所选模式组装命令、可执行文件和配置文件检查清单。
3. 用 `command -v` 检查命令，用 `-x` 检查程序，用 `-r` 检查文件。
4. 真机执行手节点 `--check-config`，检查配置和 Python 依赖。
5. 轮盘测试检查 Gateway 支持 `--test-ui-socket`，再创建并销毁一个 Tk 窗口；正弦测试额外导入 numpy、yaml。
6. Logger 模式创建录制目录，在其中创建临时探针文件并删除，验证写入权限。
7. TTS 模式执行 `aviator_tts --config ... --check`。
8. 打开 FD 9 对应锁文件，执行 `flock -n 9` 获取非阻塞独占锁。
9. 真机执行光电节点 `--check-config`，随后执行 sudo 认证预检查。
10. 调用 `/usr/bin/python3 scripts/log_paths.py --new aviator-start.` 创建持久化日志目录，安装退出和信号 trap，读取或生成会话文件。

这些检查在业务节点启动前发生，但不表示没有文件操作：Logger 探针、锁文件和日志目录均可能在准备阶段创建。trap 安装前失败时尚无本脚本启动的业务节点；安装后失败则触发统一清理。

### 6.2 按模式检查的依赖

| 范围 | 显式检查内容 |
| --- | --- |
| 所有实际运行 | setsid、flock、ps、awk、tail、curl；Bus、Gateway、Managed Core、Monitor；system、flight、robot 文件 |
| 真机 | sudo、Photoelectric、Manipulator、HAND_PYTHON；光电配置、rh56ftp_hand.yaml、手入口 |
| 仿真 | simulation、camera.yaml |
| 真实相机启动 | CAMERA_PYTHON、camera.yaml、nodes/camera/main.py |
| 轮盘测试 | UI_PYTHON、所选 ui.py；Gateway 功能标志与 Tk 显示能力 |
| 正弦测试 | 在轮盘测试基础上检查 numpy、PyYAML |
| Logger | aviator_logger、recording.yaml、录制目录写权限 |
| TTS | aviator_tts、TTS 配置、aplay、TTS 自检 |

脚本还实际使用 `/usr/bin/python3`、`scripts/log_paths.py`、dirname、cat、sleep、mktemp、rm、date、sed 等工具，但没有把所有工具或辅助文件都纳入显式检查清单。日志辅助程序只依赖 Python 标准库；Logger 的写权限探针仍使用 mktemp。仿真不会执行真机抓握配置解析，预检查中的 ROBOT_CONFIG 保持 `config/robot.yaml`；Simulation/Core 仍会自行读取 system 所指向的实际 robot 配置。仿真的 `config/monitor.yaml` 也不在前述 files 数组中，而是在生成临时 Monitor 配置时使用。

手节点 launch.py 根据 system 检查 `xcore_sdk_hand.enabled=false`、手节点启用状态、反馈超时及手配置，导入所需 Python 模块。真实手分支额外检查 pymodbus 的 `device_id` API 和 HandLink；模拟手分支不执行这些真实设备依赖检查。该 `--check-config` 路径不连接手设备。

### 6.3 单实例锁

锁路径为 `${XDG_RUNTIME_DIR:-/tmp}/aviator-start-${UID}.lock`。锁失败立即退出，提示先停止现有脚本或残留节点。

FD 9 默认由启动的子进程继承，相关进程仍持有文件描述符时，锁可能在主脚本退出后继续存在。浏览器启动时显式执行 `9>&-`，避免浏览器长期持有控制会话锁。锁文件存在本身不代表锁仍被占用；也不应删除文件绕过锁，否则可能让不同 inode 上的锁并存。

该机制按用户和锁路径互斥，不会自动发现、接管或停止手动启动的节点，也不能保证不同用户之间互斥。

### 6.4 日志与会话标识

日志辅助程序优先读取 `AVIATOR_LOG_ROOT`，未指定时使用 `$ROOT/logs`，解析符号链接后创建 `aviator-start.<随机后缀>` 子目录。源码运行默认落在仓库 `logs/`；正常部署默认落在 `/opt/aviator-data/logs/`。目录由 Python `tempfile.mkdtemp` 指定持久化父目录创建，随机名称不表示存放在 `/tmp`。目录创建或权限检查失败时终止启动，不自动退回临时目录。

会话文件固定为 `/tmp/aviator_session.uuid`：不存在或为空时，读取内核 UUID 接口生成；非空则沿用。脚本不会在每次启动时强制换新 UUID，也不验证已有内容是否是合法 UUID。

脚本明确把该 SESSION 传给真实相机。设备 READY 行里的 `session=` 由设备服务自身生成，不能把这两个值当成脚本已校验一致的会话号；READY 检查实际上只匹配日志标记结构。

## 7. 各节点的启动顺序与参数

### 7.1 真机路径

| 顺序 | 节点名称 | 命令主体和关键参数 |
| --- | --- | --- |
| 1 | bus | aviator_bus，`--config SYSTEM_CONFIG` |
| 2 | photoelectric | aviator_photoelectric，`--config PHOTOELECTRIC_CONFIG` |
| 3 | manipulator | sudo 启动 manipulator，`--config SYSTEM_CONFIG`；随后等待 READY |
| 4 | hand | HAND_PYTHON 执行 HAND_LAUNCHER，`--system-config SYSTEM_CONFIG`，可追加 fake-hand |
| 5 | gateway | flight_gateway，`--config FLIGHT_CONFIG`，可追加测试 socket |
| 6 | wheel_test_ui | 仅测试模式，连接本次日志目录的 wheel-test.sock |
| 7 | tts | 仅 TTS 模式，传入 TTS 与 system 配置 |
| 8 | camera | 按相机条件启动，传 config、camera-id、session、显示参数和可选 recording 配置 |
| 9 | core | aviator_core_managed，`--config SYSTEM_CONFIG` |
| 10 | monitor | MONITOR_BIN，`--log-dir LOG_DIR` |
| 11 | 浏览器 | HTTP 检查成功后按条件打开 Monitor |
| 12 | logger | 仅 Logger 模式，传 recording.yaml 与输出文件 |

Hand 在 Manipulator READY 后才启动；脚本没有为 Hand 增加独立 READY 等待。真机 Monitor 命令不显式传 system 或 monitor 配置，默认配置加载由 Monitor 程序负责。

### 7.2 仿真路径

```text
Bus -> Simulation -> 等待 Simulation READY
    -> Gateway -> [测试 UI] -> [TTS]
    -> Core -> Monitor -> HTTP 就绪 -> [浏览器] -> [Logger]
```

Simulation 接收 `--config SYSTEM_CONFIG`、`--camera-config config/camera.yaml`、`--camera-id cockpit`，并按选项接收 `--headless` 和 `--recording-config config/recording.yaml`。仿真 system 配置关闭光电联锁，不启动真实光电串口节点。

### 7.3 仿真 RS422 临时配置

`--simulation --rs422` 不会把串口自动替换为内存通信。Gateway 仍使用 RS422 配置中的串口与协议设置，只将视觉反馈发布者改为 Simulation：

1. 读取原始 `config/flight-rs422.yaml`。
2. 设置 `rs422.camera_publisher = simulation`。
3. 若 `rs422.release_root` 非空且为相对路径，按原始文件所在目录解析为绝对路径，避免配置移至日志目录后改变路径含义。
4. 将结果写入 `$LOG_DIR/flight-simulation.yaml`，交给 Gateway。

文件通过 PyYAML 重新序列化，原有注释和排版不保留；原始配置不改写。该步骤在 Simulation READY 之后、Gateway 启动之前执行，若失败会清理此前已启动的节点。

### 7.4 仿真 Monitor 配置

仿真从 `config/monitor.yaml` 生成 `$LOG_DIR/monitor-simulation.yaml`，用 sed 替换两处文本：`camera.detection: "camera"` 和 `publisher_id: "camera"` 的发布者值为 `simulation`。随后以 `--config 临时文件 --log-dir LOG_DIR` 启动 Monitor。

这是字面文本替换，不是 YAML 字段解析。上游配置若改用单引号、去掉引号或调整对应空格，替换可能不命中而仍成功返回。维护配置时应同步核对仿真预览和检测来源。

## 8. 进程启动封装与 READY 检查

### 8.1 start(name, command, args...)

`start` 先打印节点名，再用 `printf ' %q'` 打印经过 Shell 转义的参数。dry-run 到此返回，不生成子进程，也不等待。

普通节点使用如下结构：

```bash
setsid "$@" >"$LOG_DIR/$name.log" 2>&1 < /dev/null &
```

setsid 使节点拥有独立会话及进程组；标准输出、标准错误合并到节点日志，标准输入接 `/dev/null`。脚本保存 `$!`，并向三个同索引数组追加数据：

| 状态变量 | 含义 |
| --- | --- |
| PIDS[i] | 本次后台启动句柄的 PID；通常作为外层进程组号使用 |
| NAMES[i] | 节点名，用于日志、策略和 PID 文件定位 |
| ROOT_PIDS[i] | 是否通过 sudo 提升权限 |
| CORE_PID、HAND_PID | 为有序关闭额外保存的 Core、Hand 组号 |
| OPTIONAL_EXIT_REPORTED[i] | TTS 退出告警是否已经打印 |

登记后等待 START_DELAY，再执行 `check_nodes`。该检查遍历当前已经登记的全部节点，因此启动新节点时也会发现先前节点的退出。

### 8.2 sudo 与双层 setsid

只有 Manipulator 的启动命令以 sudo 开头。脚本假定其前四个参数固定为 `sudo -S -p ''`，内部重组为：

```text
外层 setsid
  -> sudo -S -p ''
     -> setsid --wait
        -> bash：把 $$ 写入 manipulator.pid，再 exec manipulator
```

sudo 的 use_pty 等配置可能建立不同会话，因此不能只给外层 PID 对应进程组发信号。脚本将 sudo 内部实际节点的进程组号写入 `$LOG_DIR/manipulator.pid`，停止时同时针对内部组和外层包装组发送信号。`setsid --wait` 保证需要 fork 时包装层仍等待子命令。

认证沿用脚本内置的固定 SUDO_PASSWORD，通过 here-string 送入 `sudo -S` 标准输入；预检查和每次需要权限的清理都单独提交，不依赖跨会话认证缓存。当前没有环境变量覆盖该密码的接口。维护时应理解该实现与现场 sudo 策略绑定，密码不是运行参数，也不会出现在普通启动命令打印中。

### 8.3 wait_device_ready(name)

该函数只对 `manipulator` 或 `simulation` 调用。每轮先检查进程是否存活，再用 awk 扫描本次节点日志，要求同一行同时包含：

```text
READY <节点名> session=
 service=
```

例如：`READY manipulator session=... service=tcp://127.0.0.1:5558`。标记来自 `common/device_server.cpp` 的 `runDeviceServer`；其打印位置在服务 socket 绑定、初始反馈准备及工作线程创建之后。

截止时间是 `SECONDS + DEVICE_READY_TIMEOUT`。未发现标记且未超时时，每 0.1 秒再查一次；超时打印节点日志最后 30 行，退出 1，并进入清理。超时从进入该函数开始计时，不包含此前 start 的启动间隔。

只读本次新日志目录可以避免沿用上次运行的 READY，但该匹配不校验 session 的值，也不主动向服务发送请求。READY 是启动阶段的服务门槛，不是后续持续健康检查，也不代表机械臂已经完成 Core 的初始化动作。

## 9. 启动等待、光电许可与自动 Home

### 9.1 脚本的四种等待

| 机制 | 检查对象 | 能证明什么 | 不能证明什么 |
| --- | --- | --- | --- |
| START_DELAY | 经过一段时间后检查进程存在 | 进程没有立即退出 | 设备完成初始化或通信可用 |
| 设备 READY | 本次设备日志中的标记 | 服务启动到达约定代码位置 | 后续数据一直新鲜、控制任务已就绪 |
| 相机预热 5 秒 | 固定等待后检查进程 | 给相机初始化留出时间 | 已检测到目标或发布有效位姿 |
| Monitor HTTP | 本地 8081 根路径响应 | HTTP 服务可以成功响应 | 所有硬件健康、所有画面已有数据 |

Monitor 检查最多尝试 30 次，每次先运行 check_nodes，然后执行 `curl --silent --fail --max-time 1 http://127.0.0.1:8081/`；失败后 sleep 1 秒。因此它是“30 次检查”，并非严格的 30 秒截止：请求本身也可能消耗时间。失败则退出 1，连同控制节点一起清理，即使设置了 `--no-browser` 也不跳过此门槛。

### 9.2 光电许可由 Core 判断

真机 Core 的 X1 初始化许可由 Core 自身判断：需要有效且新鲜的 `X1=1`。脚本先启动光电节点并打印提示，但不会等待 X1=1 才创建 Core 进程。当前真机 system 配置启用 `photoelectric_emergency`，通道 X1，连续无效确认及采样/断流超时 500 ms；仿真配置关闭该项。

光电节点当前配置为38400 baud、20 Hz采样/发布、串口响应超时100 ms、失败后重试间隔100 ms、样本过期150 ms。这些是光电节点的采集参数；Core 的500 ms是独立的联锁判据，不能等同于固定丢失10帧。连续无效期间收到新鲜有效的X1=1会清除计时；新鲜有效的X1=0立即急停，不等待500 ms。光电通信/连续无效超时报6301，实际X1=0触发报6302，急停锁存不能仅靠恢复X1=1清除。

### 9.3 默认自动 Home 与双手确认

生产入口 `aviator_core_managed` 读取所选 system 配置的 `startup.auto_home`，缺少时默认true。真机仍先满足X1初始化许可；仿真默认关闭光电联锁。每次Core启动只自动请求一次回位，无需先收到RS422待机指令。

```text
INIT -> INITIALIZING：初始化、使能，机械臂保持当前位置
                    -> 发出本次双手张开请求并等待确认
     -> HOMING：再次检查张开确认仍有效，执行 Home
     -> STANDBY：回位停稳，等待下一项操作
```

双手确认条件如下：

- 左右手各六个通道的实际位置与 `core_hand.open` 目标之差，都不超过 `core_hand.startup_open_tolerance`。
- 反馈有效、新鲜、无设备错误，单侧采样晚于本次张开请求；须匹配当前Core会话、控制代次、动作ID及有效序号的确认。
- 分批松手写入已完成。手节点关闭、掉线、确认被替换或撤销时，不能跳过确认。
- 等待上限从本次请求固定起算，沿用 `core_hand.completion_timeout_ms`；无效反馈恢复不能重新计时。急停或取消中止等待，Home发起前再次复核。

| 配置项 | 当前值或规则 | 含义 |
| --- | --- | --- |
| `startup.auto_home` | 默认true | false时初始化后停在READY，保留手动Home |
| `core_hand.startup_open_tolerance` | 默认0.5，合法范围[0, 1.0] | 启动专用归一化位置误差，两端均允许；独立于普通 `open_tolerance` |
| `core_hand.completion_timeout_ms` | 真机两份配置1000 ms；仿真两份配置5000 ms | 双手张开确认等待上限，不是机械臂Home执行时长 |
| `core_hand.feedback_timeout_ms` | 当前500 ms | 手部反馈新鲜度检查，与光电500 ms独立 |

误差0要求与目标完全一致；误差1.0覆盖整个归一化位置范围，位置检查不再能区分是否张开，但反馈有效性、当前动作确认等检查仍生效。默认0.5也代表允许偏差，不能理解成每个手指都精确到达目标。

张开/初始化失败通常报8202，已有更具体设备诊断时优先使用对应编码；Home失败报8203或更具体规划/设备编码。普通失败停在ERROR，急停进入EMERGENCY_STOP，不自动反复重试Home。正常完成后停在STANDBY，重复待机指令或通信恢复不会重新执行启动动作。脚本仅监督进程，Core进入ERROR但进程存活时，脚本仍可能显示“所有节点已启动”。

`startup.auto_home` 是Core配置，不是启动脚本命令行开关；修改后须重启Core。使用 `--fake-hand` 时确认来自模拟手反馈，不能作为实体手已经张开的证据。


### 9.4 待机直接控制与刚度配置

启动后仍等待Core完成自动Home并进入STANDBY。操作人员可直接发送START_CONTROL（RS422指令0x30），由Core执行：

```text
STANDBY → GRASPING（接近、闭手、确认抓握）→ CONTROL
```

无需先发送GRASP_WHEEL；抓握期间不接纳控制目标，抓握失败、取消或急停不会继续进入CONTROL。单独GRASP_WHEEL（0x20）仍进入FOLLOWING；退出控制0x40保持抓握并进入FOLLOWING，0x10或0x50松手回待机。全程不进入FOLLOWING的直接控制与直接回待机流程不切换刚度。

新增参数位于所选system配置中 `robot` 指向的文件，通常为源码 `config/robot.yaml` 或部署目录 `share/aviator/config/robot.yaml`：

```yaml
impedance_switch_enabled: true
```

- true（缺省）：进入FOLLOWING时使用 `rokae.following_joint_stiffness`，从FOLLOWING进入CONTROL或回待机时必要地恢复 `rokae.joint_stiffness`。
- false：所有阶段都使用 `rokae.joint_stiffness`，包括FOLLOWING，不为刚度切换暂停／重启控制；启动上使能仍设置默认刚度。
- 真机和仿真共用这个开关，Core与设备节点均读取它；修改后重启整套程序。启动脚本不新增命令行选项，也不覆盖该值。
- 安装器保留现场配置；旧robot配置未包含该键时默认true。要关闭必须修改实际运行文件，不能只改源码目录中未被启动程序引用的配置。

详细指令条件见[RS422状态切换使用说明](AVIATOR_RS422状态切换使用说明.md)，故障和下使能场景见[故障信息及处置交接说明](AVIATOR_RS422故障信息及处置交接说明.md)。

### 9.5 READY／STANDBY 自动恢复使能

Managed Core在READY或STANDBY空闲时持续检查双臂使能状态。如果检测到单臂或双臂下使能，同时设备状态新鲜、无故障、无锁定且无运动／制动／刚度切换任务，并满足急停及RS422通信保护条件，会自动执行一次重新上使能。该逻辑位于Core运行期，不需要启动脚本重启进程，也不重复启动自动Home。

恢复成功后保持原READY／STANDBY状态，以当前实测位置和默认刚度保持；双臂使能及新鲜实时反馈确认前，普通操作返回BUSY。恢复失败或30秒超时进入ERROR，单臂使能失败尝试下使能双臂，不无限重试；急停、设备故障和通信失效仍可抢占。该逻辑不用于ERROR、EMERGENCY_STOP及其他运动状态的自动恢复。

## 10. 附加运行模式

### 10.1 轮盘五点与正弦测试

Gateway 增加 `--test-ui-socket "$LOG_DIR/wheel-test.sock"`，UI 连接同一个 Unix socket。五点 UI 为 `tools/wheel_accuracy/ui.py`；正弦 UI 为 `tools/wheel_sine/ui.py`，并额外接收 `--system-config SYSTEM_CONFIG`。

UI 的 `--mode` 文案根据启动标志选择“真机 + 真实双手”“真机 + fake-hand（模拟双手）”或“MuJoCo 仿真”。该文案只依据命令行状态，不重新读取 system 中的 fake_hand，所以仅通过配置启用模拟手时，文案可能仍显示真实双手。

测试模式不自动打开浏览器，但仍启动 Monitor。测试窗口以退出码 0 关闭时，check_nodes 将它解释为用户正常结束本次测试，主脚本退出 0 并清理整套节点；非零退出按节点故障处理。它没有自动重启策略。

### 10.2 远程界面与键盘

`AVIATOR_REMOTE_UI=1` 的作用是调整工控机本地展示：

1. 不自动打开浏览器。
2. 真实相机使用 `--no-show`，仍输出位姿并按条件采集图像。
3. Gateway 通过 `env SDL_VIDEODRIVER=dummy` 启动。
4. 开启 Logger 时显式指定配套图像 MCAP 输出路径。

若同时设置 `AVIATOR_REMOTE_KEYBOARD=1`，Gateway 改用 `SDL_VIDEODRIVER=x11`，由现有 DISPLAY 和 SSH X11 环境显示窗口。脚本只检查 DISPLAY 非空，没有替用户建立 SSH、启用 X11 转发或验证完整图形链路。

远程 UI 不自动给 Simulation 添加 headless，也不隐藏轮盘 Tk 测试窗口，不创建端口转发或远程认证服务。Monitor 在脚本中的访问与探测地址仍固定为本机 127.0.0.1:8081。

### 10.3 浏览器选择

仅当未启用 no-browser、未启用轮盘测试且 REMOTE_UI=0 时查找浏览器。搜索顺序固定为：google-chrome-stable、google-chrome、chromium、chromium-browser、firefox、xdg-open。选择第一个能由 `command -v` 找到的命令。

Chrome/Chromium 加 `--start-fullscreen`；Firefox 加 `--new-window`；xdg-open 只接收 URL。没有浏览器只打印提示，启动失败也只写入 browser.log，不停止控制。不会在第一候选运行失败后自动尝试第二候选。

浏览器不经过 start 函数，不登记进 PIDS，不参与退出监督和清理；因此停止 AVIATOR 后浏览器可以继续打开。它还显式关闭锁 FD 9。

### 10.4 Logger 与图像记录

未指定 `--logger` 时，不启动 Logger，也不向 Camera/Simulation 传 recording 配置；节点诊断日志仍然产生。指定后向采集端传 `--recording-config config/recording.yaml`，并在 Monitor 就绪、浏览器启动动作之后启动 Logger。

主记录文件名为：

```text
$AVIATOR_RECORDING_DIR/recording_年月日_时分秒_纳秒.mcap
```

未指定录制目录时，优先使用非空 `AVIATOR_LOG_ROOT`，否则使用 `$ROOT/logs`（部署时链接到持久化日志目录）。Logger 显式接收 `--output`，因此该主数据文件由启动脚本选定。远程模式额外传 `--image-output`，将后缀替换为 `.images.mcap`；本地模式图像位置由 Logger 与 recording.yaml 决定，当前空 image_path 配置也采用配套文件名。

相机图像是否记录还取决于 `camera.mode` 等配置；非 RS422 的 wheel_initial 真机模式跳过 Camera，即使开启 Logger 也没有该真实相机图像输入。Logger 最后启动，不能据此保证录制包含此前全部初始化事件。Logger 是必需监督节点，运行中退出会停止本次整套会话。

### 10.5 TTS 的两阶段策略

TTS 启动前要求二进制、配置、aplay 存在，并通过 `--check` 检查资源。准备失败阻止设备启动。启动后若 TTS 退出，只按数组索引打印一次告警，控制继续运行；脚本不自动重启 TTS。

因此“可选 TTS”指运行期间的故障降级策略，不代表显式选择 TTS 后可以忽略缺失资源。

## 11. 持续监督、异常与退出码

### 11.1 check_nodes 的决策顺序

函数按登记顺序遍历 PIDS，使用 `kill -0 PID` 检查启动句柄是否仍存在；不对每个进程组中的所有成员做健康探测。

| 事件 | 动作 | 主脚本结果 |
| --- | --- | --- |
| 进程句柄仍存在 | 继续检查下一项 | 继续运行 |
| wheel_test_ui 退出且 wait 返回 0 | 提示测试窗口已关闭 | 退出 0，执行 cleanup |
| tts 退出 | 首次提示日志位置，后续跳过重复告警 | 继续运行 |
| 其他已登记节点退出 | 提示节点名，输出日志尾部 30 行 | 退出 1，执行 cleanup |
| wheel_test_ui 非零退出 | 按普通必需节点退出处理 | 退出 1，执行 cleanup |

启动完成后的主循环每秒调用一次该函数；启动间隔后、READY 等待中、相机预热后及 HTTP 等待中也会调用。检测延迟受当前 sleep 和阻塞命令影响，不是硬实时故障监测。进程卡住但仍存在时，该机制不能直接识别业务失效，业务超时由节点内部处理。

### 11.2 信号与退出码

| 来源 | 预期退出码 | 说明 |
| --- | --- | --- |
| help、成功 dry-run、测试窗口正常关闭 | 0 | 窗口关闭路径仍清理节点 |
| 未知参数、组合非法、基础数值或真机相机配置非法 | 2 | 发生在设备启动前 |
| 显式依赖/锁/READY/HTTP/节点失败分支 | 1 | 若已有节点则清理 |
| SIGINT，通常来自 Ctrl+C | 130 | trap 先退出，再进入 EXIT cleanup |
| SIGTERM | 143 | 同上 |
| SIGHUP，通常来自终端断开 | 129 | 同上 |

外部命令在严格模式下直接失败时，也可能保留该命令自身的其他非零状态，不应把所有失败都假定为 1。SIGKILL 无法被 trap 捕获，不能依赖它触发有序关闭。

## 12. 有序清理与进程回收

### 12.1 cleanup 的阶段

进入 cleanup 后先忽略 INT、TERM、HUP，移除 EXIT trap 并 `set +e`。这样重复 Ctrl+C 不会中断正在进行的清理，清理中的单项失败也不会阻止后续兜底动作。

```text
阶段 A：Core 组发 TERM，最多轮询 15 秒，仍存在则 KILL
阶段 B：Hand 组发 TERM，最多轮询 8 秒，仍存在则 KILL
阶段 C：逆启动顺序给其余组发 TERM，跳过已处理 Core
阶段 D：统一等待 2 秒
阶段 E：逆启动顺序给所有登记组发 KILL
阶段 F：最多约 2 秒检查残留，回收已退出直接子进程
```

Core 先退出，是为了在机械臂、手、光电和Bus仍存在时取消任务、撤销运动输出并等待停止。当前Managed Core退出没有显式双臂下使能操作；整套程序随后停止机械臂设备节点，由设备退出清理尝试下使能。Hand先于设备退出，是为了在关闭机械臂控制器连接前完成手节点的退出写入。脚本提供退出顺序和等待窗口；设备是否完成具体动作仍须结合节点日志确认。

阶段 C 不额外跳过 Hand，因此它可能再次收到 TERM；阶段 E 对全部登记组补发 KILL。给已退出对象发信号产生的错误被忽略。等待窗口合计约 27 秒，但 sudo、系统命令和调度耗时不受同一个总计时器约束，不能视为严格 27 秒退出上限。

### 12.2 signal_node 的目标选择

普通节点向 `-PIDS[i]` 发送信号，负 PID 表示进程组。提升权限的节点先尝试读取 `<name>.pid`；只有纯数字且大于 1 的值才作为内部组号加入目标，然后用 sudo 同时向内部组和外部包装组发信号。

清理范围来自本次登记数组及 PID 文件，不使用按进程名全局 pkill。这个设计避免把同名但不属于本次启动的程序直接纳入清理；若子进程主动脱离已登记进程组，脚本没有额外的 cgroup 跟踪机制兜底。

### 12.3 reap_nodes 的有界回收

函数收集外层组号和可读的内部组号，用 `ps -eo pid=,pgid=,stat=,comm=` 配合 awk 查找属于这些组且不是 Z 状态的进程，最多循环 20 次、每次 0.1 秒。

若仍有活动进程，打印 PID、PGID、状态和名称。随后只对已经不存在或处于 Z 状态的直接子进程执行 wait，避免在未退出的 SDK 进程上无限等待。处于不可中断内核等待等状态的进程可能在 KILL 后仍暂时存在；本函数报告这种残留，但不宣称已经强制回收成功。

## 13. 日志、临时文件和排查方法

### 13.1 文件清单

| 文件或路径 | 生成条件 | 用途 |
| --- | --- | --- |
| bus.log、gateway.log、core.log、monitor.log | 所有实际运行 | 基础进程诊断 |
| photoelectric.log、manipulator.log、hand.log | 真机 | 光电、机械臂、手诊断 |
| simulation.log | 仿真 | 仿真与 READY 诊断 |
| camera.log | 启动真实相机 | 采集、检测和相机启动错误 |
| wheel_test_ui.log、wheel-test.sock | 轮盘测试 | GUI 输出与测试通信 |
| tts.log、logger.log | 对应功能开启 | 附加节点诊断 |
| browser.log | 尝试打开浏览器 | 浏览器输出，不属于控制节点日志 |
| manipulator.pid | 提权机械臂启动 | 内部实际节点组号 |
| flight-simulation.yaml | 仿真 RS422 | 临时 Gateway 配置 |
| monitor-simulation.yaml | 仿真 | 临时 Monitor 来源配置 |

表中相对文件均位于本次 LOG_DIR；会话文件和启动锁位于前述固定位置。cleanup 不主动删除日志目录、会话文件或录制文件。浏览器关闭、TTS 退出与控制会话退出是不同事件，排查时应区分。

### 13.2 常见现象与解释

| 现象 | 优先检查 | 实现层面的原因 |
| --- | --- | --- |
| 真机 dry-run 就失败 | system/robot YAML、系统 Python 的 yaml 模块 | 相机选择逻辑仍在预览时执行 |
| 提示启动锁被占用 | 现有启动脚本和残留设备进程 | 子进程可能仍继承 FD 9 |
| 等待 READY 超时 | manipulator.log 或 simulation.log | 进程存活不代表服务完成初始化 |
| 所有节点启动但停在INIT | core.log、光电X1的有效性与新鲜度 | 真机Core等待有效新鲜X1=1，脚本不等待该许可 |
| 停在INITIALIZING或报8202，机械臂未回位 | core.log、hand.log、双方实际位置、动作确认及超时 | 手未满足本次张开确认时不允许Home |
| 启动后停在READY，没有自动Home | 实际所选system的 `startup.auto_home` | 显式false会保留手动模式 |
| Home阶段进入ERROR | core.log、机械臂反馈及故障码 | 已完成张开确认也不代表Home必然成功 |
| 修改新包默认值后现场仍为旧值 | 已部署system及配置迁移输出 | 部署保留现场已有合法值，仅补齐缺失项 |
| 没有相机进程或图像 | RS422 开关与实际 robot 的 grasp_wheel.source | 非 RS422 的 wheel_initial 分支主动跳过相机 |
| no-browser 后仍因 Monitor 失败退出 | monitor.log、127.0.0.1:8081 | 关闭浏览器不等于关闭 Monitor 依赖 |
| 仿真仍尝试打开串口 | 是否带 --rs422、临时 flight 配置 | 仿真只替换设备和视觉来源，保留串口通信 |
| TTS 退出但控制继续 | tts.log | 设计的运行期降级行为 |
| 关闭测试窗口后全系统退出 | wheel_test_ui 的退出状态 | 正常结束测试即结束本次会话 |
| Logger 启动较晚，缺少早期数据 | 节点启动顺序、logger.log | Logger 最后启动，无启动阶段全量记录保证 |
| 停止耗时较长或报告残留 | core.log、hand.log、残留 PID/PGID 状态 | 分阶段等待与 SDK 退出问题 |

### 13.3 部署后的日志与配置核对

正常安装器将安装根目录和资源根目录下的 `logs` 链接到 `/opt/aviator-data/logs`，SDK的 `_rokae_log_` 链接到该目录内的对应子目录；旧安装中的日志也会迁出保留。日志不再依赖 `/tmp`，重启不会按临时目录清理规则删除。自定义 `AVIATOR_LOG_ROOT` 会改变本次工具日志位置，需确认实际目录可写。

通过包内 `deploy/remote.py` 安装时，先保留现场配置，再执行迁移和运行检查，通过后才替换安装。`migrate_startup_config.py` 对 `system.yaml`、`system-rs422.yaml` 补齐缺少的 `startup.auto_home: true`；已有 `core_hand` 时补齐缺少的 `startup_open_tolerance: 0.5`。已有false、0.03或其他合法误差均保留；不会强行启用缺失或已关闭的手节点。仅解压、复制文件不会执行迁移，`start_aviator.sh` 本身也不负责补齐配置。

部署后的默认配置位置为：

```text
/opt/aviator/share/aviator/config/system.yaml
/opt/aviator/share/aviator/config/system-rs422.yaml
```

检查所选文件中的实际值。若已有0.03而希望改为0.5，应修改 `core_hand` 下的原有键，避免追加重复YAML键，再重启程序。部署本身不启动设备，也不配置开机自启。

## 14. 使用示例与 dry-run 边界

以下命令从仓库根目录书写。前两组是预览；实际运行示例会启动对应设备或仿真进程。

```bash
# 预览真机完整命令
./scripts/start_aviator.sh --dry-run

# 预览仿真 RS422、录制、语音组合
./scripts/start_aviator.sh --dry-run --simulation --rs422 \
  --headless --no-browser --logger --tts
```

```bash
# 默认真机运行
./scripts/start_aviator.sh

# 真实机械臂 + 模拟手 + 录制
./scripts/start_aviator.sh --fake-hand --logger

# 仿真，隐藏仿真主窗口且不自动打开浏览器
./scripts/start_aviator.sh --simulation --headless --no-browser

# 正弦测试，仿真设备
./scripts/start_aviator.sh --simulation --wheel-sine

# 统一指定节点日志与默认录制目录，以及设备就绪等待
AVIATOR_LOG_ROOT=/data/aviator/logs DEVICE_READY_TIMEOUT=120 \
  ./scripts/start_aviator.sh --logger

# 远程展示模式；不会自动建立 SSH 或转发端口
AVIATOR_REMOTE_UI=1 ./scripts/start_aviator.sh --rs422 --logger

# 已有可用 SSH X11 DISPLAY 时启用远程网关键盘
AVIATOR_REMOTE_UI=1 AVIATOR_REMOTE_KEYBOARD=1 \
  ./scripts/start_aviator.sh
```

dry-run 仍完成：环境加载、参数解析与组合校验、路径选择、真机 YAML 相机解析、录制路径形式和超时值校验、浏览器命令发现、全部计划命令打印。

dry-run 跳过：普通用户限制、完整依赖检查、手/光电/TTS 自检、Tk 实例检查、录制目录创建、锁、sudo、日志目录和 UUID 创建、临时 YAML 写入、所有进程启动、READY/HTTP 等待和持续监督。输出中的会话及日志目录可能是说明性占位符，不能把整段输出当成经过部署验证的启动结果。

不论是否 dry-run，配置矩阵都决定后续计划；“预览成功”只证明此次参数和已执行的前置逻辑可通过。

## 15. 实现边界与维护要点

以下是当前代码的行为边界；本文档更新不改变启动脚本：

1. **进程监督有限。** kill -0 检查启动句柄存在性，设备 READY 只在启动阶段等待；没有进程自动重启或持续服务探针。
2. **固定地址与路径。** Monitor URL 固定为 127.0.0.1:8081，session 文件固定在 /tmp；修改底层服务地址时须同步审查脚本。
3. **依赖检查不覆盖全部运行条件。** 可读文件不代表内容有效，可执行 Python 不代表所有相机依赖和桌面条件可用。部分仿真临时配置生成发生在设备进程启动之后。
4. **YAML 改写方式不同。** 仿真 flight 用 PyYAML，仿真 monitor 用字面 sed 替换；维护后者时尤其注意引号和空格。
5. **启动锁不是全机唯一设备所有权。** 不同用户或手动启动的程序可能不受同一把锁约束。
6. **sudo 命令形状有约定。** start 的提权分支按固定四参数前缀切分，修改 sudo 选项时要同步更新封装和相关测试。
7. **退出是尽力完成的分阶段操作。** trap 无法处理 SIGKILL；进程脱离组或不可中断内核等待可能留下残留，脚本会对已知组做有界报告。
8. **录制覆盖由时间与配置共同决定。** Logger 最后启动；启用 Logger 不会反过来强制启动被相机策略跳过的真实 Camera。
9. **默认模式仍可能受配置影响。** 未传 fake-hand 不会强制覆盖 system 中的模拟手设置；测试 UI 的模式文案仅依据命令行标志。

10. **启动可能自动产生回位运动。** 默认启用自动Home；脚本启动成功提示、设备READY、Monitor可访问都不能代替Core的STANDBY状态。
11. **配置默认值不覆盖现场显式值。** 安装迁移只补齐对应缺失参数，已有自动Home开关和合法误差继续生效。

修改脚本时，应同时检查参数帮助、四种 system 组合、真机相机条件、远程显示参数、READY 门槛、异常传播和 Core/Hand/设备的退出顺序。已有 `tests/scripts_test.py` 包含启动矩阵、浏览器选择、相机选择、测试 UI、设备 READY 与进程清理等离线回归用例。

## 16. 本次文档核对与参考源码

本文以静态阅读当前脚本、直接依赖和配置为依据，并使用不启动设备的语法检查与 dry-run/非法参数矩阵核对命令顺序。没有通过本次文档工作启动真实设备、执行运动或验证现场串口/SDK 连通性。PDF 由本 Markdown 内容生成，并检查中文显示、分页与文本覆盖。

| 参考文件 | 对应内容 |
| --- | --- |
| [start_aviator.sh](../scripts/start_aviator.sh) | 主启动脚本、进程监督、清理 |
| [runtime_env.sh](../scripts/runtime_env.sh) | 安装包环境默认值 |
| [log_paths.py](../scripts/log_paths.py) | 持久化日志路径和运行目录创建 |
| [StateMachineRuntime.cpp](../nodes/aviator_core/StateMachineRuntime.cpp) | Core光电门控及自动Home配置接线 |
| [Aviator.cpp](../nodes/aviator_core/Aviator.cpp) | Managed初始化、张开确认、抓握后直接控制及刚度开关 |
| [HandControl.cpp](../nodes/aviator_core/HandControl.cpp)、[HandLink.cpp](../nodes/aviator_core/HandLink.cpp) | 张开误差、反馈/动作确认和固定超时 |
| [remote.py](../deploy/remote.py)、[migrate_startup_config.py](../deploy/migrate_startup_config.py) | 安装迁移、配置保留与日志持久化 |
| [launch.py](../nodes/rh56ftp_hand/launch.py) | 手节点配置和依赖检查 |
| [device_server.cpp](../common/device_server.cpp) | READY 标记来源，runDeviceServer |
| [system.yaml](../config/system.yaml) | 默认真机设备与联锁配置 |
| [system-rs422.yaml](../config/system-rs422.yaml) | 真机 FLIGHT 输入配置 |
| [system-simulation.yaml](../config/system-simulation.yaml) | 默认仿真配置 |
| [system-simulation-rs422.yaml](../config/system-simulation-rs422.yaml) | 仿真 RS422 配置 |
| [robot.yaml](../config/robot.yaml) | 抓握来源、默认刚度及impedance_switch_enabled配置 |
| [monitor.yaml](../config/monitor.yaml) | 监视与预览发布者配置 |
| [recording.yaml](../config/recording.yaml) | MCAP 与图像记录配置 |
| [scripts_test.py](../tests/scripts_test.py) | 既有离线脚本回归用例 |

关键文件的 SHA-256 如下，用于核对本次文档对应的文件内容；其他参考文件以当前工作区为准：

```text
scripts/start_aviator.sh
62f49018f121c2c2ad77efbb53912ea0a1c845cf0ec82eb0411feccc63e0818b

scripts/runtime_env.sh
697c62ac56debf50c70a8644792a2c6e0106241f09c2324dfbe442b192d7a970

scripts/log_paths.py
c9137d9f35084a8efaf4e8d3faa4ba2215903432bb4db1b13cbf360b38553da0

config/system.yaml
901caac9df56750c5a36b4ffcf2d1c510780e44dde17357dfb92915ea7ad913a

config/system-rs422.yaml
0faf388de7f69cd787432e56d723ff4769466e3c526617945a895246f05dd936

deploy/migrate_startup_config.py
0e7a621bd492cdfebe188a4d41ad7ef50a23fd4393b81d6d917a4c9c0194fe1b

config/robot.yaml
dcbaba848d8d5d72a8d6ef87d228bb6908dfc126d26f854ae3db64c3173089d1
```
