# 配置

`photoelectric.yaml` 配置 X1 光电开关采集节点的串口、Modbus 站号、采集/发布频率及超时。手刹约定为 X1=1 未触发、X1=0 已触发，保持 `invert: false` 发布原始电平。RS422 网关由 `flight-rs422.yaml` 的 `rs422.photoelectric_publisher` 选择发布者，转换为偏移 12 的逻辑触发位。
默认 `/dev/ttyUSB0`、38400 波特率、8N1、站号 1，以 20 Hz 发布 `photoelectric.state`。
详见 [aviator_photoelectric](../nodes/aviator_photoelectric/README.md)。

`system.yaml` / `system-rs422.yaml` 的 `photoelectric_emergency` 默认启用 Managed Core 的 X1 急停联锁。
启动需先收到新鲜的 1；有效 0 立即锁存急停并请求双臂下使能。Core 与手节点共用
`timeout_ms: 500`：首次有效 1 后，连续 `valid=false` 从首条无效通知起满 500 ms 才锁存；
期间保留运行许可，不采用无效消息的数值或刷新真实采样时间，有效恢复清零计时。
无无效通知时，断流或原始样本达到 500 ms 同样锁存；已过期输入不能靠无效通知续期。
采集节点的 `stale_timeout_ms: 150` 只决定何时报告无效，不直接决定联锁时限。
`photoelectric.yaml` 的响应超时与失败后重试等待均为100 ms；修改后重启采集节点生效。
信号恢复不自动上使能；仿真配置显式关闭。`scripts/start_aviator.sh` 在真机模式
（包括 `--fake-hand`、`--rs422`）自动在 Bus 之后、设备和 Core 之前启动光电节点，
无需另开终端。`--simulation` 不启动串口采集。可用 `PHOTOELECTRIC_CONFIG` 指定配置文件；
修改发布地址或发布者标识时，须与所选 system 配置的 Bus 地址及联锁来源保持一致。

`tts.yaml` 配置同机 Managed Core 的语音提醒来源、时效、启动宽限、音频设备、音频目录、
中文文案与优先级。路径相对于配置文件；修改文案后重新生成音频并重启节点，
详见 [aviator_tts](../nodes/aviator_tts/README.md)。启动脚本 `--tts` 会将所选 system 配置的
Bus 订阅地址传给节点；`TTS_CONFIG` 可指定自定义语音配置。

`grasp.json` 的工具变换分别放在 `tool.left` 和 `tool.right` 下，各含 `position` 和
`quaternion`。`position` 单位为米，表示在对应法兰坐标系中的工具中心位置；四元数顺序为
`[w, x, y, z]`，表示工具坐标系相对法兰的朝向。修改 `tool.left.position[1]` 只调整左侧
工具的 Y 偏移，右侧同理。抓握、Servo、Rokae TCP、MuJoCo 工具及规划碰撞圆柱都使用各自变换。
`tool.radius/length/mass/mount_radius` 继续共用；安装杆几何仍由模型文件定义。
旧格式 `tool.position/quaternion` 仍可作为两侧共用配置，但不能与左右配置混用；新格式必须同时提供两侧。

抓握时从 home 用一条 Ruckig 双臂同步关节轨迹到达最终抓握目标，不经过预接近停靠点。
`grasp.json` 的 `hand_closing_distance` 默认 `0.07`（米，即 70 mm）：各侧按规划关节轨迹的
FK tool 中心到对应抓握目标的距离分别触发闭合，以五次平滑曲线从 `core_hand.open` 插值到
`core_hand.close`，与机械臂轨迹同时到达终点。执行时跟随机械臂反馈中的轨迹游标，手命令以
50 Hz 发布，终点立即发布；不按规划开始后的墙钟时间提前推进。若轨迹进入范围后又离开，
规划会报错，避免在范围外继续闭合。`approach_distance`（当前 0.06 m）只用于松开后的撤离。
实际角度同步误差需在设备上验证；终点确认仍使用 CAN/设备写入 ACK，不代表已抓稳。

- `flight.yaml`：Flight Gateway 的 `joystick`（SDL2 摇杆和键盘同时可用）/ `rs422` 输入选择、SDL 摇杆索引或自动选择、键盘方向键速度/限位及状态按钮映射，详见 [Gateway 说明](../nodes/flight_gateway/README.md#键盘操作)。
- `monitor.yaml`：Monitor 的消息来源、超时、RGB 预览及显示标定。可在网页“配置”页保存并即时应用，详见 [Monitor 说明](../nodes/aviator_monitor/README.md)。
- `recording.yaml`：Logger 配置 v1。通过 `aviator_logger --config config/recording.yaml` 加载；`camera.mode` 选择 `disabled`、`raw` 或 `compressed`。字段、默认值、校验及 CLI 覆盖规则见 [Logger 说明](../nodes/aviator_logger/README.md)。
- `camera.yaml`：相机节点的设备选择、彩色采集、深度尺寸与 ChArUco/AprilTag 参数。`detector.type` 每次只选择一种识别模式，当前选择 `charuco`。`visualization.show`、`visualization.print_pose` 默认关闭；可用 `--show --print-pose` 临时开启视频和位姿输出，`print_interval_s` 默认 0.5 秒。传入启用图像的 `--recording-config` 后发送 RGB8；对应 `camera.sources[].record_depth: true` 时才额外采集和记录 Z16。`--camera-id` 必须匹配录制配置。完整命令见 [相机说明](../nodes/camera/README.md)。
- [`inspire_hand.yaml`](inspire_hand.yaml) 同时保存 SocketCAN 配置和 Core 的 `grasp_verification` 抓握判据：达标手指数 `finger_count`、掌心有效点数 `palm_points`、掌心读数总和 `palm_sum`、掌心峰值 `palm_peak`。系统配置通过 `core_hand.grasp_verification_config` 引用，修改后重启 Core 生效。RH56FTP 的速度和力设定在 [`rh56ftp_hand.yaml`](rh56ftp_hand.yaml)，一键启动自动加载，IP/端口仍通过命令行指定，说明见 [`rh56ftp_hand`](../nodes/rh56ftp_hand/README.md)。
- 方向盘 AprilTag 标定结果写入 [`steering_wheel_calibration.yaml`](steering_wheel_calibration.yaml)，标定和验证程序见 [`tools/steering_wheel_calibration`](../tools/steering_wheel_calibration/README.md)。
- `robot.yaml`：机械臂后端、模型与规划参数。`system.yaml`：总线、设备服务与 Core 配置；`core_hand` 控制真实手接入、双手归一化开合目标与反馈时限，当前张开为 `[0,1,1,1,1,1]`、闭合为 `[0.3,0,0,0,0,0]`。MuJoCo 后端不发布真实手命令；见 [Core 使用说明](../nodes/aviator_core/README.md#core-控制真实机械手)。

除 Monitor 网页配置外，参数修改后重启会话，不支持热加载。帧率由相机采集端决定；Logger 不隐式降采样。队列大小与压缩参数为试验初值，需实机验证。完整接入过程见 [实现说明](../docs/Logger配置与图像记录实现说明.md)。


双路 RS422 台架使用 `flight-rs422.yaml` + `system-rs422.yaml`，后者显式设置 Core 的 `flight_source: FLIGHT`。MuJoCo 使用 `system-simulation-rs422.yaml`。第二台工控机推荐仅复制 [独立飞控模拟器项目](../standalone/flight_simulator/README.md)，使用其自带 `config/config.yaml`，无需整个 AVIATOR 仓库。`flight-simulator.yaml` 继续兼容仓库内 flight_gateway 模拟模式，不启动 Bus/Core。串口路径需按实际设备修改；默认配置仍为本机手柄。完整步骤见 [Gateway README](../nodes/flight_gateway/README.md)。

`robot.yaml` 的 `impedance_switch_enabled` 控制运行期间刚度切换，缺省true。false时真机和仿真全程使用 `rokae.joint_stiffness`，包括FOLLOWING；启动时仍设置默认刚度。修改后重启Core及设备节点。STANDBY可直接START_CONTROL，自动抓握确认后进入CONTROL，不经过FOLLOWING，因此该路径无刚度切换。
