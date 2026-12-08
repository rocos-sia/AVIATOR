# rh56ftp_hand — RH56FTP Modbus TCP ZMQ 节点

只测右手且不使用机械臂 SDK 时，见 [右手 RS485 独立测试流程](../../docs/RH56FTP右手RS485独立测试流程.md)：包含 USB 转 RS485 接线、完整十六进制指令、发送顺序、速度/力/保持逻辑和直接串口示例。

整机、相机随动、轮盘带宽测试和标定 UI 均通过本节点控制真实机械手，直接使用网口 Modbus TCP。
启动入口 `launch.py` 从 system 配置读取总线端点、发布者身份及手配置路径；
`xcore_sdk_hand.enabled` 必须为 `false`，Core 才会持续发送目标。
`rh56ftp_hand.fake_hand: true` 或 `--fake-hand` 使用同一控制逻辑的模拟手。

```bash
# 检查配置和依赖，不连接设备
python3 nodes/rh56ftp_hand/launch.py --system-config config/system.yaml --check-config
# 在 Bus 启动后运行（启动时会张开手）
python3 nodes/rh56ftp_hand/launch.py --system-config config/system.yaml
```

真实手需要 `PyYAML`、`pyzmq`、`pymodbus==3.11.4`。一键脚本用 `HAND_PYTHON` 指定环境。
[xCoreSDK_hand](../xCoreSDK_hand/README.md) 保留供 SDK RS485 专项调试，不可同时运行。

这个节点与 `aviator_hand` 并列运行，复用 `third_party/RH56FTP/python/pendant/handlink.py` 的
Modbus 寄存器实现，将 RH56FTP 接入 AVIATOR 的两帧 ZMQ 总线：

- 订阅 `hand.command`，支持 `NORMALIZED_POSITION` 和 `GRASP_SETPOINT`；
- 发布 `hand.state`，反馈角度、力、电流、错误码、状态码和温度；
- 独立只读线程以最高 5 Hz 读取掌心与食指、中指、无名指触觉，发布接触统计与采样时效；
- 正常启动/退出写入安全张开姿态（侧摆 `500`，其余五路 `1000`）；故障后按每手同轮六路故障证据决定保持或张开，超时/无效命令不会绕过该判定；
- 支持右手单机，也可用 `--left-host` 接入第二台 RH56FTP。

RH56FTP 的自由度顺序是 `[小指, 无名指, 中指, 食指, 拇指弯曲, 拇指侧摆]`，节点会转换为
AVIATOR 的 `[拇指侧摆, 拇指弯曲, 食指, 中指, 无名指, 小指]`。角度寄存器值按 `0..1000`
归一化到 `drive_position_normalized`。

每侧测量数组均为 AVIATOR 顺序，协议只保留以下名称：

| 字段 | 含义 |
|---|---|
| `drive_position_raw` / `drive_position_normalized` | 六路位置寄存器刻度及其除以 1000 的归一化值。 |
| `force` / `current` | 六路受力及有符号电流反馈。 |
| `current_register_raw` | 电流寄存器原始无符号字，供诊断符号转换。 |
| `error_codes` / `status_codes` | 六路设备故障位掩码及状态码。 |
| `temperature` | 六路温度，单位 ℃。 |
| `error_code` | 六路故障码最大值，供 Monitor 汇总显示；逐路故障以 `error_codes` 为准。 |

删除重复别名 `angle`、`angle_raw`、`err`、`error`、`status_code`、`status_values`、`temp`；
删除重复软件命令状态 `enabled`（使用顶层 `command_valid`）及始终为 null 的
`joint_position`、`joint_velocity`。外部订阅者须迁移到上述名称；触觉作为独立的 `tactile` 对象发布。
未配置或反馈过期时测量数组为空，每侧 `valid=false`，不伪造设备值。

## 抓握触觉反馈

真实 Modbus 手每侧使用第三个独立 TCP 连接（100 ms 请求超时上限）及只读线程，
最高 5 Hz 读取掌心 112 点和食指、中指、无名指各 185 点；不读取拇指和小指触觉，不写触觉校准、位置或模式寄存器。
手册地址按字节偏移，掌心从 4900 读 112 个寄存器；三指分段的后续地址为 `start + 2*offset`，
返回值直接使用，不再隔点抽取。原六路反馈/命令线程保持原有节奏。

`hands.<side>.tactile` 包含 `valid`、`sample_mono_us`（本轮最早读请求）、`sequence`、
`point_threshold=100`、`read_duration_ms`、`age_ms`、`error` 和 `zones`。
`zones` 的 `palm/index/middle/ring` 各含 `points`、`active_points`、`sum`、`peak`，不再发布 `little`。
值为 0..4095 原始触觉刻度，不换算为 N；任何长度/数值异常使整侧触觉无效，不把坏点改为零。
每侧完整读取后原子替换；读取失败立即发布无效结果，500 ms 未更新也失效，
不会随 hand.state 心跳刷新旧采样时间，也不会影响六路位置的独立 valid。

顶层 `simulated` 明确报告实际节点模式；`--fake-hand` 不创建触觉连接。
节点原始 `grasp_verified` 保持 false，由 Core 对当前动作、双手接触和稳定时间进行最终验证，
结果见 `flight.state.hand_control.grasp_verification`。单手独立调试仍可用，但整机真实抓握必须两手通过。
详见 [Core 双手真实抓握验证](../aviator_core/README.md#双手真实抓握验证)。

## 启动

先启动 AVIATOR 总线，再启动节点。运行环境需要 `pyzmq`、`pymodbus` 和读取配置所需的 `PyYAML`：

```bash
python3 nodes/rh56ftp_hand/rh56ftp_node.py \
  --right-host 192.168.11.210

# 两台手：.210 为右手，.220 为左手
python3 nodes/rh56ftp_hand/rh56ftp_node.py \
  --right-host 192.168.11.210 --left-host 192.168.11.220

# 只有左手时可关闭右手默认连接
python3 nodes/rh56ftp_hand/rh56ftp_node.py \
  --right-host "" --left-host 192.168.11.210
```

节点默认从总线输出 `tcp://127.0.0.1:5556` 订阅 `hand.command`（`--endpoint`），
向总线输入 `tcp://127.0.0.1:5555` 发布 `hand.state`（`--state-endpoint`）。
手动发布器的方向相反：向 5555 发布命令，从 5556 订阅状态。启动参数表包含连接地址。
单机模式下 `hands.left.valid=false`，
因此 Core 的双手闭合流程需要同时接入 `--left-host`。

节点为每只手建立独立的控制和状态读取连接；状态轮询不会阻塞 ZMQ 命令看门狗。
`--modbus-timeout` 默认 `0.2` 秒，用于限制单次 Modbus 请求等待时间。

默认状态读取和发布周期为 **60 ms**（`--state-hz` 默认 `1000/60`，约 16.67 Hz）。
读取完成后只等待本轮 60 ms 周期剩余的时间，读取超出周期时直接开始下一轮，不补发积压轮次。
每侧反馈使用该侧 Modbus 读取开始时的单调时间，数据和时间戳一起更新；另一侧读取变慢
不会使刚读到的本侧反馈带上整轮的旧时间戳。单侧读取本身超时仍会使该侧反馈过期。
命令批次处理最多占用约 10 ms（当前一次写入完成后让出），避免积压命令长期阻塞状态发布。
60 ms 是目标更新周期，不是实时调度保证，也不是过期阈值：节点 `--feedback-timeout-ms`
与 Core 的 `core_hand.feedback_timeout_ms` 仍默认 **500 ms**。
启动命令若显式带有 `--state-hz 10`，应去掉该参数以使用新默认值。

控制模式启动时，在写入全张开安全姿态之前，节点先将所有已连接手的六路
模式字节地址 **1625～1630 设置为 0（速度力保护模式）**，再写入速度、力设定。
按设备手册 2.6.20，此模式在到达目标角度或实际受力超过设定值时停止。
`NORMALIZED_POSITION` 和 `GRASP_SETPOINT` 最终都下发角度目标，因此必须使用模式 0；
模式 1 按目标力闭环运动，不适用于本节点的角度控制及全张开安全姿态。
启动时显式写回模式 0，也会恢复旧版节点留下的力控模式。
模式按两个字节一组打包为三个 Modbus 寄存器，从 1625 写入。
独立运行可加载 `config/rh56ftp_hand.yaml`，其中 `speed`、`force` 分别包含 `grasp` 和 `hold`：
运动/抓取默认速度为 500、力阈值为 1000；`hold` 参数仅为旧配置兼容保留，整手暂停不写保持速度或力。
速度为整数 `0..1000`，力阈值为整数 `0..3000`；位置运动使用 `grasp` 参数。
配置还包含 `right_host`、`left_host` 和握紧位置误差阈值 `threshold`。修改后重启生效；
显式 `--right-host`、`--left-host`、`--speed`、`--force`、`--hold-speed`、`--hold-force`、
`--threshold` 优先于配置；`--speed`、`--force` 覆盖抓取参数。旧版标量配置仍作为抓取参数读取。
某侧 IP 配置为空字符串可禁用该手。一键启动从此配置读取双手 IP。
不传 `--config` 时沿用内置默认值。

```bash
python3 nodes/rh56ftp_hand/rh56ftp_node.py \
  --config config/rh56ftp_hand.yaml
```

这些是设备寄存器设定值，不是实时测得的速度或力。抓握保持及故障保护停止直接发送整手暂停，
不降低速度或力阈值，也不向位置寄存器发送 `-1`。恢复运动使用抓取参数。
参数仅在状态切换时更新，不随每条角度命令重复写入；写角度失败后的下一次尝试会重新配置
该手。速度、力或模式配置失败时不写入新的角度目标，并在后续控制或安全姿态回落时重试。
节点不调用保存 Flash；重启节点会重新写入参数。

## 位置偏差或位置稳定保持

六个通道（拇指侧摆、拇指弯曲、食指、中指、无名指、小指）独立观察实际位置。
`NORMALIZED_POSITION` 和 `GRASP_SETPOINT` 的抓握目标都适用。
Core 在松手命令中设置 `hold_after_motion=false`：每只启用的手连续成功写入 **10 帧完整六路张开位置**，
每次执行只写一帧，按现有控制节奏推进，不阻塞循环等待十次。总线重复消息不重置计数，失败写入不计数；
新动作 ID 或新目标启动新一轮，新的抓握、失效命令或故障保护终止未完成的发送。
发送完成后只读设备反馈；Core 同时等待十帧发送完成及张开位置反馈后才确认松手完成。
不累计正常保持判据，也不在位置稳定或持续偏差后发送暂停。抓握命令为 `true`；
未携带此字段的旧客户端默认沿用抓握保持。故障保护暂停不受此开关影响。
上位机持续发送有效命令，并且新鲜反馈满足以下任一条件时，记录触发时的反馈位置，
标记该通道判据满足；每只手六路均满足后才发送一次整手暂停：

- 实际位置与目标位置之差的绝对值连续至少 10 秒严格大于 `threshold`。
  同一偏差方向的目标变化不重置此计时；偏差回到阈值以内或偏差换向时重新计时。
- 完整 10 秒观察窗口内，实际位置最大值减最小值严格小于 `threshold`。
  使用整个窗口的变化范围，避免将每次只移动少量刻度的持续运动误判为稳定。
  目标变化会重新累计稳定观察窗口；即使实际位置已到达目标，也可触发稳定保持。

整手暂停向寄存器 **1634（0x0662）写 1**；Modbus 使用 0x10 写一个 16 位寄存器 `0x0001`。
左右手独立暂停，某通道提前满足时继续等待本手其他通道，不单独发送停止位置。
写入成功后才标记 `paused=true`；失败保留判据并重试，不提前推进命令 ACK。
暂停期间只查询设备反馈，不重复写暂停、位置、速度或力；不发送 `-1` 或当前位置。
判据不依赖受力或电流，不代表已验证接触或达到力阈值。

Core 仍持续发送总线命令用于看护；除松手的固定十帧发送外，手节点不会重复写相同目标。
命令携带稳定的 `action_id`，相同 ID、相同目标维持暂停；新的明确请求使用新 ID，
即使目标相同也重新写位置恢复。暂停后目标改变也可恢复；旧客户端不带 ID 时，
只能靠目标变化或重新建立有效命令恢复，无法表达“再次执行相同目标”。
运动中的目标插值仍沿用原偏差计时和稳定窗口规则。命令超时保护保留。

读取失败、反馈过期或采样间隔达到反馈超时阈值会重新累计两个观察窗口；重复旧样本不能触发保持。
已经锁定的停止状态在暂时缺少反馈时仍保持。
命令中断达到命令超时、`valid=false`、安全姿态或重新连接会清除保持。
无法写入的新目标不会推进指令 ACK 或提交新的保持状态。
日志显示保持原因：持续位置偏差或位置稳定。

可用 `--closing-hold-ms` 调整两个观察窗口的时长（默认 `10000`，必须为正数）。
YAML 顶层 `threshold` 同时配置位置偏差和稳定变化范围阈值，默认及仓库配置均为 `10`，整数 `0..999`。
`--threshold` 可覆盖配置，旧参数名 `--closing-motion-raw` 作为别名保留。
阈值为 `0` 时严格小于阈值的稳定条件不会触发，持续非零位置偏差仍可触发保持。
10 个寄存器刻度对应归一化位置 `0.01`，不是关节角度单位。

`hand.state.hands.{side}` 新增以下字段（六路均使用 AVIATOR 顺序）：

| 字段 | 含义 |
|---|---|
| `requested_drive_position_normalized` | 上位机最近成功接受的原始位置目标。 |
| `commanded_drive_position_normalized` | 运动通道为实际下发目标；停止通道为停止时记录的位置，结合 `closing_hold_active` 判断，不表示重复下发该位置。 |
| `closing_hold_active` | 六路均为整手暂停实际写入成功状态，包含拇指侧摆。 |
| `paused` | 本手暂停写入是否已成功。 |
| `release_writes_remaining` | 本次松手尚需成功写入的完整位置帧数，0..10；动作取消时清零。 |
| `stop_criteria_met` | 六路各自是否满足偏差或稳定判据；不代表已暂停。 |
| `closing_hold_position_normalized` | 六路判据满足时记录的位置；未满足为 `null`。部分通道就绪不表示整手已暂停。 |

实际位置反馈仍来自设备，不用停止位置替换反馈值。相同目标的有效新命令仍正常更新 ACK，
表示节点已接受并应用停止策略，不代表每次都发生寄存器写入；`ack_write_age_ms` 保留距
最近实际角度写入的时间。Core 仍须持续发送命令，命令看门狗继续有效。
停止下发不是电机断电，也不切换到模式 2；设备实际停止行为和电流需真机验证。

## 故障处理与诊断

自动减载及 `hold_control` 配置已移除；电流、受力、温度继续作为反馈和诊断数据，
不再触发软件负载阈值保护、补握或松开动作。设备模式 0 的运动力阈值使用 `force.grasp`，
设备自身上报的堵转、过流、过温等故障码按以下规则处理。

控制模式检测到非零设备错误码后，先暂停双手，再向报错手的 **1004（0x03EC）写 1** 清错，
每手每轮最多尝试 **3 次**。每次写入后最多等待 200 ms，必须收到写入结束之后采样的
新鲜、读取成功、位置合法且六路错误码全零的反馈，才确认清除；写入 ACK 不代表清除成功。
成功即停止重试；第三次后仍报错或无法确认恢复，则 `status=ERROR`，Core 立即进入 ERROR。
清错阶段为 `status=RECOVERING`，保留原始错误码，顶层 `command_valid=false`，不发送运动目标。
重复命令、动作 ID 或错误码变化不重置三次预算；只读模式不自动清错。
若保护暂停无法成功，则继续保护重试，由现有设备健康超时兜底。
`hands.<side>.error_recovery` 提供 `phase`（idle/clearing/recovered/failed）、`attempts`、
`max_attempts=3` 和 `last_error`。通信异常和无效位置本身不触发清错指令。

设备错误或无效位置会设置 `hold_control_error`。所有已配置手均有新鲜、读取成功、位置合法
且故障码清零的反馈后，该字段自动恢复为空字符串；缺失、过期、读取失败或未来时间戳
不能证明故障恢复。恢复时清除故障保护的张开请求及旧保持状态，后续有效指令重新应用
正常速度、力和位置设置，无需重连或重启；仅监督到恢复不会重放故障前的运动目标。
顶层 `hand.state.valid` 只汇总已配置手的
反馈有效性：所有已配置手均有新鲜、读取成功且位置合法的反馈时为 true，与每侧 `valid`
一致；未配置的一侧不参与汇总和故障恢复判断。通信或位置反馈恢复后自动恢复 true。
设备故障由 `error_codes` 和 `status=RECOVERING/ERROR` 表达，有效测量不代表设备无故障。
Core 根据当前反馈有效性、位置和 ACK 判断张开完成，保留 `hold_control_error` 作为设备诊断。
部分自由度故障时，双手请求整手暂停；后续超时、无效命令和重复位置命令不会张开。
清错失败后，只有某只手同一轮新鲜、读取成功的反馈中六个自由度（含侧摆）均有独立故障证据，
才对该手发送 `[500,1000,1000,1000,1000,1000]` 安全张开目标，另一只手保持停止。
不累计历史故障，不跨手合并，也不把传播的软件 `failed` 状态当作设备故障。
反馈过期、读取或写入失败无法证明六路故障，故障/反馈异常后的自动保护请求停止。
主循环持续检查新反馈；清错期间维持暂停，失败后的六路故障保护保留张开请求并在写失败后重试。
正常启动、正常退出，以及无手部故障且反馈正常的普通指令超时仍安全张开。
故障未确认恢复时，普通指令继续执行上述保护；故障恢复后可接受新的开合目标。

普通 Core `ERROR` 不锁存光电禁写：在 X1 持续有效为 1、手设备及反馈正常时，
Modbus 在 Core 撤销授权、停止目标流后按指令超时张开；SDK 在收到 Core 的
`valid=false` 撤销后张开。手部自身故障或反馈异常仍使用上述设备保护规则。

光电急停优先于上述全部写入策略。通过 `launch.py --system-config` 启动时，手节点
读取同一 `photoelectric_emergency` 配置，独立订阅 `photoelectric.state`，避免仅靠
Core 停发造成指令超时张开。启用联锁后，首次取得有效且新鲜的 X1=1 前禁止写入；
有效 X1=0 立即锁存。首次取得 1 后，连续 `valid=false` 从首条无效通知起满
`timeout_ms`（默认 500 ms）才锁存，期间保留写入许可；重复无效通知不延长计时，
有效新鲜样本清零计时。无无效通知时，断流或原始样本过期达到同一时限也锁存；
无效窗口内不因旧样本年龄提前锁存，已过期输入不能由无效通知续期。
标记有效但数值非法或采样过期仍立即锁存。锁存后不再下发位置、速度、力、
模式、暂停或清错指令，普通指令、超时保护和进程退出均不能触发张开。
X1 恢复为 1 不解除锁存，需要重启控制程序及手节点。已发送的设备事务无法撤回，
禁写也不等于物理停止或保证握持力；状态及触觉读取继续运行。
`hand.state.photoelectric` 导出 `enabled/latched/write_allowed/reason`，禁写时
`command_valid=false`。直接运行 `rh56ftp_node.py` 时须传
`--photoelectric-system-config config/system.yaml` 才启用所选系统的联锁。

`hands.<side>.fault_protection` 提供本轮故障通道、计数和张开请求；
`hands.<side>.hold_control` 为兼容诊断保留各通道 `phase`，不再有减载步数或目标。
`grasp_verified` 仍为 false；暂停是设备停止请求，不能据此保证电机断流或机械自锁。

终端默认在配置加载完成后，以表格打印所有最终配置参数（含命令行覆盖、默认值和连接地址）；
JSON 模式使用 `configuration_loaded.parameters` 输出同一份配置。
每次实际发送速度或力设置命令时，`setting_write` 日志显示左右手、设备地址、AVIATOR 通道顺序
及寄存器设定值；写入失败仍由错误日志报告。保持阶段变化时明确打印抓握完成判据已满足、
判据记录位置及整手暂停成功事件；稳定保持期间不重复打印。
`--log-format json` 保留完整排障上下文：实际位置、请求位置、最近成功写入目标、
电流原始字及有符号值、受力、温度、设备错误码、反馈年龄和命令 ACK 等。
设备故障码展开为堵转、过温、过流、电机异常、通信异常及未知故障位。
“最近成功写入目标”为本节点缓存，不是设备寄存器读回。
同类错误限频打印；读取/写入失败保留设备地址、阶段、耗时、错误次数及调用栈。

如果由 `aviator_core` 接管控制，把 `config/system.yaml` 中 `core_hand.publisher_id`
改成 `rh56ftp_hand`（或用 `--publisher-id` 设成与其一致），并保证 Core 与本节点使用同一
主机单调时钟。Core 的完成判据仍只使用角度反馈，不把力或温度直接当作抓握确认。

只读状态检查可加 `--feedback-only`；此模式发布驱动状态和触觉统计，但拒绝所有控制命令，
不写入角度、速度、力或模式寄存器。

## 手动控制与排查

上述控制模式节点运行后，在同一台电脑另开终端：

```bash
python3 nodes/aviator_hand/hand_command.py
# 在交互提示中输入 both open
```

收到“已接受”表示节点成功写入目标并确认当前会话；实际反馈是否有效另行显示。
发布器重启后需重启手节点，解除旧 control_epoch 绑定（session 仅为文本启动标记，不参与授权）。

若提示“2 秒未收到有效指令确认”，先检查节点启动参数：
`--endpoint tcp://127.0.0.1:5556 --state-endpoint tcp://127.0.0.1:5555`（均为默认值）。
旧版本端点默认值颠倒，更新后须重启节点；自定义总线时也应遵循 SUB 连输出、PUB 连输入。
再检查节点的 `reject command` 日志（发布者/epoch、时钟、命令过期或 Modbus 写入失败）。


## Core 手反馈或 ACK 过期诊断

默认 `--log-format text`：启动时打印完整参数表及连接配置摘要；正常命令、反馈和稳定保持不周期打印。
异常首次出现立即打印，同一事件/设备且原因相同的重复异常每 10 秒最多提醒一次，附带省略次数；
原因改变、反馈异常状态变化和反馈恢复立即提示。设备/I/O/握持保护故障使用 ERROR。
文本模式不输出周期性 `health` 汇总。

`--log-format json` 用于详细排障，保留测量值、阈值、计时器、命令上下文和异常调用栈。
该模式下同类重复异常每秒最多打印一次；持续异常期间默认每秒输出一次 `health` 汇总，
正常保持不再被视为异常。`--diagnostic-interval-s 0` 可关闭 JSON 异常汇总，仍保留事件日志。
将手节点启动命令末尾加上 `2>&1 | tee rh56ftp-hand.log` 可保留日志。

需要进一步排障时，在 JSON 日志中重点查看：

- `hands.left/right.valid`、`feedback_age_ms`、`invalid_reason`、`last_error`：确定是哪侧反馈失效及原因。
- `read_duration_ms`、`read_in_progress_ms`、`write.duration_ms`：区分读取卡住和写入变慢。
- `reader.phase/thread_alive`、`cycle_start_age_ms/cycle_finish_age_ms`：观察读取线程是否存活、
  正在读取还是等待，以及上轮开始/完成距现在多久。
- `reader.start_gap_ms/idle_gap_ms/wait_overrun_ms`：分别为两轮开始之间的间隔、上轮完成到
  本轮开始的空档，以及超出原定等待截止时间的延迟；同时记录最大值。`current_wait_overrun_ms`
  在巡读尚未恢复时也能显示等待超期。它可能包含 OS 调度、Python GIL 或其他停顿，不能单凭
  此字段确定是操作系统调度问题。
- 各侧 `read_started_us/read_finished_us/last_success_finished_us`、`last_success_finish_age_ms`、
  `read_start_gap_ms/read_idle_gap_ms/current_read_idle_ms`：观察每只手最近一次读请求与更新空档。
- `sample_mono_us/sample_timestamp_offset_ms`：该侧读取开始时间与读取完成时间的差值。
  若 `feedback_age_ms > 500` 而 `last_success_finish_age_ms` 很小、`sample_timestamp_offset_ms`
  很大，说明该侧刚完成一次很慢的读取；若两种年龄都很大，说明更新确实中断。
- `ack_command_age_ms`：最后成功写入命令的**原始采样时间**距现在的年龄；Core 只接纳年龄
  小于 100 ms 的命令 ACK。`ack_write_age_ms` 是距写入完成的年龄，两者差距大说明写入耗时
  或命令排队造成延迟。节点无法观察 Core 是否收到了该 ACK。
- `received/accepted/rejected`、`accepted_sequence`、`bound_session`：判断有没有新命令、是否
  被拒绝以及 ACK 是否推进。`reject command` 额外打印被拒绝命令的序号、会话、epoch、
  命令和 origin 年龄、时钟 ID 及具体拒绝原因。
- `state_sent/state_dropped/max_state_gap_ms`：判断状态发布是否出现本地拥塞或长间隔；发送
  成功表示已交给本地 ZMQ，不代表 Core 已收到。

事件 `feedback_read_failed`、`feedback_status_changed`、`modbus_write_failed/slow`、
`feedback_poll_gap`、`feedback_sample_timestamp_offset`、`feedback_reader_failed`、
`command_processing_slow`、`command_batch_slow`、`command_watchdog_expired`、`safe_pose_failed`
会打印相关侧、阶段、耗时或故障原因。日志字段 `mono_us` 与同机 Core 的单调时间戳可对照。
诊断不会改变命令、反馈超时和安全姿态控制。默认反馈周期及握紧保持行为见上文。

## 仿真替代

### 只替换灵巧手

`fake_rh56ftp_hand.py` 是可独立运行的双手替代节点，不连接 Modbus、不依赖
`pymodbus`。需要 `pyzmq`；使用 `--config` 时还需要 `PyYAML`。
在 Bus 启动后，用它替换真实 RH56FTP 节点即可，Core 与其他节点保持现有配置：

```bash
python3 nodes/rh56ftp_hand/fake_rh56ftp_hand.py --config config/rh56ftp_hand.yaml

# 一键启动：真实机械臂和相机 + 模拟双手
./scripts/start_aviator.sh --fake-hand
```

一键启动使用 `HAND_PYTHON`（源码默认 rh56-pendant 环境）；`--fake-hand` 不加载 SDK 或 pymodbus。
不要同时运行真实手节点或提供手反馈的 `simulation`；`--fake-hand` 与
`--simulation` 互斥，避免同一发布者产生两份反馈。

fake 复用真实节点的命令校验、发布者/epoch 绑定、ACK、状态周期、逐通道保持和
超时张开逻辑，支持 `NORMALIZED_POSITION` 和 `GRASP_SETPOINT`。
默认 `publisher_id=rh56ftp_hand`，SUB/PUB 端点及全部原有参数保持兼容。
无配置时默认启用左右双手；配置和命令行中的非空 host 仅作为标签，不访问该地址，
空字符串仍禁用对应手。Core 的正常双手流程需要左右手都启用。
Core 重启更换 control_epoch 后，也应重启 fake 节点重新绑定。

启动位置为 `[0.5,1,1,1,1,1]`。各通道按限速连续跟随目标，默认在 `speed=500`
时全行程耗时 0.5 秒；`--motion-rate 2` 表示此速度设定下每秒归一化位移为 2，
实际模拟速率按 `speed/500` 缩放，速度为 0 时不动。
部分写入的 `None` 不改变通道，`-1` 停止在当前位置，后续新目标可恢复运动。
力、电流及错误码为 0，温度为 30℃；不模拟接触、负载、温升或机械抓握，
`grasp_verified` 始终为 false。反馈字段与真手兼容，并增加 `simulated=true`，
每侧 `position_source=simulated`、`sample_time_basis=host_simulation`，用于区分数据来源。

### 整机仿真

`simulation --config config/system.yaml` 在一个进程中提供臂服务与兼容的手部消息/ACK；仿真时不启动本节点或 manipulator。Core 手部控制使用相同的 `core_hand` 配置，不再按 backend 跳过。详见 [simulation](../simulation/README.md)。

共享配置中的 RS485 专用字段由本调试节点忽略，不改变 Modbus 命令行参数的含义。
