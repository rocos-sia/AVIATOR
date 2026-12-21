# aviator_core

当前保留直接执行、受状态机管理、纯离线测试三类入口：

| 程序 | 用途 | 执行方式 |
| --- | --- | --- |
| `aviator_core` | 原交互、`--demo`、`--servo-demo` | 直接顺序调用 Aviator 功能函数，保留动作检查和设备 watchdog |
| `aviator_core_servo` | 原自动抓握和摇杆控制 | 直接调用功能函数，Servo 周期更新目标 |
| `aviator_core_managed` | 六操作管理设备 | 调用 Aviator 大写接口，异步执行原有功能；使用设备反馈、输入时效及本地测试策略，不依赖安全文件 |
| `aviator_core_sml` | **纯软件整机状态机测试** | 真实 SML 转换逻辑 + 模拟守卫、执行器、时钟；不连接设备 |

两个原 Core 使用小写接口绕过整机业务状态机，不能把它们的执行器阶段当作十一个状态整机状态。
真实手开合与 HandLink 独立通信线程保留。设备入口均不依赖 safety.json；同一 Manipulator 只运行一个设备控制 Core。

Core 负责有限动作的 PIN-IK、Pinocchio 碰撞检查和 Ruckig 规划；连续 Servo 由设备端复用同一规划器逐周期执行。Core 通过 RemoteLink 与设备节点通信，不直接加载 xCore SDK 或创建 MuJoCo 窗口。

`aviator_core_managed` 启动时启用异步终端日志，磁盘写入或 stdout 管道短时阻塞由日志线程承担，避免阻塞状态机心跳和 Servo。保留原有 100/200 ms 时效保护；日志队列容量为 8192 条，长期阻塞直至队列满时仍会反压，退出时排空队列。

READY／STANDBY空闲时，如新鲜设备状态确认单臂或双臂下使能且无故障、锁定或运动，Core自动提交一次重新使能任务。恢复期间普通指令返回BUSY；成功后保持原状态和当前实测位置，不触发Home或抓握。使能失败／30秒超时进入ERROR；急停、设备故障和RS422失联保护优先，不无限重试。

## 离线状态机测试入口

参考 `SurgicalRobotArm/src/robot.cpp` 的“事件 → SML 转换表 → 动作 → 完成/失败事件”结构，
保留 [整机状态机设计](../../docs/AVIATOR机器人状态机设计.md) 的十一个状态和六操作。

- `include/aviator/RobotStateMachine.hpp`：事件、守卫、转换表及动作登记。
- `RobotStateMachine.cpp`：请求结果、任务 generation / 超时、完成和保护事件。
- `main_sml.cpp`：终端测试及模拟执行器；不实例化 Aviator / RemoteLink，只链接状态机库。
- `Aviator.cpp` 的 `Aviator::Managed`：拥有实际状态机和唯一任务槽，执行器完成/异常由拥有线程处理。
- `StateMachineRuntime.cpp/.hpp` 和 `ManagedGateway.cpp/.hpp`：`aviator_core_managed` 的设备反馈、终端和 Gateway 适配，调用 Aviator 大写 API，不再另建状态机。

状态机动作只登记任务，耗时执行与转换表分开。测试执行器通过 `done` / `fail` 回传结果，
所有状态机调用在单线程进行，不照搬参考文件的全局 Robot 指针和多线程直接修改状态机方式。
功能动作仍留在 Aviator / RemoteLink；Managed 路径已复用这些功能，不重复规划或手控制代码。

从仓库根目录运行，不需要 Bus、Manipulator、手节点、相机、配置文件或安全文件：

```bash
cmake -S . -B build
cmake --build build --target aviator_core_sml aviator_robot_state_machine_test -j2
# 自动演示完整正常状态流程，完成后退出
./build/bin/aviator_core_sml --demo
# 交互测试
./build/bin/aviator_core_sml
```

也可在不构建机器人依赖的配置下编译：

```bash
cmake -S . -B build-sml -DAVIATOR_COMMUNICATION_ONLY=ON -DAVIATOR_BUILD_EXAMPLES=OFF
cmake --build build-sml --target aviator_core_sml aviator_robot_state_machine_test -j2
```

启动后模拟 Boot 进入 INITIALIZING，普通守卫默认 true、emergency_latched 默认 false。
执行中 executor_idle / settled 为 false；`done` 模拟任务结束，恢复两者为 true；抓握开始后
clear_of_wheel 为 false，释放完成后为 true。手工设置的其他证据仍须满足状态机守卫。
这些值只存在测试进程内，不是真实设备反馈。

正常流程逐条输入（第一个 done 完成初始化/使能；ENTER_STANDBY 后的 done 模拟回 home 完成）：

```text
done
ENTER_STANDBY
done
GRASP_WHEEL
done
done
START_CONTROL
EXIT_CONTROL
done
LEAVE_WHEEL
done
quit
```

对应 `INIT → INITIALIZING → READY → HOMING → STANDBY → GRASPING → FOLLOWING → CONTROL → FOLLOWING → RELEASING → STANDBY`。
抓握后的第二个 `done` 和 EXIT_CONTROL 后的 `done` 表示 Following 阻抗切换完成。从FOLLOWING发START_CONTROL直接进入CONTROL；从STANDBY发START_CONTROL会先执行抓握任务，完成后直接进入CONTROL，不经过FOLLOWING。`done` 仅模拟动作完成，不会访问设备。

| 指令 | 作用 |
| --- | --- |
| 六操作名称 | ENTER_STANDBY、GRASP_WHEEL、START_CONTROL、EXIT_CONTROL、LEAVE_WHEEL、RESET_ERROR |
| `status` / `help` | 查看当前状态、控制接纳、错误、任务编号及全部模拟守卫 / 帮助 |
| `set <guard> <0\|1>` | 修改守卫并立即执行监督；例如 `set source_authorized 0`、`set input_ready 0` |
| `done` / `fail` | 模拟当前任务完成 / 失败 |
| `late_done` | 重放上次任务的完成事件，测试取消后的迟到回调 |
| `advance <毫秒>` | 推进模拟时间，不实际等待，范围 0～3600000 |
| `fault` / `safety_lost` / `emergency` | 注入故障 / 资源暂失（ready=false，可恢复窗口 100 ms）/ 急停 |
| `quit` | 退出测试 |

例如 GRASPING 中输入 `advance 180000` 触发抓握任务超时；INITIALIZING 与 RELEASING 的预算分别为
30000 / 180000 ms，独立回 home 任务也是 180000 ms。CONTROL 中 `set input_ready 0` 模拟短暂输入失效，保持 CONTROL；`advance 100` 后仍失效则进入 ERROR，恢复为 1 不自动退出 ERROR。
`fail` 进入 ERROR 后可用 RESET_ERROR 启动松手回 home，完成后进入 STANDBY。
输入 done 模拟复位动作完成并返回 STANDBY。

输出包含事件、转换前后状态、请求前守卫快照、接纳/拒绝结果和模拟动作。
模拟 stop 立即确认稳定，不模拟实际制动时间。时间仅由指令推进，交互等待不会触发真实输入时效；
测试输入超时用 input_ready=false，不宣称验证了 ZMQ watchdog。
急停只在当前进程锁存，普通请求不能解除；不写急停文件、不请求实际手刹，重启创建新的模拟实例。
独立安全监督器、物理手刹、真实抓握及真实 FOLLOWING 控制律均不属于此入口的验证范围。

离线回归（Python 只使用标准库）：

```bash
ctest --test-dir build -R '^(robot_state_machine|core_sml_demo|core_sml_cli)$' --output-on-failure
```

覆盖正常流程、非法状态、授权守卫、故障恢复、输入失效、任务超时、迟到事件与急停无出口。
`robot_state_machine_process_test.py` 单独验证 Managed 路径与隔离 MuJoCo 的集成，见下节；它不属于纯离线入口。

## Aviator 的最小状态机接入

构造时不传 `ManagedOptions` 为 Direct 模式，两个原 main 只把动作调用改为小写，流程不变。
传入 `ManagedOptions` 为 Managed 模式，外部小写动作会抛错，避免绕过正在工作的状态机。
两个模式共用同一组 `Impl` 功能实现；原接近和撤离轨迹不重写，只增加组合任务以及再次抓握前的张开确认。

释放失败会在执行器进入 FAULT 前记录 `ReleaseHandles [阶段]: 原因`，包含规划起点、
正/逆解、撤离轨迹检查、张开与撤离执行阶段。明确执行失败直接进入 ERROR 并保留原始诊断；资源短暂不可用则保留原状态和任务。

| Managed API | 事件 / 行为 |
| --- | --- |
| `Init()` | 内部 Boot → initialize 任务；库默认完成初始化后 READY；生产入口默认开启 startup.auto_home，确认双手张开后自动 HOMING → STANDBY |
| `EnterStandby()` | ENTER_STANDBY；除 ERROR / EMERGENCY_STOP 外均可请求回待机，初始化中记住请求，抓握中可中止；HOMING / RELEASING 继续原任务，STANDBY 幂等 |
| `GraspWheel()` | GRASP_WHEEL；确认手张开 → approachHandles(from_home=true) → lockHandles；不重复使能或回 home |
| `StartControl()` | START_CONTROL；直接进入 CONTROL，恢复默认刚度期间暂不接收运动目标，恢复后使用新鲜输入 |
| `ExitControl()` | EXIT_CONTROL；关闭接纳并非阻塞减速，重启操控须等 settled；直接释放请求会接管并等待停稳 |
| `LeaveWheel()` | LEAVE_WHEEL；与 ENTER_STANDBY 共用回待机流程，根据实际进度决定松手撤离或直接回 home；到位停稳后才进入 STANDBY |
| `ResetError()` | RESET_ERROR；故障已排除且可恢复时，ERROR → RELEASING，必要时松手撤离再回 home，完成后进入 STANDBY；失败回 ERROR |
| `ServoWheel(a,d,v,sample_mono_us)` | 目标接口，不是第七个操作；仅 CONTROL 接受本次操控后的有效时间戳，拒绝过期、未来、重复/倒退目标 |
| `Update()` | 拥有线程每约 5 ms 调用，刷新证据/心跳，监督、收取任务结果和执行转换 |
| `EmergencyStop(reason)` | 内部急停输入，锁存 EMERGENCY_STOP、撤销输出并异步请求双臂紧急下使能，不是普通六操作 |

直接接口为 `init/enable/disable/approachHandles/lockHandles/moveWheel/servoWheel/unlockHandles/releaseHandles/resetFault/acknowledgeFault/stop`。
原来的单步大写 Enable、ApproachHandles、LockHandles 等不再作为公共 API；调用方使用直接接口或六个业务操作。
`GetState()` 仍为执行器阶段，`GetSystemState()` / `GetSystemStatus()` 仅用于 Managed 整机状态，二者不混用。

`ManagedOptions` 必须提供 snapshot、allow_motion、heartbeat、request_brake 回调，可另提供 report。
回调来自可信运行适配器，不能让普通业务消息直接填写任意守卫。所有大写管理接口在创建 Aviator 的同一线程执行，
耗时动作由一个工作线程完成；等待结果时仍须持续调用 Update，不能在拥有线程上阻塞等待整个抓握过程。
此设备测试入口以本地策略授权跟随和释放，ready/settled/fault_cleared 使用设备反馈和执行器情况。调用 ServoWheel 前由输入适配器验证来源、会话和数值，
sample_mono_us 必须来自该有效输入；POSITION_HOLD 使用通过校验的 checked_mono_us 作为目标有效期依据，原始轴事件时间保留在输入报文中。不能用 Core 当前时间伪造续期。

独立设备控制入口（不要与两个原 Core 同时控制一个 Manipulator）：

```bash
cmake --build build --target aviator_core_managed -j2
# 设备、Bus、手节点准备好后；--console 为终端目标测试模式
./build/bin/aviator_core_managed --config config/system.yaml --console
# MuJoCo 使用同一套设备反馈守卫，通过启动 simulation 替代真机设备节点
./build/bin/aviator_core_managed --config /path/to/mujoco/system.yaml --console
```

生产入口默认初始化/使能后严格确认双手张开，自动 HOMING → STANDBY，可直接输入 START_CONTROL，等待抓握完成后进入 CONTROL；也可先输入 GRASP_WHEEL，等待 FOLLOWING 再开始控制；startup.auto_home=false 时保留 READY，需要先输入 ENTER_STANDBY。输入 START_CONTROL 后需要程序每小于 100 ms 更新
`servo <angle_rad> <displacement_m> [v]`，普通手工打字不适合持续控制。CONTROL/FOLLOWING 可直接 LEAVE_WHEEL，内部等待减速完成后撤离并回 home。Managed 入口没有 `done`，完成事件来自真实执行函数返回和设备执行确认。
`quit` / Ctrl+C 撤销输出并等待任务退出，不自动执行正常撤离；正常离开可直接调用 LEAVE_WHEEL。

此入口不再读取 safety.json，也不再支持 `--safety-file` / `--fsm-simulation`，system.yaml 无需 managed_core.safety_file。
真机和 MuJoCo 使用同一套运行适配；通过运行 manipulator + rh56ftp_hand 或 simulation 选择设备，robot.yaml 不再包含 backend。各条件来源为：

- ready：通常要求实时反馈新鲜且无故障。设备的 UNINITIALIZED/INITIALIZED/DISABLED 阶段在无轨迹、未停止中时，允许用新鲜设备状态进入待机/使能流程；使能完成、接近及操控仍要求实时反馈。fault_cleared 仍要求实时反馈新鲜且无故障。Aviator 还检查本地执行器故障。
- settled：设备停止确认、撤销输出后的轨迹清空、工作任务结束及执行器阶段。
- input_ready / source_authorized：Gateway 输入有效期及绑定会话；终端测试仍受 ServoWheel 的 100 ms 目标时效限制。
- clear_of_wheel：设备软件锁已解除，且执行器处于初始化/已使能/已失能等非接触流程阶段；这只是程序判据，不是物理脱离检测。
- following_authorized / release_authorized：启动这个本地测试入口即允许这两类业务操作，具体执行仍由状态机守卫决定。

终端 emergency 和 Aviator::EmergencyStop 进入不可用普通请求退出的 EMERGENCY_STOP，
同时通过独立服务调用请求 `emergency_disable`，不等待普通 stop/阻抗服务的互斥锁。
Core 和设备进程分别锁存；光电恢复为 1、RESET_ERROR、重新发送 enable 都不能解除。
排除原因后需停止并重启 Core 和设备进程；重启后仍须取得新鲜 X1=1 才允许初始化上使能。
锁存不写入文件，不能跨进程重启保存。
硬件急停状态未独立接入，不能将软件急停状态解释为硬件急停检测。

### X1 光电急停联锁

`aviator_core_managed` 在 Gateway 和 `--console` 模式下都使用独立订阅线程接收
`photoelectric.state`。直接执行器入口 `aviator_core` / Servo 示例没有这套整机状态机，
使用该联锁应启动 `aviator_core_managed`。

`config/system.yaml` 和 `system-rs422.yaml` 默认启用：

```yaml
photoelectric_emergency:
  enabled: true
  publisher_id: aviator_photoelectric
  channel: X1
  timeout_ms: 500
```

总线地址沿用所选 system 配置的 `bus.subscribe`；串口仍仅由
`aviator_photoelectric --config config/photoelectric.yaml` 打开。
仿真配置显式设置 `enabled: false`；缺省未配置本节时也关闭联锁。

- 未收到有效输入时保持 INIT，等待新鲜的 X1=1，不提交初始化/上使能任务。
- 收到有效 X1=0 立即锁存，包括刚启动时；收到一帧 0 后紧接着收到 1 也不会丢失急停。
- 急停后 Core 停止所有手部命令（含事件撤销）。默认 Modbus 与独立 SDK 手节点直接
  监听同一光电输入并锁存禁写，超时、故障处理及退出清理均不能因此松手；读取反馈继续。
  X1 恢复为 1 不恢复写入，需要重启控制程序及手节点。
  普通 `ERROR` 使用原有授权撤销，不进入此禁写路径：光电与手部状态正常时，
  Modbus 经指令超时松手，SDK 经 `valid=false` 撤销松手。
  `start_camera_servo.sh` 也启动光电采集供手节点使用；其直接执行器 Core 仍不具备
  Managed Core 的整机急停状态机，手部禁写不能代替双臂急停。
- 首次取得有效 1 后，连续 `valid=false` 从首条无效通知接收时起满 `timeout_ms`（默认
  500 ms）才触发急停。期间保持联锁许可，不采用无效消息的数值、不刷新真实采样时间；
  后续无效消息不延长计时，有效且新鲜的样本清零计时，有效 X1=0 仍立即锁存。
- 无无效通知时，原始样本或发布中断达到 500 ms 触发急停；已经过期的输入不能靠无效
  通知或迟到的 1 恢复。无效确认期间旧样本的年龄不提前结束 500 ms 窗口。
  标记有效却数值非法或样本过期的消息仍立即触发保护。手节点采用相同规则。
- 校验发布者、通道、本机时钟、序号及原始采样时间；错误来源不作为信号输入，
  重复发送旧样本不能延长有效期。
- 监听线程约每 2 ms 检查输入；FSM 所属线程约每 5 ms 优先处理锁存结果。
  不跨线程操作状态机，也不等待抓握、回零或阻抗任务正常完成。

`system.state.system` / `flight.state.system` 中的 `photoelectric` 导出信号健康状态、
锁存原因和最后采样时间；`emergency_power_off` 导出 `requested`、`confirmed`、
`status`（NOT_REQUESTED/PENDING/RETRYING/CONFIRMED）和错误信息。
`confirmed=true` 来自设备端双臂下使能成功确认，与物理手刹的 `brake_confirmed` 区分。

紧急下使能跳过普通减速轨迹和正常松手流程的等待。设备端会在 SDK 操作边界检查取消，
分别向两侧 SDK 并行发起下使能，停止必要的 SDK 运动后调用 `setPowerState(false)` 并查询电源状态；一侧失败仍尝试另一侧，
失败时继续重试，未确认前不宣称下使能成功。接收线程清理及轨迹文件导出不阻挡另一臂下电。
这仍是软件联锁：20 Hz 采集/发布、操作系统调度、网络与 SDK 同步调用都有延迟，
不能中断尚未返回的 SDK 调用，不能据此保证物理“零延迟”断电。

使用 `scripts/start_aviator.sh` 启动硬件系统时，脚本在 Bus 后、设备和 Core 前
自动启动光电节点（包括 `--fake-hand` 和 `--rs422`），启动前校验光电配置。
Core 仍以新鲜有效的 X1=1 作为初始化条件，脚本的启动间隔不代表信号就绪。
光电进程退出会触发整套节点清理；正常退出先等待 Core，再停止光电节点和 Bus。
`--simulation` 不启动光电节点。日志见本次日志目录的 `photoelectric.log`；
不要再手动启动第二个采集进程。测试不应同时连接生产总线和模拟光电发布者。

**当前接入限制**：未接入独立安全监督器和物理手刹驱动，brake_confirmed 始终为 false，急停时 brake_status=UNAVAILABLE；FOLLOWING
仅保持现有参考，需要相应策略授权，不是柔顺控制。保护/退出撤销手目标后仍沿用手节点的默认张开 safe_pose，
不能宣称满足设计文档的保护时抓握保持。真实硬件策略需另行落实。本次实现和验证没有驱动真机。

FOLLOWING 保持抓握结束时的关节指令目标与 wheel 参考；从 CONTROL 返回时，先按既有 Servo 流程减速，保持停止后的最后指令，不回到抓握位置。Managed Core 不订阅相机目标，仅 CONTROL 使用手柄调用 `ServoWheel`（rad/m）。开启 `robot.yaml` 的 `impedance_switch_enabled`（缺省true）时，进入 FOLLOWING 前异步切换到 `rokae.following_joint_stiffness`（缺省沿用 `rokae.joint_stiffness`）；进入 CONTROL 或释放前恢复 `rokae.joint_stiffness`。切换期间 `task_phase=STIFFNESS`、`settled=false`，停止轨迹执行，保留最后关节指令和 wheel 参考。真机依次 stopLoop、stopMove、停止独立反馈线程并 stopReceiveRobotState、设置刚度，再 startReceiveRobotState、startMove、恢复最新状态接收线程及 startLoop。重新注册的回调使用 `useStateDataInLoop=false`，SDK 控制器、连接和保持目标不重新初始化；FOLLOWING 即使数值相同也执行完整切换，default 数值相同则不暂停。恢复后的首个回调检查实时线程优先级。`impedance_switch_enabled: false` 时各阶段保持默认刚度，不发送切换请求、不为切换暂停或重启实时控制，FOLLOWING状态本身保留。STANDBY直接START_CONTROL会完成抓握并跳过FOLLOWING，全程默认刚度；CONTROL直接返回STANDBY也无需切换。启动上使能仍需设置默认刚度。独立 `change_stiffness` 示例不受此开关控制。

`start_control` 恢复返回 COMPLETED 并直接进入 CONTROL；COMPLETED 表示状态转换完成。默认刚度在已有执行器线程槽异步恢复，期间 `settled=false`、控制接纳关闭，主线程继续处理输入、服务和保护。默认刚度恢复且新反馈到达后放行原有 Servo 流程，只接受恢复后的新鲜输入；后续手柄输入不再触发阻抗切换。恢复期间 EXIT_CONTROL 立即进入 FOLLOWING，取消恢复并等待执行器退出后应用 Following 刚度；急停、输入失效或恢复失败不会被迟到结果解除。阻抗服务期限为 20 秒，覆盖最多 5 秒停稳等待及 SDK 暂停、恢复过程；反馈切换宽限为 20.5 秒，期间状态心跳仍有效，旧 RT 样本保留原时间戳，不作为新反馈。任一臂切换失败会停止双臂并进入 ERROR。可恢复输入/资源问题不取消任务，超过恢复窗口直接 ERROR。ERROR／急停撤销运动授权，不为改刚度重启运动；错误复位任务恢复默认刚度，必要时松手撤离并回 home，完成后进入 STANDBY。

保持流程回归测试：`ctest --test-dir build -R '^following_hold_process$' --output-on-failure`，使用独立端口和 MuJoCo。

```bash
ctest --test-dir build -R '^(aviator_managed_api|robot_state_machine|core_sml_demo|core_sml_cli|core_hand)$' --output-on-failure
# 需要 pyzmq / PyYAML；测试自动使用随机 loopback 端口和临时 MuJoCo 配置
~/miniconda3/envs/apriltag_realsense/bin/python tests/robot_state_machine_process_test.py \
  "$PWD/build/bin/aviator_bus" "$PWD/build/bin/simulation" "$PWD/build/bin/aviator_core_managed" "$PWD"
```

## Managed Core：摇杆按钮与连续目标驱动真机

默认启用 Gateway 模式，无需输入 `--flight-gateway`。`ManagedGateway` 在拥有线程中同时处理：

- `flight.command`：SUB 连接 system.yaml 的 Bus 输出，校验生产者、固定 Gateway 会话、时钟、序号、有效位和时效。
- 六操作服务：ROUTER 默认 bind `tcp://127.0.0.1:5559`，调用 Aviator 六个大写接口，由同一状态机决定是否执行。
控制目标统一采用 ICD 1120 的 `roll_deg`（±50°）、`pitch_mm`（−80～+70 mm）。`angle=roll_deg×π/180`，`displacement=−(pitch_mm+80)/1000` m，速度系数 1；中位为 −0.080 m，控制调度保持 50 Hz。

目标仍是绝对目标；进入 CONTROL 后，下一份通过校验的输入可能立即要求运动到当前摇杆对应位置。
静止摇杆通过新鲜设备检查保持位置；重复检查时间不能续期。原始轴事件可早于本次 START_CONTROL，
但用于放行的设备检查时间必须晚于本次操控开始。普通非 POSITION_HOLD 输入仍使用原始采样时间。
有效操控时 `flight.state.system.control_source=JOYSTICK`，否则为 NONE；额外导出 input_ready、source_authorized。

启动即自动使能双臂：Rokae 复用 `prepare()` 的上电、状态订阅及 `setJointImpedance`，随后 `startMove(jointImpedance)` 保持当前位置。
RemoteLink 的常规使能张手等待属于兼容流程；生产入口 startup.auto_home=true 时另执行强制张开确认，失败进入 ERROR，禁止自动 Home。core_hand.enabled=false 或手配置不可用也不能跳过。
新增 READY=11、HOMING=12，原状态编号保留。STANDBY 要求 home 轨迹完成后，每个关节实际位置误差不超过
`robot.yaml: home_position_tolerance`（当前配置 0.15 rad，约 8.59°；省略时默认 0.02 rad，允许范围 (0, 0.15]），且速度绝对值连续 0.15 s 低于 `robot.yaml: home_settle_speed`（当前配置 2.0 rad/s；省略时默认 0.02 rad/s，必须为有限正数）；到位等待最多 5 s。该速度阈值同时用于 Direct Demo 的 home 完成判定。
若报 `Home settling timeout`，错误中会列出左右各关节的 `target_rad`、`actual_rad`、`error_rad`、
`velocity_rad_s`、`position_ok` 和 `speed_ok`，以及最长连续达标时间 `longest_stable_ms`。
轨迹执行结束不代表实测到位；依据上述反馈区分位置残差和速度未稳定，超时仍进入 ERROR。
Direct Demo 原先只检查 home 停稳的逻辑保持不变；此新位置判据仅用于 Managed 回 home。

### 启动顺序

从仓库根目录，在不同终端执行。以下是实际设备入口，不与其他 Core 同时运行。
CAN 接口按手节点 README 预先配置，`config/robot.yaml` 选择实际后端。

```bash
cmake --build build --target aviator_bus aviator_photoelectric aviator_hand manipulator aviator_core_managed flight_gateway -j2

# 1. Bus
./build/bin/aviator_bus
# 另开终端：X1 光电输入，保持运行
./build/bin/aviator_photoelectric --config config/photoelectric.yaml
# 2. 真实手节点
./build/bin/aviator_hand --config config/inspire_hand.yaml
# 3. 双臂设备节点；sudo 用于真机实时调度权限
sudo ./build/bin/manipulator --config config/system.yaml
# 4. 启动 Managed Core，无需安全证据文件
./build/bin/aviator_core_managed --config config/system.yaml
```

不需要创建 `/run/aviator/safety.json`，也不需要启动安全文件监督程序。Gateway 模式默认开启；
`--console` 可切换到原终端目标测试模式。设备故障、反馈丢失、输入超时、任务超时及非法状态转换检查仍保留。

Gateway 默认自动识别 Core 会话，无需复制 UUID。保持 [config/flight.yaml](../../config/flight.yaml) 默认值即可：

```yaml
core_session: ""
service: tcp://127.0.0.1:5559
```

核对 device 指向实际 evdev 摇杆后，启动 Gateway：

```bash
# 5. Gateway；所有参数从 config/flight.yaml 读取
./build/bin/flight_gateway
```

Gateway 会用首次成功设备查询建立初始位置，摇杆静止也可提供有效输入；Core 应打印 `Received valid flight_gateway input` 和 `Managed flight input: valid`。会话不再参与授权，`--gateway-session` 与配置的 `core_session` 仅兼容旧调用并忽略。Gateway 收到新鲜 Core 状态及 source_authorized 确认后显示 `service_ready=1`，此时可按按钮；反馈过期时按钮仍显示 NOT_SENT，不缓存。

可用 `--operation-service tcp://127.0.0.1:<端口>` 更改 Core 服务地址，同时修改 flight.yaml 的 service；
该端点不能与 Bus 或 Manipulator 服务相同。Gateway 模式在 stdin 关闭时继续工作，可用 Ctrl+C 退出。
终端六操作、status、emergency、quit 保留；终端 servo 在此模式下拒绝，避免混用目标来源。

### 按钮验证

按钮编号由 Gateway 打印的 evdev 映射决定，不保证等于外壳标号。默认流程：

| 步骤 | 默认按钮 | 预期行为 / 状态 |
| --- | --- | --- |
| 初始化 | 无需按钮 | INITIALIZING → READY；自动使能并设置阻抗，保持当前位置 |
| 回 home 待机 | 1 / enter_standby | READY → HOMING → STANDBY；已在 STANDBY 则幂等确认 |
| 抓握 | 2 / grasp_wheel | ACCEPTED，GRASPING → FOLLOWING |
| 操控 | 3 / start_control | COMPLETED；输入有效且守卫满足时直接进入 CONTROL，默认刚度恢复后连续轴值驱动机器人 |
| 退出操控 | 4 / exit_control | FOLLOWING；等待 `system.settled=true` |
| 释放撤离 | 5 / leave_wheel | ACCEPTED，RELEASING 内完成松手、撤离及回 home → STANDBY |
| 故障确认 | 6 / reset_error | 仅 ERROR 且故障已消除、设备可用和位置关系明确等条件满足时，松手回 home → STANDBY |

CONTROL 和 FOLLOWING 中按钮 1/5 均直接受理释放、撤离及回 home，无需先按按钮 4；内部先完成减速和必要的刚度切换。
短暂输入失效保持原状态；新鲜输入恢复不会自动退出 ERROR，须错误复位完成松手撤离和回 home 后进入 STANDBY。
**异常处理**：资源或授权短暂失效保持原状态，默认 100 ms 恢复窗口到期转 ERROR；控制目标租约满 100 ms 或明确设备故障直接 ERROR 并撤销普通输出；
手节点仍可能因目标超时执行默认张开 safe_pose。它不同于按钮 4 的正常减速保持，实际测试前须理解此行为。

服务即时回复 ACCEPTED/COMPLETED/REJECTED/EXPIRED；REJECTED 的 `result.reason` 给出 BUSY、INVALID_STATE、
CAPABILITY_UNAVAILABLE 或协议拒绝原因。ACCEPTED 仅表示登记任务，动作完成看 flight.state 的最终状态和错误。
此最小适配不实现 get_result 或异步最终服务应答；相同请求重发返回原始应答，不作为完成查询。
请求在 Core 会话内去重，最多保存 1024 项，不淘汰后重复执行；满后拒绝新请求，需在安全停止后重启。
服务期限检查范围 1–10000 ms；Gateway 默认等待 100 ms，该期限不是机械动作时限。
超时显示 UNKNOWN，不自动重试或用新请求猜测执行结果。记录副本不执行；身份白名单仅适用于受控本机，不是密码学认证。

### 启动与请求拒绝排查

Rokae 未使能时尚无 RT TCP/速度采样，不能把这一条件当成初始化前的掉线。
Manipulator 的 arm.state 新增 `status_mono_us`，仅代表设备状态发布时间；Core 仍保留原始关节采样时间及 valid。
本次更新后需**同时重启 Manipulator 和 Managed Core**；旧设备节点没有此状态时间字段，不能用于新待机判据。

Gateway 按钮请求和连续轴值走不同通道，首次按钮可能先于首个有效轴值抵达。
先看到 `Received valid flight_gateway input` 和 `system.state=READY`，按按钮 1 回 home；等 `system.state=STANDBY` 再按按钮 2 抓握，输入有效后按按钮 3 操控。
请求拒绝的 result.reason 包括 GATEWAY_NOT_BOUND（尚无通过校验的输入）、CLOCK_DOMAIN_MISMATCH（时钟域不符）和 INVALID_PARAMETERS；应答保留 expected_clock_id。已取消 Gateway/Core 会话匹配及 server_session_id 必填要求，旧客户端提供此参数时忽略。
ERROR 状态不会因摇杆输入恢复而自动退出；故障排除后按 RESET_ERROR，自动完成必要的松手撤离和回 home，成功进入 STANDBY。

接近轨迹已经完整执行、仅双手接触验证失败（例如一侧实体手柄缺失）时，保留已确认的退离起点。设备反馈健康、执行器停稳后，RESET_ERROR 可在手柄仍缺失的情况下张手、沿已验证路径退离并回 home；不重试抓握，也不进入 FOLLOWING/CONTROL。接近或退离途中失败、设备故障未清除、急停锁存仍阻止复位；张手或恢复运动失败则留在 ERROR。

### 隔离联调

```bash
# 需要 pyzmq / PyYAML；临时配置固定 MuJoCo，四个随机 loopback 端口，不使用实际摇杆/CAN/机器人
~/miniconda3/envs/apriltag_realsense/bin/python tests/managed_gateway_process_test.py \
  "$PWD/build/bin/aviator_bus" "$PWD/build/bin/simulation" "$PWD/build/bin/aviator_core_managed" "$PWD"
# 若 CMake 选用的 Python 具备依赖，也会注册为 CTest：
ctest --test-dir build -R '^managed_gateway_process$' --output-on-failure
```

覆盖 Gateway 同格式请求/输入、来源/时钟/期限校验及跨启动实例接收、去重及冲突、非法状态和忙碌拒绝、静止位置保持到达目标、
完整抓握/操控/释放、设备检查冻结触发保护、恢复输入不自动恢复操控及 stdin EOF。测试不验证实际 USB 按钮标号或真实抓握。

## 原 Core 构建与使用

从 AVIATOR 根目录构建：

```bash
cmake -S . -B build
cmake --build build --target aviator_bus aviator_core aviator_core_servo simulation -j3
```

三个终端分别启动：

```bash
./build/bin/aviator_bus --config config/system.yaml
./build/bin/simulation --config config/system.yaml
./build/bin/aviator_core --config config/system.yaml --demo
```

`simulation --headless` 关闭仿真窗口。Core 的 `--servo-demo` 演示每 20 ms 更新目标；不加 Demo 选项进入交互模式：

```text
enable
approach
lock
wheel 0.1 -0.01 0.5
servo 0.02 -0.002 0.5
status
stop
unlock
disable
reset
quit
```

阻塞动作在工作线程执行，过程中可输入 status 或 stop；其他动作需等待 `[ok]`。Servo 超过 robot.yaml 的 servo_timeout 没有新目标则停止并保持。v 是速度倍率 `(0,1]`，不是时间。主线程保持任务监督心跳，机械臂与手部各自的通信线程独占自己的 PUB/SUB，规划线程只操作强类型接口。

`main.cpp` 保留易读的顺序 Demo 和目标数组。`Aviator.cpp` 实现业务与规划；`RemoteLink` 将已检查的轨迹分成有界窗口发布，等待执行进度，不以实际关节/TCP 到位误差判断完成。初次使能从设备返回的实际保持目标开始，后续从上一条已下发目标衔接。仿真与真机共用上述代码。

`ServoPlanner` 用持久的二维 Ruckig 状态在线规划轮盘角度/推拉位移。新目标继承上一段末端的位置、速度、加速度；不是每 20 ms 从静止重新规划。双臂在同一轮盘路径上用 Pinocchio 微分运动学延续接近阶段选定的逆解分支，并抑制冗余 J2 漂移。开始 Servo 时，偏离理想轮盘几何的保持姿态先按下述关节空间接管流程过渡到绝对目标。关节段采用匹配两端 q/dq/ddq 的五次曲线，逐毫秒检查关节位置限位、有限数值和规划几何。二维轮盘跟踪不再按 joint_speed/joint_acceleration/joint_jerk 拦截；关节空间接管共用 CONTROL 的角运动响应参数，并遵守关节速度上限。这里的几何检查针对**规划指令**，没有恢复实际 TCP/抓取偏差到位判断。

Ruckig 0.15.3 的 `-111` 表示时间同步求解失败。目标保持或减速接近目标时，极小的浮点残差
可能使同步时间落在数值退化边界。Servo 仅对该错误重试一次：保留原始位置、速度、加速度、
目标、运动约束和 `Time` 同步，将最短轨迹时长设为失败求解的时长加一个规划步长（最新目标模式为 1 ms）。
重试成功记录 `Servo Ruckig synchronization recovered` 及完整输入；其他错误或重试失败仍
进入原有 FAULT 处理，并输出错误码、周期、停止标志和完整规划输入，供复现排查。

生产 Core/Manipulator/Simulation 使用 `WHEEL_SERVO / LATEST_TARGET` 通道：Core 每 10 ms 发布当前最新的轮盘角度、位移、速度倍率和输入接纳时间，不发送未来关节轨迹，不预填充。设备执行线程每次双臂消费上一条指令后，用 1 ms 步长执行一次 Ruckig 和双臂 IK，随后下发唯一的下一条指令。未执行的旧目标被新目标覆盖；已生成的当前位置、速度和加速度连续继承，不能直接把新目标当作关节指令。

`servo_prefill_ms` / `servo_lookahead_ms` 已从生产配置删除，最新目标模式不读取它们。`servo_period` 仍用于直接摇杆/相机入口的目标更新节拍；设备规划步长固定 1 ms。为兼容离线 DataLink 和旧设备，原有限轨迹及旧流式接口保留，仅 `describe.capabilities.latest_servo=true` 的设备走新通道；完整构建的两个设备节点均声明此能力，轻量 communication-only 仿真保留旧窗口接口。启动日志显示实际所选模式。

`servo_timeout` 使用 Core 接纳输入时记录的单调时间，通信重发不会刷新它；输入超时或正常退出 CONTROL 从当前规划状态直接按 Ruckig 速度模式减速，不排空历史轨迹。已停止的同一 Servo ID 不会被迟到目标重新启动；重新跟踪建立更大的 ID。停稳确认同时包含执行器已提交的最终关节目标与 wheel 参考。ERROR 撤销运动授权并请求设备本地停止，心跳和反馈继续；规划/SDK 故障保留停止双臂及错误锁存。

轮盘速度、加速度、jerk 配置沿用当前数值；没有通过放宽约束提速。URDF 单周期防跳变、关节限位、可选碰撞检查、50 ms 命令和 100 ms 来源 watchdog 仍有效。RT 回调不做 IK、Ruckig 或 JSON。1 ms 是规划步长，调度/计算超时只延长执行、不追赶旧轨迹，实际频率需看 `Motion timing`；移除预填充不等于零物理响应时间。更新后需要同时重编译并重启 Core 和设备节点。

设备轨迹采用 `local.task`：已显式使能的本地任务，由 Core 主线程持续监督。它与 flight.command 分开授权，不伪造 FLIGHT/JOYSTICK 输入。普通 Demo/交互入口的 flight.state 中 control_source=NONE，task_phase 表达本地任务阶段，缺失手部和视觉反馈报告无效。

## 摇杆实时控制入口

`main_servo.cpp` 生成 `aviator_core_servo`。先 Enable → ApproachHandles → LockHandles，再订阅 `flight.command`，以 `robot.yaml` 的 `servo_period` 更新 ServoWheel。它与原 `aviator_core` 是二选一的控制入口，同一 Manipulator 不要同时启动两个 Core。

### 相机方向盘随动测试

`main_camera_servo.cpp` 生成独立入口 `aviator_core_camera_servo`，启动后自动执行
Enable → ApproachHandles → LockHandles，然后订阅 Bus 的 `camera.detection`。
真机仍由 Manipulator 使用关节阻抗执行，刚度读取 `robot.yaml` 的
`rokae.joint_stiffness`。此入口无需 flight_gateway；同一 Manipulator 只运行一个 Core。

```bash
cmake --build build/release --target aviator_core_camera_servo -j2
# 先启动 Bus、Manipulator、RH56FTP（或 fake 手）及相机节点。
./build/release/bin/aviator_core_camera_servo --config config/system.yaml --camera-id cockpit
```

只接受 `publisher_id=camera`、指定 `camera_id` 的观测，并要求消息与
`steering_wheel.valid` 有效、坐标为有限数。按 Monitor 的模型映射调用小写直接接口：
`servoWheel(clamp(-theta_rad, -0.87266, 0.87266),
clamp(-translation_along_axis_m - 0.080, -0.150, 0), 1.0)`。
角度单位 rad、位移单位 m；相机轴向位移 -0.080/0/+0.070 分别对应
0/-0.080/-0.150，目标为绝对位置，不叠加 `wheel_initial`。越界时限幅并打印提示。

更新周期沿用 `servo_period`，复用现有 IK、碰撞检查及 Ruckig Servo 规划。
`--camera-timeout-ms` 默认 200（允许 20..1000），检查本机 `clock_id` 和原始
`sample_mono_us`，同时拒绝未来时间、重复/倒退序号及倒退采样时间。
这比 Monitor 按接收时间显示更严格，积压帧不能持续刷新控制目标。
接近完成前的帧不参与随动；相机重启后可用新 session 和新鲜采样恢复。
若固定复用 `--session` 且序号从头开始，应同时重启此测试 Core，或为相机换一个 session。
不使用 `axis_match` 作为额外门槛，也不回退到原始 `pose`。

本相机的无效观测立即停止刷新目标，断流则在相机超时后停止刷新；Servo 随后按
`servo_timeout` 减速并保持锁定（不是收到无效帧就瞬时停住）。新鲜有效观测恢复后，
等待减速完成即可自动继续；运动故障则退出。Ctrl+C 停止 Servo、解锁并下使能。

先启动 Bus、Manipulator 和 flight_gateway，再直接启动：

```bash
./build/bin/flight_gateway
./build/bin/aviator_core_servo
```

真机的 `manipulator` 需要实时调度权限，可用 `sudo ./build/bin/manipulator --config config/system.yaml` 启动；Core 不需要 sudo。网关自定义总线时，修改 config/flight.yaml 的 publish / subscribe，与 system.yaml 保持一致。

默认配置路径与原 Core 相同，开发构建读取源码根目录 `config/system.yaml`，可用 `--config` 指定。输入按 flight_gateway 发布者、时钟、有效性、时效和序号检查；`--gateway-session` 已忽略，不再固定启动会话。

控制目标统一采用 ICD 1120 的 `roll_deg`（±50°）、`pitch_mm`（−80～+70 mm）。`angle=roll_deg×π/180`，`displacement=−(pitch_mm+80)/1000` m，速度系数 1；中位为 −0.080 m，控制调度保持 50 Hz。

仅接收同一时钟域、publisher_id=flight_gateway、source=JOYSTICK 的有限且滚转处于 [-50,50] deg、俯仰处于 [-80,70] mm 的数据。沿用 InputGuard 检查序号与 valid。POSITION_HOLD 输入显式按 input_state.checked_mono_us 和消息接收时刻检查时效，同时保留原始轴事件时间并拒绝时间倒退；没有扩展的普通输入仍按原始采样时间检查。输入时效取 system.yaml 的 origin_timeout_ms（默认 100 ms）。失效后不再更新 Servo 目标，现有 servo_timeout（默认 250 ms）触发减速并保持软件锁定，因此停更到触发停止的上限约为两项超时之和，实际停止还需制动时间。有效数据恢复后可恢复跟随；网关重启后按新启动标记重新计数，不需要手动绑定会话。Ctrl+C 停止、调用 UnlockHandles（启用真实手时等待张开）、释放软件锁定并失能。

新入口有效跟随时 flight.state 的 control_source=JOYSTICK，等待或失效时为 NONE。Manipulator 仍验证 Core 的 local.task 心跳；网关输入时效在本入口检查，不宣称已实现端到端 flight.command origin 传播。位置保持输入在设备检查正常时允许静止持杆，详见 [flight_gateway 位置保持与设备检查](../flight_gateway/README.md#位置保持与设备检查)。网关与 Core 需一起更新并重启。

`control_nodes_flight_hold` 验证长时间无新轴事件的阶跃跟随、设备查询过期、网关静默和设备断开；`control_nodes_flight` / `control_nodes_flight_auto` 分别验证普通输入的旧参数兼容与发布者接收，通过 ZMQ 注入同格式输入，验证完整接近/锁定流程、正负映射、最大速度参数、无效消息不能抢先绑定、其他启动实例仍须满足来源和时效检查、旧采样重发不能维持运动、输入恢复和 Ctrl+C 退出；使用无头 MuJoCo，不连接真机或 USB 摇杆。

已废除的 TCP 对齐、grasp.ready、跟踪误差及锁定丢失判据没有迁移。软件锁定只表示操作阶段。限位、IK 失败、碰撞规划、来源/时效、指令连续性、设备故障和取消仍独立生效。Home 完成后保留关节速度停稳检查。MuJoCo 实测轮盘跟踪只作为测试断言，不能反向成为运行准入条件。

协议能力、窗口与时序见 [ZMQ 文档第 19 节](../../docs/AVIATOR_ZMQ协议格式说明.md)。配置入口为根目录 `config/system.yaml`，不是旧示例的 `build/bin/config/aviator.yaml`。安装后默认查找 `share/aviator/config/system.yaml`；开发构建默认使用源码根目录配置，不依赖工作目录。

## Core 控制真实机械手

`aviator_core`（交互、Demo）与 `aviator_core_servo` 共用 `RemoteLink` 的手部控制。
配置位于 [`config/system.yaml`](../../config/system.yaml) 的 `core_hand`，手节点仍读取
[`config/inspire_hand.yaml`](../../config/inspire_hand.yaml)。两者需连接同一个 Bus，运行在同一主机。
当前源码配置启用真实手控制，双手张开为 `[0.5,1,1,1,1,1]`，闭合为 `[0.5,0,0,0,0,0]`。
初始化、复位和松开共用 `core_hand.open`；其中侧摆 `0.5` 对应寄存器 `500`。
真机、仿真配置以及未显式配置 `open` 时的程序默认值均使用此张开姿态。
六路顺序为拇指旋转、拇指弯曲、食指、中指、无名指、小指。配置使用 0～1，手节点转换为 CAN 0～1000。

```yaml
core_hand:
  enabled: true
  publisher_id: inspire_hand
  completion_timeout_ms: 5000
  feedback_timeout_ms: 500
  open_tolerance: 0.03
  open:
    left: [0.5, 1, 1, 1, 1, 1]
    right: [0.5, 1, 1, 1, 1, 1]
  close:
    left: [0, 0, 0, 0, 0, 0]
    right: [0, 0, 0, 0, 0, 0]
```

`close` 缺失或手部配置无效会记录诊断，抓握时必须失败，不能继续软件锁定。
未配置 `core_hand` 或 `enabled: false` 同样不能完成抓握。真机和 simulation
均按 core_hand 配置发送手命令；真实手还必须完成下述双手触觉验证，模拟手需明确的模拟标记及有效 ACK/反馈。
同一总线只启动一组设备节点。

从仓库根目录，在独立终端依次启动（CAN 接口应已配置并启用）：

```bash
# 终端 1，已有 Bus 可复用
./build/bin/aviator_bus --config config/system.yaml
# 终端 2，不加 --feedback-only
./build/bin/aviator_hand --config config/inspire_hand.yaml
# 终端 3，真机机械臂使用实时调度权限
sudo ./build/bin/manipulator --config config/system.yaml
# 终端 4，分步控制
./build/bin/aviator_core --config config/system.yaml
```

Core 终端逐条输入，等待每条阻塞动作打印 `[ok]`：

```text
enable
approach
lock
status
```

- `enable`：先尝试发送张开目标并等待双手实际位置到位；手部失败/超时仅警告，继续使能机械臂。
- `approach`：从 home 连续到达最终抓握位姿；各侧 tool 到目标进入 `grasp.json.hand_closing_distance`（默认 0.07 m）后，每侧闭合进度开始增加时，手指从 `core_hand.closing_start` 平滑闭合到 `core_hand.close`，跟随机械臂执行游标，与臂轨迹共用终点。`closing_start` 是左右各六个 `[0,1]` 位置值，缺省使用 `open`；当前配置为 `[0.5,1,0.6,0.6,0.6,0.6]`，拇指侧摆和弯曲沿用原起点，只有其余四指从 0.6 开始。进入闭合范围前仍保持 `open`，进入后目标直接跳至接近 `closing_start` 的位置，实际运动仍受手节点配置的速度和力阈值约束。它只改变闭合位置起点，不改变距离触发条件、平滑时间进度或松手姿态。没有预接近停靠。
- 接近前的双臂 IK 最多求解三次（首次加两次重试）。每次使用本轮冻结的轮盘位姿和接近种子；任一次双臂求解成功后才规划并下发接近轨迹，连续三次失败才抛出 IK 异常，Managed FSM 进入 ERROR。日志记录失败次数及重试成功次数。重试期间仍检查取消和设备状态；相机采集、碰撞检查、轨迹执行等其他失败不适用此重试。
- `lock`：同步接近已提交闭合终点后，复用原闭合动作，执行双手抓握验证；真实双手同时通过后才执行机械臂软件 lock。无需闭合位置全为 0，也无需等待 10 秒自动暂停。验证失败抛出任务异常，Managed FSM 进入 ERROR。
- `unlock`：持续发送张开目标，等待两手各六路实际位置距目标不超过 `open_tolerance`，再执行软件 unlock；手部失败/超时警告后仍执行软件 unlock。
- `stop`：只停止机械臂运动，保持当前手目标；等运动停止后可输入 `unlock`、`disable`、`quit`。普通 `unlock` 不带机械臂撤离。
- `disable`：若软件仍锁定，或同步接近已闭合手指但尚未 lock，先张开，再失能。正常退出也保持监督心跳直到清理动作结束。

使用摇杆时，前三个节点保持运行，改为启动：

```bash
./build/bin/flight_gateway
./build/bin/aviator_core_servo --config config/system.yaml
```

Servo 入口会自动张开、使能、接近、闭合，然后接收摇杆输入。两个 Core 入口只能运行一个。
`aviator_core_sml` 仅测试状态转换，不执行上述开合，也不提供摇杆/RS422 接入。

Core 的独立手部通信线程 `HandLink` 在持续指令模式下以 50 Hz 发布 `hand.command`，并独立接收 `hand.state`。
持续指令也携带 `action_id`：同一请求的重复消息保持 ID，新的请求生成新 ID，以便从整手暂停恢复相同位置目标。
松手设置 `hold_after_motion=false`，节点每手发送十帧完整张开位置；Core 等待 `release_writes_remaining=0` 且实际张开到位后确认完成。其他相同目标仍去重写入。
兼容 RH56FTP 精简协议：实际位置使用 `drive_position_normalized`，不依赖每侧 `enabled`、
关节量占位或旧测量别名。启动时 `accepted_command=null` 且 `command_valid=false` 的状态
正常更新反馈与消息在线检查，不作为动作 ACK。`hold_control_error` 是设备锁存的历史诊断，
保留在接收报文中，但不参与反馈有效性、续发或完成判断；恢复后的有效位置与新鲜 ACK
可以确认张开完成，即使该诊断字段始终非空。
反馈/完成确认与命令续发分开判断：反馈无效或过期、ACK 缺失或延迟、目标完成超时，
以及 `hold_control_error` 非空均不会中止 50 Hz 的最新目标发布，也不会冻结同步抓握进度。
这些情况保留诊断；恢复窗口内有界等待返回未确认，目标继续发布，不能将续发解释为动作完成。
持续无有效反馈或实时设备故障受下述 `recovery_timeout_ms` 监督。
已完成的动作在后续保持参数写入期间暂时失去新鲜 ACK，也不会停止目标流。
反馈恢复有效后重新开始完成观察窗口，张开仍需按实际位置确认到位。
它拥有单独的 PUB/SUB socket、目标/反馈锁和条件变量，不使用机械臂 IO 线程的锁。`lock/unlock`
只提交完整的双手目标快照；目标版本防止旧等待被新目标的应答完成，需要确认的操作在释放机械臂锁后等待。
`flight.state.hand_control.target_version` 可用于诊断当前目标版本。目标长期不变仍持续发送，
包括规划、等待及普通 Stop 阶段；这是普通 Linux 周期线程，不承诺硬实时调度。

origin 保留主线程的真实监督心跳。发送线程在取得手部锁后先读取心跳快照，再读取当前单调时间，
避免“先读取旧 now、再读取更新后的 heartbeat”造成误判。真正超时会打印 `age_us` 和 `limit_us`，
时钟顺序异常单独报告 `ahead_us`，发送线程不会自行刷新主线程心跳。
主线程心跳超过 100 ms、发布授权撤销或 Core 退出后，不再续发旧目标，手节点按自身
`timeout_ms`（默认 100 ms）回到 `safe_pose`（默认全张开）。因此通信保护/退出不会保证继续抓握；
软件锁定状态也不表示手仍闭合。这里沿用手节点既有超时策略，没有实现物理制动。

手部消息持续在线时，Core 将无效反馈导致的完成未确认、动作/ACK 超时、动作未到位、只读模式、发布者冲突、缺少闭合目标及手部 IO 异常作为
`Core hand warning` 输出，同一原因最多每 10 秒重复一次。等待返回未完成，继续后续流程；
这些完成/ACK 警告本身不会触发 FSM ERROR；抓握完成另受强制触觉验证约束，验证失败直接触发 ERROR。持续设备不可用则按下述恢复窗口升级为阻断故障。
本策略适用于 managed FSM、交互和 Servo 等共用 RemoteLink 的入口。

启用 `core_hand` 后，Core 独立监测配置发布者的 `hand.state` 消息：从手部连接启动起，
或最近一条通过校验的消息接收起，连续超过 **1000 ms** 未收到新消息，报 ERROR 级别错误
并将状态机切换到 `ERROR`，撤销运动授权。该检查在空闲、动作失败和已撤销授权时也有效；
持续到达的无效手部反馈仍属于消息在线，但不能刷新物理设备恢复窗口。
消息恢复后，需手动 `RESET_ERROR`；消息未恢复时不能复位。`core_hand.enabled: false` 不监测。
重复序号、其他发布者、错误时钟、过期或无法解析的消息不刷新计时。

手节点对非零设备错误码先执行最多三次自动清错，清错阶段发布 `RECOVERING`，
Core 暂不确认动作完成。收到合法的 `error_recovery.phase=failed` 且 `attempts=3` 后，
立即进入系统 ERROR，不再等待设备恢复窗口。原始错误码、测量有效性及时间戳仍参与健康监督；
缺失或格式错误的清错结果不能绕过原有超时保护。

`core_hand.recovery_timeout_ms` 默认 **3000 ms**（可配范围 1000..60000 ms），独立于消息超时和动作完成等待。
任一手持续无有效反馈（包括断电后节点仍发布 OFFLINE/STALE、反馈不可用或实测时间戳过期），
或持续报告实时 `status=ERROR` / 非零 `error_code`、`error_codes`，达到恢复窗口后进入系统 ERROR。
左右手独立计时，错误码变化、节点会话变化、换目标及撤销授权均不重置计时；只有新鲜、有效、
实时错误已清除的反馈才清零。新消息封装不能刷新旧实测数据。仅有历史 `hold_control_error` 不阻断恢复。
短暂异常在 3 秒内恢复时，维持原有流程；空闲及未下发手部目标时同样监督持续异常。
进入 ERROR 会走现有撤销运动授权和停止链路；恢复后保持 ERROR，需显式 RESET_ERROR，
且仍须满足原有设备/执行器复位条件。此判定表示设备持续不可用，不根据反馈推断具体电源故障。

机械臂、Core 总线、任务总期限、授权撤销、急停及控制输入保护仍有效，不按错误文本包含 hand 来屏蔽异常。
反馈/ACK/目标完成超时仅报告 `continuing latest hand.command publication`，不锁存为停发故障。
只读模式、发布者冲突、实际通信线程故障、授权撤销及主线程心跳失效仍停止续发。
手部自身故障状态仍保留；指令源真正中断时，手节点继续执行自身超时和安全张开保护；
软件锁定或 FSM 继续运行不代表手部正常或抓握成功。通信线程退出后需重启 Core。
不要同时运行 `hand_command.py` 或旧 `inspire_hand_node`；手节点仍绑定首个有效发布者和 control_epoch，Core 重启导致 epoch 变化时仍需
重启手节点重新绑定。`flight.state.hands` 现在来自真实手节点，`freshness.hand` 报告实际反馈时效，
`hand_control.error` 报告控制或抓握验证错误。原始 `hand.state.hands.<side>.grasp_verified` 仍为 false；
Core 在 `flight.state.hands.<side>.grasp_verified` 中发布本轮真实双手验证结果。

### 双手真实抓握验证

抓握任务在接近终点之后、软件 lock 和 FOLLOWING 之前进入验证。默认最多等待 3000 ms，
左右手必须在同一个连续 600 ms 窗口内同时满足：掌心至少 20 个点读数 >=100、总和 >=10000、
峰值 >=500；食指/中指/无名指中至少两根各有 8 个点读数 >=100 且总和 >=2000。
小指触觉不参与采集、接触计数或指标校验；小指仍正常执行闭合和张开动作，设备健康检查继续生效。
这是原始刻度的接触判定，不是牛顿，也不证明物体身份或抗滑脱能力。电流为零、拇指触觉弱、
实际位置未到空握终点都不会单独阻止通过。阈值来自正常握持样本，需以现场空握/半接触负样本继续验收。

参数集中在 `config/inspire_hand.yaml` 的 `grasp_verification`：`timeout_ms`、`stable_ms`、`freshness_ms`（默认 500，
最大 500）、`palm_points`、`palm_sum`、`palm_peak`、`finger_count`、`finger_points`、`finger_sum`。
`finger_count` 默认 2，可配置为 0、2、3，只统计食指、中指、无名指。
设为 0 仅跳过达标手指数要求；三指触觉数据仍须存在且合法，`contact_fingers` 仍报告实际达标数量。
掌心阈值、双手稳定窗口、ACK、设备健康及采样时效继续生效。
`palm_points`、`palm_sum`、`palm_peak` 分别允许 0～112、0～458640、0～4095；
设为 0 仅跳过对应的掌心接触阈值，三项全为 0 时不要求掌心接触。
掌心数据仍须存在且合法；已启用的手指接触要求、双手稳定窗口、ACK、设备健康及采样时效继续生效。
`system.yaml` 和 `system-rs422.yaml` 通过 `core_hand.grasp_verification_config: inspire_hand.yaml` 引用，
相对路径以系统配置文件所在目录为基准。修改后重启 Core 生效；启动日志和状态中的 `thresholds` 显示实际加载值。
外部文件须包含 `finger_count`、`palm_points`、`palm_sum`、`palm_peak` 四项；文件缺失或参数非法会报告配置错误。
可执行 `aviator_core_managed --config config/system.yaml --check-config` 离线校验手部配置，不连接设备。
旧系统文件仍兼容内联 `core_hand.grasp_verification`，但不能与外部引用同时设置。部署仅补齐缺失键，保留现场原值；旧内联配置应显式选择保留内联或转换为外部引用，再完成配置检查。
触觉统计点阈值固定为 100；不提供关闭真实手验证的开关。旧文件没有配置块时使用默认判定。

只接受配置发布者、本机时钟、当前 Core 会话/epoch/action_id、最终闭合目标序号对应的 ACK。
位置和触觉采样都须晚于本轮验证开始；触觉具有独立时间戳和序号，重复消息不累计稳定时间。
左右手交替通过、数据缺失/过期/越界、读取失败和单侧设备未配置均不能通过；会话重启、接触中断、
设备故障或采样间隔过长会重置稳定窗口，但不延长总期限。触觉失效不伪造位置反馈失效。

顶层 `hand.state.simulated=true` 且两侧位置来源为 `simulated` 或 `mujoco_joint_position` 时，
Core 在核验当前 ACK 和双侧新鲜健康反馈后标记 `simulated`，跳过物理触觉要求。真实机械臂配合
`--fake-hand` 也走此路径；缺标记按真实手处理，模拟/真实模式不能在同一验证中切换。
旧 CAN 或其他不支持触觉的真实后端不能通过此关卡。

`flight.state.hand_control.grasp_verification` 报告 `phase`（idle/waiting/verified/simulated/failed）、
动作 ID、开始时间、已覆盖的双侧稳定时长、期限及左右手掌心指标、有效手指数、采样时间和失败原因。
`flight.state.hands.<side>.grasp_verified=true` 仅表示本轮真实抓握已验证，模拟跳过仍为 false；
它不是 FOLLOWING/CONTROL 阶段的持续防滑监测。新动作或正常撤销清除成功结果。

当两手 ACK、设备健康和触觉数据均有效、新鲜，但掌心／手指接触不足或未达到稳定窗口而导致验证超时时，Core 自动从 GRASPING 进入 RELEASING：张开双手 → 撤离方向盘 → 回 home 并验证到位 → STANDBY。整个正常回程不进入 ERROR，不需要 RESET_ERROR，不自动再次抓握；回到 STANDBY 后可重新发送 GRASP_WHEEL。
回程期间 `current_error` 为空，`last_error` 保留本次未抓握成功的具体原因，`returning_after_grasp_rejection=true`，Web 显示对应提示。接触恢复不会取消回程，普通操作在回程中返回 BUSY。
若失败原因是通信中断、ACK 异常、设备故障、触觉缺失／损坏／过期，则仍走 ERROR 保护。自动回程中张手、撤离、回 home 失败或超时、反馈失效也进入 ERROR；急停优先。
本机制仅约束抓握任务准入，不改变正常松手、待机或抓握之后的运行判据。

离线验证（模拟设备和 SocketCAN 写入，不驱动硬件）：

```bash
cmake --build build --target aviator_core aviator_core_servo aviator_core_hand_test aviator_core_hand_link_driver aviator_hand_test -j2
ctest --test-dir build -R '^(core_hand|aviator_hand_controller|robot_state_machine|motion_protocol)$' --output-on-failure
# Python 需安装 pyzmq；亦可使用已有 apriltag_realsense 环境
python tests/core_hand_process_test.py "$PWD/build/tests/aviator_core_hand_link_driver" "$PWD/build/bin/aviator_bus"
```

手部线程回归还覆盖：人为占用机械臂 IO 锁 400 ms 时，手部发送和反馈保持连续；停止 Core 心跳后仍停止
续发旧目标并报告实际超时时间；目标替换、撤销授权和线程退出能结束相应的等待；机械臂 IO 异常会停止
手目标续发，构造失败能清理已启动的线程。测试使用随机本机端口
和模拟设备，不打开 CAN，也不连接实际机械臂。

## 轮盘初始位形与摇杆中位

`config/robot.yaml` 配置：

```yaml
wheel_initial:
  angle: 0.0           # rad，范围 [-0.87266, 0.87266]
  displacement: -0.080 # m，范围 [-0.150, 0]
```

该值表示启动时轮盘实际所在位形。Manipulator 初始化软件参考并通过 `arm.state.wheel_reference` 传给 Core；Rokae 不会因为这项配置自动移动轮盘。MuJoCo 同时设置实体轮盘关节初值。省略整个配置块时保持旧版 `(0, 0)` 初值；给出配置块时必须包含两个有限数值。

默认情况下，使能保持、回 home 和连续抓取接近沿用这一参考。抓取完成后 Servo 从该位形衔接；松开/重新抓取使用运行中的最新参考，不在每次使能时重置初值。`grasp.json` 的几何零位及抓取点不变，位移沿轮盘自身推拉轴定义。

FOLLOWING → CONTROL 不修改 flight_gateway 轴值，也不把当前位置设为零点。摇杆 `(0,0)`
固定对应 `angle=0 rad, displacement=-0.080 m`。刚度切换先将目标和恢复首帧同步到新鲜
实测关节角；最终保持目标返回 Core 并确认后，才接收本次 CONTROL 的新输入。
真机不再要求从柔性抓握姿态反解一致的轮盘位形；没有独立测量时，wheel_reference
仅保留上次软件参考，不能视为实测轮盘位置。仿真仍使用轮盘关节测量，启动时从
`grasp.json` 加载抓握约束的 handle 位姿。

Servo 从保持的实际关节角起步。当起点偏离软件参考的理想轮盘姿态时，直接求当前
CONTROL 绝对目标的邻近 IK 解，以 14 轴时间同步、限 jerk 的关节轨迹接管，不先移动到
旧轮盘参考，也不永久叠加起点偏移。接管期间更新目标继承当前 q/dq/ddq；取消或输入
超时则制动，不再求解或执行新目标。到达绝对目标后恢复二维轮盘轨迹跟踪。
接管不再使用独立的 `servo_takeover` 低速约束，直接共用 `wheel_angular_speed`、
`wheel_angular_acceleration`、`wheel_angular_jerk`，在接管阶段解释为关节 rad/s、rad/s²、
rad/s³；速度还取 `joint_speed` 和各关节 URDF 上限的最小值，并应用输入速度比例。
当前参数为速度最多 2.9 rad/s、加速度 6 rad/s²、jerk 12 rad/s³。线运动参数仍以米为单位，
用于接管后的轮盘位移跟踪，不直接作为关节约束。两阶段路径不同，不承诺相同到达时间。
不再设置起点几何残差和单关节总修正量门槛；输出仍检查关节限位和有限数值，
IK 失败或目标超限仍停止。当前 `collision_check_enabled: false`，不执行碰撞判断。
接管中间点采用关节空间轨迹，不强制满足理想刚性轮盘几何；wheel_reference 在接管完成
时才更新为到达的目标坐标，期间不是实测量，也不表示已到达目标。

可在同一个 `robot.yaml` 中选择相机作为每次抓握的位形来源，适用于 Direct 和 Managed 入口：

```yaml
grasp_wheel:
  source: camera        # wheel_initial（默认）或 camera
  camera_id: cockpit
  max_age_ms: 200        # 帧采集时间距读取时间的最大值，20..1000 ms
  wait_timeout_ms: 2000  # 等待有效新帧上限，max_age_ms..10000 ms
```

`wheel_initial` 模式保持上述行为；省略 `grasp_wheel` 也使用该模式。`camera` 模式只在抓取指令执行后、回 home 完成且开始规划接近前订阅 `camera.detection`。Core 根据设备服务 `describe.device_backend` 自动选择发布者：`simulation` 后端要求 `publisher_id=simulation`，其余后端（含未报告该字段的旧设备服务）要求 `publisher_id=camera`。因此 `--simulation`（包括 `--simulation --rs422`）无需真实相机，也无需修改 `grasp_wheel.source: camera`；需同时部署更新后的 Core 和 simulation。仍要求指定的 `camera_id`、本机时钟，以及采集时间不早于本次读取请求。初始化、使能和 Managed 的进入 STANDBY 不采集相机位形；每次重抓都重新等待新帧。仿真相机禁用或观测无效时仍终止抓握，不回退到初始位形。

使用 `steering_wheel` 派生字段换算：`angle=-theta_rad`（rad），`displacement=-translation_along_axis_m-0.080`（m），不叠加 `wheel_initial`。该约定要求相机标定零位对应控制模型的零转角、行程中位，标定轴方向与控制端正方向相反。无需转换原始标签 `pose` 或 `translation_vector_m`。两层 `valid` 均须为 true；`axis_match` 仅保留为相机诊断，不作为抓握门槛，false、null 或缺失均不阻止读取。过期、乱序、非有限值、越界或缺失必需字段不能用于抓握；等待超时则终止抓握并报告原因，不回退、不限幅。

读取成功后固定本次位形，用于双臂 IK、接近碰撞检查和闭手距离。每个接近轨迹帧携带同一位形，设备执行时同步 `arm.state.wheel_reference`；Core 同步后续 MoveWheel/Servo 的起点。同步不驱动轮盘归位，不覆盖关节保持目标，也不修改标定文件。接近过程中不继续追踪相机；后续操纵目标仍遵循各入口的原有规则。`wheel_initial` 继续用于设备启动软件参考和仿真实体初始位形，相机模式不会改变仿真实体初值。

切换来源或调整采集参数后重启 Core。相机模式的成功日志为 `Grasp camera=... angle=... rad displacement=... m`；相机无有效反馈时允许等待上述时限，期间继续检查停止请求、授权和设备状态。

控制目标统一采用 ICD 1120 的 `roll_deg`（±50°）、`pitch_mm`（−80～+70 mm）。`angle=roll_deg×π/180`，`displacement=−(pitch_mm+80)/1000` m，速度系数 1；中位为 −0.080 m，控制调度保持 50 Hz。

直接调用 `moveWheel/servoWheel` 的位移参数仍是绝对位置。`main.cpp --demo/--servo-demo` 中写明的目标值保持原样（目标 0 仍会移到零位）；改变的是抓取起始位形。

修改初值后需重启 Manipulator 和 Core；使用手节点/Gateway 时按控制 epoch 授权流程一起重启。启动日志显示 `Manipulator initial wheel`，READY/STANDBY/抓取前可检查 `wheel_reference.displacement=-0.080`。启动前真机轮盘应处于所声明的位形，这不是轮盘位置测量。

### 统一 URDF 的碰撞检查

Core 的运动学与碰撞检查均读取 `robot.yaml` 的 `urdf`（默认 `models/urdf/aviator.urdf`），
不再读取 `collision_urdf`、旧碰撞 URDF 或 SRDF，也不再要求法兰抓握圆柱。
碰撞几何使用完整 URDF 的 `<collision>`，排除固定连接及直接相邻连杆的碰撞对；
旧模型对轮盘轴承、腕部壳体和抓握圆柱的额外排除不再沿用。
当前检查接口只传入双臂与轮盘位置，其余关节（包括手指）按 URDF 零位检查，
尚不能检查实际手指开合过程。`collision_check_enabled` 控制是否启用此检查。


### 双路 RS422 输入

Managed Core 现在可通过 system YAML 的 `flight_source: FLIGHT` 接受串口网关；缺省仍为 JOYSTICK。使用 `scripts/start_aviator.sh --rs422` 会同时选中 `system-rs422.yaml` 和 `flight-rs422.yaml`，`--simulation --rs422` 使用专用仿真配置。六操作仍由原状态机执行；串口服务参数为 source=FLIGHT、operation_code，并校验二者与配置和操作名称一致。连续输入必须新鲜，恢复后不自动退出 ERROR。设备明确提供的 wheel_measurement 带采样时刻透传，上行网关不会把 wheel_reference 当作实测。详见 [Gateway 双机步骤](../flight_gateway/README.md)。

### SDK 手节点的事件式动作

当 `xcore_sdk_hand.enabled=true` 时，Core 为每次张开/闭合请求生成 `action_id`。
目标变化时发送，未确认时有界重试；收到对应 ACK 后静默，保持 `hand.state` 的反馈监测。
同一请求重试沿用 ID，新请求（即使目标相同）更换 ID。同步接近的目标插值仍保留。
ACK 的原命令时间不再要求持续刷新，但每帧反馈仍必须新鲜。
显式撤销发送 `valid=false`，手节点自主保持不再依赖 100 ms 动作续发。
完整行为及诊断字段见 [SDK 手节点](../xCoreSDK_hand/README.md)。


### 全状态 RS422 通信故障回程

启用 Managed Gateway 且 `flight_source: FLIGHT` 时，所有状态均监测有效 RS422 输入。Core 从首次监测起提供 5 秒首帧等待期；收到有效输入后结束等待期，后续连续输入失效使用现有 100 ms 恢复窗口，CONTROL 的控制输入租约到期仍可提前触发。计时不因业务状态切换而重置，不使用光电的 500 ms 参数。

故障触发后关闭控制入口并锁存通信故障：中止当前任务并等待停稳 → 必要时恢复默认刚度 → 确认松手 → 必要时撤离方向盘 → 回 home 并验证到位 → `ERROR`。READY、STANDBY、HOMING、GRASPING、FOLLOWING、CONTROL 均转入 `RELEASING`；正在 HOMING 时先停止原轨迹，再松手重新回位。已在 home 时确认位置及停稳，不重复规划回位轨迹。

INIT／INITIALIZING 中先完成回程必需的初始化、使能及张手确认，再执行故障回程，不进入正常待机。初始化保留原有超时。已经 RELEASING 的任务仅改为故障回程，保留原任务、代次和截止时间，完成后转 ERROR；接触不足回程与显式错误恢复也遵守此规则。

故障回程及其初始化准备期间 `system.returning_on_fault=true`，`task_phase` 显示执行器阶段。重复失联不重新派发任务，六个普通操作返回 BUSY；通信恢复也不会取消回程或自动恢复 CONTROL。到达 home 后保留原始故障，只有通信恢复、设备条件满足且显式 `RESET_ERROR` 后才能恢复；持续失联时复位被拒绝。

启动回程必须有可用设备反馈和释放授权。回程中设备故障、反馈失效、释放授权丢失、动作失败或超时会停止运动进入 ERROR，保留通信故障及后续失败原因；急停优先进入 EMERGENCY_STOP。已有 ERROR／EMERGENCY_STOP 时新增通信故障只记录诊断，不自动清错、使能或启动运动。完成或失败后的通信故障保持锁存，直到成功受理显式复位。手柄输入超时行为不变。单路 RS422 异常而网关仍提供有效输入时，不触发该回程。

离线验证：`robot_state_machine` / `core_sml_cli` 覆盖各状态、启动无输入、超时、复位、失败及急停；`managed_flight_process` 和 `managed_rs422_loss_*` 使用隔离模拟器验证 CONTROL 运动中及其他业务状态失联后的松手回位、故障锁存与通信恢复不取消回程。

### 光电急停诊断编码

`PhotoelectricEmergency` 保存首次锁存的结构化原因（`system.photoelectric.cause`）和错误文本。有效、新鲜 X1=0 使用现有业务码6302，经状态机当前／历史故障码传到上行报文，故障状态40。无效超时、采样过期、非法有效样本及接收异常保持内部通用码28673（线上8212），不误报为物理触发。启动与运行阶段均传递原因；监督快照也携带编码，避免先于显式急停调用观察到光电边沿时丢失诊断。急停后普通任务错误写日志但不覆盖原始锁存诊断。500 ms连续无效判据、立即响应有效0及下使能逻辑保持不变。

### 启动自动回 Home

`system.yaml` 和 `system-rs422.yaml` 的 `startup.auto_home` 默认 true，旧配置省略时也为 true。
生产入口初始化并使能保持当前位置后，重新请求双手张开；确认完成才结束 INITIALIZING，自动进入 HOMING，实际回位停稳后进入 STANDBY。
关闭该开关保留 READY/手动 ENTER_STANDBY 模式；Direct 工具不读取此开关来自动发起运动。

张开确认要求两只手六个驱动通道达到 `core_hand.open`，使用独立的 `core_hand.startup_open_tolerance`（默认0.5，允许0～1.0，包含两端）。
该误差按0～1的归一化位置计算：0要求与目标完全一致；1.0允许整个位置范围，位置检查不再能区分是否张开，但有效反馈、当前动作确认等检查仍生效。
既有 `open_tolerance: 1.0` 不参与这个独立检查。反馈须有效、新鲜、无设备错误，单侧采样时间晚于本次请求，并有匹配当前Core session、control_epoch、action_id和序号的确认；分批松手写入也须结束。
等待以本次请求起算，沿用 `completion_timeout_ms`，无效反馈或恢复通知不能延长。Home发起前再次核对同一张开目标及新鲜位置；过期、被替换、撤销或急停均拒绝运动。

自动请求每次Core启动一次，重复ENTER_STANDBY不会重新启动；通信恢复也不重新触发。张开/初始化失败报8202或更具体设备码，Home失败报8203或更具体规划/设备码。
部署迁移脚本补齐两项默认设置，保留明确关闭自动Home、自定义启动误差、现场张开目标和旧普通误差。
