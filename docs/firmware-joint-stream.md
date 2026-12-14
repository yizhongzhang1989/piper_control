# 厂家关节位置流实验入口

## 最新现场状态：首次保持切换未通过

以下实现说明和离线验证之后，已完成实际驱动与 API 接续，并执行第一次模式保持
试验。仅以当前实测关节位置进入厂家位置模式，未请求新位移。初始八帧发送回显与
模式确认通过，但第四轴瞬态偏移 0.005812 rad、报告电机速度峰值 0.485 rad/s，
超过试验门槛，原生领先量检查锁定目标。**入口可用不代表无扰动切换已验收**；
不得把这一结果解释为适合标定或生产运动，也没有通过放宽限制继续试验。

随后单独准备并完成返回 MIT，保持恢复且租约释放；电机/输出映射重新采样、旧积分
清零、工具与参考坐标不变。返回成功只表示控制事务完成，输出位置字段不变仍伴随
短时电机速度，不能当作机械无位移的证明。独立腕部相机估计整个试验前后相机中心
相对棋盘格改变约 1.209 mm，尚无精度改善结论。

厂家 SDK 的 `piper_ctrl_reset.py` 建议切换前复位，而 `ResetPiper` 对同一
`MotionCtrl_1(0x02, 0, 0)` 明确说明会失电。该动作未加入当前悬空负载的切换流程，
也未实际发送。下一步须研究控制输出连续性和反馈特性，不能假定复位无运动。

现场记录还复现了锁定原因被后续排队指令覆盖的问题。源码已修正：锁定后的指令
保持拒绝，不改写最初的越限/超时原因或目标。新增故障回归及 ROS 链路检查通过，
隔离原生测试共 46 项通过，使用 DDS 188 和私有虚拟 CAN。此修正尚未部署。

## 实现与此前验证

底层驱动新增显式 `joint_stream` / `joint_stream_hold` 模式，用于后续与 MIT 跟踪控制
比较。已接入统一 API 的控制权租约与显式交接，真机验收结果见上文。默认启动和已有
`joint` / `mit` 行为不变；不要将普通 MIT API 与原生关节流同时运行。

原来的 `set_mode("joint")` 先发送模式，再等待另一条关节指令。新增入口预装当前
实测的三个关节对，再发送模式与同一目标。这是待硬件核验的传输顺序，不代表取得了
固件目标读回。模式反馈不能证明目标缓存正确或机器人没有发生位移。

实验约束：

- 只从已确认的 MIT 或本实验模式进入，不使能电机。要求反馈在 0.2 秒内、各轴速度
  不超过 0.01 rad/s、位置在范围内。任何轴落入 ±0.006 rad 区域都会拒绝进入，
  避免用固件零值反馈区的读数生成保持目标。
- MIT 起点必须是启用超时保持的关节位置目标，各轴刚度大于零，目标速度与附加力矩
  为零；仅有实测速度为零不足以证明上一条命令已经停止。
- 使用输出关节坐标；目标距实测位置每轴最多 0.005 rad，固件速度百分比为 1–5。
  每条命令及看门狗继续检查有限的实测位置、速度和零值反馈区，也拒绝进入该区的目标。
  这是初次小幅对照的范围，不是生产运动能力。
- 首条命令须在一秒内到达；其后 0.2 秒无命令即锁定。命令回调也检查期限，不因
  看门狗尚未运行而接受过期指令。超时保留最后一个有界目标，不用延迟反馈改写它。
- 显式保持、无效指令、反馈失效或模式丢失都会锁定；恢复须显式重新进入。外部接管
  后不强行抢回模式。进入位置模式失败、固件仍确认在原 MIT 模式时，只重发原 MIT
  输出；位置模式一旦确认过，后续外部模式切换不触发这种回退。
- 返回 MIT 前必须先保持，并另行准备新的零速度、零附加力矩 MIT 目标。修订号区分
  新旧命令，不依赖时间戳不同。电机/输出侧转换由上层交接处理，不能直接把输出角
  当成 MIT 电机目标。返回时重新检查新鲜、静止反馈和控制模式；只有首次进入从未
  成功确认过的情况，才允许从仍保持原 MIT 的失败状态恢复。不能覆盖后来接管的模式。

实验模式使用严格 CAN 发送：发送队列满、无进展或只接受一部分数据都报告失败，
不沿用旧接口在队列满时直接返回的行为。预装三个关节对的发送失败会阻止后续模式
消息入队。内核接受数据不等于固件缓存已经更新；现阶段没有将此入口部署到现场。

发送交接还等待驱动级回显：接口须具有 `IFF_ECHO`，并成功开启 SocketCAN loopback
和 `CAN_RAW_RECV_OWN_MSGS`。先清空已登记的待确认帧，再依次发送并确认三个目标对、
每一条模式消息、最后重复的目标对。整段确认共用 100 ms 期限，不按阶段重新计时。
登记只包含 socket 实际接受的帧；相同 payload 的重复帧各需一次确认。缺失回显不会
被推断为成功，未知回显或记录溢出会锁定确认状态，不自动重置。

接收端用 `MSG_CONFIRM` 识别本 socket 的发送回显，并跳过传感器解析及接收计数。
其它本机发送者的 `MSG_DONTROUTE` 消息不能完成本次确认。依据为 Linux 的
[SocketCAN 消息标志说明](https://docs.kernel.org/networking/can.html#returned-message-flags)
和 [Linux 6.8 gs_usb 源码](https://github.com/torvalds/linux/blob/v6.8/drivers/net/can/usb/gs_usb.c)：
后者在设备返回 echo ID 后回送原发送 skb。本机接口报告 `gs_usb` 和 `ECHO`；源码
检查及虚拟网络验证不替代现场设备验证，也不能证明机器人固件采用了目标缓存。

`control_state` 增加 `joint_stream_target`、`joint_stream_ready`、
`joint_stream_latched` 和 `joint_stream_max_lead_rad`。目标是驱动端请求记录，
不是固件目标回读；模式确认和锁定状态要一起判断。传输异常时保持原因说明交接未确认。
另有 `can_tx_confirmation` 的 `supported`、`failed`、`pending`、`confirmed` 字段；
它们只描述接口能力和消息确认，不描述机械位置或标定精度。
普通 `HardwareBackend` 启动遇到仍使能的 `joint_stream` 会拒绝接管，不发布 MIT
目标或自动切换模式。

## 统一 API 的显式事务

仅在 `info.capabilities` 包含 `experimental_firmware_joints` 时使用以下入口。
调用方先申请已有的独占控制权租约，所有请求携带 `X-Control-Token`；客户端方法为
`RobotClient.firmware_mode(mode)` 与 `RobotClient.firmware_joints(positions, speed_percent=1)`。
它们不隐式申请控制权、使能电机或选择模式。

| POST 路径 | 请求 | 语义 |
| --- | --- | --- |
| `/api/experimental/firmware-mode` | `{"mode":"joint_stream"}` | 从静止 MIT 保持进入有界厂家位置实验 |
| `/api/experimental/firmware-joints` | `{"positions":[...],"speed_percent":1}` | 六轴输出关节目标；接受不表示实际到位 |
| `/api/experimental/firmware-mode` | `{"mode":"hold"}` | 原生锁定最后接受的目标，不自动返回 MIT |
| `/api/experimental/firmware-mode` | `{"mode":"mit"}` | 从显式保持重新建立电机/输出映射并返回 MIT |

进入和返回须有至少 1.5 秒剩余租期；旧运动、拖动及独占操作必须先结束。API 使用同一个
命令锁停止普通 MIT 生产，冻结积分与映射，保留原执行器目标并等待新的
`mit_target_revision`、目标位置、零速度及零附加力矩都得到驱动确认。随后才请求模式。
入口还检查 MIT、关节目标及驱动状态各只有一个已发现的发布者；DDS 发现不构成对其它
旁路 CAN 写入者的仲裁，现场仍必须遵循单写入者约定。

每次请求的单轴增量不超过 0.003 rad，距本次实验起点不超过 0.03 rad，同时满足原生
0.005 rad 实测领先量、限位及零值区门控。API 在租约有效期间重复同一有界目标；
租约到期或显式停止锁定原生目标。外部无令牌停止会撤销旧租约，不能由旧客户端续跑。
驱动 0.2 秒看门狗用于 API 失联。实验期间普通规划、遥操、夹爪、使能及配置入口拒绝执行。

`extra.firmware_joint_session` 报告 `phase`、错误、未决模式请求、目标和限制。
同步请求超时后保留未决 future；不在结果未知时发送第二个模式请求。显式恢复须重新检查
反馈。若之前的 MIT 返回已晚到成功，只允许接续本事务准备并确认的静止目标，不再发送
同模式 MIT 服务（该服务原有语义会释放目标）。返回时重新采样电机/输出偏置，清除旧
位置积分历史，保持已经确认的执行器目标，不改变工具或参考坐标。

停止时读取服务完成后的原生锁定目标；服务到达前已接受的目标可能晚于 API 的旧快照。
故障或锁定状态不自动发布旧 MIT 指令。当前 API 关闭要求先显式返回 MIT，否则拒绝正常
关闭；异常退出后原生看门狗锁定，但普通 API 启动仍拒绝接管该模式。尚未提供跨 API
重启的实验恢复事务，不能据此开展无人值守生产。

隔离测试覆盖协议顺序、目标保留、过期锁定、故障及 ROS 服务/消息链路。测试注入
`MockArm`，不打开 CAN；节点的通用启动日志不构成硬件成功证据。Python 初始化回归
检查未确认交接时没有发布命令、配置或启动保持进程。严格发送测试使用本机 UNIX
数据报 socket，实际制造满队列和部分接受，检查预装失败时没有发送模式数据；这也
不是实机 CAN 顺序测试。

内核回显标志可在独立用户/网络命名空间验证。测试前仅创建虚拟接口，不访问真实 CAN：

```bash
source scripts/env.sh
PIPER_TEST_PARENT_NETNS=$(readlink /proc/self/ns/net) unshare -Urn sh -c 'ip link set lo up && ip link add testcan0 type vcan && ip link set testcan0 up && PIPER_TEST_VCAN=1 ROS_DOMAIN_ID=188 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ctest --test-dir BUILD_DIR/piper_x_driver --output-on-failure'
```

测试检查命名空间和接口隔离；未显式开启时，该项标为跳过。默认 `vcan` 没有
`IFF_ECHO`，因此即使能产生 `MSG_CONFIRM`，也不能通过实验入口的驱动级回显门控。

真机对照前仍须完成现场旧生产者停止确认、独立相机观测以及驱动更新交接，并核验固件
是否采用预装目标。该次试验使用的旧驱动退出会进入拖动；当前常规 MIT 退出已改为
电机位置保持，但仍不能把停止旧驱动再启动新驱动当成无运动更新。本次隔离构建没有覆盖现场安装，也没有
重启正在保持机器人的驱动。

更新还须处理启动侧：默认 `DriverNode` 构造会调用 `start_mit()`，主动使能并从输出
反馈生成新的初始 MIT 目标；它不会继承旧进程的执行器目标或电机/输出映射。因此，
即使绕开退出动作，直接启动另一驱动也不构成保持交接。需要独立的无写入准备、
单写入者移交及原目标接续协议后再部署，不能通过同时运行两个驱动规避这个问题。

现已增加独立的 `startup_mode=observe`，在真实总线完成零写入接收检查；它不能切换
为控制模式，也没有替换原驱动。实现、隔离要求和验证边界见
[原生驱动保持接续](native-driver-handoff.md)。

本轮验证：隔离安装构建通过，22 项原生测试全部运行并通过，包含隔离 DDS 188 消息
链路、本机数据报传输故障和独立网络命名空间中的虚拟 CAN 回显；Python 回归加载该
隔离安装的 `_core`，194 项通过，保留已有的
Starlette 弃用提示。在仓库外确认了隔离 `_core` 的导入路径；完整 Python 测试仍在
仓库内运行，因为其中的分析脚本测试依赖仓库根目录。没有真实 CAN 交接、位置模式
运动、驱动替换或精度对照结果。

另做了真实 `can1` 的只读核对：新库的接口查询确认该接口具有驱动回显能力，普通
loopback 接口不具有；3 秒被动采样中六组 MIT 命令各 600 帧均标记本机来源，三组位置
反馈各约 600 帧均不是本机来源。监听 socket 的 `MSG_CONFIRM` 计数为零，符合它未
发送任何帧的事实。这只验证现有系统的来源标记，不是新驱动的现场交接测试。

另有 2 项 Python ROS 边界测试，显式使用 DDS 187、本机通信和随机 namespace：
真实 `HardwareBackend` 对接假驱动，检查新目标版本、输出/电机坐标、服务 future、
显式保持/返回、多发布者和过期状态拒绝。该测试不打开 CAN，不替代 C++ DriverNode
或硬件行为测试；普通 pytest 跳过，显式开启缺少 ROS 时失败：

```bash
source scripts/env.sh
PIPER_TEST_ROS=1 ROS_DOMAIN_ID=187 ROS_LOCALHOST_ONLY=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 \
  .venv/bin/python -m pytest tests/test_firmware_joint_ros.py -q
```

该 Python DDS 夹具在建立连接、启动假驱动和控制线程之前，主动回收前序测试的
循环对象。完整测试进程曾出现约 219 ms 的第二代垃圾回收暂停，随后原 50 ms
反馈时效保护正确拒绝继续；把单项成功扩展为混合负载下的实时性保证是不成立的。
测试运行期间仍启用自动垃圾回收，确认期限和反馈时效不放宽，也不自动重试失败
的控制事务。这项测试环境清理不修改现场控制器或提供硬实时保证。

Python 控制器与公共客户端 wheel 均已构建，在仓库外的新 venv 安装及导入新模块通过；
导入检查未创建机器人或连接，也未覆盖现场安装。

## Explicit CPV velocity-integral maintenance

The native Python extension exposes `tune_cpv_ki_held(channel, joint, expected_ki,
requested_ki, model_urdf, tool_offset)`. It is an explicit standalone maintenance
transaction: first stop and release the application, close its native CAN owner,
and record fresh bounded holding evidence. The kernel writer reservation must
exclude any other native controller. Loading the extension performs no action.
The constructor checks firmware/reporting; this operation sends no enable,
position, mode selector or explicit persistence command. Firmware persistence
across reboot is not established by this API.

Only verified S-V1.9-1 CPV holding is accepted. A fixed 120 ms observation uses
fresh motor/fine feedback, existing owner/mode, per-axis speeds and the declared
URDF/tool's combined 0.75 mm holding budget. Ki values use exact 0.01 units in
20–80; each decrease is at most 25%, and its reciprocal restoration is allowed.
These are finite experimental bounds, not manufacturer-certified tuning limits.
A fresh read must equal `expected_ki` before a single write. Own-socket TX echo,
a fresh 0xAC acknowledgement, a separate `aki` readback and post-write holding
are recorded separately. Missing ACK/readback never resends the write. Foreign
actuator commands, receive overflow, stale feedback, ownership changes, clock
steps and the 2 mm / 100 mm/s transaction envelope terminate the transaction.

The returned record preserves whether a write was attempted and whether its
actual value was confirmed. A failed or interrupted transaction requires reading
its actual state before any new action. Restoration is a separate explicit
transaction with the new measured value as its expected value. Restarting a
controller neither writes Ki nor proves that the default gains were restored.
No new position target is sent; the firmware remains responsible for CPV holding.
This does not certify physical stillness or trajectory accuracy.

Before the fixed 120 ms observation, a cold transport may passively wait up to
500 ms for the staggered driver status frames to satisfy the unchanged 200 ms
age bound. Critical motor/fine-position/status freshness, mode, ownership and
motion envelopes remain checked throughout. This initial wait selects fresh
feedback, not a quiet velocity window. Results include its duration, transaction
phase, initial/last component ages and motor kernel timestamps.
