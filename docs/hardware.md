# 真机驱动与生命周期

真机适配层通过 ROS 2 接入现有 `piper_x_driver`，没有重写 SocketCAN、MIT
控制律、重力和摩擦补偿。内环为 200 Hz，补偿及标定参数读取所选配置文件。
默认配置身份为 `piper`、namespace 为 `/piper`、CAN 为 `can1`，末端为
`gripper_with_wrench`；下文 `arm_2` 为历史实测和标定来源。
第一次接入电脑或更换转换器，先按 [USB-CAN 首次配置](usb-can-setup.md)
完成系统驱动、固定命名与 1 Mbps 接口配置，再启动机器人。

`HardwareBackend(config=FILE, launch_driver=False)` 默认只连接已经运行的驱动。
统一 `control.launch.py backend:=hardware` 默认启动或复用所选配置对应的原生驱动，
重新启动控制器会核对反馈并连接该驱动，不自动恢复故障或运动；
`start_driver:=false` 仅附着已有驱动。它不会读取摄像头或启动其它机械臂。
使用标准 ROS action 需安装 `ros-humble-control-msgs`；
本机可用 `bash scripts/install_ros_extras.sh` 安装到用户目录，再 source env.sh。

上游驱动启动后自动使能，并用**实测关节位置**初始化 MIT 支撑；没有自动归零。
适配层连接已有 MIT 保持时继承驱动的原目标；不会以实测位置覆盖正在保持的目标。
被动检查可使用 `tools/probe_can.py`；原生只读入口为
`ros2 launch piper_control driver.launch.py startup_mode:=observe`，按需要传入 `config`。
只读模式不会发送 CAN 控制帧，也不会为取得反馈而切换设备模式。

显式硬件启动支持上次驱动退出后留下的静默 Leader 状态：先短暂观察已有反馈，
核对 `S-V1.9-0` / `S-V1.9-1` 固件，再发送一次 Follower 链路配置，等待完整新鲜
状态和关节反馈后进入正常初始化。不会以固件版本响应代替关节反馈。已检测到物理
示教时拒绝配置；恢复反馈后若发现按钮仍在示教，同样拒绝使能和运动，不结束示教。
固件不匹配、无响应或反馈不完整仍启动失败。observe / prepare / controlled 入口
不执行此自动链路配置，继续保持各自的被动与显式接管契约。

## 位置控制参数

默认加载仓库中的 [position_control.yaml](../config/profiles/position_control.yaml)，
为本机 `arm_2` 的位置与轨迹跟踪采用以下运行时设置：

| 参数 | 当前设置 |
| --- | --- |
| 基础 `kp` | `[51, 64, 60, 32, 3, 3]` |
| 基础 `kd` | `[10.375, 12.12, 6.32, 0.53, 0.3, 0.08]` |
| 摩擦前馈 `friction_scale` | `0` |
| 重力补偿 `gravity_scale` | 原配置 `1` |
| 自适应刚度 `s_a` | 原配置 `2`，仍由原驱动计算实际增益 |

J4 的基础参数由旧 profile 的 `kp=64, kd=2.12` 改为 `32/0.53`，其余关节不变。
旧 J4 参数通过过轨迹终点检查，却在静止保持时出现持续振荡；本次经单变量试验
调整，并增加原始 CAN 速度、电流和运动后保持检查。原自适应刚度仍启用，在本次
姿态下 J4 实际增益约为 `kp=96, kd=0.918`，不能把基础值当成最终下发增益。
单变量试验、音频比较及其限制见 [历史记录](validation.md#历史证据)。

J1–J3 的位置增益继续用于减小稳态偏差；低速位置控制保持关闭摩擦前馈，以改善
黏滑。原重力、摩擦模型及标定仍然保留。默认 profile 写入本仓库 YAML，服务每次
启动自动加载；覆盖通过既有驱动的运行时接口应用，不写入原臂配置或标定文件，
也不改变重力补偿和自适应刚度。

`--control-profile source` 使用所选臂的原始 kp/kd，并恢复其配置中的摩擦比例；
当前 `arm_2` 的原摩擦比例是 `0.88`。也可传自定义 YAML，其中可含 `kp`、`kd`、
`friction_scale`。同一 profile 可用于仿真；`friction_scale=0` 只关闭控制侧摩擦
前馈，仿真中的拟合物理摩擦负载仍保留。`extra.command_gains`、
`extra.friction_scale` 及 `extra.driver` 的 `applied_kp`、`applied_kd`、
`gravity_scale_applied`、`friction_scale_applied` 可核对实际运行设置。

跟踪后端还支持 `tracking.feedback_zero_band`（rad，默认关闭）。本机观察到
约 ±0.3° 的原始关节反馈置零区间；适配层可在该区间保留电机反馈连续性，
同时冻结无效的坐标学习并暴露原始值与估算标记，见 [诊断及限制](tcp-zero-feedback.md)。

当前启动示例默认关闭软件关节速度上限，Dashboard 的关节运动默认时间为 `0`，
直接提交位置目标；正时长仍生成插值。可选 `--max-velocity` 或参数页的逐轴上限
约束目标轨迹，不能保证实际速度绝不超过设定值；启用的上限不超过各轴 URDF 值。
详见 [直接关节目标](direct-joint-target.md)。历史真机验收使用 `0.05 rad/s`，
不能作为直接目标模式的最大速度验收：
以 `0.05 rad/s` 上限完成的 10 项真机运动复验通过，最大终点
误差 `0.00955 rad`，记录的运动采样速度峰值 `0.113 rad/s`；各轮实测结果与
对应参数见 [历史记录](validation.md#历史证据)。旧参数的终点通过记录不能代替静止复验。

## 被动静止验收

先由正常控制器保持目标，再执行以下诊断；脚本只接收 CAN，不发送帧，不使能、
切换模式或改变目标，也不会启动机器人驱动。

```bash
source scripts/env.sh
python tools/diagnose_hold.py --can can1 --seconds 15 \
  --output .runtime/hold.json --max-speed-rms 0.01 --max-current-ac-rms 0.02
# 可选：在同一命令追加 --audio .runtime/hold.wav
```

每关节报告原始高速反馈的速度 RMS、电流交流 RMS/峰峰值、电机位置峰峰值，
以及 MIT 命令 payload 的种类和计数。高速反馈实际为 100 Hz，MIT 为 200 Hz；
少于预期 90% 的采样或时间覆盖、超过 100 ms 的间隙都会失败，缺记录不会记作零。
任一关节超过给定阈值也返回非零退出码。`0.01 rad/s` 与 `0.02 A` 是本台机器在
本次姿态的实测验收门槛，不是其他姿态、负载或机器的通用稳定性和安全保证。

可选音频使用 `arecord -D pulse` 采集 48 kHz 单声道 WAV，报告 80–84 Hz 功率
dBFS；麦克风增益和音频/CAN 时间关系未经标定，不能解释成 dB SPL 或精确同步。
格式错误或录制不足仍判失败。仿真复用动力学参数，但未复现此固件高频振荡，
不能替代真机静止验收。

## 停止与 API 生命周期

新轨迹和实时流从最后下发的位置目标接续，避免静态跟踪误差造成目标跳变。
定时轨迹、全轴限速流和 `twist` 在停止或超时时保持最后有效位置目标；直接目标和
含不限速轴的关节／位姿流则捕获实测当前位置保持，结束对旧目标的追踪。
目标速度归零；实测反馈仍用于状态与成功判定。

统一 launch 创建的原生驱动由控制器负责回收。API 正常退出时先结束直接目标、
取消任务并停止控制循环，再向自有驱动发送 SIGINT，等待它完成原生退出流程并
回收进程。驱动保留 MIT 模式和使能，退出前锁存最后的位置保持目标，并清零目标
速度与附加力矩；重力／摩擦补偿仍按原计算路径生成最后输出。若此前是速度／力矩
控制或软件零刚度拖动，则用新鲜电机位置建立正刚度保持，不采用输出编码器坐标
代替电机坐标。缺少必要反馈或发送失败会报告退出保持未确认，不切换拖动或失能。
CAN socket 关闭本身不再发送模式指令；物理按钮占用时仍由固件优先控制。
启动中断也会关闭已创建的驱动，重复停止信号不会中断清理。

进程退出后，电机内部继续执行最后的位置、增益和补偿输出，上位机的重力／摩擦
更新及反馈监测随进程结束。固件关节轨迹模式不作为退出保持的隐式切换入口。
已失能的机械臂不会在退出时重新使能；读模式退出仍不发送 CAN 指令。

仅附着外部驱动时，驱动仍由原启动者管理。API 正常退出时先结束直接目标，
控制循环继续发送最后期望位置，直到后端 `hold()` 完成保持交接，再关闭 API 的
ROS 适配层。全过程保留 MIT 模式，不发送固件关节位置指令，也不进入拖动模式。
这避免模式切换时固件沿用旧位置目标，并避免重复以实测误差位置作为新目标。

外部驱动的保持交接有两种实现，均继续使用原驱动和当前有效的补偿设置：

* 原始工作空间驱动：启动独立 `piper_control.hold_guardian` 进程，以 200 Hz
  发送同一组期望关节位置、刚度和阻尼，速度及额外力矩为零。它只通过 ROS 发布
  MIT 目标，不打开 CAN，不调用使能、失能或模式服务。确认目标回读后，API 才退出。
* 仓库附带驱动：可选 ROS 参数 `position_hold_on_timeout:=true` 让驱动自己在
  命令超时后保持最后关节位置与增益，将速度及额外力矩归零，继续每周期重算补偿。
  参数默认 false，保持上游原行为。`control_state` 中的同名字段和
  `position_hold_active` 显示配置及当前超时保持状态。适配层启动驱动时传 true。

新 API 连接时，先从新鲜驱动反馈确认原 MIT 目标，再核对 guardian 会话并发送
相同期望位置，随后通过 stop/done 文件交接让 guardian 退出；控制器用
`backend.initial_target` 继承原目标，避免静态跟踪误差累计。没有 guardian 时，
已启用持久保持的驱动直接提供原 MIT 目标。
初始化会在同一快照中确认新鲜的关节、固件和驱动控制状态，以及六个电机的有效
使能状态，再设置目标并进行配置或交接。持久 MIT 保持已使能但原目标缺失时，
等待有效目标；超时则启动失败，不回退到实测位置。这修复了反馈先后到达时可能
把跟踪误差变成新目标的初始化竞态。
重复调用 enable 在反馈新鲜、已使能且就绪时不重发使能或模式指令，也不改变当前目标。
交接失败时 API 保持进程及控制循环存活并报告错误，不能继续
销毁控制资源。guardian 意外退出时，旧驱动仍按其原 watchdog 回退为重力支撑；
这不等于固定位置保持。整机掉电或两个进程同时丢失不在该软件交接保证范围内。

驱动与 guardian 的日志、会话和 PID 保存在 `$XDG_STATE_HOME/piper_control/`，
默认 `~/.local/state/piper_control/`。`guardian_can1.json` 指向当前会话目录，
其中 spec.json 保存固定目标，ready 表示回读确认，stop 请求退出，done 确认退出。
外部驱动由原启动者正常关闭；自有驱动随控制器退出，不再常驻后台。
显式 disable 会失能，不能替代保持操作。关闭网页不会关闭 API。

本仓库的文件锁防止自身同时建立多个控制适配器；它不能阻止其他软件写同一 CAN。
正常使用示例（复用现有安装）：

```bash
source install/setup.bash
ros2 launch piper_control control.launch.py backend:=hardware
```

构建仓库内的修订驱动仅供下一次有计划启动使用；不要在运行中的机械臂上热替换 CAN
控制进程。

修订驱动还会在丢失新鲜 CAN/MIT 确认时清除 `mit_ready`，同模式服务也重新检查
固件状态。这个修复防止旧就绪标志被误用，不代表它能解除固件示教状态。

## 示教按钮与恢复外部控制

[Piper X 官方用户手册](https://cdn.shopify.com/s/files/1/0551/0630/6141/files/PIPER_X_USER_MANUAL.pdf?v=1791861496)
PDF 第 25–26 页规定：绿灯常亮表示轨迹录制，绿灯闪烁表示轨迹回放，灯灭才表示
示教停止、录制结束。短按一次在录制与结束之间切换；**按钮已松开不代表录制已结束**。
双击会回放已录制轨迹，不能用于退出录制。

恢复上层控制时，按手册顺序操作：

1. 若绿灯常亮，短按一次示教按钮，确认灯熄灭；不要双击。
2. 灯灭后，通过上位机或模式命令先切换到待机（standby）。
3. 再从待机切换到 CAN 控制，并确认 `command_ready=true` 后发送运动。

这一恢复流程不需要自动复位。Dashboard 在固件报告录制且外部控制未就绪时提示
按钮操作；提示不会代替实体操作，也不触发模式切换或复位。只看到电机使能、
新鲜反馈或旧 `mit_ready` 标志，都不能替代上述状态确认。

固件 `reset()`（`0x150 B0=2`）会关闭电机，不能用于无支撑的在线恢复。
[厂商说明](https://github.com/agilexrobotics/piper_sdk/issues/66#issuecomment-3162642963)
明确写明“令机械臂立刻掉电”，随后需至少两次使能。持续发送 MIT 也不能保证跨
复位保持姿态。2026-11-26 调试中已实际发生复位后移动，用户确认稳定且无碰撞；
见[历史记录](validation.md#历史证据)。需要这类恢复时，必须先提供电机
失能也不会下落的物理支撑；通用 API 不自动发送该复位指令。

## 构建与保持进程维护

```bash
PIPER_BUILD_TESTING=ON bash scripts/build_ros.sh --parallel-workers 2
source install/setup.bash
```

独立 guardian 的维护入口接受完整固定目标；这会发布控制命令，应仅用于明确的交接：

```bash
python -m piper_control.hold_guardian --spec /absolute/session/spec.json
```

spec.json 必含 namespace、positions[6]、kp[6]、kd[6]；可含 can_port 以注册恢复
入口。必须等待 ready，不能把进程创建成功当成交接成功。常规用户无需手动启动它。

## 通用 ROS 2 接口

启用 ROS bridge 后，以下端点默认位于 `/piper`，单位遵循 REP-103：

| 端点 | ROS 类型 | 行为 |
| --- | --- | --- |
| `joint_states` | `sensor_msgs/msg/JointState` | 实测六关节，rad / rad/s / Nm |
| `tcp_pose` | `geometry_msgs/msg/PoseStamped` | `base_link` 到配置 TCP，m 和 xyzw 四元数 |
| `state` | `std_msgs/msg/String` | 通用状态 JSON，20 Hz |
| `servo_joints` | `sensor_msgs/msg/JointState` | 全部关节目标；有名称时按名称排序 |
| `servo_pose` | `geometry_msgs/msg/PoseStamped` | 基座系 TCP 目标 |
| `servo_twist` | `geometry_msgs/msg/TwistStamped` | `base_link` 或 `tcp` 系速度 |
| `follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | 位置及可选速度轨迹，反馈、结果、取消 |
| `stop` | `std_srvs/srv/Trigger` | 取消当前命令；直接目标捕获当前位置保持，定时轨迹保持最后下发目标；目标速度归零 |
| `enable` | `std_srvs/srv/SetBool` | 显式使能/失能 |

ROS 实时流采用 best-effort / depth 1，关节和 TCP 状态默认 200 Hz。所有命令
都调用与 HTTP/WebSocket 相同的控制器。轨迹支持即刻开始（header.stamp=0）；
不支持非零计划开始时间、accelerations、effort、多自由度关节以及自定义 action
容差，这些请求明确返回 INVALID_GOAL。可在控制器配置统一的完成容差和等待时间。
Action 成功由实测位置检查决定；cancel 会停止目标推进，保持最后下发的位置目标。
