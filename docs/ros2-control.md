# ros2_control 控制契约

当前默认 `control.launch.py` 使用 ROS 2 Humble 的 `hardware_interface::SystemInterface`、
`controller_manager` 和上游 `ros2_controllers`。迁移发生在 `dev`，通过 PR 合并到 `main`。

## 控制链路

```mermaid
flowchart LR
  UI[Dashboard / 应用适配] --> JTC[joint_trajectory_controller]
  UI --> FWD[forward_position_controller]
  ROS[其他 ROS 客户端] --> JTC
  ROS --> FWD
  JTC --> CM[controller_manager 200 Hz]
  FWD --> CM
  CM --> HW[PiperSystem]
  HW --> CAN[原生 CAN / 补偿 / 物理按钮控制库]
  CAN --> ARM[Piper X]
  HW --> JSB[joint_state_broadcaster]
```

硬件插件导出 joint1..joint6 的 position 命令，以及 position/velocity/effort 状态，
单位 rad、rad/s、Nm。它直接链接 `piper_x_driver_core`，没有中间 ROS MIT 命令进程，
没有第二个 Python 轨迹执行循环。应用适配只负责规划、工具坐标、任务结果及兼容界面。
[精度模式](precision-mit.md) 使用固件输出角作为关节位置反馈，映射后的电机位置仅用于 MIT；速度、力矩仍为电机反馈。
普通配置的硬件 position/velocity/effort 使用 `0x251..0x256` 电机反馈，与 MIT 的命令参考一致；
旧执行器使用的 `0x2A5..0x2A7` 固件关节角单独保留为 `firmware_joint_positions`。
状态明确携带 `position_source`。两路角度不能混用：旧路径采集的工具／相机标定和
轨迹需核对坐标来源后再复用；切换测量来源不代表物理 TCP 精度已被重新验收。
200 Hz 是控制管理器的更新目标，不是电机内部环频率；未配置实时调度时是普通 Linux 线程。

公共 ROS 传输、规划与应用生命周期已抽取到 `robot_application_toolkit`；
Piper 保留自身硬件、模型、参数绑定和网页。Dashboard 的控制会话逻辑与 Nero 共用，
两者通过同一 ROS 契约申请控制权，测试按各自 namespace 运行。

## 标准 ROS 使用

以下示例在选择了正确 DDS 域并 `source install/setup.bash` 后运行。新启动的机械臂
必须先显式使能；保持最后一次实测姿态，不归零。启动、加载插件和激活硬件生命周期
均不会自动使能电机。相同 CAN 的第二个本模块驱动由内核独占锁拒绝。

```bash
ros2 service call /piper/enable std_srvs/srv/SetBool '{data: true}'
ros2 control list_controllers -c /piper/controller_manager
ros2 control list_hardware_interfaces -c /piper/controller_manager
```

即时目标模式：

```bash
ros2 control switch_controllers -c /piper/controller_manager \
  --activate forward_position_controller --strict
```

向 `/piper/forward_position_controller/commands` 发布 `std_msgs/msg/Float64MultiArray`，
`data` 为按 joint1..joint6 排序的六个目标角度。调用方必须根据当前姿态构造目标，
这里不提供会使设备移动到固定位置的示例数组。默认直接传递目标，电机自行闭环。
`max_velocity` 非零时在硬件写边界限制目标变化率；该参数不是物理电机速度硬限幅。

轨迹模式使用相同资源，需切换：

```bash
ros2 control switch_controllers -c /piper/controller_manager \
  --deactivate forward_position_controller --activate joint_trajectory_controller --strict
```

向 `/piper/joint_trajectory_controller/follow_joint_trajectory` 发送标准
`control_msgs/action/FollowJointTrajectory`，或向其 `joint_trajectory` topic 发布
`trajectory_msgs/msg/JointTrajectory`。action 提供进度、取消和到位结果；topic 没有任务结果。
轨迹插值、每请求容差与 action 生命周期由上游控制器负责，不再由本模块重定义一套 action。
控制器使用 position 指令和实测 position/velocity 状态，参数在 `config/ros2_controllers.yaml`。

停止：

```bash
ros2 service call /piper/stop std_srvs/srv/Trigger '{}'
```

停止先关闭硬件命令门，再停用两个运动控制器，不失能。普通配置捕获反馈位置；精度模式冻结已写入的电机目标和支撑。
新一轮标准控制需显式调用 enable，再激活所需控制器；应用适配会在新请求中完成该过程。
控制器名称是本包的接入契约，覆盖 YAML 时不要重命名这两个运动控制器。

## 控制权与中断

`controller_manager` 管理关节资源，两个运动控制器互斥。停止和物理按钮门控在
硬件插件内执行，所有上层来源均受同一门控约束，Dashboard 不拥有特殊硬件权限。
物理按钮接管时，原生 CAN 接收层立即禁止软件写入；插件关闭命令门、停用控制器。
按钮释放不重放旧目标；新 enable 使用当前物理按钮代次和实测姿态恢复。

Dashboard／兼容 `control` 服务继续使用控制租约。租约过期或实时兼容流超过
`stream_timeout` 会停止；持有应用租约时，硬件额外检查带代次的应用心跳，
0.75 秒没有有效心跳即锁存停止。迟到的旧代次心跳不能恢复输出。
标准 action/topic 不包含租约令牌，ROS 的原始标准端点按受信 DDS 内的生产者使用，
不能声称它们会校验应用事务令牌。部署方须协调同一控制器的指令生产者；
资源互斥控制的是控制器，不是多个客户端对同一个 topic 的发布权限。
底层硬件门控中断活动的应用运动／拖动时，应用适配同步终止该活动、撤销旧租约；
停止中的旧 servo 发送者不能自行恢复。已经退出拖动的再次退出请求不重新使能。

标准 forward 控制器保留最后一个目标；停止发布不等于取消该目标。
需要流超时保持的应用可使用兼容 servo 事务，或实现自己的 ROS 看门狗并调用 stop。
标准 action 则按自身任务生命周期运行；客户端断开不会隐式取消任务。

反馈过期、非有限或越限目标会关闭硬件门并停用运动控制器，恢复需新的显式 enable。
仅为保持或向限位内返回，允许保留轻微超出模型限位的实测起点，不允许进一步向外运动。
正常退出保留 MIT 位置保持、零目标速度和电机使能；物理按钮接管中退出不会夺回控制。

## Dashboard 与迁移范围

`dashboard_port`、`config`、默认 `/piper`、单独启动网页的方式保持不变。
默认不限速时，关节时长 0 使用 forward 控制器；显式设置速度上限后，应用规划器
会延长运动时间并使用 JTC。正时长、直线／圆弧规划使用 JTC action。
`servo_joints`、`servo_pose`、`servo_twist` 暂作为应用事务适配，向标准 forward 接口输出。
当前尚未集成 MoveIt Servo；其后续输出可接入标准控制器。旧独立的同名 ROS servo topics
和 `/piper/follow_joint_trajectory` 不由新 launch 创建。

旧固件 joint-stream 的任意模式切换接口、在线摩擦标定、实验性增益降额／保持参考和夹爪操作尚未移植；
新模式不宣告这些能力，调用明确拒绝，不转入旧 CAN 旁路。初始增益与补偿由启动 profile 配置；
关节刚度、阻尼及软件拖动阻尼另提供下面的标准运行时参数。
原实验代码、旧 Python CLI 与底层诊断 launch 保留，方便回归原有标定结果；
它们不是新默认运行流程，也不能与硬件插件并行控制同一个 CAN 设备。

默认 sim 是标明为仿真的确定性二阶伺服模型，用于接口、故障和资源测试；
不模拟接触、重力参数误差、真实 CAN 延迟，也不作为数字孪生或硬件验收。

### 显式固件位置控制实验

启动 profile 可选 `actuation_mode: firmware_position`（默认 `mit`），
`firmware_speed_percent: 5` 是默认值；显式 J 模式实验范围为 1..20、
`max_velocity` 在 (0, 0.6] rad/s，JS 仍限制为 1..5 与 (0, 0.3] rad/s。
静止交接继续采用原低速实测目标预载，取得确认后的首个周期才发送指定速度；
百分比是内层固件指令，不能当作 TCP 实际速度。名义轨迹与补偿共同服从关节
指令速率限制；实测提前量、零区、控制权和超时检查不变。新范围允许分档验证，
不表示 100 mm/s 或精度已经通过。
`firmware_position_response` 默认 `planned`（J，`0x151 B1=1/B3=0`）；
显式 `direct` 选择 JS（B1=1/B3=0xAD），由主机 JTC 提供平滑轨迹。
JS 的速度由目标流约束，百分比不是它的硬限速；沿用同一提前量、速度观察和
停止条件。两者状态反馈均为关节模式 1，子模式由发送回显和实际响应核查，
不能声称状态帧提供了独立的 JS 子模式确认。
不能同时开启外层 MIT 速度、积分、提前量、量化、摩擦或 Cartesian 补偿。
该模式不提供 MIT 增益调节或软件拖动；公开状态中的 MIT `applied_revision`
为 null，不把旧 MIT 增益称为固件增益。

启动仍只观察。显式 enable 在新鲜静止反馈下准备 MIT 保持，然后复用原生
joint-stream 的预装载目标和模式确认；确认失败关闭命令门，不重复未知结果的写入。
命令及公开实际位置仍用电机坐标，固件目标加上本次静止切换时固定的
`firmware_joint_position - motor_position` 偏移；偏移不随轨迹更新。
`firmware_position_control` 发布偏移、目标、原生模式和锁存状态。
这只是局部坐标转换，不是运动学或物理精度校准。

默认保留原生 5 mrad 目标提前量；可在启动 profile 显式设置
`firmware_position_lead_limit`，范围 (0, 0.02] rad，状态发布实际值。
这是有界的实验观察配置，增加提前量不代表精度通过，也不改变默认值。
保留 6 mrad 固件零带排除、200 ms 命令超时、
反馈有效性、按钮优先和独占控制。超时/停止保留最后一个已发送的有界固件目标，
不使用可能延迟的固件位置重写停止目标，不自动切回 MIT。物理停稳另行实测。
停后须显式 enable 再激活控制器；该实验不支持运动中直接互换 JTC 与 forward。
结束/进程关闭保留固件保持。上述限制是当前实验策略，不是硬件额定性能声明。

## 运行时阻抗参数

`/piper/hardware` 提供标准 `get_parameters`、`describe_parameters` 和
`set_parameters_atomically`。没有额外的 MIT 专有调参消息：

| 参数 | 类型／单位 | Piper 当前范围 |
| --- | --- | --- |
| `impedance.stiffness` | 六个 double，Nm/rad | 每轴大于 0、默认至多 500；遵守启动配置的逐轴上限 |
| `impedance.damping` | 六个 double，Nm/(rad/s) | 每轴大于 0、至多 100 |
| `freedrive.damping` | 六个 double，Nm/(rad/s) | 每轴大于 0、至多 100 |

顺序为 `joint_names`，其他品牌使用自己的关节数量及硬件范围。可通过
`ros2 param get /piper/hardware impedance.damping` 读取；批量修改使用标准
`rcl_interfaces/srv/SetParametersAtomically`，参数值类型为 `DOUBLE_ARRAY`。
整批长度、类型、非有限值与上下限检查通过后才更新；任何一项失败全部不变。
物理示教会话未恢复或反馈／故障不健康时拒绝修改。正增益要求用于位置保持；
此参数接口不是完整的逐周期力矩／速度／刚度联合命令控制器。

修改可在已使能及运动中进行，不重设目标、不使能、不切换模式，不写 MCU Flash。
硬件写循环采用参数后更新 `impedance.applied_revision`，请求修订为
`impedance.revision`；尚未写入时已应用修订为 null，失能期间接受更新不等于已应用。
最后已应用修订是主机写循环状态，不是固件内部增益读回或闭环效果证明。

实验 profile 可显式设置 `stiffness_limits: [500, 500, 750, 500, 500, 500]`，
只扩大指定轴的可配置范围，不改变实际 `kp`，也不使能或运动。默认六轴仍为
500 Nm/rad；J1–J3 的有限实验上界为 750，J4–J6 保持 500，均须为正有限值。
启动增益、标准原子参数事务、应用设置、原生命令截断和自适应增益使用同一
逐轴上限。上限只能通过启动 profile 设置，不能在运行时提高；硬件状态的
`impedance.stiffness_limits` 与设置元数据的 `element_max` 公布它们。
默认原生构造和旧独立驱动配置范围不变；这不是新的电机额定值或调参推荐。
关节侧增益经 `MIT_GAIN_SCALE` 转成 CAN 线侧值，例如 J3 的 600 Nm/rad
约为线侧 21.12，不能把线侧 500 与关节侧软件限值混为一谈。实际稳定性、
停止及精度须分别实测，不能依据可编码范围宣布可安全使用全部增益。
配置持久化需要显式保存，重启仍按启动 profile 初始化。

Dashboard 的“电机增益”页对应这三个参数，显示“可在运动中应用”。该组修改经
同一个标准原子参数服务执行，浏览器编辑旧修订遇到外部 ROS 修改会拒绝覆盖。
混合修改运动容差、坐标或恢复完整配置仍须先停止。软件拖动默认沿用位置阻尼；
profile 可单独配置 `freedrive_damping`，测试拖动模式切换不能替代补偿质量验收。

## 测试

实验 profile 可显式设置 `velocity_feedforward_scale`，范围 `[0, 1]`，默认 0。
非零时必须同时给出 `(0, 3] rad/s` 的 `max_velocity`。硬件在 200 Hz 写循环中
对经过限速的实际位置目标差分，将 `Kd * scale * qdot_des` 加到关节前馈力矩。
不直接改变 MIT 速度字段，以避免其约 0.022 rad/s 的量化台阶影响慢速运动。
未 armed/claimed、保持、物理拖动、反馈故障和停止时前馈归零；异常周期不计算
速度前馈。`hardware/state` 中的 `target_velocities` 为缩放后的前馈速度，
`velocity_feedforward_scale` 记录所用比例，不是实体速度或固件增益读回。
该选项不改变原轨迹到位容差，也不等同于静摩擦补偿或物理精度验收。

`velocity_feedforward_joint_scale` 可进一步逐轴衰减这项力矩前馈，六个值均在
`[0, 1]`，默认全为 1；实际比例为全局比例与逐轴值的乘积。它不缩放轨迹参考、
摩擦方向或提前力矩的解析速度，也不改变零速度编码偏置补偿。状态公布这六个
配置值和缩放后的 `target_velocities`，成功写入历史保留原参考速度。保持、
停止、拖动和故障仍沿用原前馈清零路径。非单位逐轴比例只支持 MIT 力矩等效
前馈，固件位置模式与直接解析 MIT 速度字段模式会拒绝该组合。

另一个显式实验参数 `motion_friction_scale` 默认 0、范围 `[0, 1]`；非零时
要求基础 `friction_scale=0`。它复用原生摩擦模型，只在 armed/claimed 的正常
位置控制阶段逐渐启用；保持、停止、物理拖动、故障与退出立即撤除这项补偿。
MIT 位置误差与静摩擦驱动方向使用电机位置反馈；重力和角度谐波继续使用其标定时
的固件角度输入。原生库的其他调用者默认仍保留原反馈语义，避免改变旧实验坐标。
`hardware/state` 公布配置比例和实际应用比例，所用实例/附件模型仍须实测验证。

`velocity_lead` 是默认关闭的实验速度预补偿，需要六轴 `horizon`（0–0.02 s）、
`torque_limit`（0–2 Nm）和 `torque_rate`（0–10 Nm/s）。非零时间必须配正的力矩
上限、变化率、有限关节速度上限及标准解析速度命令接口。仅在已使能、独占且无故障的
JTC 运动中，按实际已应用刚度计算 `Kp * horizon * planned_velocity` 附加力矩；
经过力矩限幅、变化率限制后下发。它不改变规划位置、FK 或误差参考，不适用于
forward_position_controller 的位置跳变。迟到周期不给预补偿，保持、故障、拖动
和资源释放时归零；目标速度归零时按配置变化率衰减。
原始硬件状态 `velocity_lead_horizon_s` 与 `velocity_lead_torque` 公布配置和实际值。
该实验针对实测动态滞后，不代表已辨识固件时延或物理精度通过。

`position_integral` 是默认关闭的实验力矩积分器；显式启用需要六轴 `gain`
（Nm/(rad·s)）、`torque_limit`（Nm）和 `torque_rate`（Nm/s），以及正的目标
速度上限。积分采用电机位置误差，固定 0.00075 rad 量化死区；误差超过 0.03 rad
时按限速退积分，周期异常不增加积分。限幅防止继续累积，反向误差可立即退积分。
仅正常持权位置控制时更新；停止、使能恢复、拖动及失去运行条件时清零。
原始状态 `position_integral_torque` 记录当前附加力矩。它不改变 FK、编码器或
任务目标，不自动开启，也不覆盖原轨迹的失败结果。

从模块目录构建、source 后，选空闲且隔离的 DDS 域：

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 .venv/bin/python -m pytest tests -q
ROS_DOMAIN_ID=194 ROS_LOCALHOST_ONLY=1 PIPER_TEST_ROS2_CONTROL=1 \
  PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 .venv/bin/python -m pytest \
  tests/test_ros2_description.py tests/test_ros2_control_ros.py -q
ROS_DOMAIN_ID=194 ROS_LOCALHOST_ONLY=1 PIPER_TEST_ROS2_CONTROL=1 PIPER_TEST_BROWSER=1 \
  PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 .venv/bin/python -m pytest \
  tests/test_ros2_dashboard_browser.py tests/test_ros2_application_ros.py \
  tests/test_ros2_impedance_parameters.py -q
```

`test_ros2_control_vcan.py` 仅允许在独立 Linux network namespace、唯一 `testcan0`
虚拟 CAN 接口内运行，并验证与父 namespace 不同。它执行真实硬件插件和原生报文库，
核对启动不使能、按钮抢占停止写入、释放后恢复和退出不切换拖动；仿造固件反馈不代表真机通过。
实际运行结果记录在 [验证说明](validation.md)。

上游接口依据：[ros2_control Humble](https://control.ros.org/humble/index.html)、
[JTC](https://control.ros.org/humble/doc/ros2_controllers/joint_trajectory_controller/doc/userdoc.html)、
[forward controller](https://control.ros.org/humble/doc/ros2_controllers/forward_command_controller/doc/userdoc.html)。

`zero_velocity_bias_scale` 是默认 0、范围 `[0,1]` 的实验参数。现有 MIT 编码器
把零速度写成 2047；按 `[-45,45]` 的 12 位标准映射解码为 `-45/4095 rad/s`。
正常持权跟踪时，可显式添加 `scale * Kd * 45/4095` 的有界力矩来抵消该名义偏置。
它不改变速度报文字段、运动目标或 FK；停止/保持、拖动、故障和重新使能均清零，
状态字段 `zero_velocity_bias_torque` 公布实际附加值。真实固件是否按该映射响应
需要对照实测，不能仅凭协议公式宣称精度改善。

前馈与零速度偏置使用上一写周期的原生 `applied_kd`，包含原生自适应增益与上限，
而非只用 profile 的基础 Kd。该反馈通常滞后一写周期；冻结显式增益的精度试验可
令实例配置 `s_a=0`。原生 `s_a=2` 在小误差时实际刚度约为基础值 3 倍（最多 500），
阻尼随实际刚度倍率平方根增大。`native_applied_stiffness/damping` 公开当前原生
实际增益，避免将配置值误当电机增益。

显式 `motion_friction_target_velocity: true` 可将摩擦模型速度输入切换为原生
滤波目标速度；默认 false 保留历史测量速度方式。目标速度方式用于避免陡峭的
低速摩擦模型放大静止轴反馈速度噪声；它仍使用原生摩擦模型、同坐标位置误差及
原有运动补偿门控/停止归零。新增原生选项默认关闭，改变对象布局后必须重编译
驱动与所有链接消费者，不能将旧插件与新驱动混用。

可选 `motion_friction_velocity_margin` 是六轴 rad/s 数组，默认全零（关闭）。
每轴可设为零或 `[0.001,0.1]`，且要求 MIT、目标速度摩擦、非零运动摩擦和
显式 `(0,1]` rad/s 规划速度上限。仅在解析位置/速度轨迹共同取得控制时使用：
若摩擦力矩与参考速度同向，按实测同向速度超过参考的幅度，线性减小这一摩擦
力矩；超过所设余量时降到零。反向制动力矩、重力和阻抗项保持原算法。
选中且有非零参考速度的轴要求原始电机速度反馈年龄不超过 30 ms，失效沿用
驱动故障与保持语义。保持、失联、取消、示教和控制权变化清除该状态。
状态 `motion_friction_velocity_attenuation` 公布余量、当前衰减系数、是否启用和
反馈年龄上限。它是采样反馈下的实验补偿，不是速度硬上限或稳定性保证；实际
轨迹、速度和停止仍须独立验证。默认关闭时不新增此反馈时效要求。

标准 `joint_trajectory_controller` 同时占用六轴 position/velocity 命令接口。
velocity 在此是轨迹参考：硬件按显式速度上限约束，用于已选择的力矩前馈和摩擦
参考；MIT 线上仍使用原零速度编码。零速度参考不会回退为位置差分，因此新目标
从实测关节起点重建时，不会把参考位置的调整解释为速度脉冲。
六轴速度接口必须与六轴位置接口共同取得/释放，不能单独作为速度控制入口。
`forward_position_controller` 仍只占用位置接口，使用原有有界差分路径。
停止、控制器切换、失联及物理拖动清空参考；原 position-only 自定义描述仍可加载。
状态字段 `velocity_reference_source` 区分 `controller` 与 `position_difference`。

### 实验位置编码补偿

`position_quantization_compensation_scale` 默认 0，有限范围 `[0,1]`；非零值要求
`max_velocity` 在 `(0,3]` rad/s。仅持有解析速度接口、健康且使能的运动控制器
可使用它，普通位置接口、停止、故障、物理接管和 freedrive 均清零。
硬件状态同时公布配置值和 `position_quantization_compensation_applied_scale`。

MIT 位置字段向下量化，步长 `25/65535` rad。编码器在重力偏置映射后计算
有界位置值与实际编码值之差，乘实际编码刚度及上述比例，再加入已有前馈力矩。
这保持位置、速度、增益字段和名义轨迹不变；修正不超过一个位置步长对应的
弹簧力矩，仍经过原有力矩饱和。越界位置仍先截断，不把越界量转为力矩。
此项用于验证编码误差的影响，不补偿电机反馈量化，也不代表实物精度已提高。


### Experimental Cartesian position feedback

`cartesian_position_feedback` is absent/disabled by default. It adds a bounded
`J(q)^T [K deadband(p(target) - p(measured)) + D (v(target) - v(measured))]`
torque at an explicitly configured link6 tool
point, using an explicit calibrated Piper URDF. It never rewrites the joint
trajectory or its tracking reference. The configured control point is fixed for
this profile; changing the application's selected TCP does not change it.

```yaml
cartesian_position_feedback:
  model_urdf: LOCAL_CALIBRATED_PIPER.urdf
  tool_offset: [0.0, 0.0, 0.15]
  stiffness: 0.0  # N/m; explicit experimental enable, valid range 0..3000
  damping: 0.0  # Ns/m, valid range 0..50; stiffness=0 disables both terms
  damping_source: motor_velocity  # or filtered_error; explicit experimental choice
  velocity_filter_time: 0.02  # s, filtered_error derivative filter, valid range 0.005..0.1
  deadband: 0.00025  # m, radial
  force_limit: 2.0  # N, radial saturation, maximum 5 N
  filter_time: 0.02  # s, valid range 0.005..0.1
  error_limit: 0.01  # m, local feedback envelope, valid range 0.002..0.02
  torque_limit: [0.6, 0.8, 0.8, 0.3, 0.2, 0.08]  # Nm, each <=1
  torque_rate: [10, 10, 10, 3, 2, 1]  # Nm/s, each <=20
```

Only healthy, enabled, owned analytic-velocity tracking can apply the feedback;
positive `max_velocity <= 3` and the velocity interface are required. Hold,
inhibit, teaching, freedrive and ownership loss clear its state. Invalid periods
and errors outside the local envelope also reset the additional torque; normal
joint control retains its existing safety/stop behavior. Each joint error must
remain within 0.03 rad. A radial deadband, radial force limit, torque low-pass,
per-axis slew limits and per-axis torque limits act before the unchanged native
MIT torque saturation. The deadband applies to position error; damping uses the
desired analytic joint velocity and measured motor velocity through their
respective model Jacobians by default. Optional `filtered_error` instead uses
the backward difference of the full TCP position error, low-pass filtered with
`velocity_filter_time`. Its initial derivative is zero; reset, hold, invalid
periods and envelope violations discard the derivative history. This alternative
changes control feedback only: retain raw position and velocity observations for
diagnosis and acceptance, and validate delay/noise sensitivity experimentally.
The combined position and damping force receives
the radial force limit. This experimental law does not guarantee stability or
accuracy for an arbitrary gain/model/load; validate the configured model and
small trajectories before expanding the operating envelope.

`hardware/state.cartesian_position_feedback` reports `configured`, `active`,
`stiffness_n_m`, `damping_n_s_m`, `damping_source`, `damping_velocity_error_m_s`,
the measured/model error in metres, and added torque in Nm.
These are control diagnostics, not independent physical metrology. The URDF is
loaded at configuration time; use immutable model files and record their hashes.
# Experimental firmware position integral

`firmware_position_velocity_lead` optionally compensates an identified inner-servo
lag with an actuator position offset `horizon * nominal_velocity`. It defaults
off (`horizon: 0`) and is available only in planned firmware position mode. The
horizon must be in `[0, 0.05]` s, limit in `(0, 0.015]` rad and rate in `(0, 0.1]`
rad/s (defaults: 0, 0.01, 0.05). Nominal motion, velocity lead and integral share
the same total actuator command rate. The summed target is also projected inside
model position bounds; the native measured-lead watchdog remains independent.
Offsets freeze during invalid correction timing and reset on entry/stop/fault;
stopping retains the last native bounded target. State exposes
`velocity_lead_horizon_s`, `velocity_lead_limit_rad`, `velocity_lead_rate_rad_s`
and the applied `velocity_lead_rad` separately from the integral. Feedback,
trajectory points and timestamps are never shifted. A lag-model test is software
validation, not evidence of hardware accuracy.

`firmware_position_integral` optionally adds a bounded motor-feedback correction
to the native J/JS actuator target. It is disabled by default (`gain: 0`) and
requires `actuation_mode: firmware_position`. Its scalar fields are `gain`
(0–5 /s), `limit` (positive, at most 0.003 rad), `rate` (positive, at most
0.005 rad/s), and `deadband` (0–0.001 rad). Default limit/rate/deadband are
0.003 rad, 0.003 rad/s, and 0.00035 rad.

Only a claimed, armed, healthy controller advances this correction. The nominal
position-command slew and correction slew share the configured joint speed
budget; corrected motor targets retain model joint limits and native firmware
lead checks. Invalid loop periods freeze the integral. The nominal trajectory,
motor feedback, and frozen firmware coordinate offset remain unchanged and
separately observable. State exposes `position_correction_rad` and all settings.
Stop retains the last bounded native target, clears the integral, and releases
the stream; explicit re-entry starts with zero correction at current feedback.
Virtual CAN checks model a constant inner-servo bias and exercise convergence,
stop, timeout, and recovery. They do not establish physical tracking accuracy.

The default firmware handoff observes fresh motor feedback for a 20 ms window below the
existing 0.01 rad/s per-axis threshold, waiting at most 180 ms before any writes.

`firmware_position_bounded_hold_adoption: true` is a separate, default-off option
for explicit adoption of an already enabled J hold in planned firmware position
mode. It does not apply to MIT/unknown modes, direct JS, or physical-teach recovery.
It checks the fixed most recent 120 ms interval collected by the normal read
loop before transmitting, with at least ten
distinct kernel motor timestamps per axis. Motor position codes must remain
unchanged except J4, whose total maximum-minus-minimum span may be at most one
1 mrad reporting step. This is not a per-sample or +/-1 mrad allowance; other
axes do not receive a step allowance. Firmware joint positions may change by
at most 0.05 mrad. Raw velocity
bounds are `[0.06, 0.08, 0.08, 0.23, 0.20, 0.20]` rad/s. Motor, joint and status
feedback must stay fresh, enabled and healthy, with unchanged ownership and no
teaching or active firmware motion. Zero-band and coordinate bounds remain.
Every rejected sample invalidates the interval. A fresh native recheck is required
before the ordinary measured-target preload, TX confirmation and mode acknowledgement.
The service does not wait for this observation or search for a quiet subwindow;
missing, interrupted or expired read-loop history rejects before any writes.
Feedback publication and the application's 200 ms freshness limit remain active.
The observation never reclassifies velocity as noise or claims strict stillness;
application motion and precision acceptance remain independent. State reports
`bounded_hold_adoption` and whether the last successful entry actually used it as
`bounded_hold_adoption_used`. Ordinary mode changes retain the stationary gate.
Missing quiet feedback reports the offending joint and velocity; coordinate
bounds report the firmware angle and motor-coordinate offset separately. This
does not retry a command or establish physical rest after a previous stop.
A new inactive owner may explicitly adopt already confirmed, enabled CAN J
control through the same measured-target preload and TX-confirmation sequence,
without an intervening MIT switch. Foreign control, inactive motors, stale or
moving feedback still reject; starting the plugin alone sends no motion.
The hardware Follower-link initialization can report control mode 0 (idle)
while retaining enabled J mode feedback 1. Explicit adoption also accepts this
specific idle J hold, using the same stationary/preload checks before requesting
CAN control. It does not accept a teaching or other external control mode.

Firmware stream writes use a monotonic minimum interval of 4.5 ms for the
200 Hz manager. A blocking handoff cannot replay overdue updates as CAN bursts:
only the latest bounded target is sent, and slew/integral calculations use the
actual interval. Entry starts a fresh cadence after its confirmed target.
Watchdog and interlock checks still run on every update before this gate; an
expired stream cannot be revived by rate limiting. Partial transport writes
still latch a fault and require explicit recovery.

A speed-only `0x151` can leave mode feedback at `0xff` if its batch fails before
the following J selector. This is not a confirmed motion mode. The default-off
`firmware_position_recover_unchanged_mode` option permits an explicit enable of
a new inactive owner to recover this sentinel into planned firmware position
control. It accepts only idle/CAN ownership, all motors enabled, fresh quiet
feedback and the normal coordinate bounds. It preloads current measured joint
angles with TX confirmation, requests J, and requires a new J acknowledgement
before opening the stream. It sends nothing on startup, never restores a prior
trajectory, and does not accept a CPV/MIT/foreign-mode sentinel substitute.
Use only after auditing the preceding fault and retained bounded hold; remove
the recovery option for ordinary operation.

Confirmed firmware J/JS streams now send only the three joint-target frames
at each cadence interval. A speed change sends one combined explicit J/JS
mode/speed selector before those targets; cache changes follow successful full
acceptance. Entry also uses one combined selector between its confirmed preload
and target stages. No speed-only `0xff` is emitted by entry or periodic streams.
The strict feedback-mode watchdog remains unchanged: an unexplained sentinel,
foreign mode, timeout or partial write still latches rather than being hidden
by automatic mode reassertion.


### Experimental CPV position diagnostics

`actuation_mode: firmware_position` with `firmware_position_response: cpv`
selects an opt-in position-only CPV stream on explicitly enabled hardware.
Startup sends no actuator targets or enable command. The first implementation
requires verified S-V1.9-1, `max_velocity <= 0.1 rad/s`,
`firmware_speed_percent: 1` (a placeholder, not a CPV speed limit), and
`firmware_position_lead_limit <= 0.005 rad`; outer integral and bounded J adoption
are unavailable. An optional velocity lead is limited to 20 ms, 3 mrad offset
and 0.05 rad/s offset slew. It shares the actuator position slew budget with the
nominal trajectory and retains the original measured-motor 5 mrad lead guard.
This feedforward does not alter nominal targets, feedback or timestamps; stop
retains the exact final actuator target. Firmware loop gains remain unchanged.
A separate CPV-only adoption option is described below. These are diagnostic configuration limits,
not evidence of achieved physical speed or accuracy.

Position frames use the pinned Piper X V189 SDK's millidegree units and negated
J4/J5 wire convention. The S-V1.9-1 hardware pilot showed that CPV position uses
**motor coordinates**, whereas J uses the fine firmware joint coordinates.
CPV therefore seeds and limits lead against fresh motor feedback and keeps its
coordinate offset exactly zero. State publishes `target_coordinate` explicitly.
Reusing the J offset caused a real 7.79 mm handoff displacement in the first
pilot; that failed result is retained. The corrected mapping still requires a
new bounded physical pilot and is not a full-workspace calibration.
Entry drains all measured-seed preload frames before the
mode-5 selector, then repeats the first position twice with driver TX echo
confirmation between stages. Firmware mode-5 acknowledgement is required
separately. Ordinary stationary handoff, health, teaching, exclusive ownership,
measured target lead, application watchdog and fault latch checks remain.
Stop/timeout stops target advancement and retains the last bounded target;
this does not certify physical standstill. No CPV velocity or gain write is
provided by this path.

An existing CPV holder may be explicitly returned to planned J with
`firmware_position_recover_cpv_mode: true`. This setting is default off and
requires planned firmware position control; recovery uses stationary measured
preload and new J acknowledgement. It never silently claims an external mode.
The bounded-hold exception for J cannot qualify a CPV transition. Physical
handoff, retained holding, firmware defaults and sign behavior must be observed
in a bounded pilot before increasing movement scope.

`firmware_cpv_bounded_hold_adoption: true` is a separate default-off option
for an already confirmed, enabled CPV holder. It validates every sample of the
most recent fixed 120 ms: at least ten unique motor frames per axis, original
freshness/speed/health/ownership/teaching checks, fine-position change at most
50 microradians, and at most two total 1 mrad motor reporting steps per axis.
It additionally requires an explicit `firmware_cpv_hold_geometry` mapping with
`model_urdf` and the three-component `tool_offset` in link6 coordinates.
The model and tool must match the reviewed deployment; they and the motor-span
limit are published in hardware state. CPV holding velocity bounds are
[0.06, 0.08, 0.08, 0.23, 0.30, 0.20] rad/s; the J-mode bounds are unchanged. All axis spans share a conservative 0.75 mm TCP diameter budget.
For joint-box center c, full spans s and total chain-length bound R, the bound is
`sum_i (norm(J_i(c)) + R * sum(s)) * s_i`. The nonlinear margin follows from
`norm(dJ_i/dq_j) <= 2R` and covers every asynchronous joint combination in the box.
An axis range exceeding 2 mrad, excessive combined budget or rejected intermediate sample
fails the entire fixed interval. This is a bounded holding criterion, not evidence
that velocity pulses are noise or that the arm is strictly stationary. It cannot
authorize a change from J to CPV. Missing geometry fails configuration before use.

When the same native CPV controller resumes its latched stream, this proof
retains the exact previously issued target after checking its current motor
lead. It sends no mode selector or new measured-position seed during re-entry.
A new inactive owner still performs bounded motor preload, TX confirmation
and CPV acknowledgement. Actual mode changes retain the stationary gate.
This experimental rule does not certify full-workspace precision.

CPV bounded holding adoption now combines explicit per-axis observation bounds
`[0.25, 0.25, 0.25, 0.35, 0.50, 0.50] rad/s` with a frozen-model TCP speed
limit of `0.1 m/s` checked on every native feedback snapshot. These are diagnostic
bounds, not hardware ratings or a stationary declaration. The full fixed 120 ms
window, motor span at most 2 mrad per axis, conservative combined TCP span at
most 0.75 mm, fine feedback, fresh status and ownership checks remain required.
The state publishes `holding_tcp_speed_limit_m_s`; passive kernel-time-aligned
CAN observation supplements the native latest-feedback snapshot check in local
experiments. J-mode adoption is unchanged.

`firmware_cpv_extended_diagnostics: true` is an explicit experimental profile
option requiring CPV, bounded adoption and the declared holding geometry. It
permits a joint planning/actuator slew cap up to 0.6 rad/s, measured motor target
lead up to 35 mrad, and velocity lead up to 50 ms with offset up to
23 mrad and offset rate up to 0.1 rad/s. Outer integral stays zero. These larger
budgets accommodate a 50 ms lead at approximately 0.37 rad/s plus bounded
acceleration and position feedback. J/JS retain their 20 mrad lead ceiling;
all active targets still require fresh motor feedback and latch an overrun.
An overrun records the exact rejected candidate, measured coordinates, all six
motor kernel timestamps, ages and velocities in its fault message. These are
the native validation snapshot, not a later ROS publication. Expanding this
observation ceiling does not increase the 23 mrad compensation budget.
The default
CPV envelope remains 0.1 rad/s / 5 mrad / 20 ms horizon / 3 mrad offset /
0.05 rad/s offset rate.
The state publishes the option. These configuration ceilings do not set firmware
CPV `vv`, motor speed limits, or certify Cartesian speed/accuracy. Explicit local
experiments must verify actual speed, workspace, tracking, holding and recovery;
loading the profile does not enable the arm or submit motion.

An optional speed schedule within `firmware_position_velocity_lead` requires
explicit extended CPV diagnostics. `low_speed_horizons` supplies six horizons
between zero and the configured main horizon; `low_speed` and `high_speed` are
required joint-speed thresholds with `0.005 <= low_speed < high_speed <= 0.6`
(rad/s). The horizon is constant below/above the thresholds and follows a
smoothstep between them, based on the absolute nominal target velocity. Each
axis can retain the original horizon by using the same low and main values.
The state publishes `velocity_lead_schedule` and the actual position offset.
This only schedules feedforward: the original trajectory/feedback are unchanged,
and all offsets still share the actuator slew budget, offset/rate limits,
measured motor lead guard, ownership, stop and recovery paths. Missing schedule
fields, invalid values or use outside explicit extended CPV fail configuration.

A second speed band is available only through the explicit `fast_horizons`
(six values), `fast_low_speed` and `fast_high_speed` keys in the same lead block.
It requires the original schedule, extended CPV and an actuator cap no greater
than 0.4 rad/s. Its lower speed must be at least the original upper speed; its
upper speed must be greater and no more than 0.6 rad/s. Each horizon must lie
between the main horizon and 75 ms. Below the second band the original schedule
is identical; in that band a separate smoothstep reaches the per-axis horizon.
This opt-in permits a combined offset of at most 30 mrad. Without it the 23 mrad
extended offset limit remains. The 35 mrad measured lead and 0.1 rad/s offset
rate limits are unchanged. `velocity_lead_extension` exposes the full configuration.
All target offsets still share the actuator slew budget, including acceleration
and position feedback. These limits are diagnostic capabilities, not a claim
that a longer horizon improves a particular robot or meets its TCP speed limit.

The optional CPV velocity-lead keys `acceleration_scale`, `acceleration_filter`,
and `acceleration_limit` must be supplied together. A positive scale requires
explicit extended CPV diagnostics and a positive lead horizon. Scale is bounded
by 1, the nominal-velocity derivative filter by 5–100 ms, and acceleration by
2.5 rad/s². Defaults disable this term. The lead request adds
`0.5 * scale * horizon² * filtered_reference_acceleration`, within the existing
combined offset and actuator slew budgets. Motor feedback is not differentiated.
A new claim, stop or delayed update resets derivative history; published state
includes both configuration and the filtered nominal acceleration. This optional
feedforward does not assert an identified firmware model or physical accuracy.

#### Bounded outer position feedback for CPV diagnostics

Explicit extended CPV profiles can add a small filtered correction from the
nominal joint reference minus motor position. It is disabled by default:

```yaml
firmware_position_feedback: {gain: 0.3, filter: 0.02, limit: 0.002}
```

All three fields are required. Gain must be in `[0, 0.6]`, the filter time constant
in `[0.01, 0.1]` seconds, and the per-joint request limit in `(0, 0.002]` radians.
A positive gain requires extended CPV diagnostics and an existing nonzero,
bounded position feedforward horizon. The correction contains neither an
integral nor a derivative of measured velocity. A new claim or timing gap starts
its filter at zero. It adds to the velocity/acceleration feedforward **inside**
the existing total offset, offset-rate, actuator-slew, joint-position and native
measured-lead limits; it does not increase any of those limits.

Hardware state publishes `firmware_position_control.position_feedback` and
`position_feedback_request_rad`. The latter is the filtered request before the
common rate/offset projection, not a separately applied target offset. Nominal
targets, measured motor positions and timestamps remain unchanged. Stop retains
the last actual firmware target and clears the feedback history/request along
with the other active compensation outputs. Starting or importing a profile
still does not enable or command the robot. Software tests do not establish
stability or accuracy on a real arm; each candidate needs measured validation.

The optional `reference_at_motor_time: true` reconstructs the nominal position
and velocity separately at each motor's receive timestamp. It requires analytic
velocity interfaces, extended CPV diagnostics and positive position gain. Missing
history, a new ownership epoch, a source older than 20 ms, a reference bracket
longer than 20 ms or an inconsistent clock resets the request. Measurements are
never extrapolated. This explicitly aligned variant permits a filter as short
as 5 ms; the default variant retains its 10 ms minimum.

With source alignment enabled, `velocity_gain_s` may supply six nonnegative
gains, each at most 0.01 seconds; omitted gains are zero. The filtered request is
`clip(gain * position_error + velocity_gain_s * velocity_error, -limit, limit)`.
Both errors use the same motor receive time. This adds no measured-velocity
derivative and does not enlarge the shared 2 mrad cap or downstream budgets.
State publishes the gains separately as `position_feedback_velocity_gain_s`.
Successful-write history includes the aligned position/velocity references,
both errors and the combined filtered request, allowing replay of the actual
control calculation. These optional experimental settings are not a recommended
universal tuning or a physical accuracy claim.


### CPV velocity PI maintenance

The explicit native `tune_cpv_velocity_gain_held` operation supports only `kp`
and `ki`, while `tune_cpv_ki_held` retains its existing call signature. It requires
an exclusive standalone CAN owner, already confirmed CPV holding, frozen tool
geometry, and the same fixed holding observations before and after the write.
It sends no enable, position, mode, or persistence commands. Both gains use exact
0.01 wire units; diagnostic ranges are Kp 0.2–2.0 and Ki 15–80 (J4 alone: 11.25–80), with a maximum
25% reduction or reciprocal increase per transaction. These are software
experiment bounds, not vendor-certified tuning limits.

Each call queries the expected value, writes once, and checks its transmitted
frame, acknowledgement and a new parameter-specific readback. A missing ACK
remains a failed transaction even if readback matches; it never triggers a retry
or automatic rollback. Replies for the other PI gain cannot confirm the selected
gain. The result preserves transaction phase and timestamped feedback for
independent recovery. Parameter confirmation is not motion accuracy acceptance.


`tune_cpv_gain_held` additionally supports the position-loop `pp` gain within
2–6.25, with the same exact wire units, bounded step, exclusive owner, fixed holding
observations and single-write confirmation rules. The velocity-only entry point
continues to reject `pp`. Queries and readback timestamps are separate for all
three gains; `po`, `sp`, `vv`, `ac` and `dc` are not accepted by either maintenance
entry point. This extension sends no motion or velocity reference commands.

`set_cpv_profile_velocity_held` provides a separate explicit `vv` maintenance
transaction with the same exclusive owner, frozen holding geometry, fresh expected
readback, single write and uncertain-ACK behavior as gain maintenance. It accepts
axes 1–6 and exact 0.001 rad/s values within the diagnostic range 0.05–0.4 rad/s.
It can reduce the profile parameter or explicitly restore a reviewed value within
that range; it does not send `sp`, change mode, enable, persist or issue a position
target. Gain APIs continue to reject `vv`. This parameter is the firmware contour
velocity setting, not a certified bound on actual joint or TCP speed. Plans must
be checked against all six freshly read values; independent measured speed and
position acceptance still apply.

The explicit position-gain diagnostic range also permits PP 5→6.25 and its
restoration, under the same bounded relative step and all holding/readback
conditions. This is a diagnostic candidate for measured stiction, not a new
servo rating or a precision claim.

#### Experimental friction position offset

Explicit extended CPV profiles can add `firmware_position_friction` with six
`amplitudes` in radians (each 0–0.002) and `velocity_scale` in rad/s
(0.005–0.05). The request is `amplitude * tanh(nominal_velocity / velocity_scale)`.
It uses the nominal command direction, is zero at zero nominal velocity, and
never replaces motor feedback or the nominal trajectory used for acceptance.
This empirical position offset is not a calibrated torque or a velocity command.

The offset shares the existing combined lead amplitude, lead rate, joint-limit
projection and actuator slew budgets with velocity/acceleration feedforward and
position feedback. Native measured-lead limits remain independent. It requires
explicit extended CPV and velocity interfaces; omitted settings retain zero
compensation. State includes `position_friction` configuration and
`position_friction_request_rad` before common limiting. Invalid control periods
request zero; hold, fault and loss of ownership clear the request while retaining
the already bounded finite actuator target through the existing stop mechanism.
Software tests cover reversals, joint limits, disabled equivalence, invalid
configuration, CAN mapping and stop/watchdog recovery. Real improvement requires
separate measured validation; these bounds are diagnostic software budgets.

`firmware_position_spatial` is a separate, optional angle-dependent position
feedforward for empirical local disturbance studies. It requires six-axis
`amplitudes` (0–0.002 rad), `periods` (0.005–0.05 rad), `phases` (−pi..pi),
`origins` (−2pi..2pi), plus `velocity_scale` (0.005–0.05 rad/s) and `filter`
(0.01–0.1 s). Before filtering, each request is
`amplitude * sin(2*pi*(motor_position-origin)/period+phase) * tanh(abs(nominal_velocity)/velocity_scale)`.
The configuration also requires `2*pi*amplitude/period <= 0.8`, retaining a
positive local restoring slope of the inner position error before dynamics.
This is not a full closed-loop stability certificate. The velocity gate makes it decay to zero on a stationary reference. A new claim
or timing gap starts with zero request; hold and loss of ownership reset it.
The measured angle selects phase only; it is not substituted into the nominal
trajectory or acceptance reference. This empirical map does not prove a specific
mechanical or electromagnetic source of the disturbance.

The request joins the same amplitude, slew and joint-limit projection as the
other position offsets; no separate actuator budget is added. State exposes
`position_spatial` and the filtered `position_spatial_request_rad` before shared
limiting. All settings are opt-in under extended CPV with velocity interfaces.
The finite-target stop mechanism and native measured-lead bounds are unchanged.

`firmware_position_spatial.phase_source` optionally selects `motor` (default, preserving existing profiles) or `reference`. The latter evaluates the periodic term at the rate-bounded nominal reference before compensation, avoiding feedback encoder steps in its phase. It does not change the trajectory, timestamps, feedback, or acceptance coordinates. Both sources retain the original amplitude/period/slope/filter limits unless the explicit directional reference option below is configured. The nominal-speed gate, reset on hold or timing gap, and common actuator offset, slew and native lead budgets remain active. Hardware metadata reports the selected source. This empirical option requires separate measured validation; it does not establish a calibrated friction model.

For `phase_source: reference` only, paired six-axis `negative_amplitudes` and
`negative_phases` optionally define a different harmonic for negative nominal
velocity. Existing `amplitudes` and `phases` define the positive harmonic.
The two requests are blended using `w = (1 + tanh(v / velocity_scale)) / 2`,
then multiplied by the original `tanh(abs(v) / velocity_scale)` envelope and
filtered. Each amplitude remains within 0–2 mrad; each harmonic's spatial slope
`2*pi*amplitude/period` is limited to 1.3. Unlike the original 0.8 limit, this
explicit reference-only option can locally reverse the compensated command's
direction. It must therefore be previewed with its combined reference
derivatives and independently measured; its slope bound is not a physical
speed or accuracy guarantee. Motor-position phase cannot select this option.
Hold, unclaimed resources and faults reset the request through the existing
path. Metadata adds `position_spatial.directional_reference` containing the
negative amplitudes and phases. Omitted directional fields preserve the
original behavior and metadata.

`firmware_position_dither` is an optional position excitation for friction
experiments, disabled by default. It requires extended CPV, an analytic velocity
command interface and a positive position offset budget. Its `amplitudes` array
has six entries in [0, 0.0005] rad; `frequency` is in [5, 15] Hz and
`velocity_scale` in [0.005, 0.05] rad/s. Each carrier must satisfy
`amplitude * (2*pi*frequency)^2 <= 1` rad/s². This carrier bound does not bound
acceleration of the combined nominal trajectory, envelope and compensation.

The request is a sine carrier gated by `tanh(abs(nominal_velocity)/velocity_scale)`.
The carrier has zero mean at constant envelope; a varying envelope need not have
zero mean over an arbitrary interval. A new claim seeds zero. Zero nominal
velocity, release, hold, and a timing gap outside [0.0001, 0.02] s reset the request
and phase. The term shares the existing actuator offset, slew, model position and
native measured-lead limits; it is a finite position command, not CPV velocity
mode. Hardware metadata exposes `position_dither` and
`position_dither_request_rad`. Importing or starting a controller does not apply
an excitation. This option is experimental and does not establish improved
accuracy or a calibrated friction/torque model.
# Optional reference-phase torque experiment

`motion_spatial_torque` is disabled unless explicitly configured. It is an MIT
feedforward experiment, separate from firmware position compensation. It requires
the analytic velocity command interface and a finite positive `max_velocity` at
most 3 rad/s. Firmware position mode rejects it. Configuration contains six-element
`amplitudes` (0–0.1 Nm), `periods` (0.005–0.05 rad), `phases` (±π), `origins` (±2π),
and `torque_rates` (0–2 Nm/s, positive for nonzero amplitude), plus
`phase_source: reference`, `velocity_scale` (0.005–0.05 rad/s), and `filter`
(0.01–0.1 s). All values must be finite.

J3 alone permits an explicit amplitude up to 0.3 Nm and rate up to 30 Nm/s
for shoulder disturbance identification. Every other joint retains 0.1 Nm and
2 Nm/s; there is no change to default profiles. This limited extension follows
a repeated angle-dependent residual and a small 0.1 Nm response, not an identified
torque-to-motion gain. At stiffness 500 Nm/rad, 0.3 Nm corresponds to a 0.6 mrad
static spring offset; that estimate is not a dynamic displacement bound. Experiments
still require independent joint/TCP motion, control ownership and stopping checks.
The optional higher shoulder rate permits a separately configured comparison of
filter/slew phase lag at faster references. The 10 ms minimum filter, 0.3 Nm
amplitude, and all other axes remain unchanged. Existing 6 Nm/s profiles retain
their exact behavior; permitting 30 Nm/s does not establish hardware stability
or motion accuracy.

The requested torque is a sine of the bounded nominal position, gated by
`tanh(abs(nominal_velocity) / velocity_scale)`, filtered and slew limited.
It does not alter the position reference. Zero nominal velocity decays the request;
hold, controller release, teaching, inhibition and teardown clear it immediately.
A new analytic claim starts with zero request; invalid cycle duration resets it.
The hardware state reports the configured values and `request_nm` only when this
feature is configured. The normal default state and output remain unchanged.
These bounds and lifecycle checks do not prove physical torque calibration,
disturbance identification, or improved motion accuracy.


When Cartesian feedback is configured, its state also reports `filter_time_s`,
`deadband_m`, `force_limit_n`, `torque_limits_nm`, and `torque_rates_nm_s`. These
are the loaded configuration, distinct from the current corrective torque.
They allow a client to confirm filter and output budgets before enabling a
motion. Unconfigured Cartesian feedback retains the existing default state.

### Measurement and reference timing

`tracking_reference_history` additionally retains the latest 32 successfully
written analytic MIT references, including sequence, Unix/monotonic write time,
position and nominal velocity. Records are emitted in chronological order in
each hardware state message; repeated sequences are the same historical write.
This bounded history allows an observer to recover control-cycle references
despite the lower state publication rate. It stops advancing on hold/release,
resets on configuration, and does not interpolate measurements or modify output.
Consumers must detect missing sequences/time gaps and use independent motor
receive timestamps; historical entries do not indicate current motion. Firmware
position mode does not produce MIT reference records.

Each reference also contains an additive `control_cycle` object (schema 1): the
exact copied measurement (`positions`, `velocities`, `motor_receive_unix_s`,
`sample_unix_s`), the `period_s` supplied to that write, and the applied host
integral, velocity-lead, spatial and Cartesian torque components. The
`epoch_first_sequence` identifies the reference epoch after a reset or release;
replay must not carry controller state across that boundary. These values
are captured before native submission and retained only after that write
succeeds. They remain unchanged on subsequent publications. This allows replay
of the host calculation without estimating a read snapshot from publication
time or using the interval between write timestamps as the controller period.
The components exclude the actuator's internal PD response; they are requests,
not measured net motor torque. This metadata does not alter commands, clocks,
feedback, limits or acceptance. Existing history schema 1 readers may ignore
this additive object; older records do not have it.

`hardware/state.feedback_timing` identifies the Unix receive timestamp of each
motor sample, the time the hardware interface copied that feedback, and the
publication time. Hardware uses driver CAN receive stamps (normally SocketCAN
kernel timestamps); simulation explicitly reports `simulated_sample`. The
aggregate `feedback_age` is a freshness gate across all required feedback, not
an acquisition timestamp for every motor.

For MIT position/velocity tracking, `tracking_snapshot` retains the measured
positions/velocities, their six receive stamps, and the nominal joint reference
used in one successful hardware write. `reference_unix_s` and
`reference_monotonic_s` mark reference capture before compensation and native
submission, not actuator receipt. `sequence` advances for each such write; an
inactive snapshot is historical data, not a current tracking sample. Firmware
position mode and position-only interfaces do not claim this snapshot as active.

A single published JSON message does not imply simultaneous physical acquisition.
Use source timestamps and independent bracketed feedback to evaluate temporal
tracking; never infer sample age from publication/receipt time or fit a delay to
improve acceptance. This instrumentation does not extrapolate positions, alter
references, change compensation, or establish physical accuracy.


An explicit experimental `cartesian_position_feedback.reference_at_motor_time: true`
reconstructs each joint's nominal position and velocity reference at that motor's
CAN receive time. It linearly interpolates between known control-cycle points;
the current validated reference can supply the right endpoint. Actual joint
feedback is not extrapolated, and the commanded trajectory is unchanged. This
forms an asynchronous feedback error, not a measured common-time TCP pose.
The default is false. It requires positive Cartesian stiffness and
`motor_velocity` damping. Missing history, a stop/reclaim boundary, source age or
reference gaps over 20 ms, and clock discontinuities reset this optional force
law to zero. Existing current-reference joint/TCP error envelopes, force caps,
torque limits/rates, ownership, feedback freshness and stop checks remain in
force. Published `reference_alignment` distinguishes successful reconstruction
from inactive/unavailable history. This feature has no implied hardware accuracy
or velocity compliance; acceptance uses separately recorded raw measurements.

The optional `motion_spatial_torque.j3_velocity_taper` map contains
`full_below` and `zero_above` in rad/s. It attenuates only J3's desired harmonic
feedforward using a cubic smoothstep of the absolute **reference** velocity.
Below the lower threshold the existing law is identical; above the upper
threshold the desired torque is zero. The existing filter and slew state remain
active across the transition, so residual torque decays rather than jumping to
zero. Thresholds must satisfy `0.05 <= full_below < zero_above <= 1`, with a
nonzero J3 amplitude. Omission preserves existing behavior and metadata. When
configured, state exposes `j3_velocity_taper` with `full_below_rad_s` and
`zero_above_rad_s`. Amplitude caps, torque rates, other axes and lifecycle resets
are unchanged. This experimental attenuation is not a velocity limiter or an
accuracy guarantee.

`position_quantization_compensation_axes` optionally selects six axes with a
boolean sequence, for example `[false, false, false, true, false, false]` for J4.
It requires a positive `position_quantization_compensation_scale` and at least
one selected joint. Omission retains the all-axis behavior. Only the selected
axes receive the equivalent torque correction for position-word floor loss;
position/gain/velocity words and every unselected frame remain unchanged. State
publishes the explicit selection when it differs from all axes. The existing
applied scale still returns to zero at stop, teaching, controller release and
watchdog boundaries. This compensates packet encoding, not measured encoder
quantization, and does not establish improved physical tracking.

`cartesian_position_feedback.reference_hold_delay` 默认 0，保留原来的恒定参考反馈。
显式设为 `[0.05,1]` 秒时，在解析六轴参考速度均小于等于 1e-6 rad/s、参考位置
相对窗口起点变化均不超过 1e-9 rad 的固定窗口后，按原各轴 `torque_rate` 将
这项外层修正逐步降到零。参考重新移动即退出该阶段；停止、失联和控制权变化
仍走原复位路径。`reference_hold` 状态公布设置、已观察时长和是否正在撤下修正；
它仅描述参考，不表示实测机器人静止或目标已到达。关节目标、阻抗、重力和动作
到位条件不变；实际终点误差、速度和停止仍独立验收。该选项用于隔离恒定参考下
外层补偿对保持波动的影响，默认关闭。


`position_integral.reference_at_motor_time` optionally selects six boolean axes
(default all false). It requires the analytic MIT velocity interface and positive
integral gain for every selected axis. Selected axes compare each measured joint
position with the nominal reference reconstructed at that motor's actual receive
time. The original commands, Cartesian feedback setting, integral deadband,
amplitude and slew limits remain unchanged. Missing or stale history, a reference
sequence/clock gap, or a current target outside the original 30 mrad envelope
unwinds the selected integral at its configured slew rate. Stop, fault, physical
teaching and control release retain their existing reset behavior.

The state publishes `position_integral_reference_at_motor_time` and
`position_integral_reference_alignment` (ready, reason, source ages, reference
positions and maximum bracket). This is an experimental control option, not an
acceptance time shift or a measured pose reconstruction. It does not auto-enable
the robot or establish physical accuracy.


`direct_analytic_velocity: true` is an experimental MIT-only option, disabled by
default. It requires an analytic velocity interface, a bounded joint speed in
(0, 3] rad/s and both velocity feedforward and zero-bias scales equal to one.
During analytic trajectory tracking, the velocity field carries the requested
velocity. The encoder adds a torque residual for the velocity and damping
quantizers so that decoded `torque + Kd * desired_velocity` retains the requested
damping feedforward within torque resolution. It replaces the existing zero-wire
velocity plus torque feedforward representation; it does not add both terms.
The existing torque clamp, position, stiffness, friction and gravity mapping stay
in force. The state reports configuration and activity separately.

Position-only streaming, release, timeout and shutdown retain the existing zero
velocity position hold. Physical teaching still prohibits command writes.
This option establishes neither firmware behavior nor motion accuracy; independent
raw CAN, speed, tracking and stopping measurements are required for each trial.

### Optional joint velocity feedback experiment

`joint_velocity_feedback` is absent by default and never enables the robot.
It requires the analytic MIT torque interface and is incompatible with firmware
position control and `direct_analytic_velocity`. Its six-element `gain`,
`torque_limit`, and `torque_rate` arrays are bounded to 1 Nm s/rad, 0.1 Nm and
20 Nm/s respectively; these are experimental software limits, not motor ratings.
`filter_time` is in [0, 0.02] s and `maximum_source_age` in [0.005, 0.02] s.
A nonzero gain requires a positive limit and rate.

The reference is the last successfully written nominal velocity at each motor
receive time (zero-order hold), with contiguous history, bounded clock/bracket
checks, and no measured-state extrapolation. The filtered reference-minus-motor
velocity error produces a separately capped and rate-limited torque. Invalid
history/age, periods outside 0.1–20 ms, current position error over 0.03 rad,
loss of analytic ownership, stop, freedrive or fault clears the component.
Clearing on a fault is immediate and is not subject to the normal slew limit.
This feedback is not proven passive; delay can reverse its effect. It does not
alter the trajectory or relax any execution/acceptance tolerance.

The state reports source alignment, active axes, limits and the component's
requested torque. Successful reference history records include
`joint_velocity_feedback_torque_nm` when configured, so every written component
can be audited independently of the lower-rate state publication. These values
precede native torque encoding and do not represent measured net joint torque.

`reference_dynamics` is a default-off MIT experiment for full six-link CAD
inertia and Coriolis/centrifugal feedforward. It requires the bounded analytic
velocity interface, an explicit `model_urdf` (joint1–6, link1–6) and a rigid
attachment expressed in link6: `payload_mass`, `payload_com` and six tensor
entries `payload_inertia: [xx, xy, xz, yy, yz, zz]`. The attachment must include
all intended bodies beyond link6 exactly once; it is not inferred from a TCP.
The model includes coupling onto nominally stationary axes and no gravity,
friction, rotor-inertia calibration or physical-accuracy claim.

Configuration additionally requires `scale` in [0,1],
`acceleration_filter_time` in [.001,.05] s, `acceleration_limit` in [.1,20]
rad/s² and six `torque_limit` entries in [0,1] Nm. Per-axis `torque_rate`
may be up to 40 Nm/s when that axis's cap is at most .5 Nm; a cap above
.5 Nm retains the 20 Nm/s maximum. A positive cap requires a positive rate.
An optional six-axis `additional_joint_inertia` vector defaults to zero and
accepts [0,.05] kg·m² per axis. Its diagonal `J_extra * qdd_reference`
contribution is separate from the CAD bodies: it neither changes the URDF nor
asserts identified rotor or load inertia. It uses the same filtered reference
acceleration, scale and combined effort caps/rates. The exact vector is
published as `additional_joint_inertia_kg_m2`; `unscaled_effort_nm` includes
CAD and this explicit diagonal term. Successful write history preserves the
acceleration and combined bounded output for independent component audits.
These are experiment bounds, not motor ratings. Reference acceleration uses
consecutive write clocks and analytic velocities; it is clamped and filtered
before inverse dynamics, then the effort is scaled, clamped and slew-limited.
Startup, a write interval outside [.0001,.02] s, a present tracking error over
.03 rad, or a fully quiet reference clears the component. Stop, fault,
ownership changes, freedrive and non-analytic control also clear it. Nominal
position/velocity references and existing gravity/friction stay unchanged.

The state publishes the exact model/configuration, filtered acceleration,
unscaled model effort and bounded request. Successful reference history keeps
its acceleration and torque component, so low-rate publication is not the
sole evidence of the applied request. This record does not include the motor's
unknown inner-loop torque or prove mechanical stability.

## Floating-point telemetry precision

Hardware state JSON preserves the full round-trip precision of `double`, including
Unix reference and per-motor receive timestamps. Source-time interpolation uses
differences between these timestamps; truncating large Unix-second values to 16
significant digits can prevent exact reconstruction of an otherwise unchanged
control law. This serialization rule changes neither command timing nor control
gains. Older recorded states retain their original precision and verdicts.

## Fixed-target J4 torque identification

An explicit `fixed_target_torque_probe: {j4_amplitude_nm: 0.3}` MIT profile
can identify the response to a bounded joint torque while all six nominal
position targets remain fixed. Amplitude is limited to 0.05–0.3 Nm. This is a
diagnostic waveform, not a precision-motion controller. The profile must omit
motion friction, integral, lead, spatial torque, Cartesian feedback, reference
dynamics, velocity feedback, quantization correction and torque dither.
Native stiffness, damping and gravity remain separately configured.

Startup and enable do not start the waveform. Analytic position/velocity
controller ownership starts a single 15 s waveform: 2 s baseline, 1 s quintic
ramp to the positive amplitude, 2 s plateau, 1 s withdrawal, 2 s baseline,
1 s negative ramp, 2 s plateau, 1 s withdrawal and 3 s final baseline. Continuing
the same ownership never repeats it. A fixed-position trajectory must cover
this interval; this diagnostic profile is unsuitable for ordinary motion.
The 1 Nm/s envelope is checked independently of the analytic ramp.

Changing any nominal position or using nonzero nominal velocity faults the
probe. Motor sources must be at most 30 ms old, measured positions must stay
within 10 mrad of both the captured origin and reference, and per-axis measured
speed bounds are `[.1,.1,.1,.25,.2,.2]` rad/s. Control and write periods must
remain within 0.1–20 ms. Fault, stop, teaching or loss of analytic ownership
clears the torque through the existing inhibit/hold lifecycle. A new explicit
ownership acquisition starts from zero; stale input cannot resume a pulse.
External task-space bounds and independent stopping checks remain necessary.

`fixed_target_torque_probe` publishes the frozen reference, measured origin,
phase, elapsed monotonic time and requested joint torque. Successful write
history retains the exact component and elapsed time in `control_cycle`.
These are command and measurement records; they do not calibrate motor torque
or establish physical TCP accuracy.

The optional `waveform: sine_3_5_7` selects one finite torque sequence with
3, 5 and 7 Hz excitation, twelve cycles at each frequency. Each section has a
one-cycle quintic fade at both ends; sections start at 2, 7 and 10.4 seconds,
with one second at zero between them. Output stays zero after the final
section and completes at 15 seconds. The amplitude range stays 0.05–0.3 Nm;
an independent 18 Nm/s rate bound covers the analytic envelope derivative.
The default `signed_quintic` waveform keeps its 1 Nm/s bound. Amplitude and
waveform cannot change during an ownership interval. Both modes preserve the
same immutable position, freshness and displacement checks. Only the sine
sequence uses a J4 measured-speed observation bound of 0.35 rad/s; the signed
quintic keeps 0.25 rad/s and other axes are unchanged. This observation limit
is not an accuracy or commanded-speed specification.
