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
硬件 position/velocity/effort 使用 `0x251..0x256` 电机反馈，与 MIT 的命令参考一致；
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

停止先关闭硬件命令门，再停用两个运动控制器，捕获反馈位置保持，不失能。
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

旧固件 joint-stream、在线摩擦标定、实验性增益降额／保持参考和夹爪操作尚未移植；
新模式不宣告这些能力，调用明确拒绝，不转入旧 CAN 旁路。初始增益与补偿由启动 profile 配置；
关节刚度、阻尼及软件拖动阻尼另提供下面的标准运行时参数。
原实验代码、旧 Python CLI 与底层诊断 launch 保留，方便回归原有标定结果；
它们不是新默认运行流程，也不能与硬件插件并行控制同一个 CAN 设备。

默认 sim 是标明为仿真的确定性二阶伺服模型，用于接口、故障和资源测试；
不模拟接触、重力参数误差、真实 CAN 延迟，也不作为数字孪生或硬件验收。

## 运行时阻抗参数

`/piper/hardware` 提供标准 `get_parameters`、`describe_parameters` 和
`set_parameters_atomically`。没有额外的 MIT 专有调参消息：

| 参数 | 类型／单位 | Piper 当前范围 |
| --- | --- | --- |
| `impedance.stiffness` | 六个 double，Nm/rad | 每轴大于 0、至多 500 |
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
配置持久化需要显式保存，重启仍按启动 profile 初始化。

Dashboard 的“电机增益”页对应这三个参数，显示“可在运动中应用”。该组修改经
同一个标准原子参数服务执行，浏览器编辑旧修订遇到外部 ROS 修改会拒绝覆盖。
混合修改运动容差、坐标或恢复完整配置仍须先停止。软件拖动默认沿用位置阻尼；
profile 可单独配置 `freedrive_damping`，测试拖动模式切换不能替代补偿质量验收。

## 测试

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
