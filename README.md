# Piper Control

运行中的 TCP、参考坐标和后端支持的控制参数统一通过标准 ROS 2 `set_parameters` / `set_parameters_atomically` 更新，节点为 `<namespace>/robot_interface`。旧直接 HTTP 配置写入已退役；独立 ROS Dashboard 已迁移。运行时更新不自动使能或保存，字段以 `ros2 param list/describe` 为准。

AgileX Piper X 的 ROS 2 Humble / `ros2_control` 控制模块。
`controller_manager` 在 C++ 中执行 200 Hz 读、控制器更新和写循环；
硬件插件直接调用仓库已有的 CAN、重力补偿和物理拖动控制库。
Dashboard 是 ROS 客户端，关闭网页不会关闭机械臂控制器。
模块不设置 ROS domain；由调用方或工位设置，多臂用 namespace 区分。

新臂标定、双编码器映射、显式重力补偿、标准接口与实例选择见 [MIT 运动精度标定](docs/precision-mit.md)。

原生 MIT 增益码、根据关节惯量调整整臂刚度及跟踪误差预算见[原生阻抗调节](docs/native-impedance.md)。

## 构建与启动

第一次接入 USB-CAN，按 [USB-CAN 首次配置](docs/usb-can-setup.md) 配置驱动、
接口名称和 1 Mbps 波特率，再填写 `config/piper.yaml` 的 `can_port`。
原生 CAN 驱动库仍保留在 vendor 中；新版 launch 不再启动独立原生驱动进程。

安装 Python 依赖及公共 `robot_application_toolkit` ROS 包后，安装标准控制依赖：

```bash
sudo apt install ros-humble-controller-manager ros-humble-joint-trajectory-controller \
  ros-humble-joint-state-broadcaster ros-humble-forward-command-controller \
  ros-humble-ros2controlcli ros-humble-control-msgs ros-humble-robot-state-publisher \
  ros-humble-moveit-msgs
bash scripts/build_ros.sh
source install/setup.bash
```

无 sudo 环境可运行 `bash scripts/install_ros_extras.sh`，将缺少的控制依赖解包到
忽略的 `.runtime/ros_deps`，再构建；构建后的 setup 自动加载该依赖环境。

日常仿真，只需：

```bash
source install/setup.bash
ros2 launch piper_control control.launch.py dashboard_port:=8090
```

真机：

```bash
ros2 launch piper_control control.launch.py backend:=hardware dashboard_port:=8090
```

省略 `dashboard_port` 就不启动网页。默认 namespace 为 `/piper`，默认配置是根目录
[`config/piper.yaml`](config/piper.yaml)。网页地址为 http://127.0.0.1:8090。
**启动不使能、不归零、不运动。** 状态广播器启动后，两个运动控制器保持 inactive；
通过 Dashboard 或 ROS 显式使能并发送新任务。已在电机内部保持的姿态不会因启动被覆盖。

指定另一台机械臂的配置：

```bash
ros2 launch piper_control control.launch.py backend:=hardware config:=config/right.yaml dashboard_port:=8091
```

每台机械臂使用独立 `id`、`namespace`、`can_port`。仿真允许 `namespace:=/piper_right`
覆盖，真机 namespace 必须与配置一致。`control_profile:=FILE` 选择增益与补偿，
`max_velocity:=RAD_PER_SECOND` 可选限制关节目标变化速度，默认不设软件速度上限。
`controllers:=FILE` 可覆盖标准控制器参数；保留默认控制器名称以维持停止和界面接入。

实例运动学修正可显式通过 `kinematic_calibration:=FILE` 加载。文件包含工具库辨识
结果及冻结候选后的独立图像验证，绑定当前配置的 `id` 和名义 URDF 哈希；加载不
改写编码器、关节限位、增益或名义模型。修正同时用于 FK、IK、Jacobian、ROS TF
和两个 Dashboard 的 URDF，`frames.model_sha256` 会使旧坐标计划失效。模型只在
启动时加载，切换前须完成停止、释放控制权；启动仍不使能或运动。文件结构及适用
边界见工具库的 `docs/kinematic-calibration.md`。光学模型改进不等于独立 TCP 精度验收。
已打开的原生 Dashboard 会在新反馈声明模型哈希变化后重新读取模型，清理旧网格；
加载期间隐藏旧模型，不影响反馈、控制权和停止入口。

已启动控制器后，可单独打开网页：

```bash
ros2 launch piper_control dashboard.launch.py dashboard_port:=8090
```

## 控制接口

| 用途 | `/piper` 下的接口 | 标准类型 |
| --- | --- | --- |
| 关节反馈 | `joint_states` | `sensor_msgs/msg/JointState` |
| 定时轨迹 | `joint_trajectory_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` |
| 笛卡尔序列预检 | `plan_sequence_path` | `moveit_msgs/srv/GetMotionSequence` |
| 笛卡尔序列执行/取消 | `sequence_move_group` | `moveit_msgs/action/MoveGroupSequence` |
| 轨迹 topic | `joint_trajectory_controller/joint_trajectory` | `trajectory_msgs/msg/JointTrajectory` |
| 即时关节目标 | `forward_position_controller/commands` | `std_msgs/msg/Float64MultiArray` |
| 控制器切换 | `controller_manager/switch_controller` | `controller_manager_msgs/srv/SwitchController` |
| 使能、拖动 | `enable`、`freedrive` | `std_srvs/srv/SetBool` |
| 停止 | `stop` | `std_srvs/srv/Trigger` |

两个运动控制器占用同一组 position 接口，只能同时激活一个。
默认不限速时，Dashboard 的时长 0 关节运动使用即时目标控制器；
显式设置速度上限后，规划器会延长运动时间并使用轨迹控制器。
正时长和笛卡尔规划转成标准轨迹 action。
状态及工具坐标仍通过 `state`、`control` 提供应用兼容；旧专用实验不会绕过标准控制器执行。
完整命令、控制权边界、停止／恢复及迁移范围见 [ros2_control 接入](docs/ros2-control.md)。

序列使用 `joint_spline_sequence` pipeline，驱动规划后交给现有轨迹控制器执行。
速度百分比基于 URDF 关节速度与 [sequence_planning.yaml](config/sequence_planning.yaml)
中的规划参考值，加速度独立缩放；100% 不表示实测电机最大能力。
预检不使能，执行要求已使能并取得控制权，取消或失联后保持并释放。
除标准 action 外，客户端需遵循工具库 `docs/moveit-sequences.md` 的 UUID 心跳及逐段观测契约。
支持 LIN/CIRC 与恒姿态相切连接，不自动生成拐角圆角或检查碰撞；当前只通过隔离仿真，
新设备仍需真机验收。

物理按钮始终优先：接管时硬件层立即停止写指令、停用运动控制器并终止旧任务。
按钮释放后，新显式控制请求从当前姿态恢复；旧轨迹不继续。
退出 launch 清理所有本次创建的节点，保留电机位置保持，不切换零力拖动。
退出后没有上位机补偿更新或反馈监测。

## 目录与开发

| 目录 | 职责 |
| --- | --- |
| `config/` | 机器人配置、标准控制器参数、增益 profile、标定 |
| `include/`、`src/` | C++ `hardware_interface::SystemInterface` 插件 |
| `launch/` | 标准控制统一入口与独立 Dashboard／原生诊断入口 |
| `piper_control/` | 应用适配、规划、工具坐标、Dashboard、模型资源 |
| `vendor/Piper_workspace/src/` | 现有原生驱动库、消息与标定包，保留来源 |
| `tests/` | 单元、标准控制器集成与私有虚拟 CAN 测试 |
| `scripts/`、`tools/` | 构建、依赖安装与显式诊断工具 |
| `docs/` | 接口契约、部署和验证边界 |

旧 Python 执行器与 `driver.launch.py` 暂保留用于已有实验回归；
它们不在新版 `control.launch.py` 的运动链路内，也不能与新硬件插件同时占用 CAN。
`python -m piper_control` 仍为旧实验入口，新开发统一使用上面的 launch 和标准接口。

默认 `sim` 是用于控制接口验证的确定性伺服模型，不是工位物理数字孪生。
旧 PyBullet 仿真保留在实验回归入口；硬件成功只能由真机反馈证明。
默认标定来源于原 can1 设备，其他机械臂应提供自身标定。

[配置](config/README.md) · [ros2_control](docs/ros2-control.md) ·
[应用 API](docs/api.md) · [USB-CAN](docs/usb-can-setup.md) · [验证范围](docs/validation.md)


## 命名 TCP 配置

默认工作点为机械臂末端法兰安装参考（Piper `link6`，Nero `link7`），偏移为零。
在机器人 YAML 的 `tcp` 块定义多个工作点；通过 `configure_frames(tcp=..., revision=...)`
在停稳后选择或修改。URDF 只描述机械结构。Dashboard 的“TCP 配置”支持编辑、切换
和导出；运行时更新不自动覆盖启动文件。协议见机器人工具库 `docs/tcp-configuration.md`。


### MIT gravity allocation

An optional control-profile `gravity_position_fraction` contains six finite fractions in `[0, 1]`, defaulting to all ones. It is fixed when the controller is constructed and applies only to MIT control. Each fraction selects how much model gravity is folded into the position target; the remainder, including position-offset clipping residuals, stays in feedforward torque. Zero stiffness or damping retains the existing torque fallback. The total requested model gravity is unchanged.

The diagnostic `fixed_target_torque_probe` profile accepts `joint: 3` with
`amplitude_nm` in `[0.05, 1.0]`, or `joint: 4` with amplitude in `[0.05, 0.3]`.
The legacy `j4_amplitude_nm` form remains supported; the forms cannot be mixed.
J3 supports only the finite signed quintic waveform; the optional `sine_3_5_7`
waveform remains J4-only. The target must stay fixed under explicit analytic
trajectory ownership. Startup and enabling do not start a probe. Other motion
corrections must be disabled; loss of ownership, stale feedback, target changes,
or the independent joint envelope clears the diagnostic force. This mode is for
bounded identification and does not establish motion accuracy or physical torque
calibration.

J4 also supports the explicit diagnostic waveforms `signed_quintic_carrier40`
and `signed_quintic_carrier20` (40 or 20 Hz respectively):
the same 15-second signed waveform plus a fixed 0.2 Nm carrier. The carrier
fades in over 0.5–0.75 seconds and out over 12.5–12.75 seconds, using quintic
ramps; the combined request is at most 0.5 Nm. Its rate is bounded by 55 Nm/s
at 40 Hz and 30 Nm/s at 20 Hz.
It requires at least three controller writes per carrier cycle. It retains the
10 mrad position envelope and the J4 oscillatory-probe speed bound of 0.35 rad/s.
The carrier, base request and total request clear together on completion,
cancellation or any fault. This is a fixed-target friction diagnostic, not a
trajectory compensation option; selecting the profile alone produces no force.

The J4-only `sine3_amplitude_ladder` diagnostic keeps one nominal target and one
ownership epoch for five six-cycle 3 Hz bursts. Their amplitudes are one-third,
two-thirds, full, two-thirds and one-third of the configured amplitude (maximum
0.3 Nm). Bursts start at 1, 3.5, 6, 8.5 and 11 seconds, each with one-cycle
quintic fades; the remaining time through 15 seconds is zero. This compares
amplitude and friction history without controller restarts. The request rate
is bounded by 8 Nm/s; the existing position, velocity, freshness and clearing
checks still apply. A completed diagnostic is not motion accuracy validation.

Nondefault profiles publish `gravity_position_fraction` and the native model contribution `gravity_torque_nm` in hardware state. Stopping clears motion-specific torque while retaining gravity support through the configured allocation. These are command/model quantities, not independent force measurements. Protocol quantization and firmware response can make routes physically different; selecting a fraction does not calibrate torque scale or verify accuracy. Configuration load does not enable or move hardware.

The optional `joint_velocity_feedback` diagnostic remains disabled by default.
Explicit configurations allow gain up to 4 Nm·s/rad, output up to 0.3 Nm and
slew up to 40 Nm/s, independently bounded on each joint. These are experimental
software envelopes, not actuator ratings. The last successful reference at each
motor receive time, source freshness, position envelope and reset on invalid
input or loss of tracking remain required. Aggregate frozen-input energy replay
does not establish closed-loop stability; each hardware configuration needs its
own finite-path observation and stopping evidence.

Optional `motion_spatial_torque.j3_filter` overrides the common filter for J3 only (0.001–0.1 s). J3 has a bounded experimental slew of at most 60 Nm/s and unchanged 0.3 Nm amplitude; other axes retain the 0.01 s filter floor and 2 Nm/s slew. Defaults and the reference-only claim/reset behavior are unchanged. These are software experiment limits, not actuator ratings or accuracy guarantees.

The J4-only `sine_7_10_12` fixed-target diagnostic adds twelve cycles at each
of 7, 10 and 12 Hz, one-cycle quintic fades and one-second dwells. It retains
15 s total duration, immutable nominal position, the existing joint/source/stop
checks, and a 30 Nm/s analytic waveform envelope. It is disabled by default;
startup or enable alone never starts it. The intended finite 0.2 Nm experiment
uses complete successful-write history and raw CAN, since public snapshots can
alias these frequencies. It is not a general motion controller or accuracy pass.

For a configured fixed probe, the application accepts only two identical
zero-velocity trajectory points at 0 and 18 s. It first activates the standard
controller and confirms the native captured reference in two consecutive
successful writes from that ownership interval, before excitation begins.
A capture may differ from the earlier requested hold by at most one motor
position code per axis and 0.75 mm combined model TCP displacement. The
application returns both requested and captured positions in
`fixed_target_probe_handoff` and submits the captured constant reference.
The native immutable-reference check is unchanged. Stale evidence, a changed
ownership epoch, nonzero excitation, a nonconstant request or a failed capture
stops and releases through the existing control path. General trajectories and
profiles without this diagnostic are unaffected.

For the finite J4 `sine_7_10_12` diagnostic only, `input_route: position` can
compare the MIT input paths: Kp must be exactly 96 and the equivalent force
amplitude at most 0.2 Nm. The forcing is added as `force / 96` to the native
position input, with no copy in the force field. The nominal action reference
remains fixed, while successful-write history explicitly records the route and
input offset. The whole offset envelope must remain inside joint limits.
Cancellation, faults and ownership loss clear both requests and offsets. The
default route stays `torque`; no general motion compensation is enabled by this
experiment. Equivalent requested force is not calibrated physical torque, and
position-field quantization must be included in the comparison.

`joint_velocity_feedback.j4_phase_lead` optionally supplies `zero_time` and
`pole_time` for one causal lead stage before the existing error filter. It is
restricted to a 5 ms or slower pole, at most 30 ms zero and gain ratio 6, with
feedback gain at most 0.5, force at most 0.08 Nm and slew at most 10 Nm/s.
The default omits this stage. Invalid input, source age, reference alignment,
tracking loss and stop reset its stored state as well as the output.
A narrow fixed-target comparison permits only J4 gain 0.2, cap 0.08, slew 10,
filter 3 ms, age 12 ms and lead 30/5 ms, with Kp96/D1.5 and the 0.2 Nm
`sine_7_10_12` torque-field waveform. All other correction exclusions remain.
These are experiment bounds; delayed energy replay does not establish stability.
