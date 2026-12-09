# Piper Control

AgileX Piper X 的 ROS 2 Humble / `ros2_control` 控制模块。
`controller_manager` 在 C++ 中执行 200 Hz 读、控制器更新和写循环；
硬件插件直接调用仓库已有的 CAN、重力补偿和物理拖动控制库。
Dashboard 是 ROS 客户端，关闭网页不会关闭机械臂控制器。
模块不设置 ROS domain；由调用方或工位设置，多臂用 namespace 区分。

## 构建与启动

第一次接入 USB-CAN，按 [USB-CAN 首次配置](docs/usb-can-setup.md) 配置驱动、
接口名称和 1 Mbps 波特率，再填写 `config/piper.yaml` 的 `can_port`。
原生 CAN 驱动库仍保留在 vendor 中；新版 launch 不再启动独立原生驱动进程。

安装 Python 依赖及公共 `robot_application_toolkit` ROS 包后，安装标准控制依赖：

```bash
sudo apt install ros-humble-controller-manager ros-humble-joint-trajectory-controller \
  ros-humble-joint-state-broadcaster ros-humble-forward-command-controller \
  ros-humble-ros2controlcli ros-humble-control-msgs ros-humble-robot-state-publisher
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
