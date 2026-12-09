# 仓库结构与配置入口

仓库根目录同时是 Python 项目与 ROS 包入口；公共 launch 位于 `launch/`，
设备配置集中于 `config/`，模型位于 `piper_control/assets/model/`。
日常启动见 [README](../README.md)，首次电脑配置见 [USB-CAN](usb-can-setup.md)。

## 当前入口

- `control.launch.py`：ros2_control 统一入口，默认仿真；hardware 插件直接调用原生 CAN 库。
- `dashboard_port`：可选网页端口；控制器默认纯 ROS，无 HTTP 控制端口。
- `dashboard.launch.py`：单独连接已有控制器的 ROS 网页客户端。
- `driver.launch.py`：原生调试入口；`startup_mode:=observe` 仅接收反馈。
- `config:=FILE`：默认 `config/piper.yaml`，原生与上层接口共用同一配置和 namespace。
- `scripts/build_ros.sh`：唯一模块构建脚本，输出到根目录 build/install/log。
- `scripts/env.sh`：可选环境入口，仍供工位加载依赖环境使用，不设置 ROS domain。

硬件 namespace 必须与配置一致；多臂分别提供 id、namespace、CAN 接口，网页按需
使用不同端口。仿真允许 namespace 覆盖。显式配置无效时报错，不回退选择另一台臂。
原生 FleetConfig 兼容目录输入，供原生工具和测试使用。

## 安装与资源

源码、colcon 和 wheel 共用根目录配置。Python 入口按源码、wheel 元数据和 ament
share 定位资源，不依赖当前目录。ROS launch 的源码定位仅用于寻找可选开发解释器；
源码不可用时可指定 Python，配置仍取自安装包。`config/local/` 不进入发行包。
实例配置不依赖 PIPER_WORKSPACE；显式原生 config_file 也不依赖 PIPER_CONFIG_DIR。

`calibration/arm_2_*.yaml` 保留标定来源名称，不决定运行身份。它们仅适用于原设备；
另一台机械臂应提供自己的标定。`gripper_with_wrench.urdf` 是默认模型，
`/robot/model.urdf` 是服务地址，按所选末端提供对应文件，无需重复模型副本。

原生驱动、模型与标定包保留在 vendor；许可证、上游提交及校验清单保留。
已应用的历史补丁可从 Git 历史查看，不再作为待执行安装步骤发布。

## 生命周期与开发文件

默认 launch 不使能；通过 ROS 或网页显式使能后才能激活运动控制器。
退出时 controller_manager 停用控制器并关闭硬件插件，保留 MIT 位置保持和使能，
不自动进入拖动。新版没有外部原生驱动附着模式，CAN 由插件独占。
物理按钮始终优先；Dashboard 退出不关闭控制器，控制权到期仍由控制器处理。

`tools/` 保留被动 CAN 诊断和离线分析；运动由 ROS 客户端按当前现场计划显式提交。
旧 HTTP 专用 SDK、固定运动示例和现场录制／批量运动脚本已移除。通用客户端使用
`robot_application_toolkit.ros_state.RosRobotClient`；旧 HTTP 服务仍可显式启用，
它与 Dashboard 请求校验共享实现，不是无用代码。

运行记录放在忽略的 `.runtime/` 或操作者指定目录。旧报告、截图、现场路径清单、
旧工作空间兼容链接与嵌套构建产物不作为当前源文件保留。
当前验证范围和历史文件查阅方法见 [验证说明](validation.md)。
