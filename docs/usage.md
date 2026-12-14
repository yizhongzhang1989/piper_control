# 控制接口与诊断工具

构建和 launch 见 [README](../README.md)，首次设备接入见 [USB-CAN](usb-can-setup.md)。
默认使用 ROS，客户端来自公共 robot_application_toolkit，不在 Piper 仓库重复维护 SDK。
默认运动由标准 ros2_control 控制器执行，接口与迁移范围见 [ros2_control](ros2-control.md)。

## 上层控制器

只读连接不会申请控制权或使能电机：

```python
from robot_application_toolkit.ros_state import RosRobotClient

with RosRobotClient(namespace="/piper") as robot:
    info = robot.info()
    state = robot.state()
    print(info["joint_names"], state["positions"])
```

显式运动示例及停止、到位、租约语义见 [API](api.md)。命令事务使用 `/piper/control`，
状态使用 `/piper/state`；客户端继承调用方 DDS 环境。运动、参数、坐标与恢复均由
同一控制器处理，不区分 Dashboard 或其他指令来源。

| 功能 | 事务操作或 ROS 接口 |
| --- | --- |
| 控制权 | acquire_control / renew_control / release_control |
| 关节、直线、圆弧、轨迹 | movej / movel / movec / trajectory |
| 实时跟随 | servo_joints / servo_pose / servo_twist |
| 状态 | `/piper/state`、joint_states、tcp_pose |
| 停止 | stop；兼容 `/piper/stop` 服务 |
| 参数、坐标、标定 | settings / configure_settings、frames / configure_frames、calibration 等事务 |

兼容事务入口校验控制租约；标准 action/topic 本身不携带令牌，以 controller_manager
资源互斥和硬件门控为边界，由受信 DDS 内的应用协调发布者。
长时间生产者必须续租；关闭连接不等于停止，未知结果不得自动重试或切换传输。

ROS 使用 m、rad、s、Nm 与 xyzw 四元数。默认 TCP 是配置参考，不是实物工具尖端
标定。关节默认时长 0，速度上限可选；正时长生成插值，实测到位才报告成功。
默认到位阈值及可选实验能力见 [API](api.md)、[直接目标](direct-joint-target.md)。
模型、控制 profile 和估算反馈的边界见 [硬件](hardware.md)、[仿真](simulation.md)。

## 被动与离线工具

以下命令从 Piper 仓库根目录运行。采样输出留在本地运行目录：

```bash
mkdir -p .runtime
python3 tools/probe_can.py --interface can1 --duration 2 --output .runtime/can-observation.json
python tools/diagnose_hold.py --can can1 --seconds 10 --output .runtime/hold.json
```

采样接口必须改为实际设备；工具只接收 CAN，不发送控制帧。静止诊断检查样本完整性、
速度 RMS、电流交流 RMS 和位置变化；缺失数据不会被当成零运动。

`tools/analyze_tcp_performance.py`、`analyze_tcp_repeatability.py`、`analyze_tcp_timing.py`
分析已有记录；`analyze_tcp_stop_images.py` 用于离线比较停稳图像。运行前使用各工具的 `--help`
或源码中的参数说明，核对输入记录格式、相机区域和时间来源。相机像素速度不是
经过空间标定的 TCP 速度，FK 误差也不是独立绝对精度计量。

旧自动使能验收脚本、依赖固定 BRIO 区域与旧记录格式的投影和跟踪脚本、固定相机录制脚本和现场高速批量运动清单已移除。
新工位的运动和采集计划应由工位提供，显式使用 ROS 控制权、互锁、停止和恢复。

## HTTP 兼容接口

仅旧客户端需要时显式启动 `python -m piper_control --http-port 8088 --ros`。
REST / WebSocket 请求格式见 [API](api.md)。需要 HTTP Python 客户端时使用公共
`robot_application_toolkit.client.RobotClient`，并显式取得和续约控制权。
Dashboard 后台不使用这个 HTTP 兼容服务。

## 验证与来源

测试命令、实物范围、历史记录查阅见 [验证说明](validation.md)。
原生包和模型保持各自许可证与来源，见 [复用清单](../vendor/Piper_workspace/README.md)。
