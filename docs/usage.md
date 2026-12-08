> 默认控制器和 Dashboard 使用 ROS。下文 HTTP SDK 示例须显式启动兼容 API：
> `python -m piper_control --http-port 8088 --ros`。普通 launch 无需控制 HTTP 端口。

# 控制接口与诊断工具

以下命令从仓库根目录执行；构建和 launch 入口见 [README](../README.md)。

## 上层控制器只使用通用接口

```python
from piper_control.client import RobotClient

with RobotClient("http://127.0.0.1:8088") as robot:
    robot.enable()
    state = robot.state()
    target = state["positions"].copy()
    target[0] += 0.02
    task = robot.trajectory([
        {"positions": target, "time_from_start": 2.0},
        {"positions": state["positions"], "time_from_start": 4.0},
    ], joint_names=state["joint_names"])
    robot.wait(task)  # 以实测反馈判断成功，而不是只等轨迹计时结束
```

换成仿真时只需改服务地址。另一个机器人实现相同后端或网络契约，也能继续使用
这些上层代码。客户端不导入 Piper 驱动，不访问 CAN，不判断机器人型号。

| 功能 | Python | HTTP / WebSocket | ROS 2 |
| --- | --- | --- | --- |
| 同构遥操 | `servo_joints(q)` | `/api/stream/joints`；`/ws/control` type=joints | `sensor_msgs/JointState` → `/piper/servo_joints` |
| 绝对 TCP 跟随 | `servo_pose(pose)` | `/api/stream/tcp`；type=tcp | `geometry_msgs/PoseStamped` → `/piper/servo_pose` |
| SpaceMouse 速度 | `servo_twist(v,w,frame)` | `/api/stream/twist`；type=twist | `geometry_msgs/TwistStamped` → `/piper/servo_twist` |
| 外部关节轨迹 | `trajectory(points,names)` | `/api/trajectory` | `control_msgs/FollowJointTrajectory` action |
| 关节/直线/圆弧 | `movej` / `movel` / `movec` | `/api/movej` / `movel` / `movec` | 同一控制器，可由 HTTP/Python 提交 |
| 实时状态 | `state()` | `/api/state`；`/ws/state` | `/piper/joint_states`、`tcp_pose`、`state` |
| 使能/停止/失能 | `enable` / `stop` / `disable` | 同名 `/api/` 端点 | `/piper/enable`、`stop` 服务 |

使用 REP-103 的 SI 单位：m、rad、rad/s、Nm；姿态四元数为 `[x,y,z,w]`，TCP
位姿在 `base_link` 系表达。默认 TCP 为原驱动法兰沿 z 偏移 0.16 m，可通过
`--tcp-offset x y z`、`--tcp-orientation qx qy qz qw` 更改。这是配置值，不能代替
实际工具标定。完整契约、错误及支持的 ROS action 字段见 [接口文档](api.md)。

实时输入示例：

```bash
python examples/stream.py --url http://127.0.0.1:8088 --mode joints
python examples/stream.py --url http://127.0.0.1:8088 --mode twist
python examples/trajectory.py --url http://127.0.0.1:8088
```

例子中的信号可替换为主臂关节或 SpaceMouse 轴值。驱动补偿内环为 200 Hz；上层
建议使用 ROS 或持续 WebSocket，以 50–100 Hz 发送最新输入。HTTP/Python 网络层
不是硬实时控制系统。dashboard 是同一接口的客户端，和上层控制器共享指令入口。

## 执行语义与参数

- 关节限位、惯性和三维模型来自同一套 URDF。笛卡尔轨迹在执行前完成全路径采样
  逆解、分支连续性及速度检查；上层到达时间不会被静默改写。
- 默认关闭软件关节速度上限，`movej` 和 Dashboard 关节运动默认时间为 `0`：
  下一个控制周期直接下发完整目标角度，目标速度为零，不生成位置插值。
  实际移动速度由电机闭环、阻抗参数和固件决定，零时长不表示机械臂立即到位。
  在参数页给各关节填入正数可启用目标速度上限，留空关闭；API 对应
  `motion.joint_velocity` 的逐轴 `null`。`--max-velocity` 可在启动时统一启用上限。
  启用的上限不超过对应 URDF 值，但关闭后不再隐式套用 URDF 速度上限。
  零时长请求若涉及启用上限的关节，会按上限生成五次插值并返回实际规划时长；
  明确指定正时长时保留插值，超出已启用的上限则拒绝。上限约束目标轨迹，
  不保证实际反馈速度；详见 [直接关节目标](direct-joint-target.md)。
- 新轨迹与实时流从最后下发的位置目标接续，避免静态跟踪误差变成目标跳变。
  定时轨迹和全轴限速实时流停止时保持最后目标并将目标速度归零；直接目标的
  停止、超时、租约中断和正常退出会捕获当前位置保持，结束对旧目标的追踪。
  实时流默认超时
  `0.2 s`，使用 `--stream-timeout` 配置。
  反馈中断或硬件报错会中止任务。停止后新输入可重新开始，生产者应停止旧流。
- 默认要求终点误差不超过 `0.01 rad`，所有关节速度不超过 `0.02 rad/s`，并连续
  保持 `0.15 s` 才报告成功。轨迹结束后最多等 `5 s`；分别用 `--goal-tolerance`、
  `--goal-velocity-tolerance`、`--goal-settle-time`、`--goal-timeout` 调整。
  速度反馈无效或未稳定会报告 `aborted`。到位后等待速度稳定期间冻结位置积分修正；
  若误差再次超出位置容差，允许有界修正继续收敛。
- 默认 [位置控制 profile](config/profiles/position_control.yaml) 调整 J1–J4 的
  kp/kd，并以 `friction_scale=0` 关闭摩擦前馈，改善原柔顺参数的稳态误差与低速
  黏滑。J4 基础 `kp=32`、`kd=0.53`，替换会在本机保持时振荡的旧值 `64/2.12`。
  默认 profile 随服务启动加载；重力补偿和自适应刚度仍使用原设置，所有覆盖仅在
  运行时应用，不改臂配置、模型或标定文件。`--control-profile source` 恢复原增益和所选臂的摩擦补偿比例
  （当前 `arm_2` 为 `0.88`）。自定义 YAML 同样适用于真机与仿真，关闭摩擦前馈
  不会移除仿真中的物理摩擦负载。具体参数及遥测字段见 [真机文档](hardware.md)。
- 正常退出 API 持续使用 MIT 固定目标保持，不切换固件运动模式。新驱动可自行
  保持超时目标；未修改的旧驱动由独立 ROS 保持进程接管，重启 API 后交回控制。
  保留底层驱动，显式失能不同于保持，见 [真机文档](hardware.md)。

默认服务仅绑定本机，无身份认证；外部网络部署需要自己的访问控制。该项目不做
环境碰撞规划或接触力安全判定。仿真复用物理参数与标定，但没有完整电机、静摩擦
锁止、CAN 延迟或接触辨识模型，见 [仿真文档](simulation.md)。

显式局部保持参考及其停止、清除和重连语义见 [保持参考](hold-reference.md)。
该实验保留执行器目标，不改变实测反馈，也不授予运动精度验收。

物理按钮接管、退出后的恢复与 ROS 命令代次规则见 [物理按钮优先接管](physical-teach.md)。

## 验证与仓库结构

```bash
source scripts/env.sh
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest -q

# 会通过公开接口实际运动：约 0.02 rad 关节目标、微小 TCP 路径和实时流。
python tools/acceptance.py --url http://127.0.0.1:8088 \
  --output .runtime/hardware-acceptance.json

# 静止验收：仅接收 CAN，不发送帧；应在机器人已经保持目标时运行
python tools/diagnose_hold.py --can can1 --seconds 15 \
  --output .runtime/hold.json --max-speed-rms 0.01 --max-current-ac-rms 0.02
# 如需同时采音，在上一命令加 --audio .runtime/hold.wav

# 短时原始总线检查
python tools/probe_can.py --interface can1 --duration 2

# TCP 质量记录（会实际运动）；相机工具可用 pip install -e '.[diagnostics]' 安装
python tools/record_tcp_motion.py --case line_z --distance .03 --speed .02 \
  --out .runtime/tcp-check
python tools/analyze_tcp_camera.py .runtime/tcp-check
python tools/analyze_tcp_timing.py .runtime/tcp-check

# 本机 BRIO 以原生 1920x1080 采集，保存工具附近区域，保留约 60 fps
python tools/record_tcp_motion.py --case line_z --distance .02 --speed .02 \
  --camera-focus 10 --camera-resolution 1920 1080 --camera-roi 300 420 1000 660 \
  --post-motion-seconds 5 --out .runtime/tcp-hd-check
python tools/stabilize_tcp_camera.py .runtime/tcp-hd-check
python tools/analyze_tcp_timing.py --camera-data camera-stabilized.npz .runtime/tcp-hd-check

# 本机已经审查过的固定路径；会运动，模型与起始姿态必须匹配清单
python tools/run_tcp_suite.py --manifest docs/tcp-highspeed-suite.json \
  --out .runtime/tcp-repeat --repeats 10
```

重复测试会保留每次运动、原始 CAN、相机和失败记录，超出到位或静止指标时中止
后续批次。停止点按最大两次间距验收 ≤1 mm；多平面清单为
[tcp-orthogonal-suite.json](tcp-orthogonal-suite.json)。固定清单不能代替新环境的路径检查。

相机分析使用本次 BRIO 机位的固定工具区域；换机位后先检查输出的
`camera-tracking-features.jpg`。直线时间律分析不适用于圆弧；相机像素速度不是
经过空间标定的 TCP 速度，记录中的实际到位状态与平顺性应分别检查。
背景校正的像素位移统一归一化到完整 960 像素宽画面；提高采集分辨率不会
改变指标单位。时间律分析读取实际关节参考及 Jacobian，并单独报告完整录像的
速度误差、计划结束 0.5 秒后的补动和最后 0.5 秒稳定性，不能只看计划时段。

验收结果及实测误差见 [验证记录](validation.md)。测试覆盖模型与原驱动一致性、
动力学、直线/圆弧几何、命名关节轨迹、超限/不可达预检查、看门狗、停止、并发
规划失效、HTTP/WebSocket 和真实 ROS action 传输。浏览器测试加载本地 STL 模型，
通过真实仿真 API 操作关节、直线和圆弧。

静止诊断检查每个关节的采样完整性、速度 RMS、电流交流 RMS 及位置变化；缺帧会
失败，不会把没有数据当成零振动。上述阈值是本台机器、本次姿态的实测验收门槛，
不代表通用安全保证。可选音频报告 80–84 Hz 数字功率 dBFS，未经声压或时延标定。
仿真没有复现固件高频动态，仿真通过不能证明真机保持稳定。

原始代码、模型和前端依赖保留各自许可证与来源，见
[复用清单](../vendor/Piper_workspace/README.md) 和模型目录说明。Dashboard 布局参考
[ur15_crisp](https://github.com/yizhongzhang1989/ur15_crisp)，界面代码在本仓库实现。
