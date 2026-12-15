# 配置

默认入口是 `piper.yaml`。统一 control launch 接受 `config:=FILE`，并将同一文件传给硬件插件中的原生驱动库；
Python 控制入口使用 `--config FILE`。省略时使用本目录默认文件，安装后使用安装资源。
显式路径相对当前终端目录解析；`gravity_config`、`friction_config` 相对 YAML 目录解析。

- `id`：内部配置身份，默认 `piper`。
- `namespace`：原生与统一 ROS 接口共用，默认 `/piper`。
- `can_port`：Linux SocketCAN 接口名，默认 `can1`，也可使用系统已配置的固定名称。
  首次接入、更换转换器或多接口绑定见 [USB-CAN 首次配置](../docs/usb-can-setup.md)。
  该字段不是 USB 序列号、串口路径或机器人唯一身份。
- `end_effector`、`kp`、`kd`、重力和摩擦参数：沿用驱动配置格式与校验。
- `ros2_controllers.yaml`：标准控制器参数；可用 `controllers:=FILE` 覆盖，保留控制器名称。
- `profiles/`：默认 position_control 的增益与补偿；tcp_tracking 仅供旧 Python 实验入口。arm_2_native_fixed 和 arm_2_native 使用[原生增益码与刚度比例](../docs/native-impedance.md)。arm_2_precision 和 arm_2_line 是[实例精度配置](../docs/precision-mit.md)，不得用于未核对的新设备。
- `calibration/`：已保存的设备模型。arm_2 文件名记录原始标定来源，不决定运行身份。
- `examples/arms/`：原生多臂格式示例和测试数据，不会自动启动这些设备。
- `local/`：忽略的本机试验配置。

多臂复制 `piper.yaml` 并修改 id、namespace、can_port；统一 launch 只需指定一次文件。
如把文件移到其他目录，应同时调整标定相对路径。不要给新机械臂直接沿用旧标定。
ROS_DOMAIN_ID 不写入机械臂配置，由工位统一设置。

旧 `workspace`、`arm` 和 `--arm-config` 入口由 `config` 替代。


Optional MIT diagnostic torque excitation can be configured through a control
profile as `reference_torque_dither` with exactly five fields: six `amplitudes`
in Nm (each 0–0.1), `frequency` in Hz (20–40), `velocity_scale` in rad/s
(0.005–0.05), `onset_time` in seconds (0.02–0.1), and `torque_rate` in Nm/s
(1–30). It requires the bounded analytic velocity interface. Omission disables
the feature; loading a profile never enables the arm. The carrier is gated by
reference motion, starts at zero, and resets on stationary reference, invalid
sampling intervals, stop, fault or loss of trajectory ownership. State includes
its configured bounds and current `request_nm`; this is an experimental input,
not a physical velocity limit or an accuracy guarantee.

### CPV 实验的逐轴前馈与发送间隔

显式 `firmware_cpv_extended_diagnostics` 配置可在
`firmware_position_velocity_lead.axis_scale` 提供六个 `[0,1]` 系数；默认均为 1。
每轴系数乘在已调度的时间提前量上，因此速度项按该系数缩放，加速度项按其平方缩放。
补偿幅值、变化率、位置提前量及停止时清零条件继续适用。

`firmware_position_minimum_write_interval` 默认 0.0045 秒。仅显式扩展 CPV
诊断允许设为 0.0035–0.0045 秒，用于在已核算总线负载的 200 Hz 实验中保留抖动更新。
这是目标批次的最小间隔，不改变控制器频率，不会补发过期目标。看门狗、控制权和
故障检查在每次更新执行，只有目标写入合并；发布状态保存实际配置和成功写入历史。
该设置及隔离模拟测试不代表真机稳定性、精度或速度验收。
