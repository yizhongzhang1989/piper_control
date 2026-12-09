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
- `profiles/`：默认 position_control 的增益与补偿；tcp_tracking 仅供旧 Python 实验入口。
- `calibration/`：已保存的设备模型。arm_2 文件名记录原始标定来源，不决定运行身份。
- `examples/arms/`：原生多臂格式示例和测试数据，不会自动启动这些设备。
- `local/`：忽略的本机试验配置。

多臂复制 `piper.yaml` 并修改 id、namespace、can_port；统一 launch 只需指定一次文件。
如把文件移到其他目录，应同时调整标定相对路径。不要给新机械臂直接沿用旧标定。
ROS_DOMAIN_ID 不写入机械臂配置，由工位统一设置。

旧 `workspace`、`arm` 和 `--arm-config` 入口由 `config` 替代。
