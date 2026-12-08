# 首次接入 USB-CAN

本文面向 Ubuntu 22.04 / Linux SocketCAN。首次在一台电脑上接入转换器，先完成
系统接口配置，再启动 Piper。转换器驱动、接口命名和波特率属于电脑／工位部署；
`piper_control` 通过配置中的 `can_port` 打开已经存在且启用的接口。
`source install/setup.bash` 只加载软件环境，不安装 USB 驱动，也不配置 CAN 接口。

以下步骤用于首次配置、尚无控制进程使用的接口。修改名称、波特率或重插转换器会
中断该总线通信；已有机器人在保持时应安排停机维护。结束 control launch 后原生
驱动仍可能继续保持，不能据此认定接口已经空闲。

## 1. 安装工具并确认驱动

```bash
sudo apt update
sudo apt install iproute2 usbutils udev can-utils
lsusb
ip -details link show type can
```

插入转换器后，预期能看到一个新的 CAN 网络接口，例如 `can0`。这个名称由系统
枚举产生，不表示连接的是 Piper。多个转换器并存时，对照插入前后的接口列表、
USB 插口和接线标签，确定本次配置的接口，不根据编号大小猜测。

当前所用的 candleLight 固件转换器使用内核 `gs_usb` 驱动，通常会自动加载。
仅当设备确实使用该驱动且没有出现 CAN 接口时，检查：

```bash
sudo modprobe gs_usb
sudo journalctl -k -n 80 --no-pager
ip -details link show type can
```

换其他型号时，按厂商 Linux 文档确认其 SocketCAN 驱动，不统一套用 `gs_usb`。
若设备只出现 `/dev/ttyUSB*` 或 `/dev/ttyACM*`，它可能使用 SLCAN，需要按厂商
协议通过串口桥接创建 CAN 接口；串口名不能直接填入 `can_port`。只支持私有 SDK
而不提供 SocketCAN 的设备，当前驱动不能直接使用。

转换器还需支持 Piper 所用的经典 CAN、1 Mbps，并验证实际吞吐与延迟；原生驱动
的部分接管功能还依赖内核时间戳和发送回显。接口出现不等于控制功能全部兼容。

## 2. 记录接口身份，设置固定名称

先把下例的 `can0` 换成本次确认的接口：

```bash
piper_can_iface=can0
udevadm info --query=property --path="/sys/class/net/$piper_can_iface"
readlink -f "/sys/class/net/$piper_can_iface/device"
```

记录输出中的 `ID_PATH`（USB 拓扑路径）、可用的 `ID_SERIAL_SHORT`（转换器序列号）
和驱动信息。转换器序列号不是机械臂序列号。设备绑定记录归具体工位配置，不把
某台电脑的路径或转换器序列号写成通用机器人模块的默认值。

工位固定插口时，推荐按 `ID_PATH` 命名为 `can_piper`，避免依赖 `can0/can1` 的顺序。
创建本机文件：

```bash
sudo mkdir -p /etc/systemd/network
sudoedit /etc/systemd/network/10-piper-can.link
```

写入以下内容，将占位符替换为刚才完整的 `ID_PATH`：

```ini
[Match]
Type=can
Path=REPLACE_WITH_ID_PATH

[Link]
NamePolicy=
Name=can_piper
```

若需要跟随同一个转换器在不同 USB 插口间移动，可将 `Path=...` 替换为
`Property=ID_SERIAL_SHORT=REPLACE_WITH_ADAPTER_SERIAL`，前提是该属性实际存在且唯一。
两种匹配方式按部署需求选一种；同时写入会要求两者都匹配。
多通道转换器还要核对通道对应关系，不能让一条规则给多个接口分配同一个名称。

```bash
sudo udevadm control --reload
```

仅重新插入正在配置的空闲转换器，让新规则生效，然后核对：

```bash
ip -details link show can_piper
udevadm info --query=property --path=/sys/class/net/can_piper
piper_can_iface=can_piper
```

`.link` 由 udev 应用，不要求启用 `systemd-networkd`。它只负责命名，不设置波特率。
名称应唯一且不超过 15 个字符；多臂可用 `can_piper_left`、`can_piper_right`。
如果没有重命名，后续继续使用步骤 2 中实际的 `piper_can_iface`。

## 3. 设置 1 Mbps 并启用接口

核对转换器与机械臂接头定义，连接 CAN_H、CAN_L 以及设备要求的参考地；按总线
布线要求配置两端终端电阻，不因换转换器而重复增加已有终端电阻。
在尚未启动机器人驱动的接口上执行：

```bash
sudo ip link set dev "$piper_can_iface" down
sudo ip link set dev "$piper_can_iface" type can bitrate 1000000 restart-ms 0
sudo ip link set dev "$piper_can_iface" up
ip -details -statistics link show dev "$piper_can_iface"
```

检查接口包含 `UP`、`bitrate 1000000`，且没有持续增加的总线错误。
`can state ERROR-ACTIVE` 是 CAN 的正常状态名称，不表示已经发生故障；
`ERROR-PASSIVE`、`BUS-OFF` 则需要检查波特率、接线、终端电阻和设备供电。
这里关闭自动 bus-off 重启；恢复通信不会自动恢复机器人运动。

上述 `ip link` 设置通常会在重启或拔插后丢失。固定名称仍可由 `.link` 恢复，
但启用接口的步骤需要重新执行，或交给工位现有网络管理服务完成。

若工位已经使用 `systemd-networkd`，可创建 `/etc/systemd/network/20-piper-can.network`：

```ini
[Match]
Name=can_piper

[Link]
RequiredForOnline=no

[Network]
LinkLocalAddressing=no

[CAN]
BitRate=1000000
RestartSec=0
```

在接口空闲时运行 `sudo networkctl reload` 和 `sudo networkctl reconfigure can_piper`，
并再次用 `ip -details link show can_piper` 核对。重启后也应检查名称、UP 和波特率。
使用 NetworkManager 或其他管理服务的电脑，由原部署配置管理这个接口，或保留
手动启用步骤；不要为了此示例切换整台电脑的网络管理服务，也不要让两个服务
同时管理该 CAN 接口。

## 4. 检查接收，再绑定机器人配置

机械臂上电后，可先有限时地接收反馈，不发送控制帧：

```bash
timeout 3s candump "$piper_can_iface"
```

到期返回码 124 是 `timeout` 的正常结束结果。需要 Piper 字段解码时，在
`piper_control` 仓库根目录运行：

```bash
python3 tools/probe_can.py --interface "$piper_can_iface" --duration 2
```

检查 `transmitted_frames` 为 0、接收计数和反馈时效。这个工具只解码已知帧，
不是机器人身份发现器；无反馈也不能直接断定接错设备，机械臂可能未上电、
波特率不匹配或没有主动发送周期反馈。不要用发送运动命令的方式寻找接口。
当前版本仍需根据已确认的接线选择接口，不会自动从多个 CAN 接口中找到 Piper。

同一机械臂更换转换器时，可以复制完整配置到本地目录：

```bash
mkdir -p config/local
cp config/piper.yaml config/local/piper.yaml
```

编辑 `config/local/piper.yaml`，更新以下字段，保留其余设置：

```yaml
id: piper
namespace: /piper
can_port: can_piper
gravity_config: ../calibration/arm_2_gravity.yaml
friction_config: ../calibration/arm_2_friction.yaml
```

如果没有固定命名，就把 `can_port` 改为本次确认的实际接口名。标定文件路径相对
YAML 所在目录解析，上例因复制到 `local/` 而增加 `../`。这里沿用的是同一机械臂
的标定；另一台机械臂需要自己的配置和标定，不能只替换接口名。

## 5. 使用正常 launch

完成上面的电脑配置、安装并构建 ROS 包后，加载所在工作空间的环境，再启动：

```bash
source install/setup.bash
ros2 launch piper_control control.launch.py backend:=hardware config:=config/local/piper.yaml dashboard_port:=8090
```

上例相对路径以当前目录为准；从其他目录启动时，传对应配置路径，并 source
实际工作空间的 setup。省略 `config` 会读取默认 `config/piper.yaml`，不会自动选择
刚创建的本地文件。该硬件 launch 会启动或复用原生驱动并使能保持；前面的接口
配置与被动接收检查不会执行这一步。省略 `dashboard_port` 则只启动机械臂节点。

ROS domain 由工位提供。多个机器人分别配置唯一的 `id`、`namespace`、`can_port`，
即使它们使用同型号转换器，也不能共享一个默认接口名。

## 更换转换器与排查

| 情况 | 处理 |
| --- | --- |
| USB 可见，但没有 CAN 接口 | 检查设备固件、对应 Linux 驱动、内核日志；串口型先按厂商方法桥接 |
| `Operation not permitted` | 用 sudo 执行系统接口配置；不需要为此用 sudo 启动整个 ROS 控制器 |
| `Device or resource busy` | 波特率修改需要接口 DOWN；先确认没有控制器使用，不能中断正在保持的机器人 |
| 重插后名称仍是 `can0` | 核对 `.link` 匹配属性、文件优先级、名称冲突；重新读取 udev 属性 |
| 更换转换器，保留原 USB 插口 | 重新确认驱动与 `ID_PATH`；USB 拓扑或设备接口结构变化时更新命名规则 |
| 按转换器序列号绑定后换了转换器 | 更新序列号规则，再核对实际接线；旧序列号不会自动迁移 |
| CAN 接口 UP，但无反馈或驱动报接收超时 | 检查供电、接线、1 Mbps、终端电阻及周期反馈状态；不要把“接口存在”当作机器人就绪 |
| 多个接口均有类似反馈 | CAN ID 和固件版本不能唯一标识机械臂；按工位接线绑定，当前没有自动唯一身份识别 |

本文命令和 systemd 配置项已按 Ubuntu 22.04 的工具及当前代码核对。实际电脑的
固定命名、拔插和开机自动配置需在首次部署时验证；本次文档修改未重配运行中的接口。
