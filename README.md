# Piper Control

AgileX Piper X 控制器：原生 CAN 驱动、统一控制服务和独立 Dashboard。
控制服务支持真机与动力学仿真，默认提供 ROS 2 接口，Dashboard 后台直接通过 ROS 控制机器人。
模块不设置 ROS domain；由调用方或工位统一指定。

## 启动

第一次在电脑上接入 USB-CAN，先完成 [USB-CAN 首次配置](docs/usb-can-setup.md)：
确认驱动和接口、设置固定名称、启用 1 Mbps，再将接口名写入 `can_port`。
这些是电脑／工位部署步骤；普通 launch 不负责安装驱动或自动识别转换器后面的机器人。

已安装 Python 依赖、ROS 2 Humble、`control_msgs` 和公共
`robot_application_toolkit` ROS 包后，构建一次：

```bash
bash scripts/build_ros.sh
source install/setup.bash
```

仿真（默认失能），可选启动网页：

```bash
ros2 launch piper_control control.launch.py dashboard_port:=8090
```

真机只需一个终端、一条 launch；默认不启动网页：

```bash
source install/setup.bash
ros2 launch piper_control control.launch.py backend:=hardware
```

需要网页时指定端口：

```bash
ros2 launch piper_control control.launch.py backend:=hardware dashboard_port:=8090
```

该入口先取得控制适配器的独占锁，再发现并复用已有原生驱动；没有驱动时启动它，
等待新鲜且一致的反馈后开放控制服务。新驱动会使能机械臂并建立原生保持，不归零。
启动失败返回非零，日志指出原生驱动日志位置，不会把“进程已创建”当作控制就绪。
仿真仍默认失能，不打开 CAN。同一本机 domain/namespace 的重复控制器会在启动新驱动前拒绝。

默认读取根目录 [`config/piper.yaml`](config/piper.yaml)，原生与统一接口均为 `/piper`。
控制器无需 HTTP 端口，网页为 http://127.0.0.1:8090。省略 `dashboard_port` 不启动网页。
不需要 `arm` 或 `workspace` 参数；底层进程继承同一 DDS 环境。

指定其他配置，只需传一次，支持相对路径或绝对路径：

```bash
ros2 launch piper_control control.launch.py backend:=hardware config:=config/right.yaml dashboard_port:=8091
```

多臂各用一份 YAML，设置不同的 `id`、`namespace`、`can_port`；需要网页时再分配不同的 `dashboard_port`。
硬件 namespace 从配置读取；仿真可用 `namespace:=/piper_right` 覆盖。
标定路径相对 YAML 所在目录解析。配置细节见 [config/README.md](config/README.md)。

单独启动网页：

```bash
ros2 launch piper_control dashboard.launch.py dashboard_port:=8090
```

网页后台通过 `/<namespace>/control` ROS 服务发送事务，订阅 `/<namespace>/state`，
不经过控制 HTTP 服务。`config` 或 `namespace` 选择目标机械臂。
浏览器首次操作自动申请控制权，定时续约；关闭页面释放，异常断线到期保持。
读取页面不使能或申请控制权，未知结果不自动重发。退出网页不关闭控制器。

旧 HTTP 服务仅作为显式兼容入口：`python -m piper_control --http-port 8088 --ros`。
普通 launch 无 `port` 参数；网页端口只用于浏览器访问。

结束整个 control launch 会停止控制服务、网页和本次控制器创建的原生驱动。
控制器先停止命令输出，再向自己创建的驱动发送退出信号并等待回收；
原生驱动保留 MIT 位置闭环和使能状态，锁存零目标速度的位置保持后关闭 CAN，
不切换到零力拖动。启动期间取消也会清理已创建的驱动。
若启动时复用了外部驱动，退出只断开连接，由该驱动原来的启动者负责关闭。
运行中驱动失联仍按原有反馈保护处理，不自动重启或恢复运动。

退出后由电机内部维持最后的位置、增益和补偿输出，上位机不再更新补偿或监测状态。
物理按钮始终优先；按钮已接管时退出不会重新抢占控制。显式失能不会因退出被重新使能。

仅调试时可用 `start_driver:=false` 只附着已有驱动；`driver.launch.py` 保留为
底层单独入口，`startup_mode:=observe` 是只读诊断，不发送 CAN 指令。

可选 `control_profile:=PROFILE_YAML`、`max_velocity:=RAD_PER_SECOND`、
`python:=PYTHON_EXECUTABLE`。默认使用 `config/profiles/position_control.yaml`，
不设软件关节速度上限；`movej` 默认时长 0，直接设置目标角度。
物理按钮始终优先，租约、保持、停止及恢复语义由控制器负责。

## 目录

| 目录 | 职责 |
| --- | --- |
| `config/` | 默认配置、控制 profile、标定与多臂示例，唯一配置源 |
| `launch/` | control 统一入口；driver / dashboard 为独立调试入口 |
| `piper_control/` | Python 控制器、硬件/仿真后端、接口与 UI；assets 仅模型资源 |
| `vendor/Piper_workspace/src/` | 保留来源记录的原生驱动、消息、模型与标定包 |
| `scripts/` | 构建、环境与安装脚本；统一输出到根目录 build/install/log |
| `tools/` | 显式执行的诊断、记录和实验分析工具 |
| `tests/` | 单元、仿真、隔离 DDS 与私有虚拟 CAN 测试 |
| `docs/` | 当前接口、控制设计、部署指南和验证边界 |

ROS `package.xml`、`CMakeLists.txt` 和 Python `pyproject.toml` 在仓库根目录。
colcon 与 wheel 安装均携带配置、网页和模型。没有源码时使用安装内资源。
统一构建使用 `scripts/build_ros.sh`，启动使用 ROS launch；旧的重复脚本入口已移除。

## 开发

```bash
uv venv --python /usr/bin/python3 --system-site-packages .venv
uv pip install --python .venv/bin/python -r requirements.lock
uv pip install --python .venv/bin/python -e .
source install/setup.bash
.venv/bin/python -m pytest tests -q
```

工具库 Python 依赖需先安装；默认 headless 入口需要 ROS 环境，同样支持 `--config FILE`。
源码外的校准仿真需要已安装的 `piper_x_driver` Python 包。

[接口与诊断](docs/usage.md) · [API](docs/api.md) · [硬件与已知限制](docs/hardware.md) ·
[控制权租约](docs/control-lease.md) · [受控启动](docs/controlled-startup.md) ·
[直接关节目标](docs/direct-joint-target.md) · [Dashboard](docs/dashboard.md) · [验证范围](docs/validation.md)

默认标定来源于当前 can1 设备，另一台机械臂须配置自身标定。
历史记录保留在 Git 历史，当前运行结果放入本地 `.runtime/`。
目录维护规则见 [结构说明](docs/repository-layout.md)，实物验收范围见验证文档。
