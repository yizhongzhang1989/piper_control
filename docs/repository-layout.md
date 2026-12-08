# 仓库结构与配置入口

2026-12-08：根目录是 Python 项目与 ROS 包的共同入口。
公共启动文件位于 `launch/`，设备配置集中于 `config/`；Python assets 仅保留模型。
构建脚本输出统一到根目录 `build/`、`install/`、`log/`。独立诊断程序移至 `tools/`。
原生依赖继续位于 vendor，保留来源、许可证、原始校验与修订校验，不复制其算法。
原 vendor/config 下的标定与示例已迁出，当前修订校验清单仅覆盖 vendor 内资源。

## 启动契约

- driver/control 共同读取 `config/piper.yaml`；可用 `config:=FILE` 指定一份 YAML。
- 文件声明 id、namespace、CAN 与标定。默认 id 为 piper，namespace 为 `/piper`。
- 原生与统一控制器共用 namespace；节点和 topic 名称不同，不需要额外 arm_2 层。
- 显式文件失效时直接报错，不回退另一台机器人；标定路径相对该文件解析。
- Python 入口与只读观察入口统一使用 `--config FILE`，不再需要 workspace/arm。
- 原生 FleetConfig 兼容目录输入，供原生工具使用；公共 launch 只选择一份配置。
- 硬件启动的 namespace 必须与配置一致；多臂分别提供配置及端口。仿真允许覆盖 namespace。
- 默认 headless，`dashboard_port` 显式启动独立网页。domain 由工位或调用方决定。
- 物理按钮、原目标继承、控制权、保持、停止和恢复逻辑保持原语义。

control launch 显式选择 hardware 时默认启动或复用原生驱动；新驱动会使能并保持。
`start_driver:=false` 只附着已有驱动；driver launch 继续提供独立调试与 observe 模式。
构建、导入、source setup 均不使能设备。本轮没有主动重启或停止已有进程；旧配置快照保留
在被忽略的本地运行目录中，旧路径仅作该次运行的兼容链接，不随仓库发布。
新接口、id 与 namespace 在下次启动时生效。迁移不声称完成真机重新验收。

## 配置与打包

源码、colcon 和 wheel 共用根目录配置。Python 入口按源码资源、wheel 的 distribution
资源和 ament share 定位配置，不依赖当前目录。ROS launch 只用源码定位文件寻找
可选开发解释器；源码不可用时可显式设置 Python，配置仍取自安装包。
实例配置不依赖 PIPER_WORKSPACE；显式原生 config_file 也不依赖 PIPER_CONFIG_DIR。

`calibration/arm_2_*.yaml` 的名称保留历史标定来源，不决定运行身份。
这些数据仅适用于原设备；另外的机械臂应提供自己的标定。

## 验证

- 工位构建 15 个包成功；`bash scripts/test.sh`：329 项通过。
- Piper Python 回归：1351 项通过、19 项按条件跳过；最终配置、launch 和 ROS bridge 定向检查 15 项通过。
- 工位及公共 Piper launch 的隔离 DDS／网页检查：26 项通过。
- 原生驱动 101 项 C++ 检查在私有网络与虚拟 CAN 中通过；两个公共原生 launch 用例在源码安装和仓库外安装均通过。
- 仓库外仅构建 Piper 与公共依赖共 11 包，确认未导入本站包；默认与自定义配置、真实 DDS 交接和双臂网页生命周期共 6 项通过。
- 复制安装包并令源码定位失效后，5 项配置与双臂 launch 检查通过；配置、网页、模型取自搬迁后的安装包。
- wheel 在仓库外安装后，默认配置、相对标定、profile 与物理仿真初始化通过。
- 工位环境包在仓库外全新构建后，移除源码定位仍能加载 piper 配置与相对标定，安装内容不含旧 arms 层或 local 配置。标准 setup 检查复验通过。
- vendor 修订 SHA256 校验通过。日志保存在本机临时目录，不提交运行记录。

构建保留上游 LTO 串行化提示；测试保留已有第三方弃用警告。本轮未重启真机，
没有提交真机运动或复验物理按钮周期、冷启动恢复、定位精度与生产任务。

收尾只读检查发现：原生驱动进程当时已不在运行，旧控制服务仍在线，ROS 如实报告
connected=false。CAN 帧龄经 NumPy 数组比较后，失联分支返回 numpy.bool_，导致旧
HTTP 状态请求 422、WebSocket 序列化失败。现将连接标志显式转换为 Python bool，
不更改连接判定、使能或控制行为；新增新鲜／过期反馈的 HTTP 与 WebSocket 回归。
修复后的反馈／初始化／交接／物理按钮定向回归 78 项通过；仓库外安装的四项
反馈检查同样通过。旧进程未热更新或重启，因此修复随下次启动生效。
此次没有自动恢复原生驱动。

最终重新配置暴露工位 CMake 仍检查旧 arms 目录；已改为检查 piper.yaml，并完成
15 包重新构建、标准 setup 与上述仓库外全新安装验证。

## 统一启动入口

同日后续改动将 control launch 作为正常入口：hardware 默认启动或复用原生驱动，
不再要求两个终端。`start_driver:=false` 保留只附着模式，dashboard_port 仍为网页
开关。复用已有 HardwareBackend 的独占、发现、初始目标校验和持久保持路径，
没有在 launch 中另建运动状态机；模块不选择 ROS domain，本站 CLI 编排仍只附着。
新驱动日志显示 PID 与日志文件。API 端口占用会在启动新驱动前失败；最终端口
绑定仍由 HTTP 服务完成。控制服务退出保留原生保持，网页退出不影响控制服务。

81 项定向检查、329 项工位检查、两个双臂仿真检查及七项工位隔离 DDS 检查通过。
四项统一启动检查在私有虚拟 CAN 中运行实际原生驱动，验证从无驱动启动、网页
可选与独立退出、控制服务退出后的保持进程、重连复用、缺失反馈失败及端口占用。
仓库外安装后，四项统一启动与两项原生只读 launch 检查全部通过。15 包构建成功。
本轮没有启动真机；虚拟 CAN 固件反馈与无物理响应的测试不证明真机初始化或精度。


## Dashboard 直接 ROS（2026-12-08）

统一 launch 的控制进程默认纯 ROS，无控制 HTTP 端口；`dashboard_port` 只选择网页
监听端口。Dashboard 后台复用相同 REST 请求验证，将操作映射到 ROS 事务、订阅
状态 topic。浏览器按会话持有租约，物理按钮、停止、互锁与恢复仍由控制器负责。
旧 HTTP SDK 仅在显式 `--http-port` 时启用，正常 Dashboard 不使用该接口。

本轮实际 can1 启动后，通过 Dashboard→ROS 完成 J6 +0.03 rad 和返回原目标，
均为 2 秒规划，原控制器判定 succeeded。实测最大位移 0.0297404 rad，回程
终态误差 0.005131 rad，未改变到位容差。停止、释放后继续原生保持，网页 8090
可用，旧控制 HTTP 端口未监听。现场静默反馈经单次 Follower 配置恢复；已完成的
旧 namespace 恢复记录完整校验后归档。未声称任意冷启动、实物按键周期或 TCP 接触
已验收。软件覆盖会话隔离、错误令牌、配置、下载、断线到期保持与双臂启动隔离。
