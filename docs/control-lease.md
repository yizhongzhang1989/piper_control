# 工位控制权租约

Piper 控制器采用 robot_application_toolkit 的公共会话机制，`info.capabilities` 新增 `control_lease`。开发安装需先安装共享包：

```bash
uv pip install --python .venv/bin/python -e ../robot_application_toolkit/ros2/robot_application_toolkit
uv pip install --python .venv/bin/python -e .
```

新增 POST `/api/control/acquire`（owner、ttl_s）、`/renew`（ttl_s）、`/release`。使用返回的 token 作为 X-Control-Token header；既有 Python/HTTP/ROS 入口在没有租约时保留原行为。运行或拖动示教时不能直接 acquire，应先显式 stop 并完成交接。

授权在控制器核心检查，覆盖运动、实时输入、夹爪、使能/失能、拖动、工具坐标与参数变更。ROS producer 没有会话 token，租约期间被拒绝；WebSocket 接受 header token。规划计算返回后重新检查权限。状态查询和 stop 保持可用。

每次控制循环检查 TTL；过期后调用既有 stop 保持逻辑，旧会话及无 token 输入均不能继续推进目标，须显式重新申请。持有者调用 stop 可暂停；外部 stop 中断租约，防止上层自动继续。release 先停止再交还。

作用范围是本控制器实例。底层驱动、物理急停、主机/网络故障后的硬件行为仍遵循原驱动和设备设计，不把会话机制称作物理安全认证。

2026-11-27：公共机制在仿真中测试通过；本机硬件 API 已按原命令参数重启接入，驱动保持运行，前后保持目标差异小于 0.005 rad，未发出搬运运动。工位吸盘和双板标定仍待完成。
