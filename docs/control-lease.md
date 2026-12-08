# 工位控制权租约

Piper 控制器采用 robot_application_toolkit 的公共会话机制，`info.capabilities` 声明 `control_lease`。开发安装需先安装共享包：

```bash
uv pip install --python .venv/bin/python -e ../robot_application_toolkit/ros2/robot_application_toolkit
uv pip install --python .venv/bin/python -e .
```

默认通过 `/<namespace>/control` 的 acquire_control / renew_control / release_control 操作
管理租约，ROS 客户端保存令牌并随事务发送。Dashboard 浏览器使用
`/api/control/acquire`、`/renew`、`/release` 和 X-Control-Token，后台映射到 ROS。
ROS 写入事务要求显式租约；只读、申请和停止按各自语义处理。运行或拖动示教时
不能直接 acquire，应先显式 stop 并完成交接。

授权在控制器核心检查，覆盖运动、实时输入、夹爪、使能/失能、拖动、工具坐标与参数变更。ROS 事务携带令牌；不能携带令牌的标准 topic/service/action 在租约期间被拒绝。
WebSocket 接受 header token。规划计算返回后重新检查权限。状态查询和 stop 保持可用。

每次控制循环检查 TTL；过期后调用既有 stop 保持逻辑，旧会话及无 token 输入均不能继续推进目标，须显式重新申请。持有者调用 stop 可暂停；外部 stop 中断租约，防止上层自动继续。release 先停止再交还。

作用范围是本控制器实例。底层驱动、物理急停、主机/网络故障后的硬件行为仍遵循原驱动和设备设计，不把会话机制称作物理安全认证。

当前验证范围和历史实物记录见 [验证说明](validation.md)。
