# 有符号位移观察事件

`piper_control.backends.displacement_observation.DisplacementObservationLatch`
是独立接收器可用的纯计算接口。它以固定原点和带方向的阈值记录单轴第一次
严格越界，随后的位置回归不会覆盖事件。`observe()` 只在第一次越界时返回事件，
供接收器立即发布；`event` 保存同一个不可变事件，支持较慢的读取端。

```python
from piper_control.backends.displacement_observation import DisplacementObservationLatch

observation = DisplacementObservationLatch(1, origin_rad=1.2, threshold_rad=0.0005)
event = observation.observe(
    1, 1.201, received_monotonic=12.01, kernel_unix=1700000012.01,
)
if event is not None:
    payload = event.as_dict()  # 由调用方发布，接口自身没有 I/O
```

轴序号为 0–5；正阈值检测正向变化，负阈值检测负向变化，恰好等于阈值不触发。
接收时间必须在所选轴上严格递增；时间和位置须有限。内核墙上时钟与进程单调
时钟分别保存，不相互换算，也不当作相机曝光时间。一个对象只用于一次有限观察，
没有自动清除或重新布防。其他轴的数据不参与该轴的观察。
同一实例的 `observe()` 由一个接收循环顺序调用；接口不负责多写入者同步。

该接口不打开 CAN、不启动线程、不读取时钟、不发布消息、不调用停止。接收器
仍须执行原有报文格式、时间、新鲜度、速度、电流和位置边界检查；消费者仍须
验证观察来源、计划、当前状态及控制权。锁存事件可以避免轮询漏掉短暂越界，
不能保证调度延迟、物理停车或 TCP 精度，也不能据此声称编码器读数已被独立标定。
现有控制器、增益、ROS 设置及默认行为不变。
