# finder_imu

在 Orange Pi 6 的 Ubuntu 24.04 / ROS 2 Jazzy 上读取 ATK-MS601M UART 数据，并发布 `sensor_msgs/msg/Imu`。每个校验通过的六轴帧对应一条消息，供 DM-VIO 等节点订阅。

## 接线

- IMU 的 TX 接开发板 UART3 的 RX，开发板 UART3 的 TX 接 IMU 的 RX，两端连接 GND。启动握手需要双向通信。
- 手册第 2.1 节规定模块 VCC 可接 3.3 V 或 5 V，RX/TX 为 3.3 V 逻辑电平。按开发板引脚表核对 UART3 的针脚及逻辑电平，再交叉连接 TX/RX。
- 板端设备为 `/dev/ttyAMA3`，主机端采用 **115200、8 数据位、无校验、1 停止位、无软硬件流控**。用 `ls -l /dev/ttyAMA3` 和 `id` 核对端口及权限。若端口由 `dialout` 所有，运行账户应在该组中。
- 启动前关闭占用同一串口的调试工具，检查 UART3 没有用于系统控制台或串口登录。

## 在开发板上构建和运行

```bash
cd /home/orangepi/finder_slam_ws
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src \
  --packages-select finder_imu \
  --symlink-install

source install/setup.bash
ros2 launch finder_imu imu.launch.py
```

在另一个已加载 Jazzy 和工作区的终端验证。

```bash
cd /home/orangepi/finder_slam_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 topic echo /imu/data_raw
ros2 topic hz /imu/data_raw
```

`echo` 和 `hz` 可分别运行。订阅端应使用与 `SensorDataQoS` 兼容的 QoS，例如 best effort。

## 参数和 IMU 设置

启动时读取 `config/imu.yaml`。可以复制该文件并用 `ros2 launch finder_imu imu.launch.py params_file:=/绝对路径/imu.yaml` 加载自定义配置。

| 参数 | 默认值 | 用途 |
| --- | --- | --- |
| `serial_port` | `/dev/ttyAMA3` | 串口设备 |
| `baud_rate` | `115200` | 主机串口波特率，应与模块设置一致 |
| `expected_rate` | `200.0` | 批量接收时估算时间戳所用的标称频率，单位 Hz |
| `frame_id` | `imu_link` | ROS 消息坐标系 |
| `topic_name` | `/imu/data_raw` | ROS 发布话题 |
| `acc_range_g` | `4.0` | 加速度计单侧量程，单位 g |
| `gyro_range_dps` | `2000.0` | 陀螺仪单侧量程，单位 °/s |

参数在启动时生效。波特率参数支持手册列出的标准 termios 波特率，手册中的 256000 bps 属于此实现未支持的非标准值。

每次启动时，节点读取模块的 RETURNSET 上报掩码。如果当前值不是 0x04，节点就写入 0x04 并再次读回。读回确认后才开始发布。若重试仍未收到有效应答或设置未生效，节点会报告错误并退出。排查时请检查双向串口接线、实际波特率和串口占用。

启动设置只应用于运行态，不写 Flash，不改变模块的波特率、上报频率或量程。按[用户手册第 2.3.2 节](../../../doc/ATK-MS601M模块用户手册_V1.0.pdf)，RETURNSET 的指令 ID 是 0x08，目标数据字节 0x04 只开启六轴上报。RETURNRATE 的指令 ID 是 0x0A，目标数据字节 0x01 对应 200 Hz。需要手动核对或调整时，先停止节点，再用串口工具的十六进制发送模式操作。

| 手动操作 | 完整十六进制帧 |
| --- | --- |
| 读取当前陀螺仪量程 | `55 AF 83 01 00 88` |
| 读取当前加速度计量程 | `55 AF 84 01 00 89` |
| 读取当前上报内容 | `55 AF 88 01 00 8D` |
| 读取当前上报速率 | `55 AF 8A 01 00 8F` |
| 设置仅上报加速度和角速度 | `55 AF 08 01 04 11` |
| 设置主动上报 200 Hz | `55 AF 0A 01 01 10` |
| 确认后按需保存当前设置到 Flash | `55 AF 00 01 00 05` |

读取操作的模块应答以 `55 AF` 开头，第三字节为不带读标志位的指令 ID。手册的量程编码以 `GYROFSR=0x03` 表示 ±2000°/s、`ACCFSR=0x01` 表示 ±4g。读回核对结果后，按实际量程调整 YAML。可先验证实时输出，再自行决定是否发送保存指令。

按原始计数与配置量程计算 m/s² 和 rad/s。加速度保留重力分量，沿用模块的轴顺序。上游应使 `imu_link` 与模块实际安装方向一致，外参和零偏标定由后续流程处理。姿态用 `orientation_covariance[0] = -1` 标记为不可用。加速度、角速度协方差全零，表示未知。

## 帧处理与时间戳

- 联合帧为 `55 55 03 0C + 12 字节数据 + 1 字节校验`。载荷按 `Ax Ay Az Gx Gy Gz` 排列，各轴为小端有符号 16 位。校验为除末字节外全部字节和的低 8 位。
- 串口读取使用 `poll` 等待。解析器保留跨读操作的半帧，跳过校验通过的其他上报帧及配置应答，遇到坏校验或已知帧 ID 的长度错误时逐字节寻找下一帧。线路空闲约 300 毫秒后，尝试从尚未解析的字节恢复有效帧，再丢弃残片。串口 I/O 失败时节点报告错误并退出，可排查后重启。
- 每次从内核读到字节后立即取主机 ROS 时钟。驱动将已经就绪的连续读取合为一批。最新样本用该批最后一次读取的时间，同批较早样本按 `1 / expected_rate` 回推。若会越过前一批时间戳，则缩短批内间距。ROS 时钟回拨后重新建立时间参考。
- 模块帧没有采样时间戳。估计会受 UART 传输、内核缓冲、进程调度和收包批量影响，时间戳可能出现抖动以及短时间内的间距压缩。DM-VIO 联调时应确认相机和 IMU 使用同一主机时钟，并评估所需的时钟偏移标定。发布频率由收到的有效帧决定。
- 在当前 Orange Pi 6 的 UART3 上，实测多种上报同时开启时，内核可能积攒约 4 KB 的数据再交给驱动，间隔可达约 380 ms。订阅端的队列过浅时，突发发布会导致观察到的频率偏低。可用较深的 best-effort 订阅验证收包数。改成仅六轴上报后，应重新测量 UART 交付间隔和订阅频率，再评估是否适合 DM-VIO 联调。

## 测试

```bash
colcon test --base-paths src --packages-select finder_imu
colcon test-result --verbose
```

PTY 集成测试运行真实节点，覆盖启动时设置和验证上报掩码、设置已正确时只读回、无法确认时退出，以及分包、粘包、未知帧、错误长度和校验、负数与转换、批内时间戳和串口断开。
