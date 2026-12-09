# Marsdog CAPO 里程计与 ROS 速度桥

面向 Marsdog V1.7 主控的 ROS 2 Humble 包，采用真机候选版 CAPO。一个目录包含估计器、LowState 遥测接入、`/cmd_vel` 转发、硬件参数及编译和启动入口。运控使用目标板自己的安装和标定。

## 新狗首次部署

1. 在装有 ROS 2 Humble、`colcon`、`rosdep` 和 C/C++ 编译工具的 RK3588 上，用运行运控的账号拉取和编译。全新 `rosdep` 环境先执行 `sudo rosdep init` 和 `rosdep update`。依赖清单包含标准键盘遥控、`rqt_plot` 和保存轨迹图所需的 Matplotlib。

   ```bash
   git clone https://github.com/sun-under-bird/Marsdog-odom-Capo.git ~/marsdog-capo-runtime
   cd ~/marsdog-capo-runtime
   source /opt/ros/humble/setup.bash
   rosdep install --from-paths . --ignore-src --rosdistro humble -y
   bash scripts/build_onboard.sh
   ```

   编译产物在 `.runtime/`。已有检出可以 `git pull --ff-only` 后重新运行编译入口。

2. 由运控部署者确认下节所列两路接口已经接通，并使用这台狗自己的策略、驱动和标定。更换机器人时核对关节名与槽位、关节方向、IMU 安装和足端几何。默认配置是 `config/marsdog_hardware.yaml`，接触门槛为 `-8 N`。有单机配置时，通过 `MARSDOG_CAPO_CONFIG` 指定其 YAML。

3. 在第一个终端启动 CAPO 与速度桥，再在第二个终端按本机的方式启动已接好接口的运控。运控起立完成后，在第三个交互终端启动键盘。

   ```bash
   # 第一个终端
   bash ~/marsdog-capo-runtime/scripts/run_marsdog_local_telemetry.sh bridge-ros

   # 第三个终端
   bash ~/marsdog-capo-runtime/scripts/run_marsdog_keyboard.sh
   ```

   `i` 前进，`,` 后退，`j` 左转，`l` 右转，`k` 停止。键盘节点默认使用 `0.15 m/s` 和 `0.25 rad/s` 作为指令初值，分别可用 `MARSDOG_TELEOP_SPEED` 和 `MARSDOG_TELEOP_TURN` 调整。运控应执行自身限速和失联归零。

4. 确认遥测状态的 `published` 增长、`last_error` 为空，并检查平面里程计有连续输出。在现场核对键盘前进、转向和归零响应。

   ```bash
   source /opt/ros/humble/setup.bash
   export ROS_DOMAIN_ID=173 ROS_LOCALHOST_ONLY=1
   ros2 topic echo /marsdog/lowstate_status --once
   ros2 topic hz /SMX/Odom_2D
   ```

`bridge-ros` 启动遥测桥、CAPO 和速度桥。单独启用里程计可用 `bridge`，单独启用速度桥可用 `cmd-vel`。各入口默认使用 ROS 域 `173` 和本机 ROS 通信。更换本机 ROS 域时，给桥、键盘和绘图入口设置相同的 `MARSDOG_CAPO_ROS_DOMAIN_ID`，再将手动执行的 ROS 命令设到对应的 `ROS_DOMAIN_ID`。

## 与已有运控的接口

| 方向 | 接口 | 作用 |
| --- | --- | --- |
| 运控 → CAPO | `lowstate.sock` | 运控导出已标定的 IMU 和 14 轴反馈，遥测桥做时序对齐，再发布 `/marsdog/imu` 和 `/marsdog/joint_states`。数据布局见 `integration/marsdog_lowstate.py`。 |
| ROS → 运控 | `/cmd_vel` → `cmd_vel.sock` | 速度桥订阅 `geometry_msgs/msg/Twist`，转发 `linear.x` 和 `angular.z`。其余轴有值或任一分量非法时发送零指令。数据布局为单调时间（秒）、前向速度（m/s）和偏航角速度（rad/s）三个网络字节序 `double`。运控负责接收与超时归零，`.86` 使用 0.5 秒。 |
| CAPO → 上层 | `/SMX/Odom`、`/SMX/Odom_2D`、`/SMX/ContactEstimate`、`odom → base_footprint` | 输出里程计、触地估计与平面 TF。 |

两个 socket 默认位于 `$XDG_RUNTIME_DIR/marsdog-capo/`，未设该变量时使用 `/run/user/$(id -u)/marsdog-capo/`。启动 ROS 桥和运控的用户、socket 路径需一致。ROS 桥创建 `lowstate.sock`，已有运控绑定 `cmd_vel.sock`。若运控使用自定义遥测位置，将 `MARSDOG_CAPO_SOCKET` 设为对应的绝对路径，速度桥会使用同目录下的 `cmd_vel.sock`。

两路 socket 都使用 Unix 数据报。运控初始化时先加载本机实测标定，再构造遥测导出器。位置、速度和力矩使用同一套 URDF 关节坐标，关节和 IMU 采用实际的单调采样时间和序号。同机遥测桥用本机的单调时钟和 ROS 系统时钟配对，首包排队时间保留在传输延迟中。

运控只有动作策略或电机串口时，由运控部署者在本机安装中接好这两路接口。仓库也提供可选的 DDS 传感器读取，目标机需要有兼容的 `libmarsdog_lowstate.so`。DDS 模式下，速度转发继续使用 `cmd_vel.sock`。

## 绘图和记录

图形终端实时绘制 X、Y 随时间的曲线。

```bash
bash ~/marsdog-capo-runtime/scripts/run_capo_plot_tool.sh plot \
  /SMX/Odom_2D/pose/pose/position/x /SMX/Odom_2D/pose/pose/position/y
```

走之前启动记录，走完按 `Ctrl+C`。默认在 `~/marsdog_odom_runs/` 下生成俯视轨迹图、CSV 和闭合误差摘要，SSH 终端也可以运行。

```bash
bash ~/marsdog-capo-runtime/scripts/run_capo_plot_tool.sh record
```

## 来源和验证

估计器基于 [CAPO-LeggedRobotOdometry](https://github.com/ShineMinxing/CAPO-LeggedRobotOdometry) 与 Marsdog V1.7 适配。当前版本的纵向位置观测使用相邻两帧持续支撑足的位移增量，见 `FusionEstimator/Sensor_Legs.cpp`。

在板端可运行 `python3 -B -m unittest discover -s tests` 检查时间同步和估计器预测。若要用目标板已有的 SDK 头文件验证原生 DDS 布局，把 `MARSDOG_SDK` 设为包含 `sdk/include/marsdog_lowstate.h` 的 SDK 根目录。
