# Marsdog CAPO 里程计与 ROS 速度桥

面向 Marsdog V1.7 主控的 ROS 2 Humble 包，采用真机候选版 CAPO。一个目录包含估计器、LowState 遥测接入、`/cmd_vel` 转发、硬件参数及编译和启动入口。运控使用目标板自己的安装和标定。

## 板端编译与启动

拉取本仓后在 RK3588 的仓库根目录运行。需要已经安装 ROS 2 Humble、`colcon`、C/C++ 编译工具和 `package.xml` 中的 ROS 依赖。首次从源码部署可按本机环境使用 `rosdep install --from-paths . --ignore-src --rosdistro humble -y` 补齐依赖。编译产物在 `.runtime/`，Git 忽略该目录。

```bash
bash scripts/build_onboard.sh
bash scripts/run_marsdog_local_telemetry.sh bridge-ros
```

`bridge-ros` 启动遥测桥、CAPO 和速度桥。只需里程计时使用 `bridge`。这两个入口都只启动本仓的 ROS 进程。默认使用 ROS 域 `173` 和本机 ROS 通信。`MARSDOG_CAPO_ROS_DOMAIN_ID` 可选择其他本机 ROS 域。

## 与已有运控的接口

| 方向 | 接口 | 作用 |
| --- | --- | --- |
| 运控 → CAPO | `lowstate.sock` | 运控导出已标定的 IMU 和 14 轴反馈，遥测桥做时序对齐，再发布 `/marsdog/imu` 和 `/marsdog/joint_states`。数据布局见 `integration/marsdog_lowstate.py`。 |
| ROS → 运控 | `/cmd_vel` → `cmd_vel.sock` | 速度桥订阅 `geometry_msgs/msg/Twist`，转发 `linear.x` 和 `angular.z`。其余轴有值或任一分量非法时，沿用此前的归零规则。数据布局为单调时间、前向速度和偏航角速度三个网络字节序 `double`。已有运控负责接收和超时处理。 |
| CAPO → 上层 | `/SMX/Odom`、`/SMX/Odom_2D`、`/SMX/ContactEstimate`、`odom → base_footprint` | 输出里程计、触地估计与平面 TF。 |

两个 socket 默认位于 `$XDG_RUNTIME_DIR/marsdog-capo/`，未设该变量时使用 `/run/user/$(id -u)/marsdog-capo/`。启动 ROS 桥和运控的用户、socket 路径需一致。ROS 桥创建 `lowstate.sock`，已有运控绑定 `cmd_vel.sock`。若运控使用自定义遥测位置，将 `MARSDOG_CAPO_SOCKET` 设为对应的绝对路径，速度桥会使用同目录下的 `cmd_vel.sock`。

另一张板的运控需具备这两路本机 socket 接口。运控只有动作策略或电机串口时，还需在它已有的安装中接好遥测导出与速度接收。仓库同时保留原有可选 DDS 读路径。这一模式需目标机已有兼容的 `libmarsdog_lowstate.so`，只提供传感器读取接口，速度转发仍走上表的 socket。

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=173 ROS_LOCALHOST_ONLY=1
ros2 topic hz /SMX/Odom_2D
ros2 topic info /cmd_vel -v
```

默认读取 `config/marsdog_hardware.yaml`。同款机器人首次换板时，核对实际关节名与槽位、方向、IMU 安装和足端几何。用 `MARSDOG_CAPO_CONFIG` 指定目标机专用 YAML。默认接触门槛为 `-8 N`。

## 来源和验证

估计器基于 [CAPO-LeggedRobotOdometry](https://github.com/ShineMinxing/CAPO-LeggedRobotOdometry) 与 Marsdog V1.7 适配。当前版本的纵向位置观测使用相邻两帧持续支撑足的位移增量，见 `FusionEstimator/Sensor_Legs.cpp`。

在板端可运行 `python3 -B -m unittest discover -s tests` 检查时间同步和估计器预测。若要用目标板已有的 SDK 头文件验证原生 DDS 布局，把 `MARSDOG_SDK` 设为包含 `sdk/include/marsdog_lowstate.h` 的 SDK 根目录。轨迹记录可以用 `bash scripts/run_capo_plot_tool.sh record`。
