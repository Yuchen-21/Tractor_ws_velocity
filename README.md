# tractor_velocity_controller

ROS1 速度控制节点。节点订阅 `/cmd_vel`，按四轮差速/滑移转向模型换算为左右侧轮速 ERPM，并发布到底层 CAN 适配包的 `/tractor/combined/motor_command`。节点同时订阅主车和副车电机 ERPM 反馈，做一个初步 PI 速度闭环。

本包不修改 `tractor_can_adapter`。CAN 报文编解码、主副车 CAN 口管理和副车组合命令映射仍由 `tractor_can_adapter` 负责。

## 接口

| Topic | 类型 | 方向 |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | 订阅 |
| `/tractor/main/motor_feedback` | `tractor_can_adapter/MotorFeedback` | 订阅 |
| `/tractor/secondary/motor_feedback` | `tractor_can_adapter/MotorFeedback` | 订阅 |
| `/tractor/combined/motor_command` | `tractor_can_adapter/MotorCommand` | 发布 |

只使用 `cmd_vel.linear.x` 和 `cmd_vel.angular.z`。运动学关系：

```text
right_mps = linear_x + angular_z * track_width_m / 2
left_mps  = linear_x - angular_z * track_width_m / 2
```

ERPM 换算默认使用：

```text
erpm = wheel_mps / (2*pi*wheel_radius_m) * 60 * gear_ratio * motor_pole_pairs
```

如果已经有实车标定比例，可以直接设置 `erpm_per_mps > 0`，节点会优先使用它。

## 启动

先启动 CAN 适配节点：

```bash
roslaunch tractor_can_adapter tractor_can.launch
```

再启动速度控制节点：

```bash
roslaunch tractor_velocity_controller tractor_velocity_controller.launch
```

也可以使用本包的启动脚本。脚本会自动加载 ROS 和脚本所在 workspace 的
`devel/setup.bash`，不要求 workspace 使用固定目录名：

```bash
./scripts/run_velocity_controller.bash
```

脚本安装在其他位置或需要显式指定环境时：

```bash
TRACTOR_WS_SETUP=/path/to/workspace/devel/setup.bash ./scripts/run_velocity_controller.bash
TRACTOR_ROS_SETUP=/opt/ros/noetic/setup.bash ./scripts/run_velocity_controller.bash
```

指定另一份参数文件或继续传递 `roslaunch` 参数：

```bash
./scripts/run_velocity_controller.bash /path/to/controller.yaml
./scripts/run_velocity_controller.bash closed_loop_kp:=0.0
```

发送测试速度：

```bash
rostopic pub -r 10 /cmd_vel geometry_msgs/Twist \
  "{linear: {x: 0.2, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
```

低速定时测试可使用脚本；结束、超时或按 `Ctrl-C` 时都会额外发布一次零速度：

```bash
# 参数依次为：linear.x [m/s]、angular.z [rad/s]、持续时间 [s]、频率 [Hz]、topic
./scripts/test_cmd_vel.bash 0.05 0.0 2.0 10 /cmd_vel
```

## 关键参数

参数文件在 `config/tractor_velocity_controller.yaml`，其中每个几何量和限幅都标了单位。上线前至少需要按实车确认：

| 参数 | 单位 | 含义 |
|---|---:|---|
| `wheel_radius_m` | m | 车轮半径 |
| `track_width_m` | m | 左右轮接地点中心距 |
| `gear_ratio` | ratio | 电机机械转速 / 车轮机械转速 |
| `motor_pole_pairs` | pole pairs | 电机极对数，机械 RPM 到 ERPM 的倍率之一 |
| `erpm_per_mps` | ERPM/(m/s) | 直接标定比例，设置后覆盖半径/传动比/极对数计算 |
| `closed_loop_kp` | ratio | ERPM 误差比例修正 |
| `closed_loop_ki` | 1/s | ERPM 误差积分修正 |

反馈符号默认按 `tractor_can_adapter` 当前约定处理：

- 每台车 local left/motor 2 反馈 ERPM 对前进方向取反。
- 副车反馈按组合命令的默认关系做左右交换和速度取反。

如果修改过 `tractor_can_adapter` 的 `secondary_swap_sides` 或 `secondary_invert_speed`，需要同步修改本包的 `secondary_feedback_swap_sides` 和 `secondary_feedback_invert_speed`。
