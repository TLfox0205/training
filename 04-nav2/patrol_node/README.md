# 自动巡逻节点（选做）

从 YAML 读取点位，通过 `/navigate_to_pose` 逐点导航。只有每个目标最终返回 `SUCCEEDED`，才报告整轮成功；Goal 被接受只表示开始执行。

## 依赖与构建

实测环境：Ubuntu 24.04、ROS 2 Jazzy、Python 3、Gazebo Sim。依赖 rclpy、nav2_msgs、action_msgs、geometry_msgs、visualization_msgs、PyYAML，仿真使用 Nav2、RViz 和 ros_gz。

```bash
sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-nav2-minimal-tb3-sim ros-jazzy-ros-gz python3-yaml
source /opt/ros/jazzy/setup.bash
```

程序直接使用系统 ROS Python 包，不需要 `colcon build`。下面均在仓库的 `04-nav2` 目录运行，使用系统 `python3`。

## 启动仿真

终端 A：

```bash
source /opt/ros/jazzy/setup.bash
SIM_SHARE="$(ros2 pkg prefix --share nav2_minimal_tb3_sim)"
mkdir -p ~/rm_nav2_training/config
export GZ_SIM_RESOURCE_PATH="$SIM_SHARE/models:$SIM_SHARE/..${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
xacro -o "$HOME/rm_nav2_training/config/tb3_sandbox.sdf" \
  "$SIM_SHARE/worlds/tb3_sandbox.sdf.xacro" headless:=False
gz sim -r "$HOME/rm_nav2_training/config/tb3_sandbox.sdf"
```

终端 B：

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch nav2_bringup tb3_simulation_launch.py \
  use_simulator:=False use_composition:=False \
  x_pose:=-2.0 y_pose:=-0.5 yaw:=0.0 \
  params_file:="$(pwd)/config/nav2_speed_slow.yaml" \
  rviz_config_file:="$(pwd)/config/patrol_view.rviz"
```

用 RViz 的 `2D Pose Estimate` 按真实出生位置 `(-2.0, -0.5)`、朝向 +x 初始化定位。确认 `/bt_navigator` 为 `active [3]`，激光与地图对齐后再运行。初始化定位不会移动仿真机器人。巡逻时避免同时发送手动导航目标，以免抢占。

## 验收命令

终端 C，创建新的结果目录，避免覆盖记录：

```bash
source /opt/ros/jazzy/setup.bash
LOG_DIR="$HOME/nav2_patrol_results/$(date +%Y%m%d_%H%M%S)"
mkdir -p "$LOG_DIR"
python3 patrol_node/patrol_node.py --config config/patrol_abc.yaml --check-config
python3 -u patrol_node/patrol_node.py \
  --config config/patrol_abc.yaml --results "$LOG_DIR/normal.json" \
  --ros-args -p use_sim_time:=true
echo "exit=$?"
```

第一轮结束后只换配置，源码保持不变：

```bash
python3 -u patrol_node/patrol_node.py \
  --config config/patrol_modified.yaml --results "$LOG_DIR/modified.json" \
  --ros-args -p use_sim_time:=true
echo "exit=$?"
```

最后验证不可达点：

```bash
python3 -u patrol_node/patrol_node.py \
  --config config/patrol_unreachable.yaml --results "$LOG_DIR/unreachable.json" \
  --ros-args -p use_sim_time:=true
echo "exit=$?"
```

三轮可以在同一仿真中连续执行。第三轮预期返回 1，报告巡逻失败，这是不可达场景的正确行为。

## 点位配置与可视化

| 配置 | 顺序 | 用途 |
| --- | --- | --- |
| `../config/patrol_abc.yaml` | A → B → C | 正常巡逻 |
| `../config/patrol_modified.yaml` | D → C → B → A | 新增 D 并改变顺序 |
| `../config/patrol_unreachable.yaml` | B → OUTSIDE → C | 验证失败后停止 |

`points` 定义名称和 x/y/yaw，`order` 定义顺序。坐标使用 map，位置单位 m，yaw 单位 rad。`server_timeout_sec` 是服务端等待时间，`goal_timeout_sec` 是每点最终结果等待上限。非法坐标、缺少点位、无效超时会在发目标前被拒绝。

OUTSIDE 为 `(6.0, 6.0)`，在教学地图封闭外墙之外，距已知可通行区约 5.87 m，超过 0.6 m。

RViz 的 `/patrol_waypoints` 显示编号和名称：蓝色待执行、橙色当前、绿色成功、红色失败；机器人箭头来自真实 `/amcl_pose`。成功判断始终使用 Action 最终结果。

## 失败处理策略

采用停止策略。目标被拒绝、返回 ABORTED / CANCELED 或超时后，不再发送后续点位，不输出整轮成功。超时或 Ctrl+C 时请求取消；若取消未确认，日志提示检查 Nav2 后再执行下一轮。

退出码：0 全部成功，1 失败，130 用户中断。JSON 保存配置 SHA-256、顺序、每点最终状态、Nav2 错误码及消息、墙钟耗时、整体结果和未执行点位。重复结果路径会报错，避免覆盖证据。反馈剩余距离不用于判断到达。

## 实测与录屏

结果见 [verification](verification/) 和 [作业报告](../report.md#选做自动巡逻节点)。三段独立连续录屏含配置、启动命令、RViz 运行及终端最终结果。视频保存于 GitHub Release，不进入 Git 历史。

- [正常 A→B→C](https://github.com/TLfox0205/training/releases/download/nav2-patrol-20261201/patrol_normal.webm)
- [仅修改配置 D→C→B→A](https://github.com/TLfox0205/training/releases/download/nav2-patrol-20261201/patrol_modified.webm)
- [不可达目标](https://github.com/TLfox0205/training/releases/download/nav2-patrol-20261201/patrol_unreachable.webm)
