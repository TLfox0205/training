# Nav2 作业报告

- 姓名：孙浩然
- 学号：26361104
- 完成的作业项：必做 A、B、C、D；正文速度上限对照练习；自动巡逻选做（三个场景已实测并录屏）。
- 实验日期：2026 年 11 月 30 日至 12 月 1 日。
- 实验环境：Ubuntu 24.04、ROS2 Jazzy、Gazebo Sim、RViz2。按讲义附录 C 使用 Jazzy 适配步骤，控制器为 MPPI。

## A. 跑通导航与动态避障观察

### 基础导航

启动仿真和 Nav2 后，我先用 RViz 的 `2D Pose Estimate` 设置机器人的初始位置与朝向，再用 `Nav2 Goal` 发送导航目标。机器人生成路径并开始移动，最后成功到达目标。

`2D Pose Estimate` 为 AMCL 提供初始位姿估计，帮助它将激光观测与地图对齐；它不会移动 Gazebo 中的机器人。下面的截图记录导航途中，可见地图、机器人坐标轴、路径及正在执行的导航反馈。

![基础导航过程](images/a1_navigation.png)

### 动态放障

导航过程中，我在 Gazebo 中添加一个方块作为新的障碍物。RViz 中对应位置出现了新的障碍代价区域，机器人绕过方块，最终到达目标。

雷达发现新障碍后，Local Costmap 更新机器人附近的障碍信息，Global Costmap 也可通过配置的实时观测层更新代价。图中可以看到新增的长条状障碍代价区域。绕行可能涉及局部控制或全局重规划，仅凭这张截图不能区分二者各自的贡献。

![Gazebo 新增方块及 RViz 障碍代价区域](images/a2_dynamic_obstacle.png)

## B. Costmap 膨胀半径对照实验

两组均使用相同仿真场景，重启后在原始出生位置初始化定位，使用相同地图目标 `(1.866142, 0.490657)` m，目标 yaw 为 0。两组只改变 Global Costmap 的 `inflation_radius`，Local Costmap 保持 `0.70` m；两次导航均完成。

每次手动初始化定位存在小差异，截图的比例也略有不同，因此这里做代价区域和路径通道的定性对照，不据截图测量精确距离。

### 0.35 m

- 配置：[nav2_inflation_small.yaml](config/nav2_inflation_small.yaml)。
- 参数位置：`global_costmap.global_costmap.ros__parameters.inflation_layer.inflation_radius`。
- 运行时查询结果：`Double value is: 0.35`。

![全局膨胀半径 0.35 m](images/b_inflation_035.png)

### 0.85 m

- 配置：[nav2_inflation_large.yaml](config/nav2_inflation_large.yaml)。
- 同一参数改为 `0.85` m，其余参数不变。

![全局膨胀半径 0.85 m](images/b_inflation_085.png)

### 对照现象与解释

膨胀半径从 0.35 m 增大到 0.85 m 后，墙壁和柱子周围的代价区域明显变宽，柱子之间的区域大面积连接，但本次路径仍经过大致相同的通道。原通道仍可通行且综合代价合适时，增大半径后路径可能变化不大；当障碍附近的通道代价升高、且存在更合适的替代路线时，路径可能明显外绕。

膨胀区域包含不同等级的通行代价，不能将全部彩色区域都理解为禁止通行区。调大膨胀半径也不等于改变机器人的实际尺寸。

## C. 关键节点与接口状态验证

### 接口与 Lifecycle 状态截图

在仿真及导航系统运行期间执行：

```bash
ros2 action list -t
ros2 lifecycle get /planner_server
```

列表中可见 `/navigate_to_pose`、`/compute_path_to_pose` 和 `/follow_path` 等 Action；规划器状态为 `active [3]`。截图保留了接口列表及状态输出。

![Action 列表与规划器生命周期状态](images/c_interfaces_lifecycle.png)

另外，通过 `ros2 action info` 查看了导航内部的服务端：

| Action | 服务端 |
| --- | --- |
| `/navigate_to_pose` | `/bt_navigator` |
| `/compute_path_to_pose` | `/planner_server` |
| `/follow_path` | `/controller_server` |

### 简答

**BT Navigator 怎样把路径交给 Controller，`/plan` 有什么作用？**

BT Navigator 通过 `ComputePathToPose` Action 获取规划结果，再把路径作为 `FollowPath` Action 的 Goal 交给 Controller。`/plan` 主要供 RViz 等工具显示和观察路径；本次运行中，它的订阅者是 RViz，没有 Controller。

**为什么看到节点后还要确认 Lifecycle 为 active？**

节点存在并不等于已经投入工作。Lifecycle 节点还要完成配置和激活；确认 `active` 才说明它已进入正常工作状态，而不是只创建了进程或停留在未激活状态。

本次还通过 `ros2 topic info ... -v` 确认了 Jazzy 环境中的速度链路：

```text
Controller / Behavior
    → /cmd_vel_nav → Velocity Smoother
    → /cmd_vel_smoothed → Collision Monitor
    → /cmd_vel → ros_gz_bridge → Gazebo 仿真底盘
```

## D. 故障排查与 RM 实车仓库初探

### 故障排查思路

选择场景：**全局路径已经出现，但机器人原地不动。**

1. 先确认当前导航任务确实在执行，再检查 Controller 是否处于 `active`，以及 `/follow_path` 服务端是否存在；查看 Controller 的路径跟踪错误日志。
2. 在本应运动时观察 `/cmd_vel_nav`。若没有有效速度，继续检查控制器、Local Costmap 和路径跟踪情况；若持续有非零速度，则顺着速度链路往下检查。
3. 对照 `/cmd_vel_smoothed` 和 `/cmd_vel`。上游有非零速度、下游为零时，检查速度限制、平滑器和 Collision Monitor 的传感器及安全区域条件；停车可能是有效的安全响应，不一定是程序故障。
4. 若 `/cmd_vel` 已有有效非零指令，但机器人仍不动，则检查 `ros_gz_bridge` 是否订阅并正确转发、Gazebo 是否暂停，以及底盘是否接收执行了速度。

对应命令如下；`topic echo` 在导航任务执行期间观察，用 Ctrl+C 结束：

```bash
ros2 lifecycle get /controller_server
ros2 action info /follow_path
ros2 topic echo /cmd_vel_nav
ros2 topic echo /cmd_vel_smoothed
ros2 topic echo /cmd_vel
ros2 topic info /cmd_vel -v
```

到达后或没有任务时速度为零是正常情况，不能据此判断控制器故障。

### Nav2 配置路径与插件对照

查看仓库：[SMBU-PolarBear-Robotics-Team/pb2025_sentry_nav](https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_sentry_nav)。

实车配置路径：

```text
pb2025_nav_bringup/config/reality/nav2_params.yaml
```

[配置文件固定版本链接](https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_sentry_nav/blob/8b23e297279a1eebba2f7a72659f2cd9e25c8c22/pb2025_nav_bringup/config/reality/nav2_params.yaml)

| 项目 | 配置 ID | 实车配置中的 plugin |
| --- | --- | --- |
| Planner | `GridBased` | `nav2_theta_star_planner/ThetaStarPlanner` |
| Controller | `FollowPath` | `pb_omni_pid_pursuit_controller::OmniPidPursuitController` |

![实车规划器配置](images/d_planner_theta_star.png)

![实车控制器配置](images/d_controller_omni_pid.png)

这份实车配置使用 Theta* 规划器和 OmniPidPursuitController。本次 Jazzy 教学仿真使用 `nav2_navfn_planner::NavfnPlanner`，且 `GridBased.use_astar` 查询为 `False`，即 Dijkstra 模式；控制器为 `nav2_mppi_controller::MPPIController`。配置 ID 相同不代表算法实现相同，要看各自的 `plugin`。

实车底盘的横移能力由机械结构和运动学决定，换全向底盘时需同时匹配控制器、速度约束和底盘接口，不能只修改速度上限。

## 补充练习 速度上限对照

两组从基础配置复制，只改变 MPPI 的 `controller_server.ros__parameters.FollowPath.vx_max`。使用相同出生设置和地图目标，每次重启后初始化定位。

| 配置 | 速度上限 | RViz Time taken | Recoveries | RViz 结果 |
| --- | --- | --- | --- | --- |
| [默认速度](config/nav2_speed_default.yaml) | 0.50 m/s | 59 s | 5 | reached |
| [慢速](config/nav2_speed_slow.yaml) | 0.12 m/s | 40 s | 0 | reached |

![默认速度组结果](images/speed_050.png)

![慢速组结果](images/speed_012.png)

`vx_max` 是允许的前进速度上限，不保证机器人一直以该速度行驶。本次低速组的总耗时反而更短，而默认速度组出现了 5 次恢复；总耗时受恢复、转向、避障等过程影响，不能全归因于速度上限，也不能由一次运行得出低速总是更好的结论。以上为 RViz 反馈中的时间读数，不作为录像时长或纯直线速度的测量。

## 实验配置与启动方式

提交的五份 YAML 保留本次运行参数：基础配置 `nav2_base.yaml`、两份膨胀半径配置和两份速度配置。基础配置沿用系统 Jazzy 参数，只按附录 C 将 `bt_navigator.ros__parameters.default_server_timeout` 从 20 调为 1000 ms。

依赖为 ROS2 Jazzy 的 `navigation2`、`nav2-bringup`、`nav2-minimal-tb3-sim` 和 `ros-gz`。在仓库根目录准备实验目录：

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/rm_nav2_training/config
cp 04-nav2/config/*.yaml ~/rm_nav2_training/config/
```

终端 A 生成场景并启动 Gazebo：

```bash
source /opt/ros/jazzy/setup.bash
SIM_SHARE="$(ros2 pkg prefix --share nav2_minimal_tb3_sim)"
export GZ_SIM_RESOURCE_PATH="$SIM_SHARE/models:$SIM_SHARE/..${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
xacro -o "$HOME/rm_nav2_training/config/tb3_sandbox.sdf" \
  "$SIM_SHARE/worlds/tb3_sandbox.sdf.xacro" headless:=False
gz sim -r --render-engine-gui ogre \
  "$HOME/rm_nav2_training/config/tb3_sandbox.sdf"
```

终端 B 启动 Nav2 和 RViz，下面以 0.35 m 组为例：

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch nav2_bringup tb3_simulation_launch.py \
  use_simulator:=False use_composition:=False \
  x_pose:=-2.0 y_pose:=-0.5 yaw:=0.0 \
  params_file:="$HOME/rm_nav2_training/config/nav2_inflation_small.yaml"
```

按真实出生位置初始化定位，确认 Navigation、Localization 均为 active。终端 C 查询加载值，并发送对照实验目标：

```bash
source /opt/ros/jazzy/setup.bash
ros2 param get /global_costmap/global_costmap inflation_layer.inflation_radius
ros2 param get /controller_server FollowPath.vx_max
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  '{pose: {header: {frame_id: map}, pose: {position: {x: 1.866142, y: 0.490657, z: 0.0}, orientation: {w: 1.0}}}}'
```

切换组别时，先在 B、A 依次 Ctrl+C 并等待退出，确认没有残留仿真进程，再重启场景和 Nav2，替换 B 中的配置文件名。实验中遇到过窗口退出但旧 Gazebo 服务仍运行的情况；清理本课残留服务、重新启动后，才恢复原始出生位置，不能用 `2D Pose Estimate` 代替物理场景重置。

## 选做：自动巡逻节点

源码：[patrol_node.py](patrol_node/patrol_node.py)。依赖、构建方式、仿真与三轮准确启动命令见 [运行说明](patrol_node/README.md)。使用 Python ActionClient 逐点调用 NavigateToPose，点位和顺序从 YAML 读取；收到 Goal 接受应答后继续等待最终结果，不把“已发送”当成“已到达”。

三轮在同一 Gazebo/Nav2 仿真中连续运行，使用慢速配置 `nav2_speed_slow.yaml` 和仿真时钟。第二轮与第一轮使用相同源码，只更换点位配置。耗时为程序测得的每段墙钟时间，不与前面 RViz 时间读数混用。

| 场景 | 配置与顺序 | 最终结果 | 进程退出码 |
| --- | --- | --- | --- |
| 正常巡逻 | [patrol_abc.yaml](config/patrol_abc.yaml)：A → B → C | A、B、C 全部 SUCCEEDED | 0 |
| 修改配置 | [patrol_modified.yaml](config/patrol_modified.yaml)：D → C → B → A | D、C、B、A 全部 SUCCEEDED | 0 |
| 不可达目标 | [patrol_unreachable.yaml](config/patrol_unreachable.yaml)：B → OUTSIDE → C | B 成功；OUTSIDE 为 ABORTED，错误码 208；C 未发送 | 1（预期） |

正常组每段耗时约 A 1.5 s、B 11.8 s、C 27.0 s；修改配置组约 D 11.4 s、C 10.7 s、B 25.7 s、A 14.1 s。不可达组 B 约 9.1 s，OUTSIDE 约 17.7 s 后最终失败。完整最终状态、配置 SHA-256 和原始终端日志见 [verification](patrol_node/verification/)。

失败点 `(6.0, 6.0)` 位于封闭外墙之外，距地图已知可通行区约 5.87 m，超过要求的 0.6 m。Nav2 尝试恢复后最终返回失败，程序采用**立即停止后续巡逻**的策略：保留错误码，不无限重试，不发送 C，`all_succeeded` 为 false。选择停止是为了让不可达点被明确处理，避免后续成功掩盖本轮失败。超时或用户中断时也尝试取消当前任务。

一个值得注意的现象是，不可达点反馈中的 `distance_remaining` 曾为 0，但最终结果是 ABORTED。因此程序只按 Action 最终状态判定成败，不按剩余距离是否为零判断到达。

### 连续验收录屏

每段包含所用配置、启动命令、真实 RViz 运动过程和终端最终结果。录屏在独立显示环境中捕获真实 RViz 与终端，连接实际运行的 Gazebo/Nav2，未拼接或变速。视频作为 GitHub Release 附件保存，不进入 Git 历史。

- [场景一：正常 A→B→C](https://github.com/TLfox0205/training/releases/download/nav2-patrol-20261201/patrol_normal.webm)
- [场景二：仅修改配置 D→C→B→A](https://github.com/TLfox0205/training/releases/download/nav2-patrol-20261201/patrol_modified.webm)
- [场景三：不可达点失败后停止](https://github.com/TLfox0205/training/releases/download/nav2-patrol-20261201/patrol_unreachable.webm)

![正常巡逻最终结果](images/patrol_normal.png)

![修改配置后的最终结果](images/patrol_modified.png)

![不可达点最终失败并停止](images/patrol_unreachable.png)
