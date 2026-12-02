# Voronoi Global Planner — ROS 2 Jazzy / Nav2

独立 `nav2_core::GlobalPlanner` 插件：`voronoi_global_planner::VoronoiPlanner`。
由现有 `planner_server` 加载，包内包含自己的距离场、搜索、footprint 碰撞检查和路径处理模块。
构建及运行只依赖标准 ROS 2 / Nav2 接口，不依赖 `smac_straight_planner` 或
`nav2_smac_planner`。不需要额外规划节点或 Voronoi costmap layer，不修改 Nav2。

## 构建和接入当前导航栈

```bash
cd /home/jazzy/nav_t_ws
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src/voronoi_global_planner \
  --packages-select voronoi_global_planner --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch multi_map_nav multi_map_nav.launch.py params_file:=voronoi_local \
  multi_map_dir:=/path/to/multi_maps initial_map:=map_000
```

`multi_map_nav_ros2/params/voronoi_local.yaml` 从 `straight_local.yaml` 派生，沿用
当前 1.0 × 0.47 m footprint、0.05 m padding、StaticLayer / InflationLayer，
以及 DummyController、外部 local_planner、行为树和切图流程。
本插件是可选依赖；`multi_map_nav` 可单独构建。原配置继续可用。
上面的插件构建命令适用于已经安装当前导航栈的工作空间；需要一起构建导航包时，
在 `--base-paths` 中加入 `src/multi_map_nav_ros2`，在 `--packages-select` 中加入 `multi_map_nav`。

## 融合的算法特点

| 参考资料 | 采用的思路 | 本实现 |
| --- | --- | --- |
| `voronoi_layer` / DynamicVoronoi | 距离场、最近障碍标记、随地图更新 | 自行实现 O(N) 精确二维欧氏距离变换；缓存二值障碍布局 |
| `voronoi_planner` / `Voronoi_Planner_ROS2` | GVD 引导、通道居中、A* | 最近障碍来源突变提取中轴包络；生成连续 Voronoi 势场 |
| TGH / EGVG | 保留通路连接、拓扑引导与可执行性结合 | 在完整八邻域栅格搜索中软约束靠近骨架，避免硬骨架剪枝丢失通路 |
| `smac_straight_planner` | 可通行直线、局部圆弧、重采样 | 参考其实现，包内独立维护完整轮廓扫掠检查及路径后处理 |

参考资料只用于算法设计，没有复制其中 ROS 1、修改版 costmap、DynamicVoronoi 或
TGH 源码，也没有引入其依赖。并未实现 TGH 的多候选拓扑枚举、B-spline 优化或 NMPC。

每次规划先锁定并复制当前 costmap 和 padded footprint，然后释放地图锁进行搜索。
图像尺寸、origin、resolution 或 lethal/禁止未知布局变化时整体重建距离场；
布局相同时复用距离场，但每次使用最新 inflation costs。缓存精确比较二值布局，
不使用可能碰撞的摘要；中途取消不提交不完整缓存。地图外用一圈虚拟障碍约束。
这是带缓存的完整 O(N) 重建，**不是 DynamicVoronoi 增量更新算法**。

距离场保留最近障碍来源，选择来源分离且方向相对的区域作为中轴。保留栅格中轴包络，
不进行可能破坏连接的强制细化/剪枝。令 `d` 为障碍方格净空的保守下界、`v` 为
到中轴包络的欧氏距离，栅格移动代价为：

```text
length * average(1 + cost_travel_multiplier * cost/252
                   + voronoi_weight * v/(d+v) * max(0, 1-d/influence_distance)^2
                   + clearance_weight * max(0, 1-d/preferred_clearance)^2)
+ turn_penalty * abs(turn_angle)
```

骨架为空时中轴项为 0，仍可搜索。开阔区远离障碍时骨架吸引自然衰减。
首先用正向 A* 生成低代价栅格候选，启发式为到目标格与容差格外接矩形的八邻域距离。
对候选尝试直线化和局部圆弧，并完整验证结果。
这允许去掉栅格阶梯引入的人工转向，在倾斜窄走廊中输出连续方向的直线。
候选无法通过轮廓校验时，尝试反向 Dijkstra 得到的候选，之后构造真实起终点附近的多个完整轮廓可达连接。
局部连接范围为 `max(0.5 m, 两倍 padded footprint 外接半径, 四格)`，不会移动输入端点。
以可行的终点进场连接为反向搜索种子，分别使用原软代价的 0.25、0.5、0、1 倍生成候选，
每种最多尝试四个间隔至少两格的起点连接，加上前两次搜索，最多验证 18 条候选。
这些缩放只用于生成不同候选，后处理仍使用原始完整引导代价，最终仍在原 costmap 检查。
接受第一条完整验证通过的路线，不承诺全局最小代价，也不保证枚举所有拓扑。
仍未找到路径时，再按八个到达方向分别维护代价与父节点，
避免位置相同、朝向不同的状态互相覆盖；
采用惰性反向 Dijkstra 构造考虑障碍/势场代价的距离下界，忽略朝向与转向成本以保持
可采纳性，避免长距离搜索仅靠欧氏距离盲目扩展；禁止斜穿障碍角点。搜索在完整可通行栅格进行，
可比较不同绕障方向，但不承诺连续空间、任意角度或非完整约束下的完备性。

在足够开阔处利用距离场证明整段外接圆扫掠安全；窄处检查实际凸包 footprint，
包括多边形内部、平移过程、原地转向过程、实际起点连接，
以及附近搜索节点到精确目标的连接。真实起点直接连接多个可达节点，
不要求先去所在栅格中心；终点连接同时检查进场与请求的最终朝向。
这些连接允许跨越多个格子，但全段都检查完整轮廓，不能跳过障碍。
外接圆仅用于加速，不作为窄通道硬阈值。
这尤其适用于当前长方形机器人直行能通过、原地转向不能通过的走廊。
严格方向搜索对同一快照中的姿态、定向平移和方向间转向缓存碰撞结果，避免重复扫描多边形。

后处理将同一个势场编码为内部代价地图，在直线化/圆弧时保留居中偏好；
不会发布或改写真实 costmap。最终路径必须在原始快照上再次通过完整轮廓校验。
优化不成功可以保留已验证的搜索路径；所有返回路径均通过本包自己的轮廓校验。
默认未知禁止；允许时未知代价按 252 处理，
未知策略同时作用于轮廓内部。253 禁止中心进入，254 禁止轮廓覆盖。

模型面向可原地转向的机器人；局部圆弧不是最小转弯半径约束。
有限候选若不能优化成可行路径，后续八方向离散化和有限范围的端点连接仍可能无法表达
连续空间中的某些可行姿态。
对窄通道终点选择可行 yaw，或按任务需求启用 `use_final_approach_orientation`。
机器人实际动态避障与跟踪仍由现有 local_planner 负责；当前全局仅 StaticLayer +
InflationLayer，因此实时障碍只有进入全局 costmap 后才会影响本插件。

## 参数

参数位于 planner ID 下，例如 `GridBased.voronoi_weight`。
`cost_travel_multiplier`、`voronoi_weight`、`clearance_weight` 和
`straightening.min_clearance` 支持通过 planner_server 参数服务热更新。
可以用原子参数服务一起修改多个值，下一次规划读取通过校验的整组参数。
其余参数在 lifecycle configure 时读取并声明为只读。

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `allow_unknown` | false | 允许轮廓进入未知格；未知仍有较高代价 |
| `tolerance` | 0.0 m | 目标附近允许的平面误差；目标本身必须在地图内 |
| `max_on_approach_iterations` | 1000 | 找到容差候选后继续尝试精确目标的扩展次数，0 立即采用候选 |
| `max_iterations` | 1000000 | 搜索扩展上限，必须为正 |
| `max_planning_time` | 5.0 s | 距离场、搜索、优化、最终校验的总算法预算；超时抛出 Nav2 异常 |
| `cost_travel_multiplier` | 2.0 | 真实 costmap 代价权重 |
| `voronoi_weight` | 4.0 | 越大越倾向中轴路径 |
| `clearance_weight` | 2.0 | 不足偏好净空时的软惩罚 |
| `preferred_clearance` | 0.8 m | 到障碍方格的中心净空偏好，不是 footprint 外额外距离 |
| `influence_distance` | 2.0 m | 超出此净空时不再强制靠近中轴 |
| `turn_penalty` | 0.05 m/rad | 搜索转向代价，偏好少拐弯 |
| `use_final_approach_orientation` | false | true 时最后 yaw 沿最终路径，否则保留请求 yaw |
| `try_grid_path_first` | true | 先验证原始与端点感知的备选栅格路线；关闭时直接进行支持多端点连接的严格八方向搜索；转向惩罚仅用于严格方向搜索 |
| `publish_voronoi` | false | 在成功规划时发布新版本的骨架到 `<planner_id>/voronoi_grid`，100 为骨架，0 为背景 |

`straightening.*` 由本包的 `PathProcessingOptions` 和 `PathProcessor` 实现，参数如下：

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `output_spacing` | 0.05 m | 输出点最大间距 |
| `collision_check_step` | 0.025 m | 平移/转向采样的最大轮廓移动距离，最多半格 |
| `min_clearance` | 0 m | 在已 padded footprint 外额外增加的净空；同时作用于搜索和输出 |
| `max_shortcut_length` | 20 m | 直线候选覆盖原路径的最大弧长 |
| `shortcut_candidate_spacing` | 0.25 m | 直线候选终点之间的弧长间距 |
| `max_cost_ratio` | 1.05 | 优化段加权积分代价相对原段的最大比例 |
| `max_center_cost` | 252 | 路径中心允许进入的最大已知代价 |
| `peak_cost_tolerance` | 30 | 优化段峰值代价相对原段最多增加的值 |
| `corner_radius` | 0.4 m | 拐角期望圆弧半径，0 关闭圆弧处理 |
| `min_corner_angle` | 0.1745329252 rad | 圆弧处理的最小角度，约10° |
| `max_corner_angle` | 2.6179938780 rad | 圆弧处理的最大角度，约150° |
| `max_shortcut_time` | 1 s | 直线化/圆弧优化的软预算，最终校验仍受总规划预算约束 |

峰值容差 **30** 与积分代价比 **1.05**
允许圆滑路径适度跨越离散中轴产生的软代价脊，同时限制积分代价增长。
这不放宽 footprint 或额外净空检查。峰值容差5会在LCG侧向入口拒绝可行的平滑连接。
后处理内部的未知策略和代价权重由规划器统一设置；不提供独立的
`straightening.allow_unknown` 或 `straightening.cost_travel_multiplier` 参数。

`tolerance>0` 时始终优先尝试精确目标；遇到可行候选后按上述扩展预算继续搜索，
候选之间优先选择更接近请求位置的点。预算耗尽/搜索结束可返回容差内的已验证终点；
硬时间预算到期仍报超时。取消始终抛 `PlannerCancelled`，不会返回半条路径。
总算法预算不包括插件 mutex 等待、costmap 快照复制及 ROS 消息序列化；
时间检查是协作式的，单次分配/复制不保证实时抢占。

## 测试与公平比较

```bash
cd /home/jazzy/nav_t_ws
colcon test --base-paths src/voronoi_global_planner \
  --packages-select voronoi_global_planner --event-handlers console_direct+
colcon test-result --test-result-base build/voronoi_global_planner --verbose
```

测试包含距离场与暴力最短距离对照、骨架位置、缓存/切图/增删障碍、窄走廊、
长方形 footprint、完整轮廓内部障碍、斜穿角点、目标容差、最终朝向、未知策略、
取消、超时和 pluginlib 实际加载/lifecycle。真实地图可使用已有比较脚本，显式选择
`--planners voronoi`，仅加载本插件。比较时可指定 `--planners smac2d,voronoi`，
所有插件共用同一 costmap 与 footprint。只有显式加入 `smacstraight` 对照时才需另行安装
SmacStraight；该对照插件不是 Voronoi 的依赖。`voronoi` 不加入脚本的默认规划器集合。

本机真实 Nav2 插件测试结果与复现命令见 [docs/validation.md](docs/validation.md)。
独立编译、32项包内测试、导出接口、共享库依赖及地图回归验证见
[docs/standalone.md](docs/standalone.md)。
C10 起终点接入及候选路线修复、35项包内测试和实地图回归见
[docs/c10_fix.md](docs/c10_fix.md)。
