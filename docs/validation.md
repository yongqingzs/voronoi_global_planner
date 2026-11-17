# 本机验证记录（2026-11-17）

本页保留原场景对照数据。独立包重构后的构建、运行和逐元素地图回归结果见
[standalone.md](standalone.md)。当前32项测试均在 Voronoi 包内运行，安装插件无需 SmacStraight。

最终配置：`multi_map_nav_ros2/params/voronoi_local.yaml`，Jazzy Nav2 1.3.11，Release 构建。
真实 map_server、global_costmap、planner_server 与 ComputePathToPose action，在独立本机 ROS domain 运行。
三组通行场景均使用相同的 1.0×0.47 m footprint、0.05 m padding、0.8 m inflation、衰减3、allow_unknown=true；
Voronoi 额外 footprint 净空 0.02 m。真实地图分辨率由 StaticLayer 加载为 0.1 m。
Voronoi 的 max_cost_ratio=1.05、peak_cost_tolerance=30、corner_radius=0.4，其余见 YAML。

15 项核心 GTest + 1 项 pluginlib/lifecycle GTest 全部通过；原 PathProcessor 的16项测试通过；现有启动参数 pytest 3项通过。
测试包含有/无前置栅格候选、倾斜窄通道、严格方向搜索、未知策略、碰撞、缓存与切图、容差、取消和超时。

## 最终规划结果

| 场景 | 规划器 | 长度 m | 规划 s | 转向事件 | 最长直线 m |
| --- | --- | ---: | ---: | ---: | ---: |
| 长距离多弯路线 | SmacStraight | 113.482 | 0.089 | 7 | 21.75 |
| 长距离多弯路线 | Voronoi | 116.018 | 0.365 | 8 | 37.75 |
| LCG 上部窄通道 | SmacStraight | 16.452 | 0.007 | 0 | 16.45 |
| LCG 上部窄通道 | Voronoi | 16.505 | 0.136 | 0 | 14.01 |
| LCG 中部侧向入口 | SmacStraight | 27.739 | 0.021 | 3 | 16.99 |
| LCG 中部侧向入口 | Voronoi | 28.199 | 0.169 | 3 | 16.95 |

三组场景的两种规划器均成功。长路线 Voronoi 的最长直线更长，路径也稍长；
其它指标并非全面优于 SmacStraight。中部入口两者均为3次转向。
表中时间为本机单次冷缓存测量；场景同时运行，不能作为稳定性能或时延分布的结论。
转向指标按相同0.25m弧长重采样计算，只表示规划几何，不表示实机摆头或跟踪成功率。

## 独立碰撞复核

对三条最终 Voronoi 路径使用已有 `scripts/verify_straight_path.py`，
基于保存的真实 Nav2 costmap，以 Shapely 多边形相交实现另一套平移/转向检查。
步长0.025m，包含 footprint padding 和额外0.02m净空。各场景复核结果见对应的 `voronoi-verification.json`。

| 场景 | 复核姿态数 | 障碍净空保守下界 m | 结果 |
| --- | ---: | ---: | --- |
| 长距离多弯 | 11977 | 0.0894 | 通过 |
| LCG 上部窄通道 | 1665 | 0.2088 | 通过 |
| LCG 中部侧向入口 | 3003 | 0.0767 | 通过 |

负例 `accepted-occupied-start` 使用 LCG 像素 `(300,960,π/2)` 到 `(525,935,0)`；
两种规划器均正确报告 StartOccupied（Nav2 error_code=205），没有返回路径。
未进行实机闭环跟踪、动态障碍回放或非完整约束测试。

## 文件和复现

原始结果根目录：`/home/jazzy/nav_t_ws/src/multi_map_nav_ros2/tmp/voronoi-validation-20261117`。
每个 accepted-* 目录包含 results.json、路径叠加PNG、真实 costmap.npz、三个节点的日志；
通行场景另有独立复核 JSON。其它目录保留开发诊断记录，最终结论以 accepted-* 为准。

```bash
cd /home/jazzy/nav_t_ws/src/multi_map_nav_ros2
source /home/jazzy/nav_t_ws/install/setup.bash
/usr/bin/python3 scripts/compare_global_planners.py \
  --map tmp/VW7En2y \
  --start 136.45,96.45,1.57079632679 \
  --goal 74.75,33.95,-1.57079632679 \
  --planners smacstraight,voronoi \
  --footprint '[[0.5, 0.235], [0.5, -0.235], [-0.5, -0.235], [-0.5, 0.235]]' \
  --footprint-padding 0.05 --inflation-radius 0.8 --cost-scaling-factor 3.0 \
  --allow-unknown true --save-costmap --output tmp/voronoi-reproduction
/usr/bin/python3 scripts/verify_straight_path.py tmp/voronoi-reproduction --planner voronoi
```

LCG 场景使用当前导航栈 `/home/jazzy/nav_t_ws/src/local_planner/maps/lcg/map_000.yaml`，加 `--pixels`：

- 上部：`--start 397,375,1.582916945 --goal 395,210,1.582916945`。
- 中部入口：`--start 350,375,0 --goal 403,590,-1.57079632679`。
