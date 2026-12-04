# Voronoi Global Planner

独立 ROS 2 Jazzy / Nav2 `nav2_core::GlobalPlanner` 插件（`voronoi_global_planner::VoronoiPlanner`），通过 Voronoi 中轴软引导与全轮廓平滑后处理，在保持通道居中的同时输出可执行的直线/圆弧全局路径。

---

## 实现思路与特点

### 核心实现思路

1. **缓存式 $O(N)$ 距离场与中轴势场**：规划时锁定并复制 costmap 与 padded footprint；仅在地图尺寸、origin、resolution 或二值障碍布局变化时重建精确二维欧氏距离场，基于最近障碍来源分离提取**中轴包络**（不做破坏拓扑连接的硬细化/剪枝），布局未变时直接复用距离场并叠加最新 inflation 代价。
2. **中轴软约束八邻域 A\***：正向 A\* 沿用标准中心格通行规则，在移动代价中综合真实 costmap 代价、到中轴包络的势场引力、净空惩罚与转向惩罚；通道内贴近中轴，开阔区超出 `influence_distance` 后自然衰减。起终点在局部范围内支持多邻格直接接入与 253 软代价格脱困。
3. **全轮廓直线化与圆角后处理**：合并可达直线段并对拐角做圆弧插值，按 `collision_check_step`（0.025 m）对 **padded 长方形轮廓**做平移与转向扫掠校验。平滑失败时优先尝试通过校验的栅格路径（`fallback=true`）。若起点中心通过检查、栅格路径已离开起点格且中心线可通行，但起始足迹与障碍格重叠，则沿用 SmacStraight 的做法返回原始栅格路径，并将 WARN 限频为 10 秒一次。其余栅格路径校验失败时，再检查起终点直连及经有限个中间点的连续路径，所有候选均失败时返回无有效路径。

### 主要优点与特点

- **独立轻量**：仅依赖标准 ROS 2 / Nav2 接口，无需额外 Voronoi costmap layer，直接由 `planner_server` 加载。
- **通道居中与绕障平衡**：相比纯代价规划器更倾向沿走廊/通道中心行驶，提升障碍净空；同时因采用软约束而非硬骨架剪枝，不会因骨架断裂丢失可行通路。
- **适配长方形车身**：后处理与起终点连接直接校验真实长方形轮廓，避免窄通道下因外接圆近似导致的误拒。
- **工程特性完善**：支持 `cost_travel_multiplier`、`voronoi_weight`、`clearance_weight`、`straightening.min_clearance` 参数热更新，支持 `<planner_id>/voronoi_grid` 骨架去重发布与精确容差搜索。

---

## D1M-A 端侧实测对比（Voronoi vs SmacStraight）

测试平台：D1M-A（RK3588S / `aarch64` / 8 核 / 7.7 GiB RAM），ROS 2 Jazzy + Nav2 1.3.13，Release 编译；统一使用 `1.0 × 0.47 m` footprint、`0.05 m` padding、`0.8 m` inflation、`0.10 m` 分辨率与 `0.02 m` 额外净空。

| 地图（栅格规模） | 规划器 | 冷启动中位数 | 热测 P50 / P95 | 2 Hz 成功率 (P95) | 2 Hz 单核 CPU 均值 | VmHWM 峰值 |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| `VVY4GdI` (~5.95 万) | SmacStraight | 15.3 ms | 20.5 / 33.7 ms | 24/24 (34.3 ms) | 3.17% | 54.1 MiB |
| `VVY4GdI` (~5.95 万) | **Voronoi** | 22.1 ms | 23.1 / 37.9 ms | 24/24 (54.2 ms) | 3.50% | 50.9 MiB |
| `Va4EU8X` (~111 万) | SmacStraight | 32.0 ms | 62.9 / 136.5 ms | 24/24 (135.4 ms) | 8.25% | 69.0 MiB |
| `Va4EU8X` (~111 万) | **Voronoi** | 240.3 ms | 105.4 / 183.5 ms | 24/24 (185.3 ms) | 11.00% | 111.9 MiB |
| `VcjL4X9` (~587 万) | SmacStraight | 32.6 ms | 59.0 / 263.2 ms | 60/60 (262.1 ms) | 13.17% | 114.8 MiB |
| `VcjL4X9` (~587 万) | **Voronoi** | 1,242.4 ms | 86.3 / 265.1 ms | 60/60 (270.2 ms) | 17.16% | 354.9 MiB |

- **热缓存 2 Hz 达标**：三张图热缓存 P95 与 2 Hz 节拍均通过（大图 `VcjL4X9` 60/60 完成，CPU 约多占 4% 单核，未触发 Swap）。
- **冷建场与障碍更新**：大图冷启动（1.24 s）及 3×3 障碍布局变化首帧重建（1.20 s，峰值内存 563.9 MiB）超过单个 500 ms 时隙。

---

## 栅格地图与规划结果

> 图例：**绿点** = 起点，**红点** = 终点，**青色线** = `Voronoi`，**橙红线** = `SmacStraight`。

### 1. 室内小图 `VVY4GdI`（302 × 197，~5.95 万格）

![VVY4GdI 规划结果](docs/images/vvy4gdi_paths.png)

走廊与转角处 Voronoi 明显向通道中心靠拢，拐角更宽裕；热缓存 P95 耗时 37.9 ms，与 SmacStraight（33.7 ms）接近。

### 2. 中型港口图 `Va4EU8X`（920 × 1206，~111 万格）

![Va4EU8X 规划结果](docs/images/va4eu8x_paths.png)

长/中距离路线整体路径长度增幅多在 10% 以内，`Va4EU8X_long_2` 在 Voronoi 上保守净空下界为 `0.01877 m`（无实体相交），`medium_2` 路径比 SmacStraight 长 12.9%。

### 3. 室外大图 `VcjL4X9`（2702 × 2174，~587 万格，局部裁剪）

![VcjL4X9 规划结果](docs/images/vcjl4x9_paths.png)

18 对实景路线中 Voronoi 有 11 对提升了障碍净空下界；其中 `VcjL4X9_long_2` 路径长度仅从 99.48 m 增至 100.28 m（均为 3 次转向），保守净空下界由 **0.364 m** 提升至 **0.928 m**。

---

## 构建与相关文档

```bash
colcon build --base-paths src/voronoi_global_planner --packages-select voronoi_global_planner --cmake-args -DCMAKE_BUILD_TYPE=Release
colcon test --base-paths src/voronoi_global_planner --packages-select voronoi_global_planner --event-handlers console_direct+
```

- 端侧测试方案：[docs/d1m_a_benchmark_plan.md](docs/d1m_a_benchmark_plan.md)
- D1M-A 完整实测报告：[docs/d1m_a_benchmark_results_20261204.md](docs/d1m_a_benchmark_results_20261204.md)
- 独立包与早期验证记录：[docs/standalone.md](docs/standalone.md) · [docs/validation.md](docs/validation.md) · [docs/c10_fix.md](docs/c10_fix.md)
