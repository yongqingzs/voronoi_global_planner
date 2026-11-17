# 独立构建与运行验证（2026-11-17）

`voronoi_global_planner` 现在包含自己的 `Point`、`PathProcessingOptions`、
`PathProcessingResult` 和 `PathProcessor`。轮廓碰撞检查、直线化、局部圆弧、
重采样和最终校验编译到 `libvoronoi_core.so`，由本包独立维护。
这些实现及其16项测试根据已有路径处理代码适配而来，保留 Apache-2.0 许可。

公开头文件、源文件、测试、package.xml、CMake 查找/链接/导出声明均无
`smac_straight_planner` 或 `nav2_smac_planner` 依赖。

## 验证环境和结果

构建时清空继承的工作空间环境，仅加载 `/opt/ros/jazzy/setup.bash`，
初始 `AMENT_PREFIX_PATH=/opt/ros/jazzy`。使用独立 build/install/log 目录，
没有使用当前工作空间的已安装 Voronoi 或 SmacStraight。
额外用 `CMAKE_PROJECT_TOP_LEVEL_INCLUDES` 加载 CMake 检查：任何直接或传递的
`find_package(smac_straight_planner)` / `find_package(nav2_smac_planner)` 都立即失败。
整个编译和独立下游工程配置均通过了这项检查。

- 独立 Release 构建、安装成功。
- 本包16项路径处理测试、15项规划核心测试、1项 pluginlib/lifecycle 测试全部通过。
- 仅使用本包导出配置的下游 CMake 工程能编译公开头文件并运行规划/轮廓校验。
- ament index 中找不到 SmacStraight；插件仍能通过 pluginlib 加载、配置和规划。
- `readelf`、`ldd`、`nm -DC` 审计两个共享库：没有 Smac 符号和依赖，
  没有外部 `libpath_processor.so`，没有缺失的动态库，也没有从原工作空间 install 加载库。
- 当前工作空间中的插件也已清理 CMake cache 后重新构建并安装。

完整验证文件位于：

```text
/home/jazzy/nav_t_ws/validation/voronoi_standalone_20261117/
  reject_smac.cmake       # 构建阶段拒绝查找 Smac 包
  build/                 # 独立构建与 GTest 结果
  install/               # 独立插件安装
  consumer/              # 仅使用本包公开接口的下游工程
  consumer-build/        # 下游编译产物
  dependency-audit.json   # 环境、NEEDED、ldd 和符号审计结果
  path-regression.json   # 三组地图的路径/朝向逐元素比较
  maps/                  # 单独加载 Voronoi 的真实 Nav2 规划结果和日志
```

## 地图回归

在上述独立运行环境中，真实 Nav2 planner_server 仅加载 Voronoi 插件。
使用与 [validation.md](validation.md) 相同的地图、footprint、padding、
膨胀参数、起终点及朝向。

| 场景 | 输出姿态数 | 路径长度 m | 本次规划 s | 与重构前的位置/朝向比较 |
| --- | ---: | ---: | ---: | --- |
| 长距离多弯路线 | 2382 | 116.018 | 0.332 | 全部逐元素完全一致 |
| LCG 中部侧向入口 | 597 | 28.199 | 0.144 | 全部逐元素完全一致 |
| LCG 上部窄通道 | 333 | 16.505 | 0.157 | 全部逐元素完全一致 |

规划时间是单次测量，不代表稳定时延分布。本次重构保持已有规划参数和算法行为。
保存本次真实代价地图，并对三条输出再次执行独立 Shapely 扫掠碰撞复核。
三组均通过，分别检查11977、3003、1665个姿态；额外净空为0.02m，检查步长为0.025m。
未增加实机闭环或动态障碍测试结论。

## 独立复现命令

下面的命令在清空工作空间环境的新 shell 中，仅构建本插件：

```bash
env -i HOME="$HOME" USER="$USER" PATH=/usr/bin:/bin LANG=C.UTF-8 \
  /bin/bash --noprofile --norc
source /opt/ros/jazzy/setup.bash
colcon --log-base /tmp/voronoi-independent/log build \
  --base-paths /home/jazzy/nav_t_ws/src/voronoi_global_planner \
  --build-base /tmp/voronoi-independent/build \
  --install-base /tmp/voronoi-independent/install \
  --packages-select voronoi_global_planner --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE=/usr/bin/python3
source /tmp/voronoi-independent/install/local_setup.bash
colcon --log-base /tmp/voronoi-independent/log test \
  --base-paths /home/jazzy/nav_t_ws/src/voronoi_global_planner \
  --build-base /tmp/voronoi-independent/build \
  --install-base /tmp/voronoi-independent/install \
  --packages-select voronoi_global_planner --event-handlers console_direct+
colcon test-result --test-result-base /tmp/voronoi-independent/build --verbose
```

正常工作空间的编译和启动命令见 [README.md](../README.md)。比较脚本使用
`--planners voronoi` 即可单独验证本插件。只有显式选择其它规划器作对照时才需要
安装对应的对照插件。
