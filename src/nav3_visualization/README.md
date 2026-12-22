# Nav3 导航可视化

导航 RViz 新增绿色“实际行走轨迹”显示，原有地图与规划路径显示保留。六阶段诊断继续使用独立的 `scan_debug_rviz` 窗口，目前不合并配置。独立入口和图例见[SCAN 调试说明](../../modules/Nav3_Local_Planner_ws/src/scan_planner/docs/debug_visualization.md)。

当前阶段固定保留“导航 RViz + SCAN RViz”两个窗口；先验证 FAST-LIO 时间戳等其他环节，之后再由操作者确认是否整合。打开任一窗口都不发送导航任务或启动底盘。

`nav3_visualization` 在 RViz2 中同时显示降采样全局地图、局部地图窗口、实际交给 SCAN 的全局路径、SCAN 局部轨迹和机器人已走过的定位轨迹。它只负责显示，不向导航管理器发送目标，也不修改定位或规划使用的完整地图。

导航 RViz 的 `Route Goals (全局目标点)` 默认开启，订阅 `/nav3/viz/route_goals`。黄色球体依次标出 R11、R12、R6、R7、R8，红色球体标出终点 R10。文字为区域编号。固定标记来自 `nav3_navigation_manager/config/entry_route.yaml` 的 `target`，在可视化节点启动时读取，文件存在时未执行任务也显示；该文件为可选现场配置，仓库未提供时只提示缺失并继续显示当前导航端点和路径，不使用虚构坐标。可通过route_markers节点的route_config参数显式指定。白环跟随 `/nav3/managed_path` 的末端，路径清空时消失。可在 Displays 中单独关闭目标点图层。

另显示管理器实际提交的导航起点与目标，保留主线端点标记能力。

## 准备可视化地图

从主工作空间执行一次离线采样：

```bash
python3 src/nav3_visualization/scripts/prepare_visual_map.py \
  --source data/maps/building_split_space.pcd \
  --output data/maps/building_split_space_viz_space10_open.pcd
```

默认保留原地图每个 `0.20 m` 体素的一个原始点，最多 30 万点；仅在 `region_id=10` 去除 `z ≥ 11.55 m` 的点。这个高度根据 space_10 的顶部密集点层选定，可以用 `--space10-ceiling-z` 调整。脚本不改变任何点的 XYZ、RGB 或 `region_id`，输出 `map` 坐标系的二进制 PCD 和同名 JSON 参数记录。输出文件位于主仓库已被 Git 忽略的 `data/maps/`，需要在部署机器上自行生成或传输。当前脚本只接受 `building_split_space.pcd` 的二进制 `x y z rgb region_id` 字段布局。

**完整的 `building_split_space.pcd` 仍供定位和 PCT 使用。**可视化文件去顶后不能用于碰撞检测、定位或全局规划；删除的只是 RViz 显示点。修改高度或原地图后需重新运行脚本，生成过程不会自动发生在联合启动期间。

## 启动与话题

完成主工作空间 ROS 构建并加载环境后，独立启动：

```bash
source scripts/source_env.bash
ros2 launch nav3_visualization navigation_visualization.launch.py
```

也可以随联合启动打开，默认不打开：

```bash
ros2 launch nav3_bringup nav3.launch.py visualization:=true
```

| RViz 显示 | 话题 | 坐标系 | 说明 |
| --- | --- | --- | --- |
| 降采样全局地图 | `/nav3/viz/global_map` | `map` | 本包读取小 PCD 后发布一次，Reliable + Transient Local。 |
| 局部地图窗口 | `/fast_lio/local_map` | `odom` | 直接订阅传感器模块发布的完整窗口快照。 |
| 导航起点与目标 | `/nav3/viz/navigation_endpoints` | `map` | 绿色球和“起点”文字表示管理器实际提交给 PCT 的起点；红色球和“目标”文字表示导航目标。PCT 失败后仍保留最近一次标记。 |
| 执行中的全局路径 | `/nav3/managed_path` | `map` | 管理器取消或结束任务时清空。 |
| SCAN 局部轨迹 | `/scan_planner/local_path` | `odom` | 局部轨迹失效时清空。 |
| 实际行走轨迹（绿色） | `/localization/map_path` | `map` | 由 `localization_path_recorder` 累计 `map → base_link` TF中的历史位置，不来自规划路径或速度指令。 |
| PCT 原始全局路径 | `/pct/global_path` | `map` | 默认隐藏，可在 RViz 打开；其旧路径不代表当前任务仍有效。 |

RViz 固定坐标系为 `map`；局部地图和局部轨迹需要有效的 `map → odom` TF 才能与全局地图叠加。未定位时，可暂时将 RViz Fixed Frame 改为 `odom` 单独查看局部输入。PCT 的代价地图可视化仍由独立的 `pct_planner_viz` 提供，本包启动时不加载 Tomogram。

## 实际行走轨迹

随可视化启动自动运行 `/localization/path_recorder`，即使 `rviz:=false` 也会记录，方便单独打开导航 RViz 的实机流程。
默认每秒采样5次，相对上一个记录点移动至少5厘米才追加；跳过超过0.5秒的旧TF，最多保存最近10000个点。
未定位或没有有效TF时不产生轨迹。机器人暂停或任务结束后保留已走路径，便于与规划曲线比较；
轨迹从记录节点启动开始累计，包含遥控移动，多次任务不会自动分段，重启记录节点后重新累计。
消息使用 Reliable + Transient Local，后打开RViz也能显示已有路径。

该轨迹是定位系统估计的实际运动，不是外部测量真值，定位漂移或配准校正也会反映在轨迹中。
观察绿色轨迹与青色全局路径、橙色局部轨迹的偏差，可以检查跟踪偏差和左右摆动。
录包的 `integration`、`diagnostic` 配置同时保存 `/localization/map_path`；回看已有轨迹时无需再启动第二个记录节点。
不要额外启动同名记录节点或在回放该话题时重复发布，以免不同轨迹交替显示。
