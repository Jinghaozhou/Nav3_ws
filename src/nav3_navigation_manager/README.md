# Nav3 导航任务管理器

本功能包位于主仓库，管理一次三维导航任务。它不运行雷达、定位、PCT 或 SCAN，也不直接发布速度；总启动包后续负责启动这些节点并传入统一参数。

主 bringup 现已启用 `/nav3/task_heartbeat`：管理器以 5 Hz 发布当前是否有活动任务，
SCAN 在 1 秒失联或收到失活状态后撤销旧路径，心跳恢复不会恢复旧任务。
独立 SCAN 启动默认不要求该心跳。管理器检查 PCT 端点距离后，会将有效路径连接到
精确请求目标，再由 SCAN 对连接段做碰撞检查，避免栅格化高度替换任务终点。

SCAN 的 `REPLANNING` 表示限时局部重规划；`motion_allowed=true` 时控制器可跟踪已复检的旧执行窗口，`false` 时停车重试，两种状态下管理器均保留 Action 并发布任务心跳，不重新发目标。独立的 `avoidance_timeout_sec` 默认 5 秒；超过该时限或收到终止状态、定位许可撤销、数据/TF过期时终止任务。控制器消息必须持续新鲜。详见
[SCAN 重规划说明](../../modules/Nav3_Local_Planner_ws/src/scan_planner/docs/replanning.md)。

本轮默认重复测试目标为 `config/space10_repeatable_goal.yaml`，
map 坐标约 `(-2.775160,35.362812,5.799673)`，实测规划约 2.82 m。
每次从 `(-0.450,36.930,5.800)` 附近出发，水平半径 0.5 m、高度 ±0.2 m；
配置内路线范围为 2～4 m。客户端在规划前、确认后检查起点区域，终点固定不随起点更新，
显式增加 CLI 路线限长也不能覆盖配置中的 4 m 上限。每次仍须实时预检和操作者确认。

先前短距离对照目标 `config/space10_short_test_goal.yaml` 保留，
map 坐标约 `(-1.675160,35.662812,5.808376)`。原长目标配置保留用于回归。
短目标已通过静态 PCT 和录制障碍快照检查，执行时显式指定 `--goal-file` 和 `--max-route-length 1.5`，
仍需实时预检和操作者确认，不能把录制位置当成当前机器人位置。

## 接口

| 名称 | 类型 | 用途 |
| --- | --- | --- |
| `/nav3/navigate_to_pose` | `nav3_navigation_manager/action/NavigateToPose` | 接收 `map` 中的三维目标，提供阶段、当前位置、距离反馈和终止结果。 |
| `/localization/navigation_allowed` | `std_msgs/msg/Bool` | 定位模块的持续导航许可，超过 1 秒未更新或为 false 时拒绝/终止任务。 |
| `/scan_planner/status` | `scan_planner_msgs/msg/PlannerStatus` | SCAN 任务状态；按新的 `path_id` 对应当前任务。 |
| `/scan_planner/execution_state` | `scan_planner_msgs/msg/ExecutionState` | 控制器心跳和实际轨迹跟踪状态；超时或持续未跟踪当前任务时撤销路径。 |
| `/pct/plan` | `pct_planner_interfaces/srv/Plan` | 用当前 `map → base_link` 位姿和用户目标请求三维路径。 |
| `/nav3/managed_path` | `nav_msgs/msg/Path` | 管理器独占的任务路径，Reliable + Transient Local；启动、取消、失败或到达时发布空路径。 |
| `/nav3/navigation_endpoints` | `geometry_msgs/msg/PoseArray` | 最近一次导航请求的起点和目标，`poses[0]` 为实际提交给 PCT 的起点，`poses[1]` 为目标；即使规划失败也保留，供 RViz 诊断。 |
| `/nav3/navigation_state` | `std_msgs/msg/String` | `READY`、等待原因或活动阶段；Reliable + Transient Local。 |

目标必须为 `header.frame_id=map` 且 XYZ 有限。第一版仅使用目标位置，不执行最终朝向调整，也不从 RViz 二维点击推断高度。只允许一个活动任务；新目标在旧任务结束前被拒绝。PCT 服务可以在首次请求时初始化完整地图，因此 `PLANNING` 阶段可能较长。超时阈值见 `config/navigation_manager.yaml`。

管理器先检查定位许可、SCAN 规划器与控制器状态、PCT 服务及当前 TF，再接受目标。规划成功后重新核对当前位置，拒绝从旧位置生成或起终点偏差过大的路径，再发布到 `/nav3/managed_path`。SCAN 的 `path_topic` 必须指向这个话题，不能直接订阅 PCT 保留的 `/pct/global_path`。管理器等待 SCAN 的新 `path_id`，仅用该编号对应的状态判断到达或失败；控制器必须在限定时间内跟踪同一编号。取消或故障后发布空路径并等待新指令；局部障碍触发限时停车重规划，全局路径不自动重新请求。Action 的取消结果表示撤销路径已发布，实体停车仍需在 SCAN 与底盘联调时验收。

## 显式联调放行模式

默认 `bypass_checks=false`，保持上述判断。显式传入 `bypass_checks:=true` 时，管理器跳过接收目标和执行期间的定位许可、SCAN 状态/控制器心跳、PCT 服务就绪、TF 时间戳新鲜度、路径起终点距离一致性、SCAN 故障状态、路径接收/跟踪超时等判断。管理器仍需要可查询的 `map → base_link` TF 来构造 PCT 起点，并需要 PCT 返回成功且格式有效的非空路径；目标与路径的坐标系和坐标有效性、单任务占用、SCAN `path_id` 归属、主动取消和空路径撤销仍保留。此模式将单次任务最长时间限制为 `bypass_max_task_duration_sec=45.0` 秒，超时撤销路径。

此参数只作用于导航管理器；SCAN 自身的定位许可、局部输入超时、碰撞检查和底盘命令超时仍按各自配置执行。联调时可独立启动：

```bash
ros2 launch nav3_navigation_manager navigation_manager.launch.py bypass_checks:=true
```

本次高度诊断可额外显式设置 `start_z_override_enabled:=true start_z_override_m:=5.542`，仅将管理器发给 PCT 的起点高度改为 5.542 m；实时 TF、目标高度和其他节点的位姿均不改变。默认关闭，使用时管理器会同时记录原始 TF 高度和请求高度。该参数可能使规划路径起点与机器人实际高度不一致，仅用于定位高度问题的隔离实验。

## 独立启动与联调

```bash
source /home/jinghao/Nav3_ws/scripts/source_env.bash
ros2 launch nav3_navigation_manager navigation_manager.launch.py
```

在总启动文件中将 SCAN 配置为：

```text
path_topic:=/nav3/managed_path
require_localization_permission:=true
localization_permission_topic:=/localization/navigation_allowed
```

实体底盘联调前，SCAN 的 `cmd_vel_topic` 应先指向隔离话题。当前版本未实现任务管理器失联心跳保护：若管理器进程突然退出，SCAN 可能继续执行已收到的路径；接入底盘前须单独解决并验收这一场景。速度指令仍由 SCAN 产生，底盘驱动需具备命令超时停车能力。

## space_10 固定测试目标

后续固定目标从 [`config/space10_fixed_goal.yaml`](config/space10_fixed_goal.yaml) 读取：
`map` 坐标 **`(-3.975159799676308, 29.962812033350495, 5.785488151566924)`**。
参考位置为 `(-4, 30, 5.542)`，默认任务使用附近经 PCT 输出终点回投并再次验证的实际坐标，
不会根据当前站位重新生成“前方一米”。验证使用统一地图、Go2 base_link 参考和
`pct_path_z_offset=-0.333`；依据见[目标验证记录](config/space10_fixed_goal_validation.yaml)。
旧 IMU 模式的 `(-3.975159755,29.962812060,5.924292376)` 只保留为历史记录，不混用高度。

配置只保存目标，联合启动不会自动发送。完整流程、两个 RViz 和现场确认步骤见
[固定目标完整流程](../../scripts/README.md#jh-主机固定目标完整流程)。

```bash
source scripts/source_go2_env.bash
# 默认目标先预检，不发送 Action
python3 scripts/navigate_to_target.py --check-only \
  --output "log/fixed_check_$(date +%Y%m%d_%H%M%S).json"
# 实时预检通过、操作者批准后，在交互终端执行；仍需输入“确认执行”
python3 scripts/navigate_to_target.py --timeout 180 \
  --output "log/fixed_task_$(date +%Y%m%d_%H%M%S).json"
```

每次任务与重试均需重新确认；规划预检不代表实机已经到达。
不要直接调用 Action 绕过实机测试确认环节。管理器目前只使用目标位置，不执行最终朝向。


## 固定目标点2：截图参考点附近

独立目标文件为 [`config/space12_fixed_goal2.yaml`](config/space12_fixed_goal2.yaml)，
坐标为 **`map=(-5.575159820946601, 22.9628120790441, 5.7799393288459875)`**。
它位于截图 `region_id=12` 的参考点 `(-5.559654,22.944775,5.492446)` 水平约 2.38 cm 处。
目标高度使用生产 PCT 终点及 Go2 `base_link` 的 `pct_path_z_offset=-0.333`，不直接使用点云表面 Z。

从原测试起点中心 `(-0.45,36.93,5.8)` 离线规划约 **15.41 m**；终点再次查询误差为 0。
路径按不超过 2 cm 间隔采样，955 个采样均未进入 PCT 代价 ≥50 的格子。
这是静态地图规划验证，不是实时 SCAN 碰撞验收或实机到达；起点 X 增加 0.25 m 的额外查询未找到路径，
因此不能将整个原起点范围都视为已验证。完整依据见[目标点2验证记录](config/space12_fixed_goal2_validation.yaml)。
原默认目标和目标点1保持原配置，目标点2通过文件显式选择：

```bash
source scripts/source_go2_env.bash
# 准备链路正常后，只规划检查，不发送运动任务
python3 scripts/navigate_to_target.py --check-only \
  --goal-file src/nav3_navigation_manager/config/space12_fixed_goal2.yaml \
  --max-route-length 18 --output log/fixed_goal2_check.json
```

目标点2的实机测试仍须重新检查实际起点、全路线障碍、定位许可与碰撞包络，并由操作者批准一次任务。
