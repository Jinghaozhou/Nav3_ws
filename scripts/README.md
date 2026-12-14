# 构建与运行脚本

## 后续测试流程（2026-12-07起）

取消固定90秒观察窗口、自动截图与RViz窗口排列/置前。后续测试不运行或复制历史
`log/` 下的 `static_permission_probe.py`、`wait_permission.py`、`capture_*`、`layout_rviz.py`。
历史截图和观察记录仅供回溯。两个RViz继续独立显示，保留操作者调整的窗口与视角。

正常启动直接使用项目自身的就绪判定，不运行额外的准备诊断，也不增加固定等待。
定位初始化、许可、TF/消息新鲜度、目标路径预检、碰撞检查及每次运动确认继续生效。

`scripts/run_nav3.py` 仅在启动失败（节点未就绪、启动异常或就绪前非零退出）后询问：
**是否启用一次并行只读诊断？** 输入 **启动诊断** 才运行统一的 `scripts/diagnose_startup.py`。
拒绝、EOF、非交互终端或120秒未答复均跳过；不自动重试启动或运动。
成功启动、正常退出及操作者中断不触发该诊断。

统一脚本并行检查网络、主机资源、配置文件和ROS数据/TF/参数，统一输出各项通过/失败及JSON报告。
ROS发现与响应有最长等待期限，收到所需信息可提前结束，不是固定时长稳定性观察。
诊断不请求PCT生成路径、不发送Action或速度、不切换机器人模式，不操作RViz。
单独的目标预检失败时，Codex同样先解释失败并询问，获同意后才调用该脚本；
不能把诊断通过当作运动许可或完整路径碰撞验收。

非交互启动失败会保留失败记录和后续命令。操作者选择诊断时，在已加载同一ROS环境的终端运行：

```bash
python3 scripts/diagnose_startup.py --failure-record log/startup_diagnostics/<失败记录>.json
```

该命令仍需终端明确输入“启动诊断”。不要用伪造失败原因或管道回答绕过确认。

## 当前实机定位许可模式

日常实机入口恢复默认宽松许可：`localization_permission_after_initialization:=true`，
对应定位节点 `navigation_permission.allow_after_initialization=true`。
首次有效定位被应用后，只要已应用定位状态未重置，定位节点就保持许可；各项新鲜度诊断继续记录。
SCAN 的输入超时、碰撞检查、任务心跳、轨迹租约，以及管理器的 TF/消息检查仍保持原值，
`manager_bypass_checks:=false`。固定观察窗口已取消，每次运动前的操作者确认仍保留。
变更模式须在下一次启动时生效，并检查实际节点参数；本设置不发送导航目标。

如需严格模式对照，显式传入 `localization_permission_after_initialization:=false`。
历史时间戳回归脚本 `validate_fastlio_timestamps.py` 故意保留严格模式，不随日常实机入口切换。

## 实机运动必须经过操作者确认

测试分为“准备与检查 → 操作者明确确认 → 执行一次任务 → 停车核验”。
“设备已连接”“可以开始检查”只启动准备阶段，不替代本次运动确认。
Codex 操作时，应先用普通聊天文字向操作者展示本次起点、目标、距离、限速、定位/TF 检查结果与
独立调试 RViz，再等待操作者在聊天中明确回复“确认执行本次固定目标任务”，之后才发送目标。
操作者反馈多次提交选项弹窗后 Codex 面板灰屏，后续不再用选项表单承载确认；
程序终端中的确认门仍保留，不因客户端灰屏而自动确认或重试运动。
每次新目标、重试或取消后重新执行，都重新确认，不自动沿用上一次答复。
本步骤是测试客户端的发令流程；直接调用 Action 或其他速度发布程序不经过客户端，
实机测试不使用它们绕过确认。

两个测试客户端默认都需要交互终端，目标/路径预检后等待输入 **确认执行**。
回车、其他回答、Ctrl+C、EOF 或 120 秒未确认均不发目标，非交互管道也不接受。
等待时持续处理 ROS 回调；确认后重新检查 READY、TF 年龄 ≤0.5 秒、
位移变化 ≤0.10 米、朝向变化 ≤5°。条件改变就结束，重新预检、重新确认。
没有跳过确认的参数；确认不代替碰撞检查、定位许可、心跳或底盘超时保护。

```bash
source scripts/source_go2_env.bash
# 本轮使用约 2.8 m 的固定重复测试目标，只规划，不发送 Action
python3 scripts/navigate_to_target.py --goal-file src/nav3_navigation_manager/config/space10_repeatable_goal.yaml \
  --max-route-length 4 --check-only --output "log/fixed_check_$(date +%Y%m%d_%H%M%S).json"
# 操作者看过检查结果后，在交互终端执行；仍会等待本次确认
python3 scripts/navigate_to_target.py --goal-file src/nav3_navigation_manager/config/space10_repeatable_goal.yaml \
  --max-route-length 4 --timeout 180 --output "log/fixed_task_$(date +%Y%m%d_%H%M%S).json"
```

地图目标客户端 `navigate_to_target.py` 同样先预检，再等待确认；`--check-only` 只规划。
该客户端在原有 45 秒准备期限内同时等待 READY、规划服务和新鲜 TF，
避免启动时先收到队列中的旧 TF 就立即退出；持续过期仍拒绝进入确认环节。
准备、确认后和任务运行期间均保留原有 TF 年龄门限，不因等待而放宽。
用 Codex 执行时保留交互终端，不能自动填入确认文字；只能在操作者批准本次目标后继续。
第一次静止检查与无底盘规划时保持 `chassis:=false`；演示和录包回看均不连接 SDK。

新增可视化先使用独立 `scan_debug_rviz` 验收；原有导航 RViz 继续保留。
[实机截图、图例与验收步骤](../modules/Nav3_Local_Planner_ws/src/scan_planner/docs/visual_review.md)。

## FAST-LIO 时间戳历史数据验证

当前继续保留原导航 RViz + 独立 SCAN RViz，其他环节验证完成后再由操作者决定是否整合。
时间戳验证脚本不打开 RViz，不启动实体驱动、底盘或任务，只在隔离域重算生产准备链路：

```bash
source scripts/source_go2_env.bash
export ROS_DOMAIN_ID=97
export OPENBLAS_NUM_THREADS=1
/usr/bin/python3 scripts/validate_fastlio_timestamps.py \
  --bag data/bags/wide_joint_repeat_20261124 \
  --bag data/bags/fixed_3m_test_20261128_160242 \
  --seconds 75 --output "log/fastlio_timestamp_replay_$(date +%Y%m%d_%H%M%S)"
```

脚本强制 ROS 域 97、本机通信，只以 1 倍速播放 `/lidar_points` 和 `/imu`，
由播放器提供 `/clock`；不播放旧里程计、TF、派生地图、路径或速度指令，不修改录包采样时间。
以 `driver:=false use_sim_time:=true chassis:=false` 重新启动 FAST-LIO、定位、点云窗口与 SCAN，
保留当前碰撞、TF 和定位许可门槛。没有发送导航 Action。
结束原始输入后主动推进仿真时钟 4 秒，验证过期保护；随后正常停止子进程。

输出包括输入数据库检查、原始记录时间审计、逐消息 `timing.csv`、定位/规划状态、启动日志和 `result.json`。
时间诊断目录从启动日志中的 `时间诊断记录` 查找，生产许可 CSV 可区分地图与 TF 新鲜度。
脚本记录测量结果，不能仅以进程退出码代替验收判定。
2026-11-29 的逐帧源时间核对、最终判据和图表在
`log/fastlio_timestamp_replay_20261129/`，结论见联调记录实验 47。
输出时间应对照 FAST-LIO **筛选后保留点的结束时间**，不能要求始终等于原始点云最大 offset。
ROS 原始消息已带驱动时间映射结果，因此该回放不覆盖真实设备上电时的时钟锚定或长期硬件漂移。

## 地面边界历史点云离线验证

`validate_ground_boundary.py` 顺序读取已关闭录包中的碰撞窗口与 TF，分别执行保存的旧版和当前地面过滤回调。
脚本使用隔离 ROS 域 97，在处理前把输出发布器替换为内存收集器；不启动驱动、SDK、导航或 RViz，不回放速度。
旧版文件必须是修改前保存的完整 `collision_ground_filter.py`；输出目录必须不存在。

```bash
source scripts/source_go2_env.bash
OPENBLAS_NUM_THREADS=1 python3 scripts/validate_ground_boundary.py \
  --before-file /path/to/before_collision_ground_filter.py \
  --bag data/bags/scan_legacy_live_20261130_181114 \
  --bag data/bags/scan_legacy_approved_20261130_182115 \
  --output "log/ground_boundary_replay_$(date +%Y%m%d_%H%M%S)"
```

输出逐帧数量、启动前/运动/停车后分类、处理耗时和对照快照；验证地面模型一致、源时间戳保留、
缺少支撑时两版都不发布新快照。回放通过仅证明历史输入上的行为，不代表新实机环境已验收。
运行回归测试：`colcon test --merge-install --packages-select nav3_bringup`。
新的地面边界诊断话题为 `/fast_lio/ground_boundary_recovered`，默认 diagnostic 录包已收录；
若使用自定义 topics 文件，也应加入该话题。两份 RViz 配置保持分开，不自动合并。

## JH 主机固定目标完整流程（约 2.8 m 重复测试）

本轮默认目标为 **`map=(-2.775159739855212,35.36281214715257,5.799672531258299)`**，
配置在 `space10_repeatable_goal.yaml`。这是从当前实机位置筛选后保存的固定坐标，
后续每次测试只读取该坐标，不根据起点重新生成终点。
将机器人放在 **`map=(-0.450,36.930,5.800)`** 附近，水平半径 **0.5 m**、高度误差 **±0.2 m**。
客户端在规划前和运动确认后检查起点区域，区域外拒绝发令；路线长度必须在 **2～4 m**。
即使命令传入更大的 `--max-route-length`，也不能放宽配置中的 4 m 上限。
当前实际 PCT 路线约 2.82 m，实时障碍快照 314 个包络采样无拒绝，尚未完成实机到达验收。
每次都重新检查定位、实际路线、现场净空，并等待操作者确认一次运动。

客户端不传 `--goal-file` 时使用本轮重复测试目标。以下两个旧目标配置保留为显式回归选择：

先前短距离对照目标为 **`map=(-1.675159689163527,35.66281237585743,5.808375984673432)`**，
配置在 `space10_short_test_goal.yaml`。从最后录制的静止位置规划约 1.065 m，
录制障碍快照中 122 个包络检查样本均通过；这不代表当前实机位置或当前净空。
执行前仍需实时定位、路线预检和操作者确认。
旧短任务仍须显式限制 `--max-route-length 1.5`；若实时路线超过 1.5 m，客户端在确认前拒绝，
不会因为当前起点已变化而悄悄执行更长路线。
下面的完整流程使用本轮约 2.8 m 的固定目标。

参考位置是 `map` 中的 `(-4, 30, 5.542)`，任务目标使用其附近经 PCT 终点回投并复验的
**`(-3.975159799676308, 29.962812033350495, 5.785488151566924)`**。
旧长目标从[原长目标配置](../src/nav3_navigation_manager/config/space10_fixed_goal.yaml)显式读取，
不按每次当前位置重新生成“前方一米”，也不在预检失败时自动更换终点。
[验证依据](../src/nav3_navigation_manager/config/space10_fixed_goal_validation.yaml)记录所用地图、参考点和高度参数。
原长目标用于后续回归，尚未完成到该点的实机到达验收；每次执行都重新使用实时 TF 和现场净空检查。

SCAN 已加入完整尾段验证、经完整验收的初始样条备用选择，以及有条件保留旧曲线的 REPLANNING 状态。
旧曲线不续期、不从头播放，最新地图或定位许可失效仍停车。
规则和参数见[重规划说明](../modules/Nav3_Local_Planner_ws/src/scan_planner/docs/replanning.md)。

本流程沿用实验 31 的本机 Go2 TF、地面滤波和细栅格配置。每个终端先
`source scripts/source_go2_env.bash`；下面各长期进程在独立终端运行。

```bash
# 1. 先录诊断数据
ros2 launch nav3_bag_recorder record.launch.py profile:=diagnostic

# 2. 启动感知、定位和规划，底盘保持关闭；保留原有导航 RViz
OPENBLAS_NUM_THREADS=1 python3 scripts/run_nav3.py \
  chassis:=false robot_model:=go2 initial_region:=space_10 \
  localization_permission_after_initialization:=true manager_bypass_checks:=false \
  scan_check_local_collision:=true scan_gravity_aligned:=true scan_collision_window_sec:=2.0 \
  pct_path_z_offset:=-0.333 scan_ground_filter:=true scan_ground_fit_radius:=3.0 \
  scan_override_config:="$PWD/src/nav3_bringup/config/go2_jh_scan.yaml" \
  scan_debug_visualization:=true timing_diagnostics:=true visualization:=true

# 3. 另开新增诊断 RViz；不合并原有配置
ros2 launch scan_planner debug_visualization.launch.py \
  fixed_frame:=nav_odom raw_cloud_topic:=/fast_lio/collision_map

# 4. 从实时位置到固定目标预检，输出起终点、路线长度和结果；不发送 Action
python3 scripts/navigate_to_target.py --check-only \
  --goal-file src/nav3_navigation_manager/config/space10_repeatable_goal.yaml \
  --max-route-length 4 \
  --output "log/fixed_check_$(date +%Y%m%d_%H%M%S).json"

# 5. 操作者检查两个窗口、固定目标和整条路线，并明确批准本次运动后，再接入底盘
ros2 launch go2control bridge.launch.py interface:=eno2 dry_run:=false

# 6. 交互终端执行同一固定目标，再次预检后等待输入“确认执行”
python3 scripts/navigate_to_target.py --timeout 180 \
  --goal-file src/nav3_navigation_manager/config/space10_repeatable_goal.yaml \
  --max-route-length 4 \
  --output "log/fixed_task_$(date +%Y%m%d_%H%M%S).json"
```

未获操作者确认时停在准备/预检阶段，不自动填入确认，也不把连接设备视作批准运动。
结束后核验 Action 结果、速度归零与现场停车，停止底盘桥接，再正常结束其他进程和录包，
等待 `Recording stopped` 和 `metadata.yaml`。失败后保留记录，不自动重试或改用前方一米目标。
`--target X Y Z` 和 `--goal-file 路径` 仅供另行明确指定任务；二者互斥且仍需确认。
`navigate_forward.py` 保留为明确选择的短距离辅助检查，不再是完整流程的默认目标入口。

## JH 主机 Go2 TF 实机测试

新 TF 下已完成一次前方 1 米闭环（实验 29）。以下参数只对应本轮安装状态和近似平地，
路径输出高度补偿为实机预检测得的 `-0.333 m`，地面拟合邻域为 3 m。
实测使用的本机细栅格配置及其配套 SCAN 搜索范围修改未纳入本轮提交，
因此下列命令只用于静止检查 TF 和地面滤波，不作为完整运动测试的复现命令：

此处是实验29的历史严格模式命令；当前日常实机许可模式以前文为准。

```bash
source scripts/source_go2_env.bash
OPENBLAS_NUM_THREADS=1 python3 scripts/run_nav3.py \
  chassis:=false robot_model:=go2 \
  localization_permission_after_initialization:=false manager_bypass_checks:=false \
  scan_check_local_collision:=true scan_gravity_aligned:=true scan_collision_window_sec:=2.0 \
  pct_path_z_offset:=-0.333 scan_ground_filter:=true scan_ground_fit_radius:=3.0 \
  timing_diagnostics:=true
```

`OPENBLAS_NUM_THREADS=1` 限制本轮 Python 地面拟合等小矩阵计算的 BLAS 线程数；
3 m 参数只限定拟合候选邻域，所有输入点仍参与后续障碍输出，原有拟合质量门限保留。
定位与 SDK 位移仍有差异，地面滤波存在短暂拒绝快照，不能据一次到达认定全部联调问题已解决。
本机复核文件为 `log/go2_tf_full_20261126/verification.json`，不随仓库发布。
可共享的实测结果与已知问题见[联调记录](../report/联调记录.md)实验 29。

## JH 主机指定地图终点（历史 IMU 参考点）

本次地图与安装状态下，PCT 原生路径比 `base_link` 高约 0.2 m；显式调整输出参考，
并使用保留原机器人包络的细栅格、滚动局部规划配置：

```bash
scripts/start_go2_nav3.sh robot_model:=imu chassis_interface:=eno2 pct_path_z_offset:=-0.2 scan_ground_filter:=true \
  scan_override_config:="$PWD/src/nav3_bringup/config/go2_jh_scan.yaml" visualization:=true

# 所有其他终端加载相同环境；检查只调用 PCT，不发送导航 Action
source scripts/source_go2_env.bash
python3 scripts/navigate_to_target.py --target -3.975159755 29.962812060 5.924292376 \
  --check-only --output log/target_check.json

# 已验证的终点；输出文件须为新文件
python3 scripts/navigate_to_target.py --target -3.975159755 29.962812060 5.924292376 \
  --timeout 180 --output log/target_task.json
```

长距离客户端先检查 PCT 路径和端点，最多接受 20 m 路线；执行中监视 TF、
0.8 m 路线走廊及行程范围。超时、信号中断或检查失败会请求取消。
原 `navigate_forward.py` 继续保留其 1 米短任务限制。

## zwz 主机 Go2 部署入口（历史短任务示例）

以下保留该主机的独立部署记录；当前 JH 固定目标完整流程以前文为准。

本机网卡为 `enp130s0=192.168.123.5/24`（Go2）和
`enxe466e592e70a=192.168.1.5/24`（MID360）。两条持久连接分别为
`nav3-go2`、`nav3-devices`，默认互联网路由仍由 Wi-Fi 提供。
板载 RTL8125 使用带 Secure Boot 签名的 `r8125 9.016.01` DKMS 模块。

```bash
# 启动完整实机链路；不会自动发送导航目标
/home/zwz/Nav3_ws/scripts/start_go2_nav3.sh visualization:=true

# 每个录包、诊断、发目标的终端都加载此环境
source /home/zwz/Nav3_ws/scripts/source_go2_env.bash
ros2 launch nav3_bag_recorder record.launch.py profile:=diagnostic

# 历史短任务辅助示例：需要另行选择，仍需操作者确认
python3 /home/zwz/Nav3_ws/scripts/navigate_forward.py --distance 1 --timeout 45
```

固定目标须与本机参考点及 PCT 路径高度设置一致；上面的固定目标验证使用 JH Go2 与 `pct_path_z_offset=-0.333`，其他部署先核对并只做预检。
短任务辅助客户端等待 `READY`，用新鲜 TF 生成 `map` 目标；超时、Ctrl+C、反向或明显侧偏会请求取消。
`--target X Y Z` 可继续一个距离当前位置不超过 1 米的既有终点。
实机入口使用默认宽松定位许可，仍保留碰撞检查、输入超时和管理器心跳撤销保护；
控制限幅为 `(vx,vy,wz)=(0.15,0.10,0.25)`，单位为 m/s、m/s、rad/s。
规划帧为重力对齐的 `nav_odom`，定位用长窗口，碰撞用 2 秒/5 Hz 窗口。
固定规划帧须与 FAST-LIO 一起重启，设备断电或里程计重置后不要复用旧帧。

本机环境统一为 ROS 域 193、仅本机 ROS 通信，并使用 `fastdds_local.xml`
的回环 UDP 配置与较大的发现端口范围；Go2 SDK 独立绑定实体网卡，不使用 ROS 域。
这些值可通过 `NAV3_ROS_DOMAIN_ID`、`NAV3_LOCALHOST_ONLY`、`NAV3_DDS_PROFILE` 显式覆盖。
只设 `ROS_DOMAIN_ID` 不能覆盖此主机专用入口。系统 socket 缓冲上限配置见
`/etc/sysctl.d/90-nav3-dds.conf`（两项上限均为 8 MiB）。

录包完成后先 Ctrl+C，确认 `Recording stopped` 再读取 SQLite；运行中直接查询数据库会阻塞写入。
原始点云、地图、模型和构建结果仍被 Git 忽略，部署改动及实测边界见主仓库 `report/联调记录.md`。

## 带进程组清理的统一启动

```bash
python3 scripts/run_nav3.py driver:=false chassis:=true
```

启动器自动加载本工作空间环境，把后续参数原样传给 `nav3.launch.py`。
`Ctrl+C`、向启动器发送 `SIGTERM`/`SIGHUP`，或 launch 自行结束时，
均清理本次启动的整个进程组；先给 ROS 15 秒正常退出，再对剩余进程发送
TERM/KILL。只清理本次进程组，不按名称结束其他 ROS 进程。
上例关闭雷达驱动、启用底盘空跑；实机参数仍须显式指定。
若后台运行，应把停止信号发给这个启动器的 PID，不能仅结束其 launch 子进程。
强制杀死启动器本身（SIGKILL）不经过清理逻辑。

## 传感器时间戳诊断

在已加载主工作空间环境、传感器正在运行的同一 ROS 域中执行：

```bash
source /home/zwz/Nav3_ws/scripts/source_env.bash
python3 scripts/diagnose_sensor_timing.py \
  --duration 60 --warmup 10 --output log/timing/sensor_chain.csv
```

脚本只订阅，不发布控制消息。CSV 逐条记录原始雷达、IMU、FAST-LIO
里程计、配准点云、局部地图和 FAST-LIO 动态 TF 的消息时间与接收时间；
Go2 模式记录 `odom → imu_link`，历史模式记录 `odom → base_link`。
同名 `.summary.json` 汇总预热后的接收频率、消息年龄中位数/P95/最大值、
最大接收间隔和时间戳回退次数。输出 CSV 必须使用新文件名。
缺少任一链路的样本时退出码为 1，仍保留已有数据。

雷达点云时间为扫描起点，FAST-LIO 输出通常为扫描终点，因此二者消息年龄
会有约一个扫描周期的正常差异。将原始雷达/IMU 与里程计、TF 的年龄对比，
再结合 `timing_diagnostics:=true` 产生的局部地图发布日志，可定位延迟出现在哪一段。
接收频率反映此探针回调观测，不能单独作为硬件采样频率的结论。

## 非 ROS 依赖准备

在主工作空间根目录执行：

```bash
git submodule update --init --recursive
scripts/prepare_non_ros.sh --check
scripts/prepare_non_ros.sh --jobs 4
scripts/prepare_non_ros.sh --check
```

`--check` 只读检查工具、源码、CMake 缓存路径、原生库产物和 PCT 虚拟环境中固定版本的 Python 包；依赖尚未构建时返回非零状态。默认模式进行增量配置、编译和安装，不自动清空已有构建目录，也不运行 `colcon`。可用 `JOBS=4` 指定默认并行数；`--jobs` 优先于环境变量。

| 依赖 | 源码及产物位置 |
| --- | --- |
| Livox SDK2 | `modules/Nav3_Sensor_ws/third_party/Livox-SDK2` → `modules/Nav3_Sensor_ws/external/` |
| ROBIN、KISS Matcher、small_gicp | `modules/Nav3_Localization_ws/vendor/` → `modules/Nav3_Localization_ws/external/` |
| PCT Python 依赖 | `requirements-ros2.txt` → `modules/Nav3_Global_planner_ws/.venv_pct/` |
| GTSAM、OSQP | PCT 的 `native/3rdparty/` → 各自的 `install_ros2/` |

这些产物都被对应子模块的 Git 忽略。脚本以自身位置计算路径，不依赖当前工作目录。定位子模块的 `build_from_source.sh --native-only` 只准备原生库；不带参数运行该脚本仍保留原有独立工作空间构建流程。

系统依赖由用户在构建前准备，脚本不会执行 `sudo` 或安装 apt 包。可在初始化 rosdep 后，从主目录检查所有 ROS 包的系统依赖：

```bash
source /opt/ros/humble/setup.bash
rosdep check --from-paths \
  modules/Nav3_Sensor_ws/src modules/Nav3_Localization_ws/src \
  modules/Nav3_Global_planner_ws/src modules/Nav3_Local_Planner_ws/src \
  modules/Nav3_Chassis_ws/src src \
  --ignore-src --rosdistro humble
```

若 rosdep 尚未初始化，运行上述检查前需按 ROS 2 安装说明执行 `sudo rosdep init` 和 `rosdep update --rosdistro humble`。原生库的其他系统依赖由 CMake 配置阶段检查，PCT Python 依赖由 pip 检查并安装。

若提示缺少 `ensurepip`，先在 Ubuntu 22.04 安装 `python3.10-venv`。首次创建虚拟环境失败可能留下不完整的 `.venv_pct`；安装系统包后直接重运行准备脚本，它会尝试补全该目录。

移动工作空间后，若 CMake 缓存仍指向旧源码路径，脚本会停止并提示对应目录；请先移走该构建目录再重试。PCT 虚拟环境的激活脚本也含绝对路径，移动工作空间后应重新创建 `.venv_pct`。脚本只检查 CuPy 安装，不验证 GPU 驱动或地图生成。

运行本脚本只完成统一 ROS 构建的前置依赖准备。

## 统一构建 ROS 包

先准备上述非 ROS 依赖，再在主工作空间根目录执行：

```bash
scripts/build_ros.sh --check
scripts/build_ros.sh --jobs 4
```

`--check` 只读检查非 ROS 依赖和 ROS 包发现情况；默认构建从主仓库 `src/` 和五个子模块的 `src/` 中发现的全部 ROS 包，包括 `nav3_bringup`、`nav3_navigation_manager`、`nav3_visualization`、`nav3_bag_recorder`、`scan_planner_demo` 与 `go2control`，不会扫描 `legacy/`、`vendor/` 或 PCT 原生库源码。脚本从 ROS 2 Humble 和 PCT 虚拟环境构建，使用定位子模块的 `external/` 查找算法库。`--jobs` 控制单包编译并行数；为了限制内存峰值，`colcon` 一次构建一个包。构建期测试默认关闭，测试与 Gazebo 演示运行需另行执行。

全部 ROS 包统一安装到主目录的 `install/`，构建过程写入主目录的 `build/`、`log/`；不会使用子模块已有的 `install/`。构建脚本结束前还会检查每个发现的包均指向主目录 `install/`。构建成功后，在**新终端**加载环境：

```bash
source /home/jinghao/Nav3_ws/scripts/source_env.bash
ros2 pkg prefix fast_lio
ros2 pkg prefix kiss_matcher_localization
ros2 pkg prefix pct_planner
ros2 pkg prefix scan_planner
ros2 pkg prefix nav3_navigation_manager
ros2 pkg prefix nav3_bag_recorder
ros2 pkg prefix go2control
```

脚本本身按所在位置计算主目录；如果工作空间被移动，修改上面示例命令的路径即可。统一环境加载 ROS 2、PCT 虚拟环境、主目录的 `install/` 和运行时原生库路径，并将 `PCT_MAP_DIR` 设为主目录的 `data/maps/`。联合启动由 `nav3_bringup` 显式传入地图路径，使用方式见[统一启动说明](../src/nav3_bringup/README.md)。

## MID360–Go2 TF 回放验收

主仓库联合启动默认使用 Go2 原点。用已有原始输入比较旧 IMU 模式与新 Go2 模式：

```bash
source scripts/source_env.bash
ROS_DOMAIN_ID=89 /usr/bin/python3 scripts/validate_go2_mount.py \
  --bag data/bags/wide_joint_repeat_20261124 --seconds 25
/usr/bin/python3 -m unittest discover \
  -s modules/Nav3_Sensor_ws/src/mid360_bringup/test -v
ROS_DOMAIN_ID=90 /usr/bin/python3 -m unittest discover \
  -s modules/Nav3_Sensor_ws/tools/mid360_lidar/tests -p test_bbs_async.py -v
ROS_DOMAIN_ID=91 /usr/bin/python3 -m unittest discover \
  -s src/nav3_bringup/test -p test_go2_scan_input.py -v
```

脚本顺序启动三次无驱动的传感器回放（旧模式两次、新模式一次），每次默认 25 秒，不启动底盘、不发送导航目标。
只播放 `/lidar_points` 和 `/imu`，重建 `/clock`，不播放 bag 中的旧 TF 与派生数据。
临时配置开启完整当前帧点云以核对机体/世界点一致性，关闭累计地图与 PCD 保存以减少开销；
不修改原传感器配置。检查 IMU 轨迹差异小于 2 mm / 0.05°（同时量化旧模式自身的重复回放差异）、静态 TF 父子关系正确、
世界点云无重复变换、局部地图持续发布。结果及进程日志保存在 Git 忽略的
`log/go2_mount_validation/`，成功时生成 `result.json`。
这项测试验证软件几何与数据接口，实物安装精度和机器人运动方向需现场验证。


## 离线制动估算（不连接设备）

`scripts/analyze_braking.py --bag data/bags/<已完成录包> --output <新JSON文件>` 从位置差分分析全轴停车指令后的减速段，不使用 FAST-LIO 的零 twist 作为实测速度。至少三次有效样本且覆盖速度上限、经 SDK/现场独立核对后，才可用于 `avoidance_braking_deceleration`。估算工具不写运行配置、不发指令。现有单次导航失败记录不足以标定，停车预留默认值保持不变。
