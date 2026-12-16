# Agent 交接说明

**每次修改代码后，都要将本次改动提交到 Git，并向用户报告提交哈希。**

本文件供接手本项目的 agent 使用。工作目录是本文件所在的项目根目录。**仅在修改代码时更新本文件的“最近交接记录”**：记录用户本轮目标、实际改动、验证结果、是否部署到 tianji、未完成事项。没有改动代码（如仅回答问题、生成命令、只读排查）时无需更新本文件；只写已核实的事实，不把计划写成已完成。保留最近的重要记录，旧记录可合并归档，避免文件超过 24 KB 规则上限而被截断。更新时不要覆盖其他 agent 或用户刚写的内容。

## 项目与入口

- ROS 2 Humble 工作区在 `ros2_ws/`；主要包为 `gento_driver`（SDK 桥接）、`gento_control`（运动控制与逆解）、`gento_feedback`、`scene`（MQTT 抓取流程）、`gripper`。
- 项目总览见 `README.md`、`ros2_ws/README.md`；话题见 `ROS2_TOPICS.md`；场景细节见 `ros2_ws/src/scene/README.md`。
- **以代码为实际行为依据**：场景状态机在 `ros2_ws/src/scene/scene/node.py`，动作参数在 `ros2_ws/src/scene/config/A1.yaml`、`A2.yaml`、`A3.yaml`（launch仅加载文件及通用入口），预设关节角和位姿在 `ros2_ws/src/scene/config/arm_positions.json`。`抓取流程2.0.txt` 与 `抓取流程2.0.mmd` 是当前抓取流程说明，`放置流程.txt` 是当前放置流程说明；修改流程时同步更新。`抓取流程.txt` 是较早版本，可能过时。
- `ros2_ws/run_all_first.sh` 用于夹爪重新标零后启动；`ros2_ws/run_all_second.sh` 沿用同一上电周期的零位。二者共用 `ros2_ws/scripts/run_all_common.sh`，由 `dual_arm.launch.py` 包含 `scene.launch.py`，场景动作默认参数以config/A1.yaml、A2.yaml、A3.yaml为准。`/scene/start` 的 `start` 启用自动循环并通过 HTTP 请求S6；到站自动调用 `grasp`，或已在S6时直接发送 `grasp`；测试配置grasp_require_s6_ready默认false，跳过到站检查；正式运行设true后每次异步GET /ready确认ready=true及currentStation=S6，不依赖start历史，通过后才同时向两夹爪发 0 mm，双方到位后双臂到 `pre`、躯干到 `body_photo`，随后向 MQTT `waitingforphoto` 发送 `grasp` 并等待首件目标。
- `/scene/start` 的 `end` 命令要求 scene 空闲且无附着工件：躯干六轴到 `body_home`，双臂同步到 `home`，然后向两个夹爪同时发出 0 mm 目标并等待双方反馈。

## 当前抓取流程要点

- MQTT原文：scene对抓取/放置订阅话题在过滤前记录INFO mqtt_target_received，含received_unix_ns、topic、retain、qos、scene_state和完整原始UTF-8 payload；非法UTF-8保存base64。记录收到不代表入队/运动，retained/忙/标签/拍照门控不变。越界角度分界使用scene.launch.py的outside_grasp_tilt_threshold_deg默认45.0，有效(0,90]，等于归A1低倾角侧且仍须满足原方位角条件；普通范围内grasp_tilt_threshold_deg不变，分流日志打印有效阈值。
- 2026-12-10新增仅Y越界高倾角背面：原始position2.X范围内/Y严格越界、无遮挡背面、α>outside_grasp_tilt_threshold_deg（默认45°），共用高倾角预设/固定姿态两段直线/J7归零/pre/0/body_photo复拍。按用户确认原始position2为80mm小圆筒端面中心、原始orientation定义端面平面，不加65mm或其他轴向补偿；半径40mm，目标为小圆筒真实高侧H（不使用正面内移1cm），先H上方3cm再下降到H。左肘Y<H.y−3cm/尖端Y≤H.y+2cm，右镜像，覆盖两段直线与J7全轨迹。新增outside_a2_back_diameter_m默认0.080m；沿用正面70～84cm躯干规则、选臂/第二件跳过及已有背面首件先交接；无附着计数。普通范围内正背面A2仍使用162mm大圆八段拨动，已有越界正面仍大圆高侧内移1cm。
- 2026-12-09仅Y越界高倾角正面：原始position2.X范围内含边界、Y严格越界、无遮挡正面、α>outside_grasp_tilt_threshold_deg（默认45°），沿用A2选臂/第二件跳过/躯干准备。到最终操作臂outside_grasp_left/right_high_inclination并等完成，夹爪0mm到位，读取新鲜实际法兰姿态保持不变，工具尖端目标T为真实高侧H水平向内1cm（T.XY=H.XY+inset×(nx,ny)/h，T.Z=H.Z，outside_a2_high_side_inset_m默认0.010m），先直线到T正上方3cm，再同XY/首段姿态下降到T；H.XY=position2.XY−r×nz×(nx,ny)/h，H.Z=position2.Z+r×h（n朝上、h=hypot(nx,ny)、r默认81mm），不再水平外退或取圆心Z+2/5cm。两段均成功后按新鲜七轴反馈仅J7=0，其余六轴保持；target_joints_elbow新String接口规划全关节轨迹并检查高侧Y约束含起点。H_y真实边沿，左肘Y<H_y−3cm/尖端Y≤H_y+2cm，右镜像。J7完成后pre→0mm→body_photo→grasp复拍，不附着计数；本分支取消八段拨动及姿态重试，范围内普通A2不变。预备位/pre/躯干沿用原控制；直线未执行的IK拒绝按最新记录回pre/body_photo；其他直线/J7拒绝或运行失败中止，不自动复拍；缺反馈拒绝继续。Y限制不等于完整护栏碰撞模型。 本分支躯干X专用阈值outside_a2_body_x_mid_threshold_m=0.70、outside_a2_body_x_forward_threshold_m=0.84，按原始position2.X在70～84cm含边界前移10cm，>84cm前移25cm；距离复用原body_x_*，原53cm后移规则保留，普通A1/范围内A2分界不变。
- 工件矩形范围只使用原始MQTT position2.x/y（含边界），缺失/全零position2拒绝，不回退position1；特殊仅Y越界例外的X/Y条件也按position2。此变更不改选臂、第二件跳过或躯干平移：A1选臂/跳过仍用position1.Y，A2/A3用position2.Y；A1/A3躯干X仍用position1.X，A2用position2.X。

- 2026-12-09新增优先例外：原始position2仅Y越界且X范围内、α≤outside_grasp_tilt_threshold_deg（默认45°），原始局部+Z投影方位角（+X=0°，朝+Y逆时针）正Y由A1.yaml配置（当前−2～182°），负Y关于底座X镜像时走同侧A1，四类正背面/遮挡均适用。仅接近/进给/回退过滤逆解并检查整段轨迹，左肘Y≤原始position2.y−0.03m、右肘Y≥原始position2.y+0.03m；另检查工具尖端左Y≤position2.y、右Y≥position2.y（使用实际局部Z工具偏移）；起点越限也拒绝。A3已删除；另有下述仅Y越界受限A2例外，两项例外外的越界目标忽略并发送no；pre/躯干/交接/home沿用原流程。

- `run_all_*` 与单独 `scripts/run_scene.sh` 启动时，scene 默认均订阅 MQTT `vs/workpiece/6d_pose`。处理非 retained 的 `无遮挡正面`、`无遮挡背面`，以及范围内的 `有遮挡正面`、`有遮挡背面`；忽略 `竖直`；`position2.X/Y` 按 `config/workpieceRange.yaml`（含边界）分流：越界先判断仅Y越界A1/A2例外，其余四类标签任意有效倾角均忽略并向waitingforphoto发送非retained纯文本no，不运动、不发送grasp，保持等待与持件计数；第一条、第二条及 A2 复拍均检查。自动抓取须有有效 `position1`、`position2`。
- 目标范围检查后，以 MQTT 工件局部 Z 在 `body_base` 中与世界 Z 的较小夹角 α（0°～90°，朝上/下均视为平放）分流；`grasp_tilt_threshold_deg` 在 scene launch 默认 20.0°。正常标签范围内且 α<阈值为 A1，范围内 α≥阈值为普通 A2，越界保留仅Y越界A1/A2例外，其余忽略并发送no，日志记录 flow 和 tilt_deg。A2 沿用本轮选臂、第二件跳过与背面首件先交接规则，要求有效 position2；普通A2保留J6左−0.5/右+0.5及其他五轴保持的准备和position2.X前移规则；改0mm闭合，从162mm圆形工件高侧边沿外20mm、圆心上方40mm高度水平向低侧拨动150mm，完成后直接J4+0.25/pre/夹爪0/body_photo复拍。A2 不附着、不计数；保留已有工件及第一/第二件等待阶段，可连续 A2，直至新目标走 A1。
- 第一次按 `position1.Y≥0` 选左臂，否则选右臂。`pre` 由 `arm_positions.json` 配置；转躯干 J6 前不再额外发送双臂 J1 目标，第二次需要大角度转腰的目标发no并继续等待合法MQTT。`-0.10≤Y≤0.10 m` 首次抓取只将躯干 J6 送到左 `-0.5`／右 `+0.5 rad` 绝对目标；小角度幅值由 `scene.launch.py` 的 `body_j6_small_turn_rad` 配置，第二次右臂抓取 Y≥0.05 m 或左臂抓取 Y<-0.05 m 时发no继续等待，不进入抓取；背面首件在交接前过滤，合法目标才交接。Y 外边界由 `body_j6_y_min_m`／`body_j6_y_max_m` 配置。A1按原始 `position1.X`，A2按原始 `position2.X`，共用body_x_*参数：`X≤0.53 m` 躯干沿 body_base X 后移 `0.20 m`；`X≥body_x_forward_threshold_m`（当前 scene launch 为 0.82 m）前移 `0.25 m`；`0.70 m≤X<body_x_forward_threshold_m` 时不论 Y 均前移 `0.10 m`，中间区间阈值与距离由 `body_x_mid_*` 参数配置；X 分界分别由 `body_x_backward_threshold_m`／`body_x_forward_threshold_m` 配置，实际值以 `scene.launch.py` 为准。
- A1 中 `position1` 到 `position2` 后直接张开已使能的抓取侧夹爪到 27 mm 或满足电流保持条件、自动附着并回退。回退到 `position1` 后不额外发送抓取臂 J1 目标，直接按最新反馈将躯干 J4 增加 `0.25 rad`，再到 `pre`；第一次必须回 `body_photo`（恢复 `body_photo` 走 `/gento_control/body/target_pose` 直线轨迹）。
- 首件正面：第二件由另一臂抓，不交接。首件背面：收到第二条目标后先交接首件；第二条 Y 在原抓取臂允许范围内时双臂回 pre、躯干回 body_photo 后由原臂抓第二件，超范围时发送no继续等待，尚未交接则不启动交接。第二次转 J6 的阈值和目标见 `抓取流程2.0.txt`；不要凭记忆改符号或边界。
- 自动抓取最终收尾时躯干六轴回零、双臂到 `home`，夹爪保持当前开度。`/scene/status` 为 `std_msgs/msg/String`，其 `data` 是 JSON，默认以 2 Hz（`status_publish_rate_hz:=2.0`）持续发布，状态变化时也会立即发布：`state` 为 `running`／`scrap_success`／`failed`，附带 `workpieces: {left, right}`（值为 `front`/`back`/`null`）；双臂到 `home` 后，两件均抓取发 `scrap_success`、`completed_grasps=2`，第二件跳过发 `scrap_success`、`completed_grasps=1`，错误用 `failed` 和 `reason`；`event` 不再发布，具体步骤见 scene 节点日志。状态表示程序流程，不证明实物抓牢。

- A1接近选优：a1_rank_candidates默认true且allow_tool_z_rotation=true时，position1运动下发前比较最多24个局部Z候选的完整PTP轨迹；先验硬约束再按关节变化/限位/已启用Y边界余量评分。只执行所选方案，需control返回a1_choice后场景锁定姿态；并非完整抓取/环境碰撞规划，A2不变。候选校验/评分复用本候选的成对FK样本，保持逐点硬检查；下发前仍独立重验最终轨迹，不跨任务缓存。

- A1持件跟踪：首次夹取保存原始MQTT position2/orientation与夹取时实际反馈，内部完整T_F_W=inverse(T_B_F_grasp)×T_B_W_MQTT；以后当前法兰×T_F_W。交接用接收臂反馈重算变换，保留局部XY/姿态，局部Z恢复使用tool_tip_offset_z_m标定深度（当前0.20m），原始测量另存审计；背面局部X180°坐标修正保留。放置按保存变换反算，交接深度修正避免间隙引起高度偏差；新记录在内存/日志，重启需重新建立持件。

## 验证与部署

- 常用dual_arm.launch.py的acc默认9.0（9%，手臂/头部共用），body_acc仍6.0；速度不变，0.9余量/控制器额定/30deg/s²规划上限保留。节点单独启动仍原保守默认，显式启动参数可覆盖。
- 执行前起点漂移：driver保留原速度/加速度阈值；仅手臂首点等于规划声明起点、实时反馈≤0.2°漂移导致sample0超限且确认尚未请求RunTraj、无停止/故障时返回结构化entry_state_changed许可。control同任务ID、同绝对目标从新反馈完整重规划最多2次（总3次），所有约束重验；持续漂移停止。上传后/播放比例切换后也检查，恢复比例失败或已请求执行不重试。stop回调兼容缺省MessageInfo，缺来源信息不阻断停止。
- 场景测试：`PYTHONPATH=ros2_ws/src/scene python3 -m pytest -q ros2_ws/src/scene/test`。
- 本机构建 scene：先加载 `/opt/ros/humble/setup.bash` 和 `ros2_ws/install/setup.bash`，再用 `colcon build --base-paths ros2_ws/src --packages-select scene`；若使用新的独立 install 目录，需先构建 gripper 等依赖。
- 用户明确要求部署时，从本机执行 `cd ros2_ws && ./deploy_arm.sh`。脚本先检查远端架构与运行进程、交叉编译 ARM64 SDK、rsync 项目，再在远端构建。默认 SSH 别名 `tianji`，目标路径 `/home/nvidia/wxy/tianjizhineng`。脚本**不会自动停止机器人节点，也不会启动机器人**；运行节点会令部署预检失败。远端可用 `ssh tianji` 验证。不要把本地构建等同于远端已部署。
- 涉及实机运动或部署时，先看当前设备状态和用户授权。不要为了验证文档而发送运动命令。

## 工作区注意事项

- 本工作区当前存在多处尚未提交的用户/前序 agent 改动，包括场景代码、文档、启动脚本；不要 `git reset`、`git clean` 或覆盖不相关改动。`gripper_RS485_so/tmp/` 是未跟踪目录，未经确认不要清理。
- 用户通常用中文交流。变更后说明改了什么、怎样验证、是否部署；没有实测就明确写未实测。

## 最近交接记录

### 2026-12-16：恢复放置流程

- 按用户要求撤回今日放置代码、测试和文档修改，恢复预设点调姿。本地构建通过，1001项通过，躯干行位姿类型不符2项及0.86/0.82不符1项失败。未部署、未实测。

### 2026-12-15：越界A1方位角配置及镜像

- A1.yaml新增正Y侧方位角上下限−2°/182°，含端点；负Y按底座X轴镜像，同步流程文档。日志第2条复算通过此项检查。
- 1003项scene测试通过，1项既有0.86/0.82配置预期不符；本地构建及安装配置核对通过。未部署到tianji、未实机验证。

### 2026-12-11：持件全no后返回S6拍照确认

- 用户要求视觉四字段全no且仍持件时，放完再回S6拍照，有合法目标继续抓取。全no按持件记录保留/启用auto_cycle_active，沿用正背面交接、放置/回位及start到站grasp流程；空手全no才关闭循环并end。满位/故障保护保留，同步流程图文及说明。
- 979项scene测试通过，原有0.86/0.82配置预期不一致1项失败；覆盖循环原开启/关闭、持件放完回S6、空手再次全no结束。scene本地构建和diff检查通过。未部署、未实机验证。

### 2026-12-11：第二件Y超限发送no继续等待

- 用户要求第二件超抓取范围不再跳过收尾。左右臂原Y阈值不变；A1用position1.Y、A2/A3用position2.Y，在交接/运动及门控消耗前过滤，waitingforphoto发送非retained纯文本no并保留等待、首件、计数及自动循环。背面首件等合法目标才交接；发布失败仍停止。同步流程图文、总览与话题。
- 977项scene测试通过，原有0.86/0.82配置预期不一致1项失败；覆盖两臂边界、A1/A2、正背面首件、后续合法MQTT及发布失败。scene本地构建和diff检查通过。未部署、未实机验证。

### 2026-12-11：抓取无解恢复后通知视觉继续收件

- 用户要求左右臂接近无可行逆解后发送no并继续等待MQTT。共用IK恢复完成后向既有waitingforphoto话题发送非retained纯文本no，成功后重新开放收件门控，恢复首/第二件等待；A1/A2/A3原恢复条件及持件计数不变，恢复或发布失败不开放门控。同步流程图文和scene README。
- 968项scene测试通过，原有0.86/0.82配置预期不一致1项失败；覆盖两臂/首第二件/no消息与后续MQTT入队、发布失败及A3恢复。scene本地构建、diff检查通过。未部署、未发送实机命令、未实机验证。归档最旧详细记录至AGENTS_HISTORY.md以控制体积。

### 2026-12-11：左右臂放置XYZ补偿

- 用户要求place.yaml分别配置左右臂XYZ偏移，默认0mm。新增六项place_{left,right}_offset_{x,y,z}_m，单位米、有限且[-1,1]；按实际放置臂在body_base对视觉position1加偏移后反算法兰，姿态与5cm悬停差保持，重复收件不累加。launch新增place_config_file并默认加载/校验，setup安装；日志区分原始/偏移/补偿目标，流程图文同步。
- 966项scene测试通过，原有0.86/0.82预期不一致1项失败保留；scene构建、ROS六项double零值/安装一致核对、launch参数、语法及diff检查通过。未部署、未实机验证。


### 2026-12-11：到站自动抓放循环

- 用户要求start后S6自动grasp，放置站自动place，全部放完回位后自动start，直到空手时抓取MQTT四字段全no。新增auto_cycle_active：start启用，空手合法全no/end关闭；全no仍持件先放完再返回S6拍照确认。沿用入口检查、可配置ready检查、导航失败/重试与8坑容量限制，满位不重置坑位并停止循环；单独grasp/place不启用循环。同步总览/话题/流程及图；归档最旧详细记录至AGENTS_HISTORY.md以控制体积。
- 930项scene测试通过，1项原有配置0.86/测试预期0.82不一致仍失败；新增自动到站、回程、全no持件/空手、满位及ready门控验证。scene本地构建、Python编译和diff检查通过。未部署、未发送实机命令、未实机验证。


### 2026-12-11：中央Y方位过滤

- 按用户要求，实际抓取臂中央Y/原始+Z方位命中时，交接/运动前发no并保留等待与持件；A1用position1.Y，A2/A3用position2.Y。六项central_grasp_*上下限写入A1.yaml并校验；同步流程/图/分类/README。
- 923项测试通过；1项原有失败为配置0.86与测试预期0.82不符，保留配置。scene构建、Python编译及diff检查通过。未部署、未实机验证。


### 2026-12-11：A3配置及参数统一命名

- 用户要求配置文件和参数名称统一并区分A2/A3。outside_A2.yaml改名A3.yaml，launch路径入口改a3_config_file；A3专用outside_a2_*参数/内部状态改a3_*，控制profile改a3_high_side，不保留旧参数别名；安装清单/帮助/代码/测试/文档同步。共用outside_grasp_tilt_threshold_deg仍表示仅Y越界A1/A3分界。
- A3独立正面直径a3_front_diameter_m和J6幅值a3_body_j6_turn_rad初值0.162m/0.5rad，避免普通A2参数影响A3；共用躯干平移/交接仍在A1.yaml。动作、数值和约束不变。
- 851项scene测试、169项控制/驱动测试及三包本地构建通过，新增两臂A2/A3直径与J6独立性验证；真实ROS解析49项安装配置类型/值一致，launch仅a3_config_file。旧生成配置校验原哈希后备份到/tmp并退役；deploy脚本下次部署时归档远端旧源/安装文件。Python/shell语法及diff检查通过。未部署、未启动机器人、未实机验证。


### 2026-12-11：仅Y越界高倾角正背面统一命名A3

- 用户要求将仅Y越界正面/背面高倾角两类由A2改A3。分流grasp_flow/日志flow改A3，新增outside_y_a3_routed、outside_a3_*及a3_completed事件；共享A2/A3准备/选臂/躯干及不附着保护显式兼容A3。普通A2八点及首段选优不变；A3保持原两直线/J7/复拍及全部Y约束。
- outside_A2.yaml、outside_a2_*参数/内部状态、控制a2_high_side profile及预设名保留兼容，未恢复早期已删侧移A3。同步分类/流程/图、README/话题/优化和YAML注释。
- 839项scene测试通过，覆盖两臂/首第二件/正背面A3全程动作与约束保持、flow/事件、复拍和不附着保护、普通A2及阈值回归。scene本地构建、Python编译及diff检查通过；未部署、未发送运动命令、未实机验证。


### 2026-12-11：受限A1尖端边界收紧至position2.y

- 用户将仅Y越界受限A1的工具尖端边界改为左Y≤原始position2.y、右Y≥原始position2.y；肘部左≤position2.y−3cm/右≥position2.y+3cm保持。共享tip_limit_y仅无A2高侧profile时取消2cm余量，故候选筛选/评分、control全轨迹和driver检查同步生效；越界A2高侧±2cm边界保持。同步分类、流程/图及README/话题/优化。
- 169项控制/驱动相关测试及837项scene测试通过，新增两臂旧2cm余量内的越界拒绝、边界包含及A2仍保留2cm回归；修正既有几何复用测试按profile取尖端边界。两包本地构建、Python编译及diff检查通过。未部署、未发送实机运动命令、未实机验证。


### 2026-12-10：三个流程动作参数迁入YAML

- 用户要求A1/普通A2/outside_A2动作配置表并移除launch重复参数。新增三个ROS参数文件（scene_vision_targets.ros__parameters），保留原launch实际数值，共用躯干/交接项仅在A1.yaml定义；launch按文件加载、不再以字典覆盖动作参数，新增三文件路径入口；缺失/空文件/跨文件重复参数拒绝启动。setup.py安装三YAML。
- 新增动作参数及范围校验，普通A2八点所有位移、重置夹爪，越界A2接近高度/J7绝对目标/夹爪，A1夹爪（含交接接收侧）/J4增量/遮挡回退抬高/进给重试数接入代码；预览同步。保留流程顺序/模式、现有安全检查，pre/body_photo/outside预设仍在arm_positions.json、范围仍在workpieceRange.yaml。同步README/流程/分类/优化/话题及run_scene帮助。
- 837项scene测试、scene本地构建、Python编译、shell语法及diff检查通过；覆盖动作参数边界及非默认八点/J7/J4/夹爪重置。真实ROS解析核对47项类型和值；三安装YAML与源文件一致；launch --show-args确认只有文件路径、已去除重复动作参数；缺文件/跨文件重复拒绝已验证。未部署、未启动机器人、未实机验证。


### 2026-12-10：普通A2第6步下降8cm

- 用户要求第6步下降6cm改8cm；仅普通A2 lowered.Z改forward.Z−0.080m，第7/8相对位移保持，故第6～8点均低2cm，末点相对起点Z+12cm（默认高侧Z+10.5cm）。同步流程文字/图、分类、launch注释、README及优化说明。
- 752项scene测试、scene本地构建及diff检查通过，覆盖两臂八点位移及各下降量参数下的全路径高度。未部署、未发送运动命令、未实机验证。


### 2026-12-10：普通A2选优缩小到首段悬停接近

- 用户进一步明确仅第1段到起点上方10cm比较完整方案，后七段找到合法解即可。保留a2_rank_candidates默认true/allow_tool_z_rotation门控，首段比较最多24个工具局部Z朝向的完整PTP轨迹，按本段累计归一化关节变化选最小，45秒候选间预算。删除完整八段预规划及私有预测snapshot；第2～8段不评分、不提前求解，保持所选朝向，按实际反馈原安全校验后执行。
- 控制ranked接口新增rank_flow=A2区分，拒绝旧a2_waypoints避免误用，选择回执仍a1_choice、a2_rank_scope=approach_only；无首段合法候选按原规则回pre/body_photo。普通A2轨迹及原安全检查保持，越界分支不变；同步流程/图、分类、README、话题和优化。
- 752项scene测试、119项control测试及两包本地构建通过；覆盖仅首段消息、两臂选优及后七段锁定朝向、累计首段变化与折返、非法候选、取消/断连、预算及无解恢复。Python编译和diff检查通过；未部署、未发运动命令、未实机验证。


### 2026-11-24～25：历史记录归档

- 早期抓取、交接、MQTT 过滤、状态话题、参数化、恢复/诊断、多次部署及部分12月7～8日记录保存在 `AGENTS_HISTORY.md`。当前行为以本文件开头流程要点和代码为准；旧记录反映当时版本，部分已被后续修改覆盖。
