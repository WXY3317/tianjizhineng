# 历史交接记录

### 2026-11-25：背面首件交接后超范围仍双臂回 pre

- 用户修改 `抓取流程2.0.txt` 第三节第 4 步：第二件 Y 超范围时，首件交接及接收臂退回之后，双臂同步回 `pre`，跳过躯干 `body_photo`，再按既有顺序执行躯干六轴回零、双臂 `home`、左右夹爪闭合；不抓第二件，完成后 `completed_grasps=1`。已修改 scene 的交接后分支，并同步 Mermaid 图、scene README 和双侧交接测试。当前流程要点已按此更新；下面旧记录描述的是当时的历史行为。
- 本地 scene 150 项测试通过，Python 编译与 `git diff --check` 通过。**未部署到 tianji**、未发送运动命令；该新分支尚未实机验证。

### 2026-11-25：背面首件交接后按第二条 Y 分流

- 用户修改 `抓取流程2.0.txt`：首件背面时，收到第二条消息仍先完成首件交接；交接臂退回后，第二条目标 Y 在原抓取臂允许范围内才让双臂回 `pre`、躯干回 `body_photo` 并抓第二件。若超范围，跳过这两步，直接执行躯干六轴回零、双臂同步到 `home`、左右夹爪依次闭合；收尾后 `completed_grasps=1`。scene 在接收第二条时保存 Y 判定，交接退回后据此选择路径，不对超范围目标发送第二件抓取动作。
- 同步更新流程文字、Mermaid 图、scene README 与两侧交接测试。本地 scene 150 项测试通过，scene 包构建成功；未启动机器人、未发送运动命令，**未部署到 tianji**，新路径尚未实机验证。

### 2026-11-25：确认 `/scene/status` 不发布细节步骤

- 用户强调细节步骤不要发到 `/scene/status`。只读核对当前 `scene/node.py`：唯一发布位置的 JSON 仅含 `state`、`workpieces`，失败时另带 `reason`，收尾成功时另带 `completed_grasps`；`event`、手臂、步骤和动作参数仅写节点日志，不在该话题发布，内容相同时不重复发布。
- 本轮未修改业务代码、未运行测试、未部署到 `tianji`、未发送运动命令。

### 2026-11-25：取消抓取前重复使能并精简 `/scene/status`

- 用户说明 `run_all_first.sh`／`run_all_second.sh` 已在启动时使能夹爪，要求抓取时不再使能；希望 `/scene/status` 保留 `state`、`workpieces`，去掉 `event` 并简化输出。已删除 scene 的双夹爪抓取前 ENABLE 发送、等待和超时分支；`position2` 完成后直接向抓取侧发送 27 mm MOVE。反馈中的未使能、故障和超时仍导致流程失败。单独 `run_scene.sh` 启动时需另外确保夹爪已使能。
- `/scene/status` 现在仅在可见数据变化时发布 `state` 和 `workpieces`；失败附带 `reason`，收尾成功附带 `completed_grasps`（1 为第二件跳过、2 为两件均抓取）。不再发布 `event`、`arm`、`step`、角度等逐步字段；这些步骤仍写入 scene 节点日志。交接释放后立即报告工件状态变化。同步更新流程文字、Mermaid 图、README、话题文档和测试。
- 本地 scene 148 项测试通过，scene 包构建成功，Python 与脚本语法、`git diff --check` 通过。**未部署到 tianji**、未发送运动命令；新消息格式和抓取动作尚未实机验证。

### 2026-11-25：第二件 Y 超范围后直接收尾

- 用户再次修改 `抓取流程2.0.txt`：第二次右臂目标 `position1.Y≥0.05 m` 或左臂目标 `position1.Y<-0.05 m` 时，不再等待 MQTT 或抓取第二件，而是直接收尾；首件背面则先完成交接，再跳过第二件抓取并收尾。scene 现在排入躯干六轴回零、双臂同步到 `home`、左右夹爪依次闭合 0 mm 的既有收尾动作。`/scene/status` 先发 `second_target_skipped`，最终闭合确认后发 `state=success`、`event=post_grasp_skipped_completed`、`completed_grasps=1`；两件均抓取仍用 `post_grasp_completed`。
- 同步更新流程文字、Mermaid 图、scene README、工作区 README、`ROS2_TOPICS.md` 和测试。本地 scene 148 项测试通过，scene 包构建成功，Python 编译和 `git diff --check` 通过。**未部署到 tianji**、未发送运动命令；收尾分支尚未实机验证。

### 2026-11-25：第二次目标需要大幅转腰时跳过，J1 避让改为 ±1.1 rad

- 用户修改 `抓取流程2.0.txt`，要求第二次抓取不再大幅度转躯干 J6；第二次右臂目标 `position1.Y≥0.05 m` 或左臂目标 `position1.Y<-0.05 m` 时，scene 发布 `second_target_skipped`，丢弃本条目标并继续等待下一条合法 MQTT，不发送抓取运动。首件背面流程在交接前检查，超范围消息不会触发交接；范围内仍按小角度 J6 或不转 J6 的既有分支执行。删除不再使用的大角度 J6 参数及第二次抓取臂完整预备动作。按用户流程文档同步抓取后 J1 避让为左 +1.1／右 -1.1 rad，并更新配置测试以匹配现有 `pre` JSON。
- 同步更新流程文字、Mermaid 图、scene README 和测试。本地 scene 147 项测试通过，scene 包构建成功，Python 编译及 `git diff --check` 通过；安装后的 scene launch 仅显示小角度 J6 参数。**未部署到 tianji**、未发送运动命令；新跳过规则和 J1 避让尚未实机验证。

### 2026-11-25：同步中间 X/Y 平移规则到 tianji

- 用户要求同步 tianji。部署前确认远端为 `aarch64`，`deploy_arm.sh` 预检确认无运行中的机器人节点。脚本执行成功，ARM64 SDK 校验、架构与动态加载通过，远端六个 ROS 包构建成功。
- 远端已安装的 `scene.launch.py` 核对包含 `body_x_mid_forward_m=0.10`、`body_x_mid_forward_threshold_m=0.70`、`body_x_mid_y_threshold_m=0.15`，远端 scene 源码包含对应判断。本轮未启动机器人或发送运动命令；新平移规则尚未实机验证。

### 2026-11-25：增加中间 X/Y 区间的躯干前移规则

- 用户在 `优化.md` 要求：每次抓取当 `0.70 m≤position1.X<body_x_forward_threshold_m` 且 `|position1.Y|>0.15 m` 时，躯干沿 body_base X 前移 0.10 m。已在 scene 两次抓取共用判断中实现，新增 launch 参数 `body_x_mid_forward_threshold_m=0.70`、`body_x_mid_y_threshold_m=0.15`、`body_x_mid_forward_m=0.10`，并校验阈值顺序和参数有限非负。`X≥body_x_forward_threshold_m` 的原有前移 0.25 m 优先；当前 scene launch 的该分界为 0.80 m。
- 已同步更新 `抓取流程2.0.txt`、`.mmd`、scene README 和边界测试。scene 本地 146 项测试通过，本地 scene 构建、Python 编译、`git diff --check` 通过；安装后的 `scene.launch.py --show-args` 显示新增参数及默认值。**未部署到 tianji**、未发送运动命令；实机动作未验证。

### 2026-11-25：同步工件正反面状态记录到 tianji

- 用户要求同步。部署前确认远端为 `aarch64`；`deploy_arm.sh` 预检确认无运行中的机器人节点。执行脚本成功，ARM64 SDK 在远端通过校验与加载检查，远端六个 ROS 包构建成功。远端 scene 源码已核对包含 `workpiece_faces` 和 `/scene/status.workpieces`。
- 本轮未启动机器人或发送运动命令；工件正反面记录尚未实机验证。

### 2026-11-25：记录左右臂工件的正反面状态

- 用户要求按 `优化.md` 记录每只手臂夹具上的工件是正面还是反面。scene 现在维护 `workpiece_faces`，每条 `/scene/status` JSON 均带 `workpieces: {left, right}`，值为 `front`、`back` 或 `null`。夹爪确认抓取并附着后按视觉标签写入；背面件交接时原夹爪确认释放后，接收臂记为正面、原臂清空；最终闭合及人工 detach 清空记录。同步更新 `优化.md`、`抓取流程2.0.txt`、scene README 与测试。
- 本地 scene 140 项测试通过，`git diff --check` 通过。随后已同步到 tianji；实机夹持状态未验证。

### 2026-11-24：取消转腰前额外双臂 J1 预备

- 用户已将 `arm_positions.json` 的 `pre` 改为左臂 J1 `+1.2`、右臂 J1 `-1.2 rad`，要求转躯干 J6 前不再额外发送双臂 J1 命令。已删除 scene 中的双臂 J1 预备发送、等待和状态处理；首次小角度与第二次小角度分支直接转躯干 J6，第二次大角度分支仍保留抓取臂完整预备关节角动作（左 `[1.2,1.57,-1.57,-1.7,0,0,0]`、右 `[-1.2,1.57,1.57,-1.7,0,0,0]`）。同步更新流程文字、Mermaid 图、scene README 与配置测试，本地 scene 138 项测试通过，随后已随 2026-11-25 同步到 tianji。

### 2026-11-24：X 平移与 J6 转腰边界参数化、整机 launch 统一与直线恢复 `body_photo`

- **边界与角度参数化**：在 `scene.launch.py` 新增 `body_x_backward_threshold_m=0.53`、`body_x_forward_threshold_m`、`body_j6_y_min_m=-0.10`、`body_j6_y_max_m=0.10`、`body_j6_small_turn_rad=0.5`、`body_j6_large_turn_rad=1.57`；首次转腰改为保留实时躯干前五轴、只改 J6；`body_x_backward_m` 默认统一为 `0.20 m`。
- **整机 launch 与 MQTT 统一**：`dual_arm.launch.py` 改为通过 `IncludeLaunchDescription` 直接包含 `scene.launch.py`，移除重复的 `scene_*` 参数声明和 `run_all_common.sh` 对 `dry_run` 的硬编码覆盖；`run_all_*` 与 `run_scene.sh` 统一默认订阅 MQTT `vs/workpiece/6d_pose`。
- **自动恢复 `body_photo` 走直线**：将 `scene/node.py` 中全部 5 处 `body_photo_restore` 改为经 `/gento_control/body/target_pose`（`motion_mode='body_pose'`）发布，兼容配置中的 `body_pose` 与 `body_pose_ptp`。
- 上述改动均已通过本地 pytest 与 `colcon build`，并已通过 `deploy_arm.sh` 同步到 tianji（实机未测）。

### 2026-11-24：更早代码改动与部署归档摘要

- **抓取前躯干 X/Z 参数化**：新增 `body_x_forward_m`、`body_x_backward_m`、`body_z_lower_m`（默认 0.00 关闭）；抓后避让 J1 改为左 `+1.1`／右 `-1.1 rad`；已部署到 tianji。
- **夹具末端位姿反馈**：`gento_feedback` 新增 `/gento_feedback/{left,right}/tool_tip_pose_body_base`（`PoseStamped`，按法兰局部 `+Z` 偏移 `tool_tip_offset_z_m` 计算）；已部署到 tianji。
- **启动/收尾命令与状态**：`/scene/start` 支持 `start` 与 `end`，均采用两夹爪并行闭合 0 mm；`/scene/status` 增加 `state`（`running`/`success`/`failed`）与 `event` 字段；已推送提交 `5511354` 到 `origin/feature/leg-j1-arm-targets` 并部署到 tianji。
- **未完成事项**：各次新部署后的实机抓取、护栏 Z/Y 包络轨迹保护（见 `优化.md`）尚未实机验证或实现。

### 2026-11-26：中间 X 区间不再按 Y 限制平移

- 用户要求 `0.70≤position1.X<0.84 m` 时，包含 `-0.15≤position1.Y≤0.15 m` 的目标也沿 body_base X 前移 0.10 m。scene 已改为该 X 区间内任意 Y 均前移，删除不再使用的 `body_x_mid_y_threshold_m` 参数；同步更新流程文字、Mermaid 图、scene README 和边界测试。`scene.launch.py` 当前大幅前移分界为 0.84 m。
- 本地 scene 测试 154 项通过，另有 1 项因工作区现有 `body_photo` Z 配置为 0.5 m 而测试仍期望 0.6 m 失败，与本次平移修改无关。**未部署到 tianji**，未启动机器人或发送运动命令；新平移规则尚未实机验证。


### 2026-11-25：按 workpieceRange.yaml 过滤 MQTT 工件位置

- 用户要求 `position1` 超出 `workpieceRange.yaml` 范围时不响应、继续等待合法 MQTT。scene 启动时加载并校验该配置（X 0.46～0.98 m、Y -0.27～0.27 m，均含边界）；MQTT 回调在入队前过滤越界的第一条或第二条消息，记录节点日志，不触发抓取、交接或收尾。新增 `workpiece_range_file` launch 参数，安装时打包 YAML，并声明 `python3-yaml` 运行依赖。同步更新流程文字、Mermaid 图、scene README 和边界测试。
- 本地 scene 154 项测试通过，Python 编译、`git diff --check`、scene 包构建及安装文件检查通过。**未部署到 tianji**、未启动机器人或发送运动命令；过滤行为尚未实机验证。


### 2026-11-25：`/scene/status` 改为 2 Hz 持续发布

- 用户要求将 `/scene/status` 以 2 Hz 频率发布。已在 `ros2_ws/src/scene/scene/node.py` 和 `ros2_ws/src/scene/launch/scene.launch.py` 新增 `status_publish_rate_hz` 参数（默认 `2.0`，须为有限正数），通过定时器按 2 Hz（每 0.5 s）调用 `publish_status()` 持续发布当前状态 JSON（持久化 `status_reason` 和 `completed_grasps`，新一轮开始时清除）；可见状态变化时 `report()` 仍立即发布，不发送 `event` 等细节字段。同步更新 `ros2_ws/src/scene/README.md`、`ROS2_TOPICS.md` 和单元测试。
- 本地 scene 152 项 pytest 测试通过，Python 语法检查、本地 `scene` 包构建、`scene.launch.py --show-args` 与 `git diff --check` 均通过。**未部署到 tianji**、未启动机器人或发送运动命令；尚未实机验证。


### 2026-11-26：同步 `body_photo` 高度 0.50 m 到 tianji

- 用户确认 `arm_positions.json` 中 `body_photo` 的 Z 已改为 0.50 m，并要求同步到 tianji。已将对应配置加载测试期望从 0.60 m 改为 0.50 m；本地 scene 152 项测试通过，`git diff --check` 通过。
- 部署前确认远端为 aarch64，脚本预检确认无运行中的机器人节点。首次部署在远端构建阶段因 SSH 超时中断，重试 `ros2_ws/deploy_arm.sh` 后完成 ARM64 SDK 校验、项目同步与远端构建。远端 scene 源文件和安装目录中的 `body_photo.position` 均核对为 `[-0.05, 0.0, 0.5]`。**已部署到 tianji**；未启动机器人或发送运动命令，实机动作未验证。

### 2026-11-26：抓后直接抬躯干 J4

- 用户修改 `抓取流程2.0.txt`：抓取臂回退到 `position1` 后不再执行抓取臂 J1 避让，直接将躯干 J4 从最新反馈角增加 `0.25 rad`。已调整 scene 正面、背面及第二次抓取共用的抓后步骤，移除自动抓后的 J1 发送分支；同步更新 Mermaid 图、scene README 和相关测试。交接预设关节角动作未改。
- 本地 scene 测试 151 项通过，另 1 项因现有 `body_photo` Z 为 0.5 m、测试仍期望 0.6 m 失败；`git diff --check` 通过。**未部署到 tianji**，未启动机器人或发送运动命令；该动作顺序尚未实机验证。


### 2026-11-27：第二件跳过也发布 scrap_success

- 用户补充 `优化.md`：第二件按范围规则跳过时，自动收尾后也发布 `state=scrap_success`，`completed_grasps=1` 仍区分实际只完成一件；夹爪保持当前开度。已更新 scene 状态映射、流程文字、Mermaid 图、话题和 scene 文档及相关测试。本地 scene 测试 150 项通过、2 项因现有范围测试将 Y=0.27 当作合法值而配置上限为 0.25 失败；`git diff --check` 通过。未部署到 tianji，未启动机器人或发送运动命令。

### 2026-11-27：自动抓取收尾保持夹爪开度

- 按 `优化.md` 修改自动抓取最终收尾：躯干回 `body_home`、双臂同步回 `home` 后不再向两夹爪发送 0 mm；双臂到位即完成流程。两件抓取完成发布 `state=scrap_success`、`completed_grasps=2`；第二件跳过仍发布 `state=success`、`completed_grasps=1`。自动收尾保留 `workpieces` 当前记录；手动 `/scene/start end` 不变。同步更新流程文字、Mermaid 图、话题和 scene 文档及测试。
- 本地 scene 测试 150 项通过、2 项失败；失败是现有范围测试认为 Y=0.27 合法，但当前 `workpieceRange.yaml` 上限为 0.25，与本轮收尾修改无关。未部署到 tianji，未启动机器人或发送运动命令；实机行为未验证。



### 2026-12-01：同步独立放置流程说明

- 用户要求同步 `放置流程.txt` 和本交接文件。已根据当前 scene 实现补全 `放置流程.txt`，说明 `place` 入口条件、坑位与停车位、MQTT 格式、按坑位选躯干行位姿、J5 调姿、直线放置、交接及收尾；本文件的入口索引也加入放置流程。仅修改文档，未改运行代码。
- **未部署到 tianji**，未启动机器人或发送运动命令；放置流程尚未实机验证。

### 2026-12-01：按坑位行号选择放置躯干位姿

- 用户再次更新 `优化.md` 第 4 步：1～4 号坑选 `row1_body_place_{left,right}`，5～8 号坑选 `row2_body_place_{left,right}`；左右后缀仍取当前放置臂，MQTT 的 Y 不再决定行位姿。已修改 `scene/node.py` 与边界测试，同步流程文字、Mermaid、scene README 和话题文档。当前 `arm_positions.json` 已无 12 号 `body_adjust_orientation`，同步修正加载测试及编号文档；未改用户的其他配置值。
- 本地 scene 165 项测试、Python 编译、scene 包构建、`git diff --check` 通过。**未部署到 tianji**，未启动机器人或发送运动命令；放置动作尚未实机验证。


### 2026-12-01：放置躯干行位姿按左右臂区分并兼容 `home` 新编号

- 用户更新 `优化.md` 与 `arm_positions.json`：放置步骤 4 的躯干行位姿按当前放置臂拆分为 `row1_body_place_left/right`、`row2_body_place_left/right`（编号 `6`～`9`），`body_place_photo` 移至 `10`、`home` 移至 `11`、`body_adjust_orientation` 移至 `12`。已更新 `scene/node.py`：放置启动校验四项行位姿，`prepare_place_targets` 按 `position1.y≤0.55 m` 与当前放置臂选择 `row1/row2_body_place_{left,right}`；并将 `/scene/start end` 改为按名称查找 `body_home` 与 `home` 编号，避免 `home` 改为 `11` 后 `end` 失效。同步更新单元测试、流程文字、Mermaid、scene README 与话题文档。
- 本地 scene 165 项 pytest 测试、Python 编译、scene 包构建及 `git diff --check` 通过。**未部署到 tianji**，未启动机器人或发送运动命令；新的左右臂行位姿与放置路径尚未实机验证。


### 2026-12-01：放置交接后双臂回 pre

- 用户更新 `优化.md`：放置流程中背面工件完成左右臂交接后，双臂同步回 `pre` 再继续下一件放置。scene 将该交接分支的末步从双臂 `home` 改为双臂 `pre`；全部放置完成时的双臂 `home` 不变。同步更新流程文字、Mermaid、scene README、话题文档和交接动作测试。
- 本地 scene 164 项测试、Python 编译、scene 包构建及 `git diff --check` 通过。**未部署到 tianji**，未启动机器人或发送运动命令；新交接后动作尚未实机验证。


### 2026-12-01：新增双臂调试放置流程

- 用户在 `优化.md` 添加放置步骤，要求 `/scene/start` 的 `place` 命令启动。scene 现在先让躯干到 `body_place_photo` 并等待新 MQTT `vs/workpiece/place_pose` 的左右工件 XYZ，再执行躯干 `body_home`、双臂同步到 `workpiece_place_outside`、按初始工件姿态 `(0,1,0,0)` 和 `default_place_orientation` 计算左右 J5 增量、躯干到 `body_place_outside`，随后左臂、右臂依次保持姿态到目标上方 5 cm、下降、夹爪闭合 0 mm。目标单位米、坐标系 `body_base`，无实物工件时仍模拟双侧动作。新增独立 MQTT 主题参数与解析，更新流程文字、Mermaid、话题和 scene 文档及测试。
- 本地 scene 159 项测试、Python 编译、scene 包构建、安装后 launch 参数检查和 `git diff --check` 通过。**未部署到 tianji**，未启动机器人或发送运动命令；放置路径和 J5 调姿未实机验证。


### 2026-11-30：核对新增预设编号的 `/scene/arm_position` 路由

- 用户要求用 `/scene/arm_position` 发送新增数字到对应位置。核对现有 scene 已按 `arm_positions.json` 动态加载编号并发送目标：4、6 是同步双臂关节目标；5、7、8 是躯干点到点位姿目标。本轮未改 scene 运行逻辑；补充新增编号的配置加载测试和话题、scene 文档说明。
- 本地 scene 154 项测试通过，`git diff --check` 通过。**未部署到 tianji**，未启动机器人或发送运动命令；新增目标的实机可达性未验证。


### 2026-11-27：确认自动收尾后继续发布工件状态

- 用户要求夹爪不闭合时，后续移动手臂仍发送工件状态。核对 scene：自动收尾保留 `workpiece_faces` 和附着记录；`/scene/status` 的 2 Hz 定时发布不依赖运动状态；已跟踪工件的 `/scene/workpiece_pose` 随持有臂法兰反馈更新。补充收尾后收到手臂位姿反馈仍保留并再次发布工件状态的回归测试，更新 `优化.md`、scene README 和话题文档。未改动 scene 运行逻辑。
- 本地 scene 153 项测试通过，`git diff --check` 通过。**本轮未部署到 tianji**、未启动机器人或发送运动命令；实机行为未验证。



### 2026-11-27：同步自动抓取收尾状态到 tianji

- 用户要求同步到 tianji。部署前把 MQTT 范围测试的合法 Y 边界改为从当前 `workpieceRange.yaml` 读取；本地 scene 152 项测试通过，`git diff --check` 通过。
- 远端确认 aarch64，`deploy_arm.sh` 预检确认无机器人控制节点；脚本完成 ARM64 SDK 校验、文件同步与远端 ROS 包构建。远端 scene 源码确认跳过第二件与双抓取均映射 `scrap_success`，最终收尾不含夹爪闭合目标；scene 以 symlink install 链接构建目录。**已部署到 tianji**；未启动机器人或发送运动命令，实机行为未验证。



### 2026-11-30：按左右手分别发布工件位姿

- 用户要求双臂均有工件时区分 `/scene/workpiece_pose` 的所属手臂。scene 现在分别保存两侧工件的附着变换，并新增 `/scene/workpiece_pose/left`、`/scene/workpiece_pose/right`（均为 `PoseStamped`，坐标系 `body_base`）；各侧随自身法兰反馈更新。旧 `/scene/workpiece_pose` 保留最近一次抓取或交接所跟踪的工件位姿。交接释放、手动 detach 会清理相应跟踪记录。同步更新话题文档与 scene README，新增双侧发布回归测试。
- 本地 scene 155 项测试通过，Python 编译及 `git diff --check` 通过。**未部署到 tianji**，未启动机器人或发送运动命令；实机双侧位姿尚未验证。

### 2026-12-01：按新版 `优化.md` 重做放置流程

- 用户将放置流程改为 1～8 号坑顺序放置，按左右工件正反面选臂；`/scene/carPosition` 用 `std_msgs/Int8` 发布停车位 1～5，重启 scene 后坑位从 1 开始，无工件记录时拒绝 `place`。已重写 scene 的放置状态机：每件先发布停车位、躯干到 `body_place_photo` 等待单件 `position1`+`orientation` MQTT，再按 Y≤0.55 m 选躯干行位姿、持有臂到单臂放置预设、按最新工件姿态只调整 J5、直线悬停与下降、闭合夹爪、退回悬停点和该臂 `pre`；背面件由空手接收交接后再放，放置目标使用换手时保存的法兰到工件偏移，最后躯干 `body_home`、双臂 `home` 并发布 `place_success`。修正用户新增 JSON 的末尾逗号，加载器和 `/scene/arm_position` 支持单臂预设。同步更新流程文字、Mermaid、scene README 与话题文档。
- 本地 scene 164 项测试、Python 编译、scene 包构建、安装后 launch 参数检查及 `git diff --check` 通过。**未部署到 tianji**，未启动机器人或发送运动命令；停车位置、J5 调姿、交接和放置路径未实机验证。
