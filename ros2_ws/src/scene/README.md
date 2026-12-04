# scene: MQTT 视觉目标到双臂位姿命令

启动真机驱动后，在另一个终端运行：

```bash
cd ~/wxy/tianjizhineng/ros2_ws
./run_scene.sh
```

首次构建或源码更新后使用 `./run_scene.sh --build`。脚本自动加载 ROS 和工作区环境。

默认 `dry_run:=false`，收到有效目标后会执行运动。预览时使用 `./run_scene.sh dry_run:=true`；预览的法兰位置和姿态写入 scene 节点日志，不发送运动命令。

MQTT 视觉目标是 `body_base` 下的工件位姿；工件原点作为夹具尖端目标，工件局部 Z 轴作为夹具局部 Z 轴方向，绕该轴的角度允许调整。控制器逆解目标表示第 7 轴法兰。默认夹具尖端相对法兰沿法兰局部 +Z 方向偏移 0.20 m，坐标轴平行。scene 直接按目标姿态减去这段偏移，得到发给手臂的法兰目标。请先在 `dry_run:=true` 核对法兰目标方向；若实际沿局部 -Z，使用 `tool_tip_offset_z_m:=-0.20`。随真机启动时同样使用 `tool_tip_offset_z_m`。

持续查看左右夹具尖端估计位姿可订阅 `/gento_feedback/left/tool_tip_pose_body_base` 与 `/gento_feedback/right/tool_tip_pose_body_base`；反馈节点使用同一个 `tool_tip_offset_z_m` 启动参数计算，`header.frame_id=body_base`。这两个话题不依赖工件附着状态；`/scene/workpiece_pose` 仍仅表示附着工件的估计位姿。

也可以在真机启动命令中传入 `start_scene:=true` 一起启动。此选项默认关闭；
收到新 MQTT 目标后才会向双臂控制话题发布命令。

默认订阅本机 Broker 的 MQTT 主题 **`vs/workpiece/6d_pose`**。发送 `/scene/start` 的 `start` 后，仅 HTTP 请求 S6 并等待到站；到站后手动发送 `grasp`，scene 才等双夹爪、双臂 `pre` 和躯干 `body_photo` 均完成，再向 MQTT `waitingforphoto` 发布非 retained 文本 `grasp`，此后才接收第一条抓取目标。第一次抓取回到 `body_photo` 后再发布一次 `grasp`，随后才接收第二条目标。与放置共用的请求主题可用 `place_photo_request_topic` 启动参数覆盖；发布失败会报告 `failed`。
如需其他 Broker，可向脚本传入 `mqtt_host:=... mqtt_port:=... mqtt_topic:=...`。

消息以 UTF-8 发送。`label` 是字符串；支持标准 JSON，也兼容未加引号的顶层字段名：

```json
{
  "label": "无遮挡正面",
  "position1": {"x": 0.12, "y": -0.08, "z": 0.39},
  "position2": {"x": 0.12, "y": -0.08, "z": 0.35},
  "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}
}
```

当前执行 `无遮挡正面` 和 `无遮挡背面`。第一次按 `position1.Y≥0` 选左臂，否则选右臂；`position2` 沿用同一手臂。第一次抓取前在 -0.10 m≤Y≤0.10 m 时，直接读取最新躯干关节反馈，仅改 J6 的绝对目标：左臂 -0.5 rad、右臂 +0.5 rad；其余五轴保持反馈角。小角度幅值由 `body_j6_small_turn_rad` 配置（默认 0.5 rad），第二次若需大角度转 J6，则跳过第二件抓取并进入收尾。每次抓取按 position1.X 判断躯干 X 前移 0.25 m／后移 0.20 m；有效 position2.z≤0.50 m 且 Z 下降参数大于 0 时，在转腰和 X 平移后，沿 body_base Z 下降配置距离，等待完成才送手臂到 position1；默认不下降。第二次右臂抓取且 Y≥0.05 m，或左臂抓取且 Y<-0.05 m 时，发布 `second_target_skipped`，跳过第二件抓取并直接进入收尾；背面首件先交接；超范围时接收臂退回后双臂同步回 pre，跳过躯干 body_photo，再进入收尾。其余小角度分支直接转腰。第二次选臂由第一次抓取臂决定：正面第一次抓取后换另一臂，背面第一次抓取后先把第一件交给另一臂，第二次仍由原抓取臂抓。第二条标签正面或背面均按相同 Y 范围判断，范围内抓取，不再按标签重复交接；其他标签在入队前忽略。每次抓取退回 position1 后，按最新躯干反馈将 J4 增加 0.25 rad，随后回 pre。第一次必须恢复 body_photo，第二次仅在本次转过 J6 或移动过躯干 X/Z 时恢复。自动抓取结束后躯干六轴回零、双臂同步到 home、夹爪保持当前开度。超范围跳过第二件时，收尾完成发布 `post_grasp_skipped_completed`、`completed_grasps=1`；两件均抓取后发布 `post_grasp_completed`。完整分支见 [抓取流程 2.0](../../../抓取流程2.0.txt)。自动抓取的 body_photo 恢复与手动 `/scene/arm_position data:2` 均把配置的 `body_photo` 位姿发到 `/gento_control/body/target_pose`，执行直线轨迹。

上述三个躯干平移距离可分别通过 `body_x_forward_m`、`body_x_backward_m`、`body_z_lower_m` 配置，默认值为 0.25、0.20、0.00 m；Z 下降默认关闭。距离参数为非负数，设置为 0 可关闭对应平移。通过整机 `dual_arm.launch.py` 启动时也使用这三个同名参数，其默认值来自 `scene.launch.py`。 X 分界由 `body_x_backward_threshold_m=0.53` 和 `body_x_forward_threshold_m=0.84` 配置；首次抓取的 J6 Y 区间由 `body_j6_y_min_m=-0.10`、`body_j6_y_max_m=0.10` 配置，端点均包含。中间区间 `body_x_mid_forward_threshold_m=0.70`≤X<前移分界时（任意 Y），躯干 X 前移 `body_x_mid_forward_m=0.10`；两个中间区间参数均在 scene launch 中可配置。第二次小角度转腰沿用这组 Y 外边界，内部 ±0.05 m 分界保持不变。
抓取前还按 `position1` 的 X 值调整腰部末端：X ≤ 0.53 m 时沿 `body_base` 的 X 轴移动 -0.20 m，X ≥ 0.75 m 时移动 +0.25 m，其余不移动。平移以新鲜的 `/gento_feedback/body/tcp_pose` 位姿为起点，保持 Y、Z 和姿态不变；如果 Y 也触发上述 J6 预备动作，则先完成 J6，再读取腰部末端位姿并平移，完成后才发送手臂目标。缺少新鲜反馈或平移被控制器拒绝时停止抓取。

位置单位为米，姿态为 `body_base` 下的 `xyzw` 单位四元数，两个目标共用姿态。
按 `position1`、`position2` 顺序执行。
两点分别表示同一只手臂的预抓取位置和工件实际位置；只根据 `position1` 的 Y 值选臂，`position2` 始终沿用该手臂。
`position2` 可以省略；恰好为 `(0,0,0)` 时视为占位并跳过。
两种模式下，`position1` 的 Y = 0 由左臂抓取；`position2` 的 Y 值不参与选臂。MQTT retained 消息被忽略。`position1` 的 X/Y 必须位于 `config/workpieceRange.yaml` 配置范围内（含边界；当前 X 为 0.46～0.98 m、Y 为 -0.25～0.25 m）；越界的第一条或第二条 MQTT 均不入队，继续等待下一条合法消息。可通过 `workpiece_range_file` launch 参数指定其他范围文件；启动时校验配置。

节点直接使用 MQTT 给出的 `body_base` 工件位姿，换算为法兰位姿后依次发布：
`position1` 使用 `/gento_control/{left,right}/target_pose_ptp`，按关节空间轨迹到目标；
`position2` 使用 `/gento_control/{left,right}/target_pose`，按法兰直线轨迹到目标。
若 `position1` 通过绕工具局部 Z 轴旋转才到达，`position2` 直接继承该次选定的法兰目标姿态和旋转角；
第二步只改变位置，姿态保持相同。若此姿态下 `position2` 无法执行，则拒绝第二步，不再搜索其他角度。
第一步收到控制节点的 `completed` 后等待 `interval` 秒再发送第二步（默认 1.0 秒，另有最多约 50 ms 的定时器调度间隔）。
两种启动方式都可用 `interval:=秒数` 覆盖。
执行期间收到的新 MQTT 消息会被忽略。`position2` 为全零占位或省略时不会发送第二步。
需要控制节点；绕轴候选先尝试原始姿态，再按绝对角度从小到大尝试。
可在 `/scene/status` 查看总体 `state` 和工件状态 `workpieces`；失败时带 `reason`，具体步骤写入 scene 节点日志。状态消息默认以 2 Hz（`status_publish_rate_hz:=2.0`）持续发布，且在可见数据变化时立即发布。
每条状态 JSON 的 `workpieces` 记录左右臂工件面向：`front` 为正面、`back` 为反面、`null` 为无工件。抓取夹爪确认后记录；背面件交接的原夹爪确认释放后，接收臂记为正面，原臂清空；人工 detach 后清空；自动收尾时保留。它只表示程序流程状态。

到达 `position2` 后，scene 直接向所选手臂夹爪发送 27 mm 命令（夹爪需已由启动脚本使能），等待夹爪到位或触发电流阈值并保持当前位置。电流保持可能发生在 27 mm 之前；这两种完成反馈都会自动记录工件附着并启动回退，无需手动调用附着服务。背面第一次抓取会回退到 `position1`、抓取臂 `pre`，再等待第二条 MQTT 目标。收到第二条目标后先让躯干回零并完成首件双臂交接。交接臂退回后，若第二件在原抓取臂允许的 Y 范围内，双臂回 `pre`、躯干回 `body_photo`，再执行暂存目标；若超范围，双臂同步回 `pre`，跳过 `body_photo`，再执行最终回零、双臂 `home` ，夹爪保持当前开度。第二件即使是背面也不再交接。第二条若选中另一臂，则跳过第二次抓取并收尾。左抓取交接使用 `left_post_grasp_joints` 和 `right_handover_joints`，右接收臂沿 +Y 靠近 6.5 cm；右抓取交接使用 `right_post_grasp_joints` 和 `left_handover_joints`，左接收臂沿 -Y 靠近 6.3 cm。正面模式第一次抓取后等待第二条 MQTT 目标；同侧目标跳过第二次抓取并进入收尾，另一侧的无遮挡正面或无遮挡背面目标完成第二次抓取后进入收尾，不进行交接。收尾依次让躯干回零、双臂同步回 `home`、夹爪保持当前开度。每段运动均等待完成反馈才继续。

scene 将所选绕轴角和法兰到夹具尖端的偏移作为固定变换，
每次收到该手臂的新鲜法兰位姿，就在 `/scene/workpiece_pose` 发布工件在 `body_base` 下的估计位姿。
四段运动期间也持续更新，工件姿态按法兰反馈乘以先前局部 Z 轴旋转的逆旋转求得。`header.stamp` 沿用法兰位姿的时间戳。服务成功只表示退回命令已发送；详细交接步骤查看 scene 节点日志。两次抓取且双臂回 home 后 `/scene/status` 为 `state=scrap_success`、`completed_grasps=2`；第二件跳过且收尾完成时为 `completed_grasps=1`。失败时为 `state=failed` 并带 `reason`，其余流程为 `state=running`。释放工件时调用分离服务，停止发布。夹爪达到目标或触发电流保持时自动附着；电流保持不保证实物已夹牢。scene 重启后需重新建立附着状态。

```bash
ros2 topic echo /scene/status
ros2 topic echo /scene/workpiece_pose
ros2 service call /scene/detach_workpiece std_srvs/srv/Trigger '{}'
```

`/scene/status` 是 `std_msgs/msg/String`，`data` 为 JSON。常见消息：
`{"state":"running","workpieces":{"left":null,"right":null}}`；
`{"state":"running","workpieces":{"left":"front","right":null}}`；
`{"state":"scrap_success","workpieces":{"left":"front","right":"back"},"completed_grasps":2}`（工件面向以实际标签为准）；
`{"state":"failed","workpieces":{"left":null,"right":null},"reason":"..."}`。
`completed_grasps=1` 表示第二件因 Y 超范围跳过后收尾完成。自动收尾后夹爪未闭合，`workpieces` 保留，后续手臂移动时 `/scene/status` 仍以 2 Hz 发布当前工件面向；已跟踪工件的 `/scene/workpiece_pose` 随持有臂法兰反馈继续更新。节点启动时发布 `running`；新一轮抓取开始时恢复为 `running`。节点默认按 `status_publish_rate_hz:=2.0`（2 Hz）持续发布当前状态，可见数据变化时也会立即发布；`event` 和逐步目标数据只写入节点日志。

左臂到达交接点后，右臂自动先到 `right_handover_joints`；控制节点确认到位后等待 `interval`（默认 1.0 秒），再保持姿态沿 `body_base` 的 +Y 直线运动 6.5 cm。随后右夹爪到 27 mm 或触发电流保持，切换工件附着到右臂，左夹爪到 0 mm，右臂先退回预备交接关节位，再到 `right_arm_joint_pre` 准备姿态。右夹爪到位时根据双臂当前法兰反馈计算接收臂局部横向偏移与工件相对姿态；局部 Z 深度使用已配置的 `tool_tip_offset_z_m`（默认 0.20 m），避免双臂间隙被计入放置深度。日志同时保留原始推算偏移和实际采用偏移，接收臂反馈按采用偏移持续发布工件位姿。`right_handover_joints`、`handover_y_offset_m`（右接收臂）和 `left_handover_y_offset_m`（左接收臂）在两种启动方式下均可用同名参数覆盖。夹爪反馈错误或 15 秒未到位时流程停止，需检查现场并重启 scene。

该位姿由法兰位姿和固定夹具几何推算，不是工件的独立视觉测量；前提是工件夹取后相对夹具不滑动。分别订阅 `/scene/workpiece_pose/left` 与 `/scene/workpiece_pose/right` 可区分两侧工件；原 `/scene/workpiece_pose` 保留最近一次抓取或交接所跟踪的工件位姿。
附着期间只在第一次抓取完成并进入 `awaiting_second_target` 状态时接收第二条无遮挡正面或无遮挡背面 MQTT 目标；其他阶段不接收新目标。

左右臂关节预设写在 `config/arm_positions.json`，单位弧度。`left` 或 `right` 单独出现时只控制该臂；两侧都有时同步发送双臂目标。躯干 TCP 位姿使用 `body_pose`（直线）或 `body_pose_ptp`（点到点），躯干关节目标使用 `body_joints`。当前编号：`0=init`、`1=pre`、`2=body_photo`、`3=body_home`、`4=workpiece_place_left`、`5=workpiece_place_right`、`6=row1_body_place_left`、`7=row1_body_place_right`、`8=row2_body_place_left`、`9=row2_body_place_right`、`10=body_place_photo`、`11=home`。

`/scene/start place` 按 `/scene/status.workpieces` 中的正反面状态选件，双侧正面时先左臂，无工件状态时拒绝。坑位按 1～8 顺序使用；同一 scene 进程内继续计数，重启后从 1 开始。首件先通过小车 HTTP 确认到站，然后躯干到 `body_place_photo`，向 MQTT `waitingforphoto` 发布非 retained 文本 `place`，再等待新到达的、非 retained 的 `vs/workpiece/place_pose` MQTT。请求主题可用 `place_photo_request_topic` 参数覆盖：

```json
{"position1":{"x":0.5,"y":0.2,"z":0.6},"orientation":{"x":0,"y":1,"z":0,"w":0}}
```

目标是 `body_base` 下工件最终位姿。按当前坑位选躯干行位姿：1～4 号坑用 `row1_body_place_left/right`，5～8 号坑用 `row2_body_place_left/right`；左右后缀由放置臂决定。持有臂到 `workpiece_place_left/right`，结合工件与法兰的固定变换，通过 `/gento_control/{side}/target_pose_ptp` 将工件调到视觉完整姿态，终点保持工件原点位置不变，各轴由逆解决定。再保持法兰姿态到目标上方 5 cm，等待 `interval`，下降、夹爪闭合到 0 mm、直线退回悬停点并到该臂 `pre`。若只剩背面件，躯干回 `body_home`，交接给空手并记为正面，双臂同步回 `pre` 后继续。全部放完，躯干回 `body_home`、双臂回 `home`，`/scene/status.state=place_success`。缺少工件跟踪、控制拒绝或反馈故障时停止；完成状态不证明实物放置成功。
修改配置后重新启动 scene；也可用 `arm_positions_file:=/绝对路径/arm_positions.json`
指定另一份文件。通过 `/scene/arm_position`（`std_msgs/msg/Int8`）发送编号；
双臂关节姿态作为同一个任务发送，左右臂使用同一轨迹时间线；躯干位姿直接发送到
`/gento_control/body/target_pose`，`body_pose_ptp` 发到 `/gento_control/body/target_pose_ptp`；编号 2 的 `body_photo` 例外，按配置位姿发到 `/gento_control/body/target_pose` 走直线。若此时 J6 偏离 0 超过 0.01 rad，先按最新反馈将 J4 增加 0.15 rad，再执行位姿目标。躯干关节预设发送到 `/gento_control/body/target_joints`。任一步失败即停止。
此功能仅在 `dry_run:=false` 且 scene 和控制节点空闲时执行。例如：

```bash
ros2 topic pub --once /scene/arm_position std_msgs/msg/Int8 '{data: 0}'
ros2 topic pub --once /scene/arm_position std_msgs/msg/Int8 '{data: 1}'
ros2 topic pub --once /scene/arm_position std_msgs/msg/Int8 '{data: 2}'
ros2 topic pub --once /scene/arm_position std_msgs/msg/Int8 '{data: 3}'
ros2 topic pub --once /scene/arm_position std_msgs/msg/Int8 '{data: 11}'
ros2 topic pub --once /scene/start std_msgs/msg/String '{data: start}'
ros2 topic pub --once /scene/start std_msgs/msg/String '{data: end}'
```

`/scene/start` 的 `start` 仅请求小车到 S6；到站后手动发送 `grasp`，才同时向左、右夹爪发送闭合到 0 mm 的命令，确认双方都到位后执行 `pre`（原 `data:1`）
和 `body_photo`（原 `data:2`）。每一步完成后才发下一步；中途被拒绝则停止。
`/scene/start` 发送 `end` 时，先执行 `body_home`（`data:3`，躯干六轴绝对目标全 0），再同步执行双臂 `home`（`data:11`）；完成后在同一阶段向左、右夹爪分别发出 0 mm 命令，不等待一侧到位才发另一侧。两侧均确认到位才在节点日志记录 `end_completed`；故障或 15 秒超时使 `/scene/status` 变为 `failed` 并带 `reason`。两个命令经同一 RS485 总线处理，物理起动无法保证严格同一时刻。`end` 要求 scene 空闲、`dry_run=false`、没有附着工件。
原来的两个单独命令继续可用。
在执行 `ros2 topic pub --once /scene/start ...` 的终端按 Ctrl+C，只会退出这个一次性发布进程；如果 scene 已接收消息，动作会继续。若在运行 `run_all_first.sh` / `run_all_second.sh` 的终端按 Ctrl+C，脚本向两个 launch 发 SIGINT，driver 关闭时会尝试停止正在进行的运动，夹爪节点关闭时会尝试禁用电机；必须查看设备反馈确认停止，不能把 Ctrl+C 当作实体急停。需要立即中断运动时，使用实体急停或向 `/gento_driver/stop` 发布 `std_msgs/msg/Empty`。

随 `run_real_robot.sh` 启动时，使用 `arm_positions_file:=/绝对路径/arm_positions.json` 覆盖配置。

通过 scene 节点日志观察 `arm_position_sent` 和
`arm_position_completed`。启动或更新代码后需要重新构建并重启 scene 节点。

默认 `allow_tool_z_rotation:=true`：如果控制节点因逆解、关节限位或轨迹逆解问题拒绝 `position1` 目标，
scene 保持夹具尖端目标位置和局部 Z 轴方向不变，按 `0°、+15°、-15°、+30°、-30°…` 搜索绕轴角度。每次尝试仍由控制节点完整校验；一旦开始运动，
不再自动切换目标。`position2` 不重新搜索姿态。所有候选被拒绝时，scene 报告拒绝，不能保证任意位置都可达。
scene 节点日志中的 `sent` 记录包含当前尝试的 `tool_z_rotation_deg` 和 `attempt`。
控制节点确认 `completed` 后，`step_completed` 事件包含 `rotation_matrix`（本次绕夹具局部 Z 轴增加的 3×3 旋转矩阵 B；未换角度时为单位矩阵）和 `flange_rotation_matrix`（最终法兰姿态在 `body_base` 下的旋转矩阵）。相同数据也写入 `~/.ros/scene_last_rotation.json`，包括位置、四元数和旋转角度；可用 `last_rotation_file:=PATH` 指定其他路径。预览和被拒绝的姿态不会覆盖该文件。

若成功目标曾绕局部 Z 轴旋转非零角度，scene 还会将增量矩阵 B 和角度保存在 `~/.ros/scene_tool_z_angle.json`（可用 `tool_z_angle_file:=PATH` 改路径）。手臂随后可移动到其他位置 C；需要在 C 处反向转回时，调用 `ros2 service call /scene/restore_tool_z std_srvs/srv/Trigger '{}'`。若新鲜关节反馈显示第 6、7 轴都在 0° 附近（各不超过 0.5°），scene 只调整第 5 轴：将 `-B` 分成每段不超过 90° 的关节目标，逐段等待完成，并在发送前核对第 5 轴及其他关节反馈。目标第 5 轴超出模型限位时在运动前拒绝。每段完成后更新文件里的剩余角度；若运动中断导致实际关节角不确定，标记记录并禁止自动重试。其他第 6、7 轴姿态使用原来的笛卡尔回转，目标仍为 `R_C · B⁻¹`，保持 C 的法兰目标位置。服务返回 `success: true` 只代表首段已发送；最终结果看 scene 节点日志中的 `restore_completed`，或 `/scene/status` 的 `failed` 与 `reason`。成功后清除待回转矩阵，避免重复调用。`dry_run:=true`、scene 忙或反馈过期时拒绝调用。
若工件要求夹具固定绕轴角度，启动时设置 `allow_tool_z_rotation:=false`；
随真机一起启动时同样使用 `allow_tool_z_rotation:=false`。

此包发布控制目标和推算的工件位姿，不直接调用 SDK；目标的直线路径逆解和执行由 `gento_control` 负责。
运行 scene 时不要同时从其他来源向同一个控制节点发送目标，以免完成状态混淆。

背面工件交接时，在计算接收臂法兰到工件的固定变换前，将原持有臂推算的工件姿态绕工件自身局部 X 轴旋转 180°：`q_front = q_back × (1, 0, 0, 0)`（xyzw）。工件原点位置保持不变；这是正面坐标系的姿态修正，不额外发送机械臂翻转动作。接收后按该正面姿态及接收臂反馈持续跟踪，抓取交接与放置交接共用此规则。



通信中断重连与当前任务重发：
- 控制节点在本次进程内保存已接受的当前运动目标（不跨进程/重启恢复）。断连后 scene 保留当前步骤并进入 reconnect_waiting，/scene/status 为 failed；不清空工件附着记录和未完成流程。完成的夹爪动作不重放。
- 在中断任务已终止后执行：`ros2 topic pub --once /gento_control/reconnect std_msgs/msg/Empty '{}'`。该命令会重新建立 SDK 连接、复位并恢复 POSITION 控制，成功后自动重新下发中断的运动目标，因此可能立即产生运动。
- 重连后读取最新反馈、创建新会话与任务编号，从当前位置重新规划到保存的绝对目标；不继续发送旧轨迹剩余采样点。相对旋转保存为绝对终点，避免重复转角。scene 按 retry_of 匹配当前步骤，重发完成后继续后续流程。
- 仅断连任务可自动重发，普通 stop、逆解/限位等故障不走该重发路径。重连失败或重连期间收到 stop 时不重发，保留任务供再次重连；有断连待恢复任务时拒绝新运动目标覆盖它。无待恢复任务时仅重连。此入口只恢复控制运动任务，非夹爪动作的重复发送入口。


躯干当前位置直线升降：scene 空闲且有 0.5 秒内的有效躯干位姿反馈时，向 `/scene/body_move`（std_msgs/msg/Int8）发送 `1`，沿 body_base Z 上移 0.10 m；发送 `-1` 下移 0.05 m。保持当前 X、Y 和完整姿态，目标经 `/gento_control/body/target_pose` 执行直线轨迹；由控制器检查可达性与高度限位。等待完成反馈后才能继续发送，除 1、-1、2 外的数字、dry_run、忙碌、反馈无效或缺订阅时拒绝。持有工件时也可在空闲状态下使用。
```bash
ros2 topic pub --once /scene/body_move std_msgs/msg/Int8 '{data: 1}'
ros2 topic pub --once /scene/body_move std_msgs/msg/Int8 '{data: -1}'
```

`/scene/body_move` 发送 `2`：读取最新躯干六轴关节反馈，只将 J4 绝对目标设为当前 J4 +0.15 rad，其他五轴沿用当前反馈值；经 `/gento_control/body/target_joints` 执行并等待完成，不依赖躯干位姿反馈。
```bash
ros2 topic pub --once /scene/body_move std_msgs/msg/Int8 '{data: 2}'
```




小车 HTTP 联动（以《小车与机械臂HTTP接口协议_v1.0.pdf》为准）：
- 默认服务 `http://6.6.7.6:8092`，参数 `car_http_base_url`、`car_http_timeout_s`（默认 20 秒）。不再发布 `/scene/carPosition`，不再使用 `/parking_completed` 或 ROS 停车位的 1 Hz 重发。
- 抓取成功收尾（含第二件跳过）后，立即按下一坑位和持有臂选择 S1～S5 站点，无需先发 place。先 GET /ready，确认 ready=true 且 stations 支持目标站点，再 POST /goto，JSON 为 `{requestId, station, armSafe:true}`。按用户确认，当前步骤完成、停止后的姿态直接作为 armSafe，不额外回行车预设。
- accepted 后每 0.5 秒 GET /status?requestId=...；小车行驶/对位/暂停及通信异常期间，scene 阻止后续机械臂动作。只有匹配当前 requestId 和 station 的 arrived 才能继续。抓取后行车期间收到 /scene/start place 时记住该请求，等 arrived 后才启动放置动作；未发 place 时，到站后保持空闲等命令。
- 第一件先确认 HTTP arrived，再到 body_place_photo、发送 MQTT waitingforphoto=place。放完一件回 pre 后：另一件正面先到 body_place_photo，再请求下一站并等 arrived，然后发 MQTT place；另一件背面先 body_home 交接、接收臂退回、双臂 pre，再请求下一站并等 arrived，然后到 body_place_photo、发 MQTT place。
- 坑位 1/5、2/6、3/7、4/8：右臂站点 S1、S2、S3、S4；左臂 S2、S3、S4、S5。新站点用新 requestId；同站点保留原请求并重新查询 /status，不重复发 /goto。例如双手正面放 1/2 号坑都在 S2，小车不换站。
- /goto 超时或 busy：保留原 requestId 和站点，1 秒后重试，避免重复调度。/status 断线时继续等待查询，绝不当作已到站。unknown 时先重新查 /ready，通过后换新 requestId 请求目标站点。failed/canceled/rejected 或响应不匹配时暂停并报告 failed，保留当前放置队列。
- 处理小车异常后，可手动调用 `/scene/car_retry`（std_srvs/srv/Trigger）重新查询/请求：拒绝的 goto 保留编号，已终止的 failed/canceled 在 ready 后换编号。恢复到站后继续原步骤。程序退出不会自动调用 /cancel，小车按协议可继续到站；/cancel 不属于急停。
```bash
ros2 service call /scene/car_retry std_srvs/srv/Trigger '{}'
```

站点名称大小写：scene 内部使用 S1～S6 逻辑编号，HTTP 客户端从 /ready 的 stations 匹配实际名称，并按服务端原样发送 /goto。例如服务端公布 S1～S6 时发送 S6，统一发送大写 S6；同站点复查也保留实际名称。ready=false 时继续等待并记录原因（如操作员正在手动接管），不会发送 /goto。
