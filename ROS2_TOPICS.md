# 项目控制接口

本文只列对外使用的控制入口。以下示例会向机器人发送目标；请按现场情况填写目标值。位置单位为米，关节角和旋转增量单位为弧度。

目标命令中的 `stamp: now` 会在发布时生成新时间戳。控制任务忙碌时，新目标不会排队。

## 左右臂

| 控制话题 | 作用 |
| --- | --- |
| `/gento_control/left/target_joints` | 左臂七轴绝对关节目标 |
| `/gento_control/right/target_joints` | 右臂七轴绝对关节目标 |
| `/gento_control/dual/target_joints` | 左右臂共十四轴绝对关节目标，同一任务同步执行 |
| `/gento_control/left/target_pose` | 左臂法兰绝对位姿，末端按直线轨迹运动 |
| `/gento_control/right/target_pose` | 右臂法兰绝对位姿，末端按直线轨迹运动 |
| `/gento_control/left/target_pose_ptp` | 左臂法兰绝对位姿，按关节空间轨迹运动 |
| `/gento_control/right/target_pose_ptp` | 右臂法兰绝对位姿，按关节空间轨迹运动 |
| `/gento_control/left/rotate_tcp` | 保持左臂当前 TCP 位置，按固定 `body_base` 轴旋转姿态 |
| `/gento_control/right/rotate_tcp` | 保持右臂当前 TCP 位置，按固定 `body_base` 轴旋转姿态 |

七轴目标按关节名对应，单位为弧度。分别发送到左右臂的样例：

```bash
ros2 topic pub --once /gento_control/left/target_joints sensor_msgs/msg/JointState \
  '{header: {stamp: now}, name: [left_joint_1, left_joint_2, left_joint_3, left_joint_4, left_joint_5, left_joint_6, left_joint_7], position: [1.91314266, 1.31929438, -1.61547676, -1.34913951, -1.97765003, 0.11096803, -0.39805724]}'

ros2 topic pub --once /gento_control/right/target_joints sensor_msgs/msg/JointState \
  '{header: {stamp: now}, name: [right_joint_1, right_joint_2, right_joint_3, right_joint_4, right_joint_5, right_joint_6, right_joint_7], position: [0.25, -0.45, 0.30, -1.00, 0.0, 0.0, 0.0]}'
```

左右夹具尖端在 `body_base` 下的估计位姿持续发布到
`/gento_feedback/left/tool_tip_pose_body_base` 和
`/gento_feedback/right/tool_tip_pose_body_base`（`geometry_msgs/msg/PoseStamped`）。
它们使用法兰反馈与局部 `+Z` 方向的夹具偏移计算；默认偏移为 0.20 m，
可通过启动参数 `tool_tip_offset_z_m` 配置。反馈来自模型和关节角，
并非夹具尖端的独立传感器测量。

```bash
ros2 topic echo /gento_feedback/left/tool_tip_pose_body_base --once
ros2 topic echo /gento_feedback/right/tool_tip_pose_body_base --once
```

法兰位姿目标使用 `body_base` 坐标，位置为米，姿态为单位四元数 `x/y/z/w`。下例分别使用左臂直线轨迹和右臂关节空间轨迹。将话题后缀在 `target_pose` 与 `target_pose_ptp` 之间替换，即可切换轨迹方式；关节空间轨迹不保证法兰路径为直线。

```bash
ros2 topic pub --once /gento_control/left/target_pose geometry_msgs/msg/PoseStamped \
  '{header: {stamp: now, frame_id: body_base}, pose: {position: {x: 0.5599476948, y: 0.2499921409, z: 0.6499149393}, orientation: {x: 0.7070993883, y: 0.0000101756, z: -0.0000073963, w: 0.7071141739}}}'

ros2 topic pub --once /gento_control/right/target_pose_ptp geometry_msgs/msg/PoseStamped \
  '{header: {stamp: now, frame_id: body_base}, pose: {position: {x: 0.5600184529, y: -0.2699976378, z: 0.6497690436}, orientation: {x: -0.0000354015, y: 0.7078026320, z: 0.7064102419, w: 0.0000559751}}}'
```

`rotate_tcp` 的 `vector.x/y/z` 是绕 `body_base` 固定 X/Y/Z 轴的相对增量；同时指定多轴时按 X、Y、Z 顺序应用，即 `Rz × Ry × Rx`。例如左臂绕固定 Z 轴旋转 10°，或右臂绕固定 X 轴旋转 5°：

```bash
ros2 topic pub --once /gento_control/left/rotate_tcp geometry_msgs/msg/Vector3Stamped \
  '{header: {stamp: now, frame_id: body_base}, vector: {x: 0.0, y: 0.0, z: 0.1745329252}}'

ros2 topic pub --once /gento_control/right/rotate_tcp geometry_msgs/msg/Vector3Stamped \
  '{header: {stamp: now, frame_id: body_base}, vector: {x: 0.0872664626, y: 0.0, z: 0.0}}'
```

## 躯干与头部

| 控制话题 | 作用 |
| --- | --- |
| `/gento_control/body/target_joints` | 躯干六轴绝对关节目标 |
| `/gento_control/body/target_pose` | 躯干第六轴 `BD_J6` 的绝对位姿目标，执行运动 |
| `/gento_control/body/preview_pose` | 对躯干位姿目标求解预览，不执行运动 |
| `/gento_control/body/target_pose_ptp` | 躯干位姿目标，只求终点逆解并执行关节位置运动，末端路径不保证直线 |
| `/gento_control/head/target_joints` | 头部两轴绝对关节目标 |

躯干关节和头部关节目标的单位为弧度。头部控制需启用 `enable_head_control:=true`。

```bash
ros2 topic pub --once /gento_control/body/target_joints sensor_msgs/msg/JointState \
  '{header: {stamp: now}, name: [body_joint_1, body_joint_2, body_joint_3, body_joint_4, body_joint_5, body_joint_6], position: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}'

ros2 topic pub --once /gento_control/head/target_joints sensor_msgs/msg/JointState \
  '{header: {stamp: now}, name: [head_joint_1, head_joint_2], position: [0.0, 0.0]}'
```

躯干位姿目标使用 `body_base` 坐标和完整的位置、姿态。下面先给出不执行运动的预览样例；确认目标后，将话题改为 `/gento_control/body/target_pose` 执行末端直线运动，或改为 `/gento_control/body/target_pose_ptp` 执行终点逆解后的关节位置运动。默认目标高度范围为 0.55～0.76 m，目标仍需满足关节限位。

```bash
ros2 topic pub --once /gento_control/body/preview_pose geometry_msgs/msg/PoseStamped \
  '{header: {stamp: now, frame_id: body_base}, pose: {position: {x: 0.0011537186, y: 0.0, z: 0.6644140365}, orientation: {x: 0.0000079485, y: 0.4554128364, z: 0.0000155383, w: 0.8902803761}}}'
```

## 场景控制

| 控制入口 | 作用 |
| --- | --- |
| `/scene/start`（`std_msgs/msg/String`） | `start`：HTTP 请求 S6，到站等待；`grasp`：S6 到站后手动启动双夹爪闭合、双臂 pre、躯干 body_photo；`end`：躯干回零、双臂到 `home`、双夹爪闭合；`place`：按工件状态、坑位顺序和视觉目标执行放置流程 |
| `/scene/arm_position`（`std_msgs/msg/Int8`） | 单独执行 `arm_positions.json` 中的编号 `0`～`11`（编号与预设见下文） |
| `/scene/car_retry`（`std_srvs/srv/Trigger`） | 小车 HTTP 失败后重试，只有 arrived 才恢复后续动作 |
| `/scene/restore_tool_z`（`std_srvs/srv/Trigger`） | 在当前法兰位置撤销 scene 上一次工具局部 Z 轴旋转 |
| `/scene/attach_workpiece` / `/scene/detach_workpiece`（`std_srvs/srv/Trigger`） | 手动附着 / 解除工件跟踪；正常自动抓取不需要手动附着 |
| `/scene/status`（`std_msgs/msg/String`） | JSON 默认以 2 Hz（`status_publish_rate_hz:=2.0`）持续发布，状态变化时也会立即发布：`state` 为 `running`、`scrap_success`（抓取完成）、`place_success`（放置完成）或 `failed`，`workpieces` 记录左右臂 `front`/`back`/`null`；收尾成功时 `completed_grasps` 为 2 或 1，失败时带 `reason`。详细步骤写入 scene 节点日志，不再发布 `event` |
| `/scene/workpiece_pose/left`、`/scene/workpiece_pose/right`（`geometry_msgs/msg/PoseStamped`） | 分别根据左、右持有臂法兰反馈推算工件位姿，坐标系 `body_base`；双臂均有工件时分别持续更新，自动收尾后仍随反馈更新 |
| `/scene/workpiece_pose`（`geometry_msgs/msg/PoseStamped`） | 兼容旧订阅者，仅发布最近一次抓取或交接所跟踪的工件位姿；双臂均有工件时请订阅带左右后缀的话题 |

预设位置来自 `ros2_ws/src/scene/config/arm_positions.json`。`data: 3` 向躯干发送六轴绝对关节角 `[0, 0, 0, 0, 0, 0]`，不是末端 XYZ 回零。`data: 2` 把 `body_photo` 的配置位姿发到 `/gento_control/body/target_pose`，执行末端直线轨迹；若当前 J6 偏离 0 超过 0.01 rad，先依据最新反馈将 J4 增加 0.15 rad，并等待完成。自动抓取中的 `body_photo_restore` 同样把 `body_photo` 的配置位姿发到 `/gento_control/body/target_pose`，执行末端直线轨迹。修改配置后重启 scene；随真机启动时可用 `arm_positions_file:=绝对路径` 覆盖配置。

当前编号：`0=init`、`1=pre`、`2=body_photo`、`3=body_home`、`4=workpiece_place_left`、`5=workpiece_place_right`、`6=row1_body_place_left`、`7=row1_body_place_right`、`8=row2_body_place_left`、`9=row2_body_place_right`、`10=body_place_photo`、`11=home`。`4`、`5` 是单臂关节目标，`6`～`10` 是躯干点到点位姿目标，`11` 是双臂 `home` 关节目标。单臂预设只控制对应手臂。修改配置后需重启 scene。

放置：`/scene/start` 发送 `place`。scene 根据 `/scene/status.workpieces` 选正面工件，双侧正面先左臂；没有工件状态时拒绝。坑位按 1～8 顺序使用，同一进程内持续计数，scene 重启从 1 开始。首件放置前通过小车 HTTP 请求站点并确认 arrived，随后躯干到 `body_place_photo`，等待独立 MQTT 主题 `vs/workpiece/place_pose` 的新消息，例如 `{"position1":{"x":0.5,"y":0.2,"z":0.6},"orientation":{"x":0,"y":1,"z":0,"w":0}}`。坐标系为 `body_base`，位置单位米，姿态为 xyzw 单位四元数；按坑位选择躯干行位姿：1～4 号坑用 `row1_body_place_left/right`，5～8 号坑用 `row2_body_place_left/right`；左右后缀由放置臂决定。持有臂到对应放置关节预设、通过 target_pose_ptp 对齐工件完整目标姿态（结合附着变换，调姿终点保持工件原点位置不变，各轴由逆解决定），再直线到目标上方 5 cm，等待 `interval` 后下降、闭合夹爪到 0 mm、直线退回悬停点并到 `pre`。若另一侧是背面件，先回 `body_home` 并交接给空手，双臂同步回 `pre`，改记正面后继续放置。全部放完再回 `body_home` 和双臂 `home`，发布 `place_success`；控制拒绝或反馈故障时停止。`place_mqtt_topic` 可覆盖 MQTT 主题。

抓取时，`/scene/start` 先通过 `start` 请求 S6，到站后手动发送 `grasp`，完成双夹爪闭合、双臂 `pre` 和躯干 `body_photo` 后，scene 向 MQTT `waitingforphoto` 发布非 retained 文本 `grasp`，然后才接收第一条 `vs/workpiece/6d_pose`；首件抓取后再次到达 `body_photo`，重新发布 `grasp`，再接收第二条。拍照请求发布失败会报告 `failed`。放置时，躯干到 `body_place_photo` 后向同一 MQTT 主题发布非 retained 文本 `place`，再等待 `vs/workpiece/place_pose`。请求主题可由 `place_photo_request_topic` 覆盖。停车位映射：坑位 `1/5`、`2/6`、`3/7`、`4/8` 分别由右臂使用 `1、2、3、4` 号停车位，由左臂使用 `2、3、4、5` 号停车位。

```bash
ros2 topic pub --once /scene/start std_msgs/msg/String '{data: start}'
ros2 topic pub --once /scene/start std_msgs/msg/String '{data: place}'
ros2 topic pub --once /scene/start std_msgs/msg/String '{data: end}'
ros2 topic pub --once /scene/start std_msgs/msg/String '{data: grasp}'
ros2 topic pub --once /scene/arm_position std_msgs/msg/Int8 '{data: 1}'  # 双臂到 pre
ros2 topic pub --once /scene/body_move std_msgs/msg/Int8 '{data: 1}'
ros2 topic pub --once /scene/arm_position std_msgs/msg/Int8 '{data: 2}'  # 躯干沿直线到 body_photo
ros2 topic pub --once /scene/arm_position std_msgs/msg/Int8 '{data: 3}'  # 躯干六轴回零
ros2 topic echo /scene/status
```

运行时 scene 必须设置 `dry_run:=false`，且上一任务已完成。正常抓取前无需调用 `/scene/attach_workpiece`：有效的 `position2` 到位后，scene 直接让抓取侧夹爪张开到 27 mm（需已在启动时使能）；到位或触发电流限制保持后，自动附着工件并回退。若 `position2` 缺失或是全零占位，不会自动附着和进入完整回退。夹爪电流限制保持只满足程序继续条件，不能证明实际夹牢。

无论是随 `run_all_first.sh` / `run_all_second.sh` 启动还是单独运行 `run_scene.sh`，scene 默认均订阅 MQTT `vs/workpiece/6d_pose`。消息须含 `label`、`position1`、`orientation`，自动抓取还须提供有效 `position2`。只处理 `无遮挡正面` 和 `无遮挡背面`，其他标签与 retained 消息被忽略。位置单位为米，姿态是 `body_base` 下的 `xyzw` 单位四元数；位置是夹具尖端目标，法兰到尖端默认沿局部 +Z 相距 0.20 m。第一次按 `position1.Y≥0` 选左臂，否则选右臂；第二次按第一件所在手臂和流程分支选臂，详见 [抓取流程 2.0](抓取流程2.0.txt) 与 [流程图](抓取流程2.0.mmd)。

```bash
mosquitto_pub -h 127.0.0.1 -t vs/workpiece/6d_pose -m \
  '{"label":"无遮挡正面","position1":{"x":0.65,"y":0.15,"z":0.50},"position2":{"x":0.65,"y":0.15,"z":0.45},"orientation":{"x":0,"y":0,"z":0,"w":1}}'
```

上述 MQTT 数值仅示意消息格式，不能直接作为现场抓取目标。抓取过程和异常处理见 [scene 功能包说明](ros2_ws/src/scene/README.md)。

## 夹爪

| 控制话题 | 作用 |
| --- | --- |
| `/gripper/command` | 单夹爪启动方式下的控制入口 |
| `/left_gripper/command` | 双夹爪启动方式下的左夹爪控制入口 |
| `/right_gripper/command` | 双夹爪启动方式下的右夹爪控制入口 |

动作编号：`0` 移动到指定开度，`1` 标零，`2` 使能，`3` 失能，`4` 清错，`5` 设置电流触发保持阈值。移动开度 `position_m` 单位为米，范围 0～0.098 m；动作 `5` 的 `current_threshold_a` 单位为安培。标零会驱动夹爪到机械全开端，应先确认空载、张开路径畅通。

```bash
ros2 topic pub --once /left_gripper/command gripper/msg/GripperCommand '{action: 1}'
ros2 topic pub --once /left_gripper/command gripper/msg/GripperCommand '{action: 2}'
ros2 topic pub --once /left_gripper/command gripper/msg/GripperCommand '{action: 0, position_m: 0.060}'
ros2 topic pub --once /left_gripper/command gripper/msg/GripperCommand '{action: 5, current_threshold_a: 0.8}'
ros2 topic pub --once /left_gripper/command gripper/msg/GripperCommand '{action: 3}'

ros2 topic pub --once /right_gripper/command gripper/msg/GripperCommand '{action: 4}'
```

单夹爪模式下将样例话题换为 `/gripper/command`；双夹爪模式分别使用左右话题。

## 停止与清错

| 控制话题 | 作用 |
| --- | --- |
| `/gento_driver/stop` | 软件停止当前任务并锁定故障 |
| `/gento_control/reset_error` | 全局清错与恢复 |
| `/gento_control/left/reset_error` | 左臂清错 |
| `/gento_control/right/reset_error` | 右臂清错 |
| `/gento_control/body/reset_error` | 躯干清错 |
| `/gento_control/head/reset_error` | 头部清错 |

```bash
ros2 topic pub --once /gento_driver/stop std_msgs/msg/Empty '{}'
ros2 topic pub --once /gento_control/reset_error std_msgs/msg/Empty '{}'
ros2 topic pub --once /gento_control/left/reset_error std_msgs/msg/Empty '{}'
ros2 topic pub --once /gento_control/right/reset_error std_msgs/msg/Empty '{}'
ros2 topic pub --once /gento_control/body/reset_error std_msgs/msg/Empty '{}'
ros2 topic pub --once /gento_control/head/reset_error std_msgs/msg/Empty '{}'
```


停止来源诊断：驱动收到 `/gento_driver/stop` 时先锁定停止，再记录发布者 GID 与可匹配的节点全名；图发现尚未完成或发布者退出时可能只有 GID。动作取消独立记录 task_id。控制节点发送停止时记录异常或 stop 回调，反馈节点发送停止时记录任务、对象、轨迹偏差/阈值或反馈超时时长。来源信息在节点日志中；既有历史诊断文件无法追溯未记录的发布者。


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
