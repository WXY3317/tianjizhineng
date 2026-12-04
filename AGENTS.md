# Agent 交接说明

本文件供接手本项目的 agent 使用。工作目录是本文件所在的项目根目录。**仅在修改代码时更新本文件的“最近交接记录”**：记录用户本轮目标、实际改动、验证结果、是否部署到 tianji、未完成事项。没有改动代码（如仅回答问题、生成命令、只读排查）时无需更新本文件；只写已核实的事实，不把计划写成已完成。保留最近的重要记录，旧记录可合并归档，避免文件超过 24 KB 规则上限而被截断。更新时不要覆盖其他 agent 或用户刚写的内容。

## 项目与入口

- ROS 2 Humble 工作区在 `ros2_ws/`；主要包为 `gento_driver`（SDK 桥接）、`gento_control`（运动控制与逆解）、`gento_feedback`、`scene`（MQTT 抓取流程）、`gripper`。
- 项目总览见 `README.md`、`ros2_ws/README.md`；话题见 `ROS2_TOPICS.md`；场景细节见 `ros2_ws/src/scene/README.md`。
- **以代码为实际行为依据**：场景状态机在 `ros2_ws/src/scene/scene/node.py`，参数在 `ros2_ws/src/scene/launch/scene.launch.py`，预设关节角和位姿在 `ros2_ws/src/scene/config/arm_positions.json`。`抓取流程2.0.txt` 与 `抓取流程2.0.mmd` 是当前抓取流程说明，`放置流程.txt` 是当前放置流程说明；修改流程时同步更新。`抓取流程.txt` 是较早版本，可能过时。
- `ros2_ws/run_all_first.sh` 用于夹爪重新标零后启动；`ros2_ws/run_all_second.sh` 沿用同一上电周期的零位。二者共用 `ros2_ws/run_all_common.sh`，由 `dual_arm.launch.py` 包含 `scene.launch.py`，场景默认参数以 `scene.launch.py` 为准。`/scene/start` 的 `start` 仅通过 HTTP 请求 s6；到站后手动发送 `grasp`，才同时向两夹爪发 0 mm，双方到位后双臂到 `pre`、躯干到 `body_photo`，随后向 MQTT `waitingforphoto` 发送 `grasp` 并等待首件目标。
- `/scene/start` 的 `end` 命令要求 scene 空闲且无附着工件：躯干六轴到 `body_home`，双臂同步到 `home`，然后向两个夹爪同时发出 0 mm 目标并等待双方反馈。

## 当前抓取流程要点

- `run_all_*` 与单独 `run_scene.sh` 启动时，scene 默认均订阅 MQTT `vs/workpiece/6d_pose`。只处理非 retained 的 `无遮挡正面`、`无遮挡背面`；`position1.X/Y` 须在 `config/workpieceRange.yaml` 范围内（含边界），越界 MQTT 不入队，继续等待；第一条和第二条均检查。自动抓取须有有效 `position1`、`position2`。
- 第一次按 `position1.Y≥0` 选左臂，否则选右臂。`pre` 由 `arm_positions.json` 配置；转躯干 J6 前不再额外发送双臂 J1 目标，第二次需要大角度转腰的目标跳过抓取，随后直接收尾。`-0.10≤Y≤0.10 m` 首次抓取只将躯干 J6 送到左 `-0.5`／右 `+0.5 rad` 绝对目标；小角度幅值由 `scene.launch.py` 的 `body_j6_small_turn_rad` 配置，第二次右臂抓取 Y≥0.05 m 或左臂抓取 Y<-0.05 m 时跳过，不进入抓取；背面首件先交接，再判断是否跳过第二件抓取。Y 外边界由 `body_j6_y_min_m`／`body_j6_y_max_m` 配置。每次抓取按 `position1.X`：`X≤0.53 m` 躯干沿 body_base X 后移 `0.20 m`；`X≥body_x_forward_threshold_m`（当前 scene launch 为 0.84 m）前移 `0.25 m`；`0.70 m≤X<body_x_forward_threshold_m` 时不论 Y 均前移 `0.10 m`，中间区间阈值与距离由 `body_x_mid_*` 参数配置；X 分界分别由 `body_x_backward_threshold_m`／`body_x_forward_threshold_m` 配置，实际值以 `scene.launch.py` 为准。
- `position1` 到 `position2` 后直接张开已使能的抓取侧夹爪到 27 mm 或满足电流保持条件、自动附着并回退。回退到 `position1` 后不额外发送抓取臂 J1 目标，直接按最新反馈将躯干 J4 增加 `0.25 rad`，再到 `pre`；第一次必须回 `body_photo`（恢复 `body_photo` 走 `/gento_control/body/target_pose` 直线轨迹）。
- 首件正面：第二件由另一臂抓，不交接。首件背面：收到第二条目标后先交接首件；第二条 Y 在原抓取臂允许范围内时双臂回 pre、躯干回 body_photo 后由原臂抓第二件，超范围时交接臂退回后双臂回 pre，跳过 body_photo 再收尾。第二次转 J6 的阈值和目标见 `抓取流程2.0.txt`；不要凭记忆改符号或边界。
- 自动抓取最终收尾时躯干六轴回零、双臂到 `home`，夹爪保持当前开度。`/scene/status` 为 `std_msgs/msg/String`，其 `data` 是 JSON，默认以 2 Hz（`status_publish_rate_hz:=2.0`）持续发布，状态变化时也会立即发布：`state` 为 `running`／`scrap_success`／`failed`，附带 `workpieces: {left, right}`（值为 `front`/`back`/`null`）；双臂到 `home` 后，两件均抓取发 `scrap_success`、`completed_grasps=2`，第二件跳过发 `scrap_success`、`completed_grasps=1`，错误用 `failed` 和 `reason`；`event` 不再发布，具体步骤见 scene 节点日志。状态表示程序流程，不证明实物抓牢。

## 验证与部署

- 场景测试：`PYTHONPATH=ros2_ws/src/scene python3 -m pytest -q ros2_ws/src/scene/test`。
- 本机构建 scene：先加载 `/opt/ros/humble/setup.bash` 和 `ros2_ws/install/setup.bash`，再用 `colcon build --base-paths ros2_ws/src --packages-select scene`；若使用新的独立 install 目录，需先构建 gripper 等依赖。
- 用户明确要求部署时，从本机执行 `cd ros2_ws && ./deploy_arm.sh`。脚本先检查远端架构与运行进程、交叉编译 ARM64 SDK、rsync 项目，再在远端构建。默认 SSH 别名 `tianji`，目标路径 `/home/nvidia/wxy/tianjizhineng`。脚本**不会自动停止机器人节点，也不会启动机器人**；运行节点会令部署预检失败。远端可用 `ssh tianji` 验证。不要把本地构建等同于远端已部署。
- 涉及实机运动或部署时，先看当前设备状态和用户授权。不要为了验证文档而发送运动命令。

## 工作区注意事项

- 本工作区当前存在多处尚未提交的用户/前序 agent 改动，包括场景代码、文档、启动脚本；不要 `git reset`、`git clean` 或覆盖不相关改动。`gripper_RS485_so/tmp/` 是未跟踪目录，未经确认不要清理。
- 用户通常用中文交流。变更后说明改了什么、怎样验证、是否部署；没有实测就明确写未实测。

## 最近交接记录

### 2026-12-04：整理 GitHub 真机代码与分支

- 用户要求推送当前代码并清理旧分支，保留一个仿真分支。已纳入当前工作区的场景、驱动、控制、夹爪及相关测试和流程文档；本地 scene 239 项测试通过，`git diff --cached --check` 通过。未部署到 tianji，未进行实机验证。

### 2026-12-04：修正交接后放置高度

- 用户实测交接后右手放置高一截；日志中视觉 Z 均约 0.526 m，直接抓取法兰下降 Z=0.7267 m，交接后 Z=0.7764 m。交接估计局部 Z=0.25 m，较工具标定 0.20 m 多 5 cm。接收臂偏移改为保留实测局部 X/Y、姿态，局部 Z 使用 `tool_tip_offset_z_m`；日志同时记录原始与采用偏移。同步放置说明和 scene README。
- 本地 scene 239 项测试、编译及 diff 检查通过。预检无运行节点，远端 6 包构建、源码哈希和安装代码检查通过。**已部署到 tianji**；未启动机器人，物理偏差待实测。

### 2026-12-04：增加放置高度诊断日志

- 为分析右手放置高度差，scene 记录视觉工件绝对位姿、附着偏移、法兰目标、估计工件目标，以及交接时双臂法兰和估计工件位姿。未改运动目标。
- 本地 scene 238 项测试及 Python 编译通过；全仓 diff 检查仅有 `ROS2_TOPICS.md:117` 原有行尾空格。用户随后将双夹爪速度从 0.008 改为 0.012 m/s 并要求部署。`deploy_arm.sh` 预检无运行节点，ARM64 SDK 校验及远端 6 包构建完成；夹爪 launch、scene 源码哈希一致，安装环境确认诊断日志。**已部署到 tianji**；未启动机器人或实机验证。待下次完整运行日志分析。

### 2026-12-03：修复连续两轮抓取计数残留

- 用户日志显示首轮两抓两放完成，第二轮第一件抓取回 body_photo 后报 Post-grasp steps ended before final home motions。根因是上一轮 front_grasp_arms 两项未清空，新抓取追加后长度为三，无法进入等待第二件或两件收尾分支。新一轮手动 grasp 通过入口校验后清空该计数及 second_grasp_skipped、背面交接暂存标志；保留连续放置坑位 place_slot，不修改实物工件记录。
- 本地 scene 238 项测试、Python 编译、scene 构建及 diff 检查通过。新增前轮残留两件情况下启动新 grasp 并在首件结束后请求第二张照片、进入 awaiting_second_target 的回归。随后按用户要求**已部署到 tianji**：预检无运行节点，远端构建完成，代码/配置/流程文档哈希一致，安装模块确认新轮计数及交接暂存清理。未启动机器人或发送运动命令，未恢复现场已停流程、未实机验证。旧收尾部署记录移入历史文件。

### 2026-12-03：统一大写 S1～S6 并部署

- 用户要求发送 S1～S6 并部署。scene 抓取入口固定请求 S6，放置映射和客户端校验统一大写，保留按 ready 公布名称匹配；更新测试和流程文档。
- 本地 237 项测试、Python 编译及 diff 检查通过。部署预检无运行节点，deploy_arm.sh 完成远端构建；代码/launch/完整流程文档哈希一致，安装模块确认大写站点及匹配逻辑。**已部署到 tianji**，未启动机器人、请求小车行驶或发送运动命令，未实机验证。旧状态记录移入历史文件。

### 2026-12-03：HTTP 站点按服务端大小写发送

- 用户报告 s6 不支持。只读查询远端小车 /ready 确认 stations 为 S1～S6，ready=false、原因为操作员手动接管；未发 goto。客户端新增从 stations 唯一匹配逻辑编号后按原大小写发 goto，同站点复查保持实际名称。ready=false 时记录原因并等待，不下发任务。
- 本地 scene 237 项测试、Python 编译、scene 构建和 diff 检查通过，覆盖大写站点、同站点复查及手动接管期间不派车。同步完整流程、README、话题说明。**未部署到 tianji**，未派车或发送机械臂运动命令，未实机验证。旧预设路由记录移入历史文件。

### 2026-12-03：start 请求 s6，到站后手动 grasp

- start 经 HTTP 请求 S6，到站后手动 grasp 才准备抓取；提前 grasp 拒绝，导航失败支持 car_retry。同步流程与测试，本地 235 项通过。**已部署到 tianji**；未启动机器人或实机验证。

### 2026-12-03：HTTP 站点改为 s1～s5

- 用户确认 HTTP 站点使用 s1～s5。修改 scene 映射、日志、客户端校验及模拟测试：坑位 1/5、2/6、3/7、4/8 的右臂站点 s1～s4，左臂 s2～s5；同步抓取放置流程与相关说明，保留同站点复查和请求编号重试逻辑。
- 本地 scene 232 项测试、Python 编译、scene 构建及 diff 检查通过。**未部署到 tianji**，未连接真实小车或发送运动命令。旧交接 pre 记录移入历史文件。

### 2026-12-03：小车改用 HTTP 协议联动

- 用户要求按《小车与机械臂HTTP接口协议_v1.0.pdf》替换停车位 ROS 发布/反馈，并确认按当前停止姿态直接 armSafe=true、不额外回行车预设。新增 car_http.py 异步协议状态机，默认 6.6.7.6:8092、20 秒超时；ready→goto→每 0.5 秒 status，goto 超时/busy 同编号重试，unknown 经 ready 换编号，同站点只复查原请求。移除 /scene/carPosition 发布和 /parking_completed 订阅。
- 抓取收尾即请求首站；行车时 scene 不推进动作，提前 place 排队到 arrived。后续正面件到 body_place_photo 后请求下一站；背面交接回 pre 后请求，到 arrived 再继续。失败保留队列，新增 /scene/car_retry（Trigger）。同步 launch 参数、流程文字/图、README、话题文档。协议含定位偏差但未用于修改手臂目标。
- 本地 224 项 scene 测试、Python 编译、scene 构建和 diff 检查通过，覆盖 HTTP 报文、busy/超时重试、unknown、同站点、断线/失败/编号不匹配及机械臂等待门控。**未部署到 tianji**，未连接真实小车或发送运动/复位命令，未做实车联调。旧行位姿记录移入历史文件以控制大小。

### 2026-12-03：后续放置等待停车反馈

- 用户要求第一件放完回 pre 后，若另一件正面先到 body_place_photo，再更新停车位、等反馈、发 MQTT place；若背面先 body_home 交接、接收臂退回、双臂 pre，再更新停车位、等反馈、到 body_place_photo、发 place。新增 parking_wait 门控，暂订 /parking_completed（Int8 data=1），主题可由 parking_completed_topic 覆盖。非等待态和非 1 反馈不推进；等待期间停车位按 1 Hz 保持，无反馈不自动继续。首件正面直接放置保持原启动顺序。
- 同步优化、放置/抓取流程与图、README 和话题命令。本地 scene 206 项测试、Python 编译、scene 构建及 diff 检查通过；覆盖正面/交接分支时序、提前/重复/无效反馈、完整两件模拟。**未部署到 tianji**，未发送运动命令或实机验证。两条旧放置说明记录已归档。

### 2026-12-03：body_move 增加 J4 相对调整

- 用户要求 body_move=2 时 J4 在当前角度增加 0.15 rad，其他躯干关节保持。新增分支读取有效的新鲜六轴反馈，按名称排序，仅改 J4，经 body/target_joints 下发并沿用完成等待；不依赖位姿反馈。更新话题文档和 scene README。
- 本地 scene 204 项测试通过，覆盖其他五轴保持、乱序反馈、过期/缺失反馈和无订阅拒绝；Python 编译、scene 构建和 diff 检查通过。随后按用户要求**已部署到 tianji**：初次预检因节点运行拦截；用户关闭后重试完成远端构建，源码/配置哈希一致，安装模块确认 body_move 三个动作。未启动机器人或发送运动命令，未实机验证。

### 2026-12-03：新增躯干当前位置直线升降话题

- 用户要求 /scene/body_move（Int8）发送 1 时在当前位置沿 Z +10 cm，-1 时 Z -5 cm。新增订阅和完成反馈分支，基于 0.5 秒内 body_base 躯干位姿保持 X/Y/姿态，经 body/target_pose 执行直线运动；忙碌、无有效反馈、无订阅、dry_run 或非法数字拒绝。等待完成，支持断连后沿已保存绝对目标恢复，不重复叠加位移。同步 README 和话题命令。
- 本地 scene 200 项测试、Python 编译、scene 构建及 diff 检查通过。**未部署到 tianji**，未发送运动命令或实机验证。两条已被后续覆盖的 11 月 27 日收尾记录移至历史文件。

### 2026-12-02：增加手动重连并重发中断任务

- 用户要求断连后不重启并重新下发当前任务。新增 /gento_control/reconnect（Empty）：driver 在无活动任务时重建 SDK 连接、初始化控制并刷新会话；control 在进程内保存当前目标，重连成功后从最新反馈重新规划、以新任务编号重发，仅通信断连任务可重发。相对转角转换为绝对目标，成功任务清除记录。重连失败/恢复中 stop 不重发，待恢复目标不可被新命令覆盖。
- scene 断连时保留等待中的步骤、队列和工件记录，按 retry_of 接续新任务完成反馈，不重复已完成夹爪动作。同步入口命令及流程文档。旧记录归档以控制大小。
- 本地 scene 191 项及恢复/来源回调 10 项测试、三包构建、Python 编译和 diff 检查通过；本机缺 rclpy，未做 ROS/SDK 重连集成或实机验证。随后按用户要求部署：初次预检因节点运行被拦截、未同步；用户关闭后重试通过，远端构建完成，四项源文件哈希一致，安装模块确认重连、任务重发与 scene 接续代码。**已部署到 tianji**；未启动机器人，未执行重连、复位或运动命令，未实机验证。

### 2026-12-02：记录 stop 来源

- 用户要求修改代码追查停止来源。驱动接收 stop 时先置停止标志，再按消息 publisher_gid 匹配图中的发布节点，日志记录 GID、节点或查询错误；动作取消独立记录 task_id。控制节点记录发 stop 的异常/回调，反馈节点记录轨迹偏差或反馈超时原因。同步话题文档。
- 3 项无 ROS 回调测试通过（包括图查询失败仍锁定停止），三个包构建、Python 编译及 diff 检查通过。本地缺少 rclpy，ROS 反馈回归测试收集失败，未完成 ROS 集成验证。随后按用户要求**已部署到 tianji**：预检无运行机器人节点，远端构建通过，三个节点源码哈希一致，安装模块导入及来源日志检查通过。未发送运动命令，未触发 stop 实测；旧状态发布记录移至历史文件。

### 2026-12-02：抓取收尾即以 1 Hz 发布停车位

- 用户要求无需等待 place 命令。scene 在抓取成功收尾（含跳过第二件）时立即计算停车位，新增 1 秒定时器持续发布 /scene/carPosition；每件退回 pre 后更新，背面件按交接接收臂预告，无剩余或坑位耗尽时停止，新 start 清除旧目标。place 仍启动放置动作。同步流程与话题文档。
- 本地 187 项测试、Python 编译、scene 构建和 diff 检查通过。**未部署到 tianji**，未发送运动命令；1 Hz 发布未实机验证。范围过滤旧记录移至历史文件以控制大小。

- 随后按用户要求已部署到 tianji：预检无运行节点，远端构建完成，源码及配置哈希一致；安装模块确认 1 Hz 停车位发布和释放崩溃修复均已安装。未启动机器人或发送运动命令，未实机验证。

### 2026-12-02：修复释放一侧后工件位姿发布崩溃

- 用户提供夹爪释放后 NoneType 崩溃日志。修复 publish_workpiece_pose 中 dict.get 默认参数提前访问空 attached_workpiece 的问题，优先使用侧别附着记录，仅在匹配的旧记录存在时回退；缺失记录报 ValueError。回归测试覆盖释放当前选中工件后，另一侧继续发布且已释放侧停止发布。
- 本地 181 项测试、Python 编译、scene 构建和 diff 检查通过。**未部署到 tianji**，未发送运动命令；实机恢复未验证。为保持文件大小，将中间 X 区间历史记录移至 AGENTS_HISTORY.md。

### 2026-12-02：放置改为完整姿态调姿

- 用户要求放置步骤 6 对齐 MQTT orientation。scene 移除仅调整 J5 的放置分支，改按工件相对法兰固定姿态反算完整法兰目标，经 target_pose_ptp 调姿；终点保持工件原点位置，各轴由逆解决定，完成后继续直线悬停和下降。兼容初次抓取的局部 Z 补偿与交接附着变换。同步优化、流程、Mermaid、话题及 README。
- 本地 181 项测试、Python 编译、scene 构建及 diff 检查通过，覆盖左右臂与交接偏移。**未部署到 tianji**，未发送运动命令；新调姿路径未实机验证。

- 用户随后要求同步远端：部署预检无机器人节点运行，deploy_arm.sh 完成 SDK 校验、同步和远端构建；源码、launch、关节预设哈希一致，安装模块确认包含完整姿态分支。**本次已部署到 tianji**，未启动机器人或发送运动命令，未实机验证。

### 2026-12-02：同步背面交接姿态修正到 tianji

- 用户要求同步到 tianji。本地 scene 177 项测试、Python 编译与 `git diff --check` 通过；远端确认为 aarch64，部署预检未发现运行中的机器人节点。`ros2_ws/deploy_arm.sh` 完成 ARM64 SDK 交叉编译、校验、源码同步及远端 ROS 包构建。
- 远端 scene 源码、launch、两项配置哈希与本地一致；安装环境导入构建目录 scene，确认包含局部 X 轴 180° 姿态修正。**已部署到 tianji**；未启动机器人或发送运动命令，交接姿态尚未实机验证。

### 2026-12-02：背面交接修正工件正面姿态

- 用户确认绕工件自身局部 X 轴旋转 180°。`capture_attachment` 在原持有臂工件标记为 `back` 时，以 `q_front = q_back × (1,0,0,0)` 修正姿态，再计算接收臂到工件的固定变换；位置不变，不新增翻转运动。抓取与放置交接共用；正面工件不修正。同步 scene README、抓取及放置流程说明和 Mermaid 注释。
- 本地 scene 177 项测试通过，新增左右交接、两种附着表示及正反面覆盖；Python 编译和 `git diff --check` 通过。**未部署到 tianji**，未启动机器人或发送运动命令；实机姿态尚未验证。

### 2026-12-02：模拟双臂各持正面工件的放置流程

- 用户要求先做本地模拟测试，假定左右臂各持一件正面工件。新增完整状态机回归测试，以模拟的控制、夹爪、MQTT 反馈完成两件放置；核对先左臂放 1 号坑、再右臂放 2 号坑，两次 `/scene/carPosition=2`、两次 `waitingforphoto=place`、对应 `row1` 躯干位姿、两侧夹爪释放、最终躯干 `body_home`、双臂 `home`、工件记录清空及 `place_completed`。仅修改测试，未改运行代码。
- 本地 scene 169 项测试、Python 编译和 `git diff --check` 通过。**未部署到 tianji**，未启动机器人或发送运动命令；模拟反馈不证明实机放置可达或工件实际掉落。

### 2026-12-01：同步抓取与放置拍照联动到 tianji

- 用户要求同步到 tianji。本地 scene 168 项测试、Python 编译和 diff 检查通过；远端预检无运行节点，`deploy_arm.sh` 完成 ARM64 SDK 交叉编译、同步和 6 包构建，关键源码及配置哈希一致。**已部署**；未启动机器人或发送运动命令，当时未实机验证。

### 2026-12-01：抓取前两次请求视觉拍照

- 用户修改 `抓取流程2.0.txt`：`/scene/start start` 完成双夹爪、双臂 `pre`、躯干 `body_photo` 后，先向 MQTT `waitingforphoto` 发布非 retained 文本 `grasp`，再接收首件抓取目标；首件抓取后重新到达 `body_photo` 时再发布 `grasp`，然后等待第二件目标。scene 增加拍照请求门控和发布失败处理，放置 `place` 请求沿用同一可配置主题。同步流程文字、Mermaid 图、scene README、话题文档及测试。
- 本地 scene 168 项测试、Python 编译和 `git diff --check` 通过。**未部署到 tianji**，未启动机器人或发送运动命令；抓取拍照联动尚未实机验证。

### 2026-12-01：放置拍照请求 MQTT

- 用户更新 `优化.md` 第 3 步：每件放置时躯干到 `body_place_photo` 后，向 MQTT `waitingforphoto` 发送文本 `place`，再等待 `vs/workpiece/place_pose`。scene 在进入放置目标等待态时发送非 retained 请求，新增可覆盖的 `place_photo_request_topic` 参数；同步放置流程、抓取流程中的放置章节与图、scene README、话题文档及测试。
- 本地 scene 166 项测试、Python 编译和 `git diff --check` 通过。**未部署到 tianji**，未启动机器人或发送运动命令；放置拍照联动尚未实机验证。

### 2026-11-24～25：历史记录归档

- 早期抓取、交接、MQTT 过滤、状态话题、参数化与多次部署记录保存在 `AGENTS_HISTORY.md`。当前行为以本文件开头流程要点和代码为准；旧记录反映当时版本，部分已被后续修改覆盖。
