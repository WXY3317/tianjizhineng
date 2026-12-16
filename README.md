# 天机机器人 ROS 2 常用启动命令

## 1. 整机启动（在 tianji 上运行）

一条命令同时启动双夹爪、双臂/躯干驱动控制与 MQTT 视觉场景；按夹爪是否需要重新标零选择脚本：

```bash
cd /home/nvidia/wxy/tianjizhineng/ros2_ws

# 首次启动或断电后：双夹爪重新标零并使能
./run_all_first.sh

# 同一上电周期内已标零：沿用零位并使能
./run_all_second.sh

# 预览模式：只预览视觉目标，不执行场景运动
./run_all_second.sh dry_run:=true
```

按 `Ctrl+C` 会退出该脚本管理的全部节点。

## 2. 场景控制与状态查看（在 tianji 新终端执行）

先加载工作区环境：

```bash
cd /home/nvidia/wxy/tianjizhineng/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
```

常用指令：

```bash
# 启动自动抓取→放置→返回S6循环
ros2 topic pub --once /scene/start std_msgs/msg/String '{data: start}'

# 单独开始抓取（双夹爪归零、双臂 pre、躯干 body_photo 后请求拍照）
ros2 topic pub --once /scene/start std_msgs/msg/String '{data: grasp}'

# 单独开始放置已持工件
ros2 topic pub --once /scene/start std_msgs/msg/String '{data: place}'

# 结束回位（躯干回零、双臂 home、双夹爪闭合到 0 mm）
ros2 topic pub --once /scene/start std_msgs/msg/String '{data: end}'

# 查看场景状态
ros2 topic echo /scene/status
```

> 在发布 `/scene/start` 的终端按 `Ctrl+C` 只会中断该发布命令，不会停止正在执行的运动；需要中断运动请使用下面的停止命令或实体急停。

## 3. 停止与清错

```bash
# 软件停止（停止双臂与躯干并锁定故障）
ros2 topic pub --once /gento_driver/stop std_msgs/msg/Empty '{}'

# 排除故障原因后恢复
ros2 topic pub --once /gento_control/reset_error std_msgs/msg/Empty '{}'
```

## 4. 分模块启动（调试用，在 tianji 的 `ros2_ws` 目录执行）

已运行 `run_all_first.sh` / `run_all_second.sh` 时，不要重复启动以下脚本；首次运行或修改代码后可在参数前加 `--build` 先编译：

```bash
# 仅启动双臂/躯干驱动、反馈与控制（加 start_scene:=true 可同时启动场景）
./scripts/run_real_robot.sh

# 仅启动 MQTT 视觉场景
./scripts/run_scene.sh

# 仅启动双夹爪（重新标零 / 沿用零位）
./scripts/run_gripper_frist.sh
./scripts/run_gripper_second.sh
```

## 5. 部署到 tianji（在本机运行）

部署前先在 `tianji` 停止运行中的机器人和夹爪节点（脚本不会自动启停节点）：

```bash
cd ros2_ws
./deploy_arm.sh
```

---

详细说明：[工件流程分类](工件流程分类.txt) · [抓取流程 2.0](抓取流程2.0.txt) · [工作空间](ros2_ws/README.md) · [场景](ros2_ws/src/scene/README.md) · [夹爪](ros2_ws/src/gripper/README.md) · [ROS 2 话题](ROS2_TOPICS.md)

自动循环：发送一次 `/scene/start` 的 `start` 后，S6 的匹配 arrived 自动调用原有 grasp 入口（保留 grasp_require_s6_ready 配置及 /ready 检查）；抓取收尾后到放置站自动调用 place，全部工件放置并完成躯干/双臂回位后自动再次 start 返回 S6。无需重复手动 grasp/place/start，也不通过 shell 再发布命令。完整抓取消息 {label: no, position1: no, position2: no, orientation: no} 在有效拍照等待时：仍持件则保留/启用循环，放完剩余工件并回位后返回S6重新grasp拍照确认，合法目标继续原抓取流程；空手收到全no才关闭循环并执行end。普通越界/方位过滤发送的 no 不结束循环。坑位继续累计，沿用8坑容量限制，满位停止并记录auto_cycle_capacity_reached；错误/导航失败沿用停止或人工重试，不自动重试运动。单独手动grasp/place通常不启用循环；持件收到全no时会启用放完返回S6确认流程。空闲时接受end关闭循环。

第二件Y超限（右臂Y≥0.05m、左臂Y<−0.05m；A1用position1.Y，A2/A3用position2.Y）向waitingforphoto发非retained纯文本no，保留持件计数与收件门控并继续等待；背面首件先过滤，合法目标才交接。
