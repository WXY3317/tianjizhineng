当前命名：范围内八点拨动仍为A2；仅Y越界无遮挡正面/背面高倾角分支统一为A3，日志flow=A3、完成事件a3_completed。A3动作、选臂及安全约束保持；A3独立使用A3.yaml；专用参数统一使用a3_*，控制约束profile统一为a3_high_side。

## 动作配置文件（当前入口）

A1、普通A2和仅Y越界高倾角A3的动作量已集中到`ros2_ws/src/scene/config/`下的三个ROS参数文件，启动时实际加载；不再在`scene.launch.py`重复定义这些默认值或同名launch参数。

| 文件 | 配置内容 |
| --- | --- |
| `A1.yaml` | A1夹爪开度、J4抬升、遮挡回退抬高、进给重试上限、选优；共用interval、范围内倾角分界、躯干准备及交接参数仅在此定义 |
| `A2.yaml` | 普通A2的直径、起点外退/高度、八点各段位移、首段选优、动作前及回pre后夹爪开度 |
| `A3.yaml` | 越界倾角分界、正面高侧内移量、背面直径、专用X分界、接近/下降高度、J7目标及夹爪开度 |

当前普通A2：E在高侧水平外1cm、低于高侧1.5cm；先到E上10cm→下降到E→拨8cm→上10cm→前4cm→下8cm→回6cm→上10cm。越界A3：到目标上3cm→下降到目标→仅J7到0；A1默认夹爪27mm、抓后J4增加0.25rad。所有距离用m，关节角用rad，倾角用度，等待用秒；每个配置项旁有中文用途说明。A2/A3的直径、动作及J6幅值独立配置；躯干平移距离仍共用A1.yaml。

修改YAML并重新启动scene后生效；使用安装目录启动时先构建/部署以更新配置。原`interval:=...`、`grasp_tilt_threshold_deg:=...`、`a2_*:=...`、`body_x_*:=...`等已迁移动作参数的launch覆盖方式已移除；要临时换一套配置，使用`a1_config_file:=/绝对路径/A1.yaml`、`a2_config_file:=/绝对路径/A2.yaml`、`a3_config_file:=/绝对路径/A3.yaml`。同一参数只定义一次；文件缺失、为空、格式不符或三个文件间参数重复时拒绝启动。

启动方式仍为`run_all_first.sh`/`run_all_second.sh`，独立启动仍用`ros2 launch scene scene.launch.py`。launch保留配置文件路径、MQTT/HTTP、dry_run、状态发布、工具标定等通用入口。动作顺序和PTP/直线模式仍由状态机定义；pre/body_photo/outside预设关节角仍在arm_positions.json，矩形范围仍在workpieceRange.yaml。硬件关节/速度/加速度保护和既有肘部/尖端Y安全检查没有改成可关闭开关，仍按原逻辑执行；YAML不代表完整护栏碰撞模型。

# Gento 真机工作空间

原始MQTT日志与越界倾角参数（2026-12-10，本地修改尚未部署）
scene收到已订阅的抓取/放置话题时，在retain、标签、忙状态和拍照门控过滤前记录INFO mqtt_target_received。字段包含received_unix_ns（接收时Unix纳秒）、topic、retain、qos、scene_state及payload（原始UTF-8字符串，保留全部position1/position2/orientation数值、空白及格式）。以单行JSON转义换行/引号；非UTF-8字节记payload=null、payload_base64供精确恢复。记录收到不代表入队/执行，原有retained拒绝和门控不变；ROS日志按原配置保存。
A3.yaml参数outside_grasp_tilt_threshold_deg，当前40.0°、有效范围(0,90]。仅Y越界且X范围内时，α≤该参数并满足原始+Z投影方位角条件才走特殊A1；无遮挡正/背面α>该参数走高倾角A2，等于归低倾角侧。A1方位角区间仍为负Y[182,358]、正Y[2,178]，不满足的低倾角目标保持原忽略规则；遮挡越界行为不扩展。范围内分流仍用grasp_tilt_threshold_deg，不受此参数影响。outside_y_a1_routed/outside_y_a3_routed日志增加tilt_threshold_deg，以便确认运行值。
修改A3.yaml中的outside_grasp_tilt_threshold_deg后需更新安装配置并重新启动。


A1候选选优计算提速（2026-12-10，本地修改尚未部署）
仍比较最多24个局部Z候选，45秒候选间预算、评分公式、轨迹采样和所有硬约束保持。geometry_points将同一点的肘部/尖端正解合为一次chain；check_path对全部点使用同样的左/右方向、严格肘部或含边界规则检查，并可输出本候选临时几何样本；rank_candidates仅在该候选校验成功后把样本交给score_path复用，长度不匹配拒绝，不跨候选/任务缓存。最终选中路径下发前仍独立重新校验，不复用评分缓存；驱动边界检查保留。
校验每32点检查取消，安全余量和关节限位评分不变；plan_info新增a1_search_elapsed_s记录实测搜索时间。没有改SDK调用序列、候选角间隔、速度/加速度或肘部/尖端阈值。本机模拟24候选×150点的几何校验/评分基准由约3.37s降至0.60s，候选与评分一致；不包含SDK逆解/通信，实机总体耗时待验证。


全局启动加速度（2026-12-10，本地修改尚未部署）：dual_arm.launch.py的acc默认改为9.0，即手臂/头部启动POSITION及离线规划加速度比例9%；躯干body_acc仍独立配置。速度默认不变，保留0.9规划余量、SDK额定上限、cartesian_joint_acc=30deg/s²及全部轨迹检查。J2按450×9%×0.9=36.45deg/s²计算后受30deg/s²上限封顶，原日志26.7851deg/s²可落在该上限内；不保证其他路径或重求逆解后一定可行。显式传入acc参数仍覆盖默认，单独启动driver节点仍保留原保守默认。


执行前起点漂移重规划（2026-12-09，本地修复尚未部署）
驱动仍按20ms采样独立检查速度、加速度。仅机械臂轨迹第0点与规划声明起点一致、但实时反馈发生≤0.2°差异导致第0点速度/加速度超限时，抛出EntryStateChanged并记录object/joint、planned_start_deg/actual_start_deg/delta_deg、计算值及限制值；不提高阈值、不忽略编码器差异、不拼接或平移轨迹。
在首次校验、上传后或100%播放比例设置后的最终校验中，只有确认尚未请求RunTraj、无停止/取消/故障且控制状态允许时，驱动才返回失败动作结果details={code:entry_state_changed,retryable_entry:true,execution_started:false,...}，发布entry_replan_required；恢复原播放比例成功后保持可重规划，不锁故障，也不将未执行任务标记为已执行。恢复比例失败仍锁故障且撤销重规划许可。
control保持同一任务ID/忙状态和原始绝对目标，从新snapshot重新计算完整轨迹及全部限位/速度/加速度、直线、已启用肘部/尖端约束；发布entry_replanning，最多2次重规划（总3次尝试），持续漂移则停止报错。相对rotate_tcp首次求出的绝对目标保留，重试不累加相对旋转。外部消息最初仍须通过时间戳检查，内部有限重试不要求重新发布旧目标。
轨迹中途/末端超限、刻意非零首点、>0.2°移动、躯干/头部入口、过期/未知任务、停止/取消、硬件故障，以及已经请求执行后的异常均不授权此重试；保留原停止/故障逻辑。实际实机故障锁定需按原方式处理，本次改动不自动复位或重发已经执行的动作。停止回调兼容仅传消息的ROS环境：MessageInfo缺省时仍先锁停止标志，来源GID记为null，不因诊断参数缺失阻断停止。


仅Y越界高倾角正/背面：预备位→目标上方3cm→下降到目标→J7归零→复拍（2026-12-10，尚未部署）
触发仍为原始position2.X范围内含边界、Y严格越界、标签“无遮挡正面”或“无遮挡背面”、较小倾角α>45°，无方位角条件。保留原A2选臂、第二件Y超限发no等待/背面首件合法目标后交接及躯干准备；范围内普通A2继续原八段拨动，本分支不执行八段拨动。
仅该越界高倾角分支的躯干X使用原始position2.X：0.70≤X≤0.84m前移0.10m，X>0.84m前移0.25m；两项独立阈值为a3_body_x_mid_threshold_m=0.70、a3_body_x_forward_threshold_m=0.84。距离仍复用body_x_mid_forward_m/body_x_forward_m；X≤原后移阈值（默认0.53m）后移0.20m、其余低于0.70m不前移。普通范围内A2及所有A1仍使用原body_x_*分界（launch大前移为X≥0.82m），不受新阈值影响。
躯干准备完成后，按最终操作臂到arm_positions.json的outside_grasp_left_high_inclination或outside_grasp_right_high_inclination，等待completed，每条新目标一次。沿用夹爪0mm到位准备；读取本臂新鲜实际法兰反馈，使用实际姿态和tool_tip_offset_z_m计算工具尖端当前坐标及平移量，正面使用162mm大圆真实高侧H，最终目标T从H水平朝低侧/圆心内移1cm（a3_high_side_inset_m默认0.010m）；背面新增使用80mm小圆筒端面真实高侧H，T=H，不水平内移，直径参数a3_back_diameter_m默认0.080m。背面按用户确认直接将原始position2视为小圆筒端面圆心，原始orientation定义端面平面，不添加65mm高度或其他轴向补偿。两种目标均保持对应真实H.Z。保持实际反馈姿态先直线到T正上方3cm；完成后相同XY及首段锁定姿态直线下降3cm到T。不再水平外退1cm，也不再使用圆心Z+2cm/5cm；不搜索/旋转工具姿态。H的XYZ均由原始MQTT position2和orientation计算：令朝上法线n=R(q)×Z（若nz<0则翻转），h=sqrt(nx²+ny²)、r=直径/2（正面默认0.081m，背面小圆筒默认0.040m），H=(position2.x−r×nz×nx/h,position2.y−r×nz×ny/h,position2.z+r×h)。水平工件无唯一高侧则拒绝，竖直平面最高点可计算。
两段直线均成功后读取新鲜实际七轴反馈，前六轴保持反馈值，仅J7设0rad；通过受限String话题/gento_control/{left|right}/target_joints_elbow发送全七轴目标。J7整个插值轨迹含起点也必须通过肘部/尖端检查；只有J7完成后才操作臂pre→夹爪0mm到位→躯干直线body_photo→向waitingforphoto发送grasp复拍。无附着、无计数，保留首/第二件等待及其他臂已有工件。
安全边界使用各自真实边沿H.y（正面大圆、背面小圆筒），不能用正面内移后T.y替代；目标不使用普通A2的a2_push_outside_m或a2_push_distance_m。左肘Y<H_y−0.03m、尖端Y≤H_y+0.02m；右肘Y>H_y+0.03m、尖端Y≥H_y−0.02m。两段直线均走target_pose_elbow，逆解筛选及全轨迹检查；J7走target_joints_elbow、全轨迹检查后才上传。两者携带原始position2_y_m、实际tool_tip_offset_z_m和y_constraint={mode:a3_high_side,high_side_y_m:H_y}，不回退普通无约束话题。预备位、pre、躯干/交接沿用原关节/躯干控制。
缺少新鲜位姿/关节反馈、缺预设/订阅者时拒绝继续；预备位、直线或J7收到rejected/fault/stopped即停止，不更换姿态、不继续J7/回pre/复拍；固定姿态直线拒绝不走原24姿态重试及自动IK恢复。dry_run仅展示尖端目标、预设和反馈姿态依赖，不伪造预备位到位后的法兰姿态。两项Y限制不是全臂/护栏碰撞模型，仍可能拒绝或发生其他部位碰撞，未实机验证。


早期A3正面侧移方案已删除。当前A3专指仅Y越界高倾角正/背面的两段直线、J7及复拍流程。


### 工件范围依据

工件范围改用position2（已部署到tianji，2026-12-09）
workpieceRange.yaml仅检查原始MQTT position2.x和position2.y，边界包含；不再检查position1来决定范围内/越界。position2缺失或全零占位时，启用范围配置的抓取消息拒绝执行，不回退到position1。
范围内A1/A2、越界no以及特殊“仅Y越界且X范围内”的A1例外均使用position2做范围判断；例外的正/负Y及方位角区间对应position2.Y。较小倾角与原始+Z投影角计算不变。
本次只改变范围分类：A1首次选臂及第二件Y范围判断仍使用position1.Y，A2首次选臂及第二件Y范围判断仍使用position2.Y；A1躯干X平移仍用position1.X，A2仍用position2.X。
特殊A1仍按最终操作臂选择outside_grasp_left/right预备位，并使用原始position2.y计算肘部3cm与尖端position2.y边界；预备位、完整附着变换及候选评分逻辑不变。本次已于2026-12-09部署到tianji，未启动机器人、未实机验证。


### 工件完整相对变换

完整相对变换跟踪（已部署到tianji，2026-12-09）
首次A1无遮挡夹取到27mm或电流保持完成后，读取新鲜实际法兰反馈，同时使用本条原始MQTT position2位置和orientation建立工件坐标系；原始工件姿态不被所选工具绕Z角覆盖。
内部保存T_F_W=inverse(T_B_F_grasp)×T_B_W_MQTT；后续按T_B_W_now=T_B_F_now×T_F_W发布工件位置及姿态。F为法兰、W为工件、B为body_base。
这与工具尖端参考的T_G_W=inverse(T_B_G_grasp)×T_B_W_MQTT、T_B_W_now=T_B_G_now×T_G_W完全等价；T_B_G由实际法兰反馈和当时配置的工具变换得到。内存审计记录同时保留MQTT工件位姿、实际法兰/工具位姿及两种完整相对变换。
新抓取记录不再只用固定工具偏移和负绕Z角；缺少/无效原始position2位姿或无新鲜反馈时拒绝建立附着，不虚构简化记录。两臂各自持件记录独立，第二件不覆盖第一件。
交接时先从原持有臂当前反馈和完整相对变换求工件位姿，再用接收臂实际反馈计算新的完整T_F_W；保留计算出的局部X/Y和相对姿态，接收臂局部Z使用标定深度tool_tip_offset_z_m（当前0.20m），避免将交接间隙带入放置高度；原始完整测量变换另存审计记录。背面转正面的局部X轴180°坐标系修正规则保留，工件原点不变、没有额外翻转运动。
放置反算T_B_F_goal=T_B_W_goal×inverse(T_F_W)，使用记录的相对姿态和XYZ偏移（交接记录的局部Z已按接收臂标定深度修正）；不再次叠加标称工具长度。tool_tip_offset_z_m仍用于抓取目标换算、工具尖端安全检查及工具参考审计。
工件位姿由法兰反馈和固定相对变换推算；前提为MQTT代表夹取瞬间工件位姿、夹持后无滑动/转动。记录在当前进程内及节点日志（workpiece_attachment_geometry/workpiece_transfer_geometry），重启后需重新建立持件记录；旧内部None记录仍可兼容读取，但新自动夹取不产生此类记录。
2026-12-09高度回归修正：恢复交接接收臂局部Z标定，首次抓取完整变换不变。此次修正尚未部署，未做实机验证。


### A1多候选评分

A1接近阶段多候选评分（已部署到tianji，2026-12-09）
新增a1_rank_candidates参数，默认true；同时allow_tool_z_rotation=true时，A1首次前往position1（含允许的下降失败后重新接近）在下发前比较最多24个15°间隔的局部Z候选。
所有候选保持尖端位置和局部+Z方向不变。每个候选由driver做终点逆解，再由control生成完整PTP接近轨迹；先经过关节限位、速度/加速度及已启用的肘部/尖端约束检查，合格才评分，越限方案不会因分数较低而执行。
分数越小越优：score=D+0.5L+0.5C。D为终点相对当前关节角变化除以各轴活动范围后的七轴平均值；L为整段轨迹各轴(1−2×归一化最近限位距离)²的平均值；C为已启用肘部/尖端Y边界的轨迹平均0.05/(0.05+安全余量m)。普通A1未启用Y边界时C=0，不额外设置固定边界。并列优先绝对绕Z角更小的方案。
最多比较24个候选；45秒为候选间检查的搜索预算，不中断正在执行的只读逆解RPC。已有可行方案时可在预算耗尽后选取已比较的最优方案，并记录搜索未完成；没有可行方案则拒绝。取消/断连不作为普通候选失败继续搜索。
只上传选中的一条接近轨迹，status回传a1_choice（所选绕Z角、body_base目标四元数及评分）。scene核对候选后锁定成功姿态，供position2、回退、工具绕Z记录及原有工件姿态换算使用；缺少或无效选择结果时不推进流程。
本次比较的是position1的接近轨迹，不是整次抓取、交接或环境障碍物的全局碰撞规划；position2仍锁定成功姿态，保留既有规划拒绝后回position1换角度重试规则。普通A2仅对首段使用独立的累计关节变化选优，恢复/手动预设不启用此评分。
a1_rank_candidates=false恢复顺序尝试；allow_tool_z_rotation=false保持原始单一姿态。dry_run仍只预览，不调用SDK评分。当前改动已部署到tianji（2026-12-09）、未启动机器人、未做实机验证。


### 仅 Y 越界的 A1 与肘部约束

仅Y越界A1例外（2026-12-09，优先于其余越界忽略/75°规则）：
以原始position2检查：X在workpieceRange.yaml范围内（含边界），Y严格越出对应边界，工件较小倾角α≤45°。
方位角θ使用原始工件局部+Z轴的XOY投影：θ=atan2(ny,nx) mod 360°，+X为0°、朝+Y逆时针增加；不要将朝下法线翻转后再计算θ。
Y<0且Y<y_min时要求θ≥178°或θ≤2°（镜像正Y配置）；Y>0且Y>y_max时要求θ≥358°或θ≤182°（A1.yaml当前配置−2°～182°）。角度边界均包含；水平投影退化时不启用例外。
满足条件的四类正背面/遮挡标签走A1，首次仍按position1.Y选同侧臂（Y<0右、Y>0左），保留第二件可操作臂/Y超限发no等待、首件背面先交接及遮挡释放复拍规则。
仅此例外的接近position1、position1到position2、抓取/遮挡回退启用肘部约束：左侧第4关节旋转中心在body_base下Y≤position2.y−0.03m，右侧Y≥position2.y+0.03m。
动态边界始终取本条原始MQTT的position2.y（body_base，单位m），接近、进给、重试及回退共用；不取position1、法兰补偿目标或回退点的Y。该分支缺少有效非全零position2时拒绝执行，不再使用固定28cm兜底。
新增工具尖端Y约束：沿用特殊仅Y越界A1的接近、进给、旋转重试和抓取/遮挡回退，同一条目标同时满足肘部与尖端限制。
尖端左臂Y≤原始position2.y，右臂Y≥原始position2.y；原肘部左Y≤position2.y−0.03m、右Y≥position2.y+0.03m保持不变。
尖端位置由逆解关节角正解到法兰，再沿法兰局部Z使用本条scene配置tool_tip_offset_z_m换算，转换到body_base。不能用法兰中心或世界Z偏移替代；不得缺省工具偏移而绕过检查。
每个逆解候选及下发前整段轨迹（含起点）都检查两种限制；任何一项越限则换候选或拒绝，不上传越限轨迹。正常抓取尖端终点position2.y即为允许包含的尖端边界。
原pre、同侧outside_grasp关节预备位、躯干、交接、home及其他分支的适用范围不变。当前工具尖端2cm修改仅完成本地验证，已部署到tianji（2026-12-09）、未实机验证。
当前暂定Y向间距为3cm：这是第4关节旋转中心相对本条工件position2.y的坐标约束，不是电机外壳到边框的实测净距。后续按实测需要调整；本次仍使用0.03m。例：左臂position2.y=+0.35m时肘部Y≤+0.32m；右臂position2.y=−0.35m时肘部Y≥−0.32m。
2026-12-09部署状态：动态肘部边界及同侧outside_grasp预备位已部署到tianji，远端6个包构建成功，13项关键文件哈希核对一致。未启动机器人、未发送运动命令、未做实机验证。
逆解过滤不满足约束的候选并搜索其他合法解；下发前检查整段规划轨迹（含起点），任一点违反即拒绝，不上传轨迹。当前起点已越限时也拒绝；模型/参数读取失败不降级为无约束运动。
控制话题使用/gento_control/left或right/target_pose_elbow（直线）和target_pose_ptp_elbow（PTP）。pre、躯干、交接及最终home沿用原流程，不附加此限制。
新增越界预备位：沿用当前pre及躯干准备，按最终操作臂到同侧outside_grasp_right（右）或outside_grasp_left（左）；首次A1选臂仍按position1.Y（关节角来自arm_positions.json，单位rad）。
等待该关节任务completed后才允许前往position1；同一目标的旋转重试、position2和回退不重复发送预备位。每条新接受的越界A1目标重新执行一次。
该预备位使用现有关节轨迹控制；后续接近/进给/回退继续使用原肘部约束话题。预设缺失或无关节订阅者时在躯干准备前拒绝，预备位rejected/fault/stopped或超时不进入抓取；dry_run只预览。
不满足A1/A2两项越界例外的目标按no规则处理。模型预测不等同实物碰撞检测，未做实机验证。

以下原有越界规则均用于不满足上述例外的目标。


ROS 2 Humble 工作空间，提供双臂、躯干、夹爪控制，关节与法兰位姿反馈，
以及 MQTT 视觉目标场景。driver 独占唯一 SDK 连接；control、feedback、scene 不直接连接 SDK。

六轴躯干正逆解在 `gento_driver.body_kinematics` 中实现，使用躯干固定基座和第 6 关节 `BD_J6` 末端，支持控制器限位、J2 [-50°, 80°] 约束及接近当前关节角的选解。调用方式和离线示例见 [躯干运动学说明](src/gento_driver/BODY_KINEMATICS.md)。

## 编译、部署与启动

需要 ROS 2 Humble、Python 3.10、colcon，以及与运行主机架构、固件匹配的 SDK。以下命令在 `ros2_ws` 目录执行。

根目录仅保留日常启动入口 `run_all_first.sh`、`run_all_second.sh` 和部署入口 `deploy_arm.sh`。辅助脚本统一放在 `scripts/`，包括整机启动共用逻辑、单独调试入口及 SDK 构建工具；下面的辅助命令也从工作区根目录执行。

```bash
# 部署前先在远端按 Ctrl+C 退出机器人和夹爪节点
# 自动交叉编译 ARM64 SDK、同步并在远端编译工作区全部 ROS 包，不启动机器人或夹爪
./deploy_arm.sh

# 一条命令启动夹爪、真机驱动/控制和视觉场景；按是否需要夹爪标零选择
./run_all_first.sh
./run_all_second.sh

# 启动二选一；--build 表示先编译，后续启动可省略
./scripts/run_feedback_only.sh --build  # driver + feedback，开放执行接口，control 单独启动
./scripts/run_real_robot.sh --build    # driver + feedback + control，并构建 scene；允许控制

# 临时覆盖参数
./scripts/run_real_robot.sh speed:=5.0 acc:=5.0 cartesian_angular_speed:=0.1

# 场景节点单独启动，自动加载工作区环境；首次构建可加 --build
./scripts/run_scene.sh
# 或随真机程序一起启动场景（不再单独运行 scripts/run_scene.sh）
./scripts/run_real_robot.sh start_scene:=true
```

无需图形界面。`scripts/run_feedback_only.sh` 与 `scripts/run_real_robot.sh` 不能同时运行，也不要同时使用其他厂商客户端连接机器人。两个脚本都会执行恢复和 POSITION 初始化，等待 `ready` 后发送目标，启动不会自动回零。`scripts/run_feedback_only.sh` 仅表示不启动 control，并非只读模式。

需要分两个终端启动时：

```bash
# 终端一：启动允许控制的 driver + feedback，不启动 control
./scripts/run_feedback_only.sh --build
# 终端二：只启动 control，复用 driver 的 SDK 连接
./scripts/run_control_only.sh
```

`scripts/run_control_only.sh --build` 可先编译控制包及其依赖。不要重复启动 control。
两个终端须使用相同的 ROS_DOMAIN_ID 和可互通的 DDS 配置。只有 driver 建立 SDK 连接，control 通过 ROS 接口使用它。
`scripts/run_scene.sh` 只启动视觉目标节点，不启动真机驱动；须确保 control 与 feedback 已运行。
`run_all_first.sh` 和 `run_all_second.sh` 在一个终端管理夹爪和双臂/场景两个 launch 进程，退出时一同停止。
可通过 `./run_all_second.sh dry_run:=true` 让场景只预览。
`run_all_*` 通过 `gento_driver/dual_arm.launch.py` 包含 `scene/scene.launch.py`；场景参数默认值统一以 `scene.launch.py` 为准。修改 launch 源文件后需重新构建并重启相应节点。
scene 默认 MQTT Broker 为本机 `127.0.0.1:1883`，可通过
`mqtt_host:=... mqtt_port:=... mqtt_topic:=...` 覆盖；默认主题为 `vs/workpiece/6d_pose`。反馈镜像节点单独使用 `feedback_mqtt_host`、`feedback_mqtt_port`。

| SDK 构建脚本 | 用途 |
| --- | --- |
| `scripts/build_gento_sdk.sh` | 用本机编译器构建 SDK，输出到 `../tianji-robot-SDK/PYTHON_SDK/libGentoSDKPY.so` |
| `scripts/cross_build_gento_sdk.sh` | 默认交叉编译 ARM64 SDK，输出到 `artifacts/gento-sdk/arm64/`，不覆盖本机库 |
| `deploy_arm.sh` | 默认连接 `tianji`，自动交叉编译 ARM64 SDK、同步源码和夹爪 ARM 库，并在远端的 `build/install` 编译全部 6 个 ROS 包；`--dry-run` 预览操作 |

## 脚本目录与用途

日常使用根目录两个启动入口；只有需要单独调试或构建 SDK 时才运行 `scripts/` 中的脚本。以下路径均相对 `ros2_ws/`。

| 路径 | 用途 |
| --- | --- |
| `run_all_first.sh` | 双夹爪重新标零并使能，同时启动驱动、反馈、控制和场景 |
| `run_all_second.sh` | 同一上电周期内沿用夹爪零位并使能，启动相同整机程序 |
| `deploy_arm.sh` | 同步到 tianji 并构建，不启动机器人 |
| `scripts/run_all_common.sh` | 两个整机入口共用的启动与退出逻辑，不单独运行 |
| `scripts/run_gripper_frist.sh` | 单独启动双夹爪，重新标零并使能；保留原文件名中的 frist 拼写 |
| `scripts/run_gripper_second.sh` | 单独启动双夹爪，沿用零位并使能 |
| `scripts/run_real_robot.sh` | 启动驱动、反馈和控制；默认不启动夹爪或场景 |
| `scripts/run_feedback_only.sh` | 启动驱动和反馈，进行恢复与 POSITION 初始化，不启动 control；并非只读模式 |
| `scripts/run_control_only.sh` | 单独启动 control，需已有驱动和反馈 |
| `scripts/run_scene.sh` | 单独启动 MQTT 场景，实机流程需已有机器人和夹爪节点 |
| `scripts/build_gento_sdk.sh` | 构建当前主机架构的 SDK 库 |
| `scripts/cross_build_gento_sdk.sh` | 交叉编译 ARM SDK，默认 ARM64 |

整机入口会并行启动夹爪 launch 和机器人/场景 launch。已经运行整机入口时，不要再重复启动上述组件。辅助脚本可以从其他目录通过绝对路径调用；文档示例统一从 `ros2_ws/` 执行。

2026-12-09 已将此目录结构同步到 tianji，远端 6 个包构建成功，16 个关键文件哈希一致；旧根目录辅助脚本备份在远端 `ros2_ws/artifacts/retired-root-scripts-c377cf03/`。部署后未启动机器人、未实机验证。

## 反馈与目标命令

在本机无需配置跨设备 DDS，即可经 SSH 读取 tianji 的电池电量：

```bash
./read_tianji_battery.sh
```

脚本读取远端 `/driver/battery/Data` 的一条消息，逐块输出 `id` 和 `energy`（百分比）。
本机需有 SSH 别名 `tianji` 和 Python `PyYAML`。

在运行主机的新终端先加载环境：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 topic echo --once /gento_feedback/left/tcp_pose
ros2 topic echo --once /gento_feedback/right/tcp_pose
ros2 topic echo --once /gento_feedback/body/tcp_pose
ros2 topic echo --once /gento_feedback/left/tcp_pose_body_base
ros2 topic echo --once /gento_feedback/left/tcp_pose_bd_j6
ros2 topic echo --once /gento_feedback/full_joint_states
ros2 topic echo /gento_control/status
```

控制目标统一使用 `/gento_control/` 前缀，左右臂可单独发送：

| 话题后缀 | 消息与单位 |
| --- | --- |
| `left/target_pose`、`right/target_pose` | `geometry_msgs/msg/PoseStamped`，位置 m、姿态单位四元数 |
| `left/target_pose_ptp`、`right/target_pose_ptp` | `geometry_msgs/msg/PoseStamped`，只求终点逆解，再执行关节空间轨迹；末端路径不保证直线 |
| `left/rotate_tcp`、`right/rotate_tcp` | `geometry_msgs/msg/Vector3Stamped`，保持当前末端位置，绕固定 `body_base` X/Y/Z 轴增量旋转，角度 rad |
| `body/target_pose` | `geometry_msgs/msg/PoseStamped`，躯干 `BD_J6` 位姿目标，逆解后执行，参考系 `body_base` |
| `body/preview_pose` | `geometry_msgs/msg/PoseStamped`，仅预览躯干逆解，不执行 |
| `body/target_pose_ptp` | `geometry_msgs/msg/PoseStamped`，求躯干终点逆解并执行关节位置运动；末端不保证直线 |
| `body/ik_result` | `std_msgs/msg/String`，逆解结果 JSON，含六轴角度和弧度 |
| `left/target_joints`、`right/target_joints` | `sensor_msgs/msg/JointState`，完整的 7 个关节名称与位置，rad |
| `dual/target_joints` | `sensor_msgs/msg/JointState`，左右臂共 14 个关节名称与位置，rad；一次任务同步执行 |
| `body/target_joints` | `sensor_msgs/msg/JointState`，完整的 6 个关节名称与位置，rad |
| `head/target_joints` | `sensor_msgs/msg/JointState`，完整的 2 个关节名称与位置，rad |

目标是绝对值，必须带新鲜时间戳。JointState 不接受 velocity/effort。任务不排队，等待 `completed` 后再发下一条。以下为话题发布格式示例，数值不代表机器人当前位置，执行前应替换为现场确认过的目标；不要连续执行全部示例。

手臂位姿目标若无需末端直线，可把话题换为 `/gento_control/left/target_pose_ptp` 或 `/gento_control/right/target_pose_ptp`，消息内容与 `target_pose` 相同。该接口求终点逆解后生成关节轨迹，仍校验限位、速度、加速度、起点和执行反馈；不能保证夹具中途避障。scene 的 `position1` 使用 `target_pose_ptp`，`position2` 使用直线 `target_pose`。

`rotate_tcp` 是相对当前反馈姿态的角度增量，消息的 `frame_id` 必须是 `body_base`。例如左臂绕固定 X 轴旋转 10°：

```bash
ros2 topic pub --once /gento_control/left/rotate_tcp geometry_msgs/msg/Vector3Stamped \
"{header: {stamp: now, frame_id: body_base}, vector: {x: 0.1745329252, y: 0.0, z: 0.0}}"
```

三个角同时非零时按 X → Y → Z 顺序旋转；机器人可达范围、关节限位和路径检查仍适用。

头部控制先读取 `/gento_feedback/head/joint_states`，按当前关节角填写目标。`head/target_joints` 需要两个关节名和弧度位置；运行参数 `enable_head_control:=true` 且控制器报告 2 自由度时启用。驱动读取控制器头部限位和速度参数，并在执行时检查反馈。

```bash
ros2 topic pub --once /gento_control/head/target_joints sensor_msgs/msg/JointState \
"{header: {stamp: now}, name: [head_joint_1, head_joint_2], position: [0.0, 0.0]}"
```

```bash
# 左臂末端位姿：位置 m，姿态四元数
ros2 topic pub --once /gento_control/left/target_pose geometry_msgs/msg/PoseStamped \
"{header: {stamp: now, frame_id: body_base},
  pose: {
    position: {x: 0.25, y: 0.25, z: 0.21},
    orientation: {x: -0.5523719707682738, y: 0.3977202702536071, z: -0.30106956732332846, w: 0.6678779141210726}
  }}"

# 右臂末端位姿
ros2 topic pub --once /gento_control/right/target_pose geometry_msgs/msg/PoseStamped \
"{header: {stamp: now, frame_id: body_base},
  pose: {
    position: {x: 0.31, y: -0.31, z: 0.21},
    orientation: {x: 0.631002025966013, y: 0.3239363696324344, z: 0.14142256111728738, w: 0.6905804304084884}
  }}"

# 左臂关节位置：rad，与 name 顺序对应
ros2 topic pub --once /gento_control/left/target_joints sensor_msgs/msg/JointState \
"{header: auto,
  name: [left_joint_1, left_joint_2, left_joint_3, left_joint_4, left_joint_5, left_joint_6, left_joint_7],
  position: [2.47, -1.45, -1.62, -2.49, -0.02, 0.60, 0.075]}"

```

双臂位姿目标标准坐标系为固定在躯干第 1 轴中心的 `body_base`；程序使用当前躯干角度转换到 SDK 臂基座后逆解，不依赖设备 TF。`/gento_feedback/left|right/tcp_pose_body_base` 给出统一坐标下的法兰反馈；`/gento_feedback/left|right/tool_tip_pose_body_base` 根据法兰反馈与法兰局部 +Z 偏移持续发布夹具尖端估计位姿，偏移默认 0.20 m，随 `tool_tip_offset_z_m` 一起配置。`/gento_feedback/left|right/tcp_pose_bd_j6` 给出相对当前躯干末端 `BD_J6` 的位姿，仅用于反馈，不作为逆解目标。旧 `left|right/tcp_pose` 仍为各自 SDK 基座坐标。安装变换包含控制器 DH 中 SDK 基座到第 1 轴中心的 158.6 mm 偏移；双臂零位法兰相对 `BD_J6` 的 Y 约为 ±0.8296 m。躯干 `body/tcp_pose` 来自当前六轴反馈角的本地正解，末端为 `BD_J6`，不是外部测量。旧 `/gento_dual_arm/...` 话题已移除。

`BD_J6` 双臂反馈和躯干末端位姿同时通过独立 MQTT 节点发往设备原有配置的 `127.0.0.1:1883`，主题为
`gento/feedback/left/tcp_pose_bd_j6`、`gento/feedback/right/tcp_pose_bd_j6` 和 `gento/feedback/body_pose_bd_j6`。躯干消息的 `frame_id` 为 `body_base`。
启动参数 `start_mqtt_feedback:=false` 可关闭；tianji 的 Mosquitto 默认在
`0.0.0.0:1883` 监听所有 IPv4 接口，本机通过 `127.0.0.1:1883`、
局域网设备通过 `192.168.2.121:1883` 发布与订阅；服务启动无需等待局域网 IP。

### MQTT 视觉目标场景

无论是随 `run_all_first.sh` / `run_all_second.sh` 启动还是单独运行 `scripts/run_scene.sh`，scene 默认均订阅 MQTT `vs/workpiece/6d_pose`；两种入口都使用 `scene.launch.py` 的 `mqtt_topic` 和 `dry_run` 等参数。
消息必须包含 `label`、`position1` 和 `orientation`；自动抓取还需要有效的 `position2`。位置单位为米，姿态为 `xyzw` 单位四元数，坐标系为 `body_base`；`position1` 和 `position2` 是夹具尖端目标，法兰局部 +Z 到尖端默认相距 0.20 m。只处理 `无遮挡正面` 和 `无遮挡背面`；其他标签和 retained 消息被忽略。第一次按 `position1.Y≥0` 选左臂，`Y<0` 选右臂；第二次选臂由第一次抓取情况决定，见 [抓取流程 2.0](../抓取流程2.0.txt)。
scene 到 `position2` 后直接张开已使能的抓取侧夹爪并自动记录工件附着；不需要人工调用附着服务。通过 `/scene/status` 的 JSON `state` 观察总体状态：两次抓取及收尾完成后为 `scrap_success`，第二次Y超范围发no继续等待，保持 `running`；未完成时为 `running`，报错时为 `failed`。成功时用 `completed_grasps=2` 表示两件完成、`completed_grasps=1` 表示第二件跳过；失败时带 `reason`。具体步骤写入 scene 节点日志。手动发送 `/scene/start` 的 `start` 时启用自动循环并 HTTP 请求 S6；到站后自动调用 `grasp`，才同时命令两夹爪到 0 mm，双方到位后双臂到 `pre`、躯干到 `body_photo`；发送 `end` 时依次执行躯干六轴回零、双臂同步到 `home`，最后向两夹爪同时发 0 mm 并等待双方完成。两命令都要求 scene 空闲且没有附着工件。完整消息和状态说明见 [scene 功能包说明](src/scene/README.md)。

躯干位姿通过 `/gento_control/body/target_pose` 发送，`frame_id` 设为 `body_base`。该话题执行末端直线运动；`/gento_control/body/target_pose_ptp` 只求终点逆解后发送关节位置命令，末端路径不保证直线；只预览逆解时使用 `/gento_control/body/preview_pose`，结果发布到 `/gento_control/body/ik_result` 并在 control 日志打印。以当前反馈位姿为起点修改目标，必须重新填写时间戳。逆解约束完整位置与朝向，并在有效关节限位内优先接近当前关节角；J2 额外限制为 [-50°, 80°]。关节角执行仍使用 `/gento_control/body/target_joints`。详见 [躯干话题用法](src/gento_driver/BODY_KINEMATICS.md#ros-话题反馈和控制)。

`target_pose` 现在从当前 `BD_J6` 位姿到目标做位置直线插补和姿态 SLERP，沿同一逆解分支求出关节锚点，再生成 50 Hz 关节样本。下发前逐点检查正解位姿、关节限位、速度和加速度；driver 按时间顺序发送关节目标并监控实际末端到线段的偏差。`target_joints` 仍是单点关节目标，不走此直线规划。轨迹点由控制器跟踪，实机路径误差受 `cartesian_path_tolerance` 监控，不能把模型直线等同于物理上的零误差直线。

躯干位姿逆解的 `body_base` 高度范围默认 **0.55–0.76 m**（包含端点），预览和执行均检查目标以及最终逆解结果；超出范围会拒绝。可在 `src/gento_driver/launch/dual_arm.launch.py` 修改 `body_z_min_m`、`body_z_max_m`，或启动时覆盖：`./scripts/run_real_robot.sh body_z_min_m:=0.55 body_z_max_m:=0.76`。零位正解高度为 0.765 m，因此零位不能作为这两个位姿话题的逆解目标。直线路径允许从当前范围外高度向范围内移动，但不能越过当前高度继续远离范围。关节角执行话题不经过此位姿逆解限制。

## 躯干控制命令

以下命令在运行主机的 `ros2_ws` 目录执行。先在终端一启动驱动、反馈和控制节点：

```bash
./scripts/run_real_robot.sh  # 代码更新后需重新编译时加 --build
```

在终端二加载环境，先读取当前躯干末端位姿和六轴关节角：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 topic echo --once /gento_feedback/body/tcp_pose
ros2 topic echo --once /gento_feedback/body/joint_states
```

**按末端位姿执行运动**：将下面 `X/Y/Z` 替换为目标位置（m），`QX/QY/QZ/QW` 替换为目标单位四元数。以刚读取的当前位姿为基础修改；若保持朝向，直接沿用当前反馈的四元数。下面的命令会让躯干运动。

```bash
ros2 topic pub --once /gento_control/body/target_pose geometry_msgs/msg/PoseStamped \
"{header: {stamp: now, frame_id: body_base},
  pose: {
    position: {x: X, y: Y, z: Z},
    orientation: {x: QX, y: QY, z: QZ, w: QW}
  }}"
```

只想预览逆解时，把上述命令的话题改为 `/gento_control/body/preview_pose`。在另一终端读取预览结果：

```bash
ros2 topic echo --once /gento_control/body/ik_result
```

结果 JSON 中 `joints_deg` 是六轴角度（度），`joints_rad` 是弧度，`reference_joints_deg` 是求解时的当前反馈角。结果话题保留最近一条消息，读取时应核对 `target_stamp` 是否与本次目标一致。手动发送 `target_joints` 时使用 `joints_rad`，先自行核对零位、限位和实机姿态。`preview_pose` 不会调用执行 Action。

参考系 `body_base` 固定在第 1 轴中心，轴方向与配置中的 AGV 平行；末端是第 6 关节坐标系 `BD_J6`，不包含其后的 391.5 mm 安装偏移。目标和反馈均表示 `T_B_BD_J6`；当前配置全零位的位置为 `[0, 0, 765]` mm（ROS 消息为 `[0, 0, 0.765]` m）。消息是绝对目标位姿，不是位移增量。该话题同时约束位置和朝向，不自动做 TF 转换。

旧 `BD_FL` 目标不能直接复用，需按 `T_B_J6 = T_B_FL @ inverse(T_J6_FL)` 转换。当前安装变换等价于沿旧末端自身 Z 方向减去 391.5 mm（ROS 为 0.3915 m），朝向不变；不能一律从 `body_base` 的 Z 坐标相减。

**按六轴关节角控制**：将 `J1` 至 `J6` 替换为目标绝对角度，单位 **rad**，不能直接填写度数。

```bash
ros2 topic pub --once /gento_control/body/target_joints sensor_msgs/msg/JointState \
"{header: {stamp: now},
  name: [body_joint_1, body_joint_2, body_joint_3, body_joint_4, body_joint_5, body_joint_6],
  position: [J1, J2, J3, J4, J5, J6]}"
```

预览求解及执行均受有效关节限位约束。第 2 轴额外限制为 ±50°，即约 ±0.872665 rad。目标不排队；在另一终端观察状态，预览等待 `previewed`，执行等待 `completed` 后再发送下一条新目标：

```bash
ros2 topic echo /gento_control/status
```

需要软件停止时执行以下命令；这会停止双臂与躯干并锁定故障，恢复步骤见下一节：

```bash
ros2 topic pub --once /gento_driver/stop std_msgs/msg/Empty '{}'
```

## 停止与清错

```bash
# 唯一软件停止话题
ros2 topic pub --once /gento_driver/stop std_msgs/msg/Empty '{}'

# 排除故障原因后恢复；等待 ready，再发送新目标
ros2 topic pub --once /gento_control/reset_error std_msgs/msg/Empty '{}'
```

停止会锁定故障，不续跑旧轨迹，control 同时取消规划。全局恢复会清错、确认 POSITION 并更换会话。`/gento_control/{left,right,body}/reset_error` 只处理对应对象，恢复整体运动仍使用全局恢复命令。正常退出用 Ctrl+C，节点会处理停止、模式退出和 SDK 断开。

## 夹爪控制命令

远端夹爪话题驱动与其他 ROS 包统一安装在 `install`。每个终端先加载环境：

```bash
cd /home/nvidia/wxy/tianjizhineng/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
```

**单夹爪启动**（在终端一执行）：

```bash
ros2 launch gripper gripper.launch.py side:=left
# 或只启动右夹爪：ros2 launch gripper gripper.launch.py side:=right
```

单夹爪 launch 默认使用 `/dev/gripper_rs485`、未确认零位和 `0.002 m/s`（2 mm/s）速度。可在启动时覆盖单项参数，例如左夹爪使用其他串口：

```bash
ros2 launch gripper gripper.launch.py side:=left namespace:=left_gripper \
  port:=/dev/ttyUSB4 speed_mps:=0.005
```

单夹爪 launch 默认 `use_existing_zero=false`，不会自动使能或运动。驱动器断电后先通过话题发送 ZERO；只有确认驱动器一直通电、零位有效时才添加 `use_existing_zero:=true`。`speed_mps` 启动参数决定所有 MOVE 的速度。

在其他已加载环境的终端分别查看状态和应答：

```bash
ros2 topic echo /gripper/state
ros2 topic echo /gripper/ack
```

**控制指令**：逐条发送并检查 ACK 和状态，不要整段连续执行。移动前应满足 `valid=true`、`error_code=0`、`homed=true`，并先成功使能。

```bash
# 1. 断电后先空载标零；ZERO 会主动张开，确认运动路径畅通
ros2 topic pub --once /gripper/command gripper/msg/GripperCommand \
  '{action: 1}'

# 2. 使能
ros2 topic pub --once /gripper/command gripper/msg/GripperCommand \
  '{action: 2}'

# 3. 移动到 60 mm 开度，使用 launch 中配置的速度
ros2 topic pub --once /gripper/command gripper/msg/GripperCommand \
  '{action: 0, position_m: 0.060}'

# 4. 改为 30 mm 开度
ros2 topic pub --once /gripper/command gripper/msg/GripperCommand \
  '{action: 0, position_m: 0.030}'

# 5. 失能
ros2 topic pub --once /gripper/command gripper/msg/GripperCommand \
  '{action: 3}'

# 清错：不自动使能，也不自动恢复旧目标
ros2 topic pub --once /gripper/command gripper/msg/GripperCommand \
  '{action: 4}'
```

开度 `position_m` 单位 **m**，当前左右均为 `0～0.098`；数值越大越张开。MOVE 使用 launch 中配置的 `speed_mps`，消息中不包含速度字段。ACK 中的 `command_id` 由节点按每侧收到命令的顺序自动生成，state 中为最后成功接受的编号。MOVE 的 ACK 只代表指令已接受，完成需查看 `at_target`；触发电流保持时查看 `current_limit_reached`、`holding_position`。

| action | 动作 |
| --- | --- |
| `0` | MOVE，移动到指定开度 |
| `1` | ZERO，按已有标定流程标零，会主动张开，完成后失能 |
| `2` | ENABLE，使能 |
| `3` | DISABLE，失能 |
| `4` | CLEAR，清错 |
| `5` | SET_CURRENT_THRESHOLD，更新该侧软件电流触发阈值 |

ZERO 可以从旧角度超出标定行程的状态尝试寻找机械张开端；执行前必须确保夹爪空载、张开路径畅通。找零失败时不会确认零位，禁止继续 MOVE：

```bash
ros2 topic pub --once /gripper/command gripper/msg/GripperCommand \
  '{action: 1}'
```

`/gento_driver/stop` 和 `/gento_control/reset_error` 只处理机器人双臂、躯干，不控制这个独立夹爪节点。夹爪使用自己的 DISABLE / CLEAR 指令。

**双夹爪共用一路串口**：不要同时运行单夹爪节点。设备地址须已设置为左 1、右 2；两侧共用 `config/calibration.csv`：

```bash
ros2 launch gripper dual_gripper.launch.py
```

双夹爪节点默认使用 `/dev/gripper_rs485`、左 ID 1、右 ID 2、左右电流阈值 0.8 A；两侧默认不自动标零，也不沿用旧零点。已在当前上电周期正确标零并确认实际全开约 98 mm 后，可用 `left_use_existing_zero:=true`、`right_use_existing_zero:=true` 按侧沿用零点。左侧 SDK 曾在约 72 mm 时误报成功，确认真实全开前不要使能左侧。控制消息格式与单夹爪相同，仅替换话题：

双夹爪速度分别由 `dual_gripper.launch.py` 的 `left_speed_mps`、`right_speed_mps` 配置，均默认 `0.003 m/s`。例如启动时覆盖：`left_speed_mps:=0.005 right_speed_mps:=0.010`。

左右共用 `config/calibration.csv`，0 mm 端点按本次实测左 63.363472 rad、右 63.657230 rad 的平均值设为 63.510351 rad；5 mm 以上保留原始映射。两侧实测端点相差约 0.294 rad，空载闭合时须关注左侧接触电流及右侧余隙。ROS state 中的开度由 CSV 换算，并非开度传感器读数。

| 夹爪 | 命令话题 | 状态 / ACK |
| --- | --- | --- |
| 左 | `/left_gripper/command` | `/left_gripper/state`、`/left_gripper/ack` |
| 右 | `/right_gripper/command` | `/right_gripper/state`、`/right_gripper/ack` |

```bash
# 当前仅右侧完成机械全开确认；使能前检查右侧实际开度
ros2 topic pub --once /right_gripper/command gripper/msg/GripperCommand '{action: 2}'

# 右侧设置 60 mm 开度，速度使用 launch 配置
ros2 topic pub --once /right_gripper/command gripper/msg/GripperCommand '{action: 0, position_m: 0.060}'
```

标定、电流保持和双夹爪总线细节见 [gripper 功能包说明](src/gripper/README.md)。

## 参数与运动行为

默认值和详细注释见 [dual_arm.launch.py](src/gento_driver/launch/dual_arm.launch.py)。启动时用 `参数名:=值` 覆盖；运行中参数只读，修改后需重启。

| 参数 | 含义 |
| --- | --- |
| `ip` | 机器人控制器地址，与部署用 SSH 地址不同 |
| `speed` | 手臂/头部 POSITION 速度比例及手臂规划速度百分比，范围 `(0,100]`，默认 12% |
| `acc` | 手臂/头部 POSITION 加速度比例及手臂规划加速度百分比，范围 `(0,10]` |
| `cartesian_speed`、`cartesian_angular_speed` | 手臂末端线速度 m/s、姿态角速度 rad/s 上限 |
| `cartesian_joint_speed`、`cartesian_joint_acc` | 手臂关节速度 °/s、加速度 °/s² 上限 |
| `body_speed`、`body_acc` | 躯干 POSITION 比例及规划速度、加速度百分比，范围 `(0,10]` |
| `body_cartesian_speed`、`body_cartesian_angular_speed` | 躯干 `BD_J6` 末端线速度 m/s、姿态角速度 rad/s 上限 |
| `body_cartesian_joint_speed`、`body_cartesian_joint_acc` | 躯干关节速度 °/s、加速度 °/s² 上限 |
| `body_z_min_m`、`body_z_max_m` | 躯干 `BD_J6` 位姿逆解目标与结果的高度范围，`body_base` 中，默认 0.55–0.76 m |
| `tolerance`、`timeout` | 最终关节到位容差 °、执行超时 s |
| `body_position_tolerance_mm`、`body_orientation_tolerance_deg` | 躯干末端到位容差，默认 1 mm / 0.2°；与关节容差同时满足并持续 0.5 秒才完成 |
| `cartesian_path_tolerance` | 实际 TCP 到起终点线段的最大距离，默认 0.005 m |
| `publish_rate` | 反馈发布频率 Hz，不改变轨迹的 50 Hz 采样周期 |
| `sdk_length_to_m` | SDK 长度换算为米，默认 0.001（mm → m），不能用于调速 |
| `trajectory_log_dir` | 轨迹记录目录，默认 `~/.ros/gento_trajectories`，空字符串关闭记录 |
| `start_scene` | 随真机包含 `scene.launch.py`（默认关闭）；MQTT 主题等场景参数见该 launch 文件 |

双臂位姿任务先做位置直线插值和姿态 SLERP，再以上一点关节解为参考逐点求 IK。完整路径通过限位、连续性、速度和加速度检查后，才上传关节轨迹执行，必要时自动延长时间。终点可达不代表保持指定姿态的整条直线路径可达。

轨迹播放期间，移动臂的 SDK 全局比例临时设为 100%，避免控制器重复限速扭曲轨迹；规划和驱动校验仍使用原低速约束，完成或停止后恢复比例。反馈中看到 100% 不等于以额定速度运动。

## 功能包与通信

| 包 | 职责 |
| --- | --- |
| `gento_driver` | 唯一 `robot.link(ip)`；SDK 读写、点级 FK/IK、独立轨迹校验与执行保护 |
| `gento_control` | 接收目标、路径和时间规划、Action 执行管理与心跳 |
| `gento_feedback` | 汇总关节/TCP/错误反馈，诊断并记录轨迹 JSON |
| `gento_interfaces` | 查询服务和轨迹 Action 定义，不运行节点 |
| `scene` | MQTT `body_base` 工件位姿解析、夹具尖端到法兰换算及双臂目标顺序发布 |
| `gripper` | RS485 左右夹爪状态与控制 |

control 通过 `/gento_driver/query` 查询、计算 IK/FK 和恢复，通过 `/gento_driver/execute` 提交轨迹，通过 `/gento_driver/heartbeat` 维持心跳。driver 发布 `/gento_driver/raw_state` 和 `/gento_driver/status`；feedback 整理为 `/gento_feedback/...`，结合 `/gento_control/plan` 和 `/gento_control/status` 保存记录。control、feedback 不直接连接 SDK。

driver 独立检查起点、限位、速度、模式、断链、超时、心跳和 TCP 直线偏差，异常会停止并锁定故障。诊断 JSON 包含规划、实际反馈和结束原因，可用于排查问题。软件保护依赖 ROS、SDK 和通信，不能替代实体急停；SDK 阻塞会延迟停止处理，当前没有碰撞检测，跨机器运行需同步时钟。

修改代码后可运行回归测试（先构建并加载环境）：

```bash
python3 -m pytest src/gento_driver/test src/gento_control/test src/gento_feedback/test src/scene/test -q
```

### 普通 A2 当前八目标路径

普通A2：范围内高侧向低侧往返拨动
适用范围内无遮挡正面/背面且α≥grasp_tilt_threshold_deg；当前launch默认25°。
position2为直径162mm工件圆心。原始局部Z翻转为朝上法线n后，令h=sqrt(nx²+ny²)、高侧水平单位方向d=−(nx,ny)/h。
起点S.XY=position2.XY+d×(0.081×nz+0.020)m，S.Z=position2.Z+0.020m；高到低方向u=−d。水平或竖直等无法确定高侧的退化姿态拒绝。
夹爪先闭合到0mm并等到位。按下列八目标执行，位移均在body_base下，相对前一目标：
1. PTP到S上方100mm悬停。
2. 直线下降100mm到S。
3. 沿u前拨80mm，PTP；由a2_push_distance_m配置，当前0.080m。
4. Z上升50mm，PTP。
5. 沿u前移40mm，PTP。
6. Z下降80mm，PTP。
7. 沿−u回拨60mm，PTP。
8. 保持XY，Z上升100mm，PTP。
最后目标相对S：沿u净前移60mm、Z净上升90mm。悬停Z=圆心Z+120mm；末点Z=圆心Z+110mm。
初始工具姿态保留MQTT局部X的水平投影朝向，工具+Z朝body_base−Z；局部X投影退化时使用局部Y。首段可按allow_tool_z_rotation搜索，后续锁定选定目标姿态。
PTP仅约束目标，不保证中间路径直线、同高或姿态恒定；所有工件尖端目标均保留工具到法兰补偿。
八目标完成后：操作臂pre→夹爪0mm到位→躯干直线body_photo→waitingforphoto发送grasp复拍。
不附着、不计数，不增加J4，保留另一臂工件和首/第二件等待阶段。
准备：仅当position2.Y在body_j6_y_min/max范围内（默认±0.10m，含边界），J6左−0.5/右+0.5rad；其他五轴保持反馈。
躯干X按原始position2.X，复用body_x_*：X≤0.53m后移0.20m，0.70≤X<0.82m前移0.10m，X≥0.82m前移0.25m，其余不平移。

逆解拒绝与异常
A1和普通A2在尚未运动的规划拒绝、可用旋转候选耗尽后，操作臂pre→躯干直线body_photo；不增加J4、不自动复拍，保留持件和计数。
仅Y越界A1的候选仍受肘部约束，不会改用普通话题绕过限制。规划拒绝后的pre/body_photo恢复属于原有恢复流程，不附加肘部约束。
运行故障、停止或反馈无效不触发上述规划恢复；任一恢复步骤失败即停止。

详细分类见 [工件流程分类](../工件流程分类.txt)。

2026-12-09本次部署核对：工具尖端2cm约束、A1接近轨迹候选评分和完整工件相对变换均已同步到tianji，远端6包构建成功，安装模块只读验证通过。该次部署采用完整XYZ；后续高度回归修正恢复交接局部Z标定，修正尚未部署；未启动机器人、未发送运动命令、未做实机验证。

2026-12-09范围分流部署核对：原始MQTT position2.x/y范围判断及x_max=0.94已部署tianji，远端6包构建成功，13项关键文件/安装模块核对通过。未启动机器人、未发送运动命令、未实机验证。


普通A2首段选优：a2_rank_candidates默认true且allow_tool_z_rotation=true时，仅在第1段“到起点上方10cm悬停点”下发前，比较最多24个工具局部Z朝向对应的完整PTP接近轨迹。保留原逆解、关节限位及速度/加速度检查，按该段累计归一化关节变化量最小者优先，并列优先绝对绕Z角更小者；候选间搜索预算45秒。第2～8段不预规划参与评分，保持首段选定朝向，从实际反馈逐段求解，通过原安全检查即可执行。
无可行首段时按原规则回pre/body_photo，不自动复拍；首段成功不保证后七段均可解。控制接口复用target_pose_a1_ranked及a1_choice，rank_flow=A2区分普通A2，a2_rank_scope=approach_only；日志a2_candidate_selected记录选择。未新增肘部/尖端Y限制或护栏碰撞模型，越界高倾角分支不变；禁用a2_rank_candidates或allow_tool_z_rotation后沿用原流程。

自动循环：发送一次 `/scene/start` 的 `start` 后，S6 的匹配 arrived 自动调用原有 grasp 入口（保留 grasp_require_s6_ready 配置及 /ready 检查）；抓取收尾后到放置站自动调用 place，全部工件放置并完成躯干/双臂回位后自动再次 start 返回 S6。无需重复手动 grasp/place/start，也不通过 shell 再发布命令。完整抓取消息 {label: no, position1: no, position2: no, orientation: no} 在有效拍照等待时：仍持件则保留/启用循环，放完剩余工件并回位后返回S6重新grasp拍照确认，合法目标继续原抓取流程；空手收到全no才关闭循环并执行end。普通越界/方位过滤发送的 no 不结束循环。坑位继续累计，沿用8坑容量限制，满位停止并记录auto_cycle_capacity_reached；错误/导航失败沿用停止或人工重试，不自动重试运动。单独手动grasp/place通常不启用循环；持件收到全no时会启用放完返回S6确认流程。空闲时接受end关闭循环。

第二件Y超限（右臂Y≥0.05m、左臂Y<−0.05m；A1用position1.Y，A2/A3用position2.Y）向waitingforphoto发非retained纯文本no，保留持件计数与收件门控并继续等待；背面首件先过滤，合法目标才交接。
