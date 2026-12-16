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

# scene: MQTT 视觉目标到双臂位姿命令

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
缺少新鲜位姿/关节反馈、缺预设/订阅者时拒绝继续；固定姿态首段或下降段在尚未执行时因无合法逆解（含关节限位）被rejected，操作臂先回pre，完成后躯干直线回body_photo，恢复原首/第二件等待阶段；不继续下降/J7；恢复完成向waitingforphoto发送非retained纯文本no并开放MQTT收件门控，继续等待合法目标，持件及计数保留。预备位/J7拒绝、其他拒绝、fault/stopped或已开始运动后失败仍停止；恢复步骤失败不继续，不更换姿态重试。dry_run仅展示尖端目标、预设和反馈姿态依赖，不伪造预备位到位后的法兰姿态。两项Y限制不是全臂/护栏碰撞模型，仍可能拒绝或发生其他部位碰撞，未实机验证。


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


日常使用工作区根目录的 `run_all_first.sh` 或 `run_all_second.sh`，它们已包含场景节点，无需重复运行本脚本。仅单独调试场景时，先启动真机驱动、控制、反馈和夹爪，再在另一个终端运行：

```bash
cd ~/wxy/tianjizhineng/ros2_ws
./scripts/run_scene.sh
```

首次构建或源码更新后使用 `./scripts/run_scene.sh --build`。脚本自动加载 ROS 和工作区环境。

默认 `dry_run:=false`，收到有效目标后会执行运动。预览时使用 `./scripts/run_scene.sh dry_run:=true`；预览的法兰位置和姿态写入 scene 节点日志，不发送运动命令。

MQTT 视觉目标是 `body_base` 下的工件位姿；工件原点作为夹具尖端目标，工件局部 Z 轴作为夹具局部 Z 轴方向，绕该轴的角度允许调整。控制器逆解目标表示第 7 轴法兰。默认夹具尖端相对法兰沿法兰局部 +Z 方向偏移 0.20 m，坐标轴平行。scene 直接按目标姿态减去这段偏移，得到发给手臂的法兰目标。请先在 `dry_run:=true` 核对法兰目标方向；若实际沿局部 -Z，使用 `tool_tip_offset_z_m:=-0.20`。随真机启动时同样使用 `tool_tip_offset_z_m`。

持续查看左右夹具尖端估计位姿可订阅 `/gento_feedback/left/tool_tip_pose_body_base` 与 `/gento_feedback/right/tool_tip_pose_body_base`；反馈节点使用同一个 `tool_tip_offset_z_m` 启动参数计算，`header.frame_id=body_base`。这两个话题不依赖工件附着状态；`/scene/workpiece_pose` 仍仅表示附着工件的估计位姿。

也可以在真机启动命令中传入 `start_scene:=true` 一起启动。此选项默认关闭；
收到新 MQTT 目标后才会向双臂控制话题发布命令。

`grasp` 不要求本轮发送过 `start`：每次命令都异步 GET 小车 `/ready`，仅当 `ready=true` 且 `currentStation` 为 `S6`（大小写兼容）时开始抓取准备。检查不调用 `/goto`；小车已在 S6 时可直接发送 `grasp`。不在 S6、未就绪、字段无效或 HTTP 查询失败时拒绝本次命令，无夹爪/机械臂动作；纠正后重新发送。检查期间拒绝重复命令，查询完成后重新检查 scene 空闲及无工件等原入口条件。

默认订阅本机 Broker 的 MQTT 主题 **`vs/workpiece/6d_pose`**。发送 `/scene/start` 的 `start` 后，启用自动循环并 HTTP 请求 S6 等待到站；到站后自动调用 `grasp`，scene 才等双夹爪、双臂 `pre` 和躯干 `body_photo` 均完成，再向 MQTT `waitingforphoto` 发布非 retained 文本 `grasp`，此后才接收第一条抓取目标。第一次抓取回到 `body_photo` 后再发布一次 `grasp`，随后才接收第二条目标。与放置共用的请求主题可用 `place_photo_request_topic` 启动参数覆盖；发布失败会报告 `failed`。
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

当前接收 `无遮挡正面`、`无遮挡背面`，以及范围内或满足仅Y越界A1例外的 `有遮挡正面`、`有遮挡背面`。A1/A2 判定与复拍（2026-12-05）：先检查 position2.X/Y 是否在 workpieceRange.yaml 范围内，再将 MQTT 的 xyzw 四元数作用于工件局部 Z 轴，在 body_base 中计算它与世界 Z 轴的较小夹角 α（0°～90°，朝上和朝下均视为平放）。计算式为 α=atan2(sqrt(zx²+zy²), abs(zz))，不对世界 Z 轴作 XOY 投影。scene.launch.py 参数 grasp_tilt_threshold_deg 默认 25.0°：正常标签且 position2.X/Y 在范围内、α<阈值才走 A1；范围内 α≥阈值走普通 A2，越界先判断仅Y越界A1及新增A2例外，其余忽略并发送no；范围内有遮挡正面/背面走下述A1释放复拍分支；“竖直”和其他标签忽略。越界分流记录 outside_range_routed，不满足X范围内/Y越界例外的高倾角背面忽略记录 outside_high_back_ignored；字段无效或 A2 缺少有效 position2 仍拒绝，第二件可操作臂及跳过规则仍适用。节点日志的 grasp_started / previewed 记录 flow=A1/A2 和 tilt_deg。

范围内有遮挡目标（2026-12-07）：接收“有遮挡正面”和“有遮挡背面”，以 position2.X/Y 检查 workpieceRange.yaml，含边界；范围外且不满足仅Y越界A1例外时，这两个标签忽略并向waitingforphoto发送no，不请求新照片，保持等待。范围内无论倾斜角 α，均使用 A1 的 position1→position2 路径及 MQTT 姿态（保留工具补偿及 A1 调姿重试），必须有有效、非全零 position2。到 position2 后夹爪张开到27 mm，实际到位或满足电流保持条件后，保持成功姿态直线退回 position1 的 X/Y、Z=position1.Z+0.06 m；随后夹爪闭合到0 mm并等实际到位，让工件落下，操作臂回pre，再直线恢复body_photo并请求grasp复拍。不创建附着、不增加抓取计数、不执行抓取后的J4增量；保留另一臂工件及当前第一/第二件等待阶段。第二件仍按既有可操作臂、Y跳过及首件背面先交接规则处理；运动拒绝、夹爪故障/超时或拍照发布失败则停止。


其余越界规则（不满足仅Y越界A1例外；以 position2.X/Y 对照 workpieceRange.yaml，边界仍算范围内）：
- α>75°且标签为“无遮挡背面”：仅Y越界且X范围内时走80mm小圆筒高侧分支；不满足该例外则忽略并发送no，保持等待及持件计数。
- α>75°且为“无遮挡正面/背面”：仅Y越界、X范围内时进入受限A2，否则发送no并保持等待及持件/计数。
- α≤75°：忽略本条，保持第一/第二件等待阶段和已有持件记录，向waitingforphoto发送非retained纯文本no，不请求新照片，不选臂、不转腰、不抓取、不收尾。
范围内继续按 grasp_tilt_threshold_deg（默认25°）分流：α<阈值 A1，α≥阈值普通 A2；普通A2改为0 mm闭合高侧向低侧水平拨动，结束退出并复拍。“竖直”和其他非正常标签仍忽略。所有分支保留拍照门控、有效位姿校验、工具偏移补偿及控制完成等待。

以下为 A1 正常抓取规则。第一次按 `position1.Y≥0` 选左臂，否则选右臂；`position2` 沿用同一手臂。第一次抓取前在 -0.10 m≤Y≤0.10 m 时，直接读取最新躯干关节反馈，仅改 J6 的绝对目标：左臂 -0.5 rad、右臂 +0.5 rad；其余五轴保持反馈角。小角度幅值由 `body_j6_small_turn_rad` 配置（默认 0.5 rad），第二次若需大角度转 J6，则跳过第二件抓取并进入收尾。每次抓取按 position1.X 判断躯干 X 前移 0.25 m／后移 0.20 m；有效 position2.z≤0.50 m 且 Z 下降参数大于 0 时，在转腰和 X 平移后，沿 body_base Z 下降配置距离，等待完成才送手臂到 position1；默认不下降。第二次右臂抓取且 Y≥0.05 m，或左臂抓取且 Y<-0.05 m 时，发布 `second_target_skipped`，跳过第二件抓取并直接进入收尾；背面首件先交接；超范围时接收臂退回后双臂同步回 pre，跳过躯干 body_photo，再进入收尾。其余小角度分支直接转腰。第二次选臂由第一次抓取臂决定：正面第一次抓取后换另一臂，背面第一次抓取后先把第一件交给另一臂，第二次仍由原抓取臂抓。第二条标签正面或背面均按相同 Y 范围判断，范围内抓取，不再按标签重复交接；其他标签在入队前忽略。每次抓取退回 position1 后，按最新躯干反馈将 J4 增加 0.25 rad，随后回 pre。第一次必须恢复 body_photo，第二次仅在本次转过 J6 或移动过躯干 X/Z 时恢复。自动抓取结束后躯干六轴回零、双臂同步到 home、夹爪保持当前开度。超范围跳过第二件时，收尾完成发布 `post_grasp_skipped_completed`、`completed_grasps=1`；两件均抓取后发布 `post_grasp_completed`。完整分支见 [抓取流程 2.0](../../../抓取流程2.0.txt)。自动抓取的 body_photo 恢复与手动 `/scene/arm_position data:2` 均把配置的 `body_photo` 位姿发到 `/gento_control/body/target_pose`，执行直线轨迹。

上述三个躯干平移距离可分别通过 `body_x_forward_m`、`body_x_backward_m`、`body_z_lower_m` 配置，默认值为 0.25、0.20、0.00 m；Z 下降默认关闭。距离参数为非负数，设置为 0 可关闭对应平移。通过整机 `dual_arm.launch.py` 启动时也使用这三个同名参数，其默认值来自 `scene.launch.py`。 X 分界由 `body_x_backward_threshold_m=0.53` 和 `body_x_forward_threshold_m=0.84` 配置；首次抓取的 J6 Y 区间由 `body_j6_y_min_m=-0.10`、`body_j6_y_max_m=0.10` 配置，端点均包含。中间区间 `body_x_mid_forward_threshold_m=0.70`≤X<前移分界时（任意 Y），躯干 X 前移 `body_x_mid_forward_m=0.10`；两个中间区间参数均在 scene launch 中可配置。第二次小角度转腰沿用这组 Y 外边界，内部 ±0.05 m 分界保持不变。
抓取前还按 `position1` 的 X 值调整腰部末端：X ≤ 0.53 m 时沿 `body_base` 的 X 轴移动 -0.20 m，X ≥ 0.75 m 时移动 +0.25 m，其余不移动。平移以新鲜的 `/gento_feedback/body/tcp_pose` 位姿为起点，保持 Y、Z 和姿态不变；如果 Y 也触发上述 J6 预备动作，则先完成 J6，再读取腰部末端位姿并平移，完成后才发送手臂目标。缺少新鲜反馈或平移被控制器拒绝时停止抓取。

位置单位为米，姿态为 `body_base` 下的 `xyzw` 单位四元数，两个目标共用姿态。
按 `position1`、`position2` 顺序执行。
两点分别表示同一只手臂的预抓取位置和工件实际位置；A1首次按 `position1.Y` 选臂，A2首次按 `position2.Y`；第二件沿用既有可操作臂规则。
`position2` 可以省略；恰好为 `(0,0,0)` 时视为占位并跳过。
两种模式下，`position1` 的 Y = 0 由左臂抓取；`position2` 的 Y 值不参与选臂。MQTT retained 消息被忽略。`position1` 的 X/Y 必须位于 `config/workpieceRange.yaml` 配置范围内（含边界；当前 X 为 0.46～0.94 m、Y 为 -0.25～0.25 m）；越界的第一条或第二条 MQTT 均不入队，继续等待下一条合法消息。可通过 `workpiece_range_file` launch 参数指定其他范围文件；启动时校验配置。

节点直接使用 MQTT 给出的 `body_base` 工件位姿，换算为法兰位姿后依次发布：
`position1` 使用 `/gento_control/{left,right}/target_pose_ptp`，按关节空间轨迹到目标；
`position2` 使用 `/gento_control/{left,right}/target_pose`，按法兰直线轨迹到目标。
若 `position1` 通过绕工具局部 Z 轴旋转才到达，`position2` 直接继承该次选定的法兰目标姿态和旋转角；
第二步保持已选姿态直线到position2；若尚未运动且规划拒绝，沿用既有回position1更换局部Z角并重新接近的重试规则，最多4次，不在下降目标处直接换角度。
第一步收到控制节点的 `completed` 后等待 `interval` 秒再发送第二步（默认 1.0 秒，另有最多约 50 ms 的定时器调度间隔）。
两种启动方式都可用 `interval:=秒数` 覆盖。
执行期间收到的新 MQTT 消息会被忽略。`position2` 为全零占位或省略时不会发送第二步。
需要控制节点；开启a1_rank_candidates时比较接近轨迹评分后选姿态，关闭时按既有绕Z顺序尝试。
可在 `/scene/status` 查看总体 `state` 和工件状态 `workpieces`；失败时带 `reason`，具体步骤写入 scene 节点日志。状态消息默认以 2 Hz（`status_publish_rate_hz:=2.0`）持续发布，且在可见数据变化时立即发布。
每条状态 JSON 的 `workpieces` 记录左右臂工件面向：`front` 为正面、`back` 为反面、`null` 为无工件。抓取夹爪确认后记录；背面件交接的原夹爪确认释放后，接收臂记为正面，原臂清空；人工 detach 后清空；自动收尾时保留。它只表示程序流程状态。

A1 到达 `position2` 后，scene 直接向所选手臂夹爪发送 27 mm 命令（夹爪需已由启动脚本使能），等待夹爪到位或触发电流阈值并保持当前位置。电流保持可能发生在 27 mm 之前；这两种完成反馈都会自动记录工件附着并启动回退，无需手动调用附着服务。背面第一次抓取会回退到 `position1`、抓取臂 `pre`，再等待第二条 MQTT 目标。收到第二条目标后先让躯干回零并完成首件双臂交接。交接臂退回后，若第二件在原抓取臂允许的 Y 范围内，双臂回 `pre`、躯干回 `body_photo`，再执行暂存目标；若超范围，双臂同步回 `pre`，跳过 `body_photo`，再执行最终回零、双臂 `home` ，夹爪保持当前开度。第二件即使是背面也不再交接。第二条若选中另一臂，则跳过第二次抓取并收尾。左抓取交接使用 `left_post_grasp_joints` 和 `right_handover_joints`，右接收臂沿 +Y 靠近 6.5 cm；右抓取交接使用 `right_post_grasp_joints` 和 `left_handover_joints`，左接收臂沿 -Y 靠近 6.3 cm。正面模式第一次抓取后等待第二条 MQTT 目标；同侧目标跳过第二次抓取并进入收尾，另一侧的无遮挡正面或无遮挡背面目标完成第二次抓取后进入收尾，不进行交接。收尾依次让躯干回零、双臂同步回 `home`、夹爪保持当前开度。每段运动均等待完成反馈才继续。

scene 将所选绕轴角和法兰到夹具尖端的偏移作为固定变换，
每次收到该手臂的新鲜法兰位姿，就在 `/scene/workpiece_pose` 发布工件在 `body_base` 下的估计位姿。
持件运动期间持续更新，工件完整位姿由当前法兰反馈乘以夹取/交接时保存的完整相对变换求得。`header.stamp` 沿用法兰位姿的时间戳。服务成功只表示退回命令已发送；详细交接步骤查看 scene 节点日志。两次抓取且双臂回 home 后 `/scene/status` 为 `state=scrap_success`、`completed_grasps=2`；第二件跳过且收尾完成时为 `completed_grasps=1`。失败时为 `state=failed` 并带 `reason`，其余流程为 `state=running`。释放工件时调用分离服务，停止发布。夹爪达到目标或触发电流保持时自动附着；电流保持不保证实物已夹牢。scene 重启后需重新建立附着状态。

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

左臂到达交接点后，右臂自动先到 `right_handover_joints`；控制节点确认到位后等待 `interval`（默认 1.0 秒），再保持姿态沿 `body_base` 的 +Y 直线运动 6.5 cm。随后右夹爪到 27 mm 或触发电流保持，切换工件附着到右臂，左夹爪到 0 mm，右臂先退回预备交接关节位，再到 `right_arm_joint_pre` 准备姿态。接收夹爪到位时根据双臂新鲜法兰反馈和原持有臂附着记录计算接收臂完整相对变换，保留计算出的局部XY及相对姿态，局部Z采用tool_tip_offset_z_m标定深度，原始计算值另存日志；后续按此完整变换持续发布工件位姿并反算放置目标。`right_handover_joints`、`handover_y_offset_m`（右接收臂）和 `left_handover_y_offset_m`（左接收臂）在两种启动方式下均可用同名参数覆盖。夹爪反馈错误或 15 秒未到位时流程停止，需检查现场并重启 scene。

该位姿由当前法兰位姿和夹取/交接时记录的完整相对变换推算，不是工件的独立视觉测量；前提是工件夹取后相对夹具不滑动。分别订阅 `/scene/workpiece_pose/left` 与 `/scene/workpiece_pose/right` 可区分两侧工件；原 `/scene/workpiece_pose` 保留最近一次抓取或交接所跟踪的工件位姿。
附着期间只在第一次抓取完成并进入 `awaiting_second_target` 状态时接收第二条无遮挡正面、无遮挡背面或竖直 MQTT 目标（按 A1/A2 分流）；其他阶段不接收新目标。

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

`/scene/start` 的 `start` 启用自动循环并请求小车到 S6；到站后自动调用 `grasp`，才同时向左、右夹爪发送闭合到 0 mm 的命令，确认双方都到位后执行 `pre`（原 `data:1`）
和 `body_photo`（原 `data:2`）。每一步完成后才发下一步；中途被拒绝则停止。
`/scene/start` 发送 `end` 时，先执行 `body_home`（`data:3`，躯干六轴绝对目标全 0），再同步执行双臂 `home`（`data:11`）；完成后在同一阶段向左、右夹爪分别发出 0 mm 命令，不等待一侧到位才发另一侧。两侧均确认到位才在节点日志记录 `end_completed`；故障或 15 秒超时使 `/scene/status` 变为 `failed` 并带 `reason`。两个命令经同一 RS485 总线处理，物理起动无法保证严格同一时刻。`end` 要求 scene 空闲、`dry_run=false`、没有附着工件。
原来的两个单独命令继续可用。
在执行 `ros2 topic pub --once /scene/start ...` 的终端按 Ctrl+C，只会退出这个一次性发布进程；如果 scene 已接收消息，动作会继续。若在运行 `run_all_first.sh` / `run_all_second.sh` 的终端按 Ctrl+C，脚本向两个 launch 发 SIGINT，driver 关闭时会尝试停止正在进行的运动，夹爪节点关闭时会尝试禁用电机；必须查看设备反馈确认停止，不能把 Ctrl+C 当作实体急停。需要立即中断运动时，使用实体急停或向 `/gento_driver/stop` 发布 `std_msgs/msg/Empty`。

随 `scripts/run_real_robot.sh` 启动时，使用 `arm_positions_file:=/绝对路径/arm_positions.json` 覆盖配置。

通过 scene 节点日志观察 `arm_position_sent` 和
`arm_position_completed`。启动或更新代码后需要重新构建并重启 scene 节点。

默认 `allow_tool_z_rotation:=true`：如果控制节点因逆解、关节限位或轨迹逆解问题拒绝 `position1` 目标，
scene 保持夹具尖端目标位置和局部 Z 轴方向不变，以15°间隔生成最多24个保持局部Z不变的候选；开启a1_rank_candidates时，A1先比较接近轨迹评分再选择。每次尝试仍由控制节点完整校验；一旦开始运动，
不再自动切换目标。`position2` 保持选定姿态；规划拒绝时沿用返回position1换角度的重试。所有候选被拒绝时，scene 报告拒绝，不能保证任意位置都可达。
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
- accepted 后每 0.5 秒 GET /status?requestId=...；小车行驶/对位/暂停及通信异常期间，scene 阻止后续机械臂动作。只有匹配当前 requestId 和 station 的 arrived 才能继续。抓取后行车期间收到 /scene/start place 时记住该请求，等 arrived 后才启动放置动作；自动循环中无需发送 place，到站后自动启动放置；单独手动grasp流程仍可发送place。
- 第一件先确认 HTTP arrived，再到 body_place_photo、发送 MQTT waitingforphoto=place。放完一件回 pre 后：另一件正面先到 body_place_photo，再请求下一站并等 arrived，然后发 MQTT place；另一件背面先 body_home 交接、接收臂退回、双臂 pre，再请求下一站并等 arrived，然后到 body_place_photo、发 MQTT place。
- 坑位 1/5、2/6、3/7、4/8：右臂站点 S1、S2、S3、S4；左臂 S2、S3、S4、S5。新站点用新 requestId；同站点保留原请求并重新查询 /status，不重复发 /goto。例如双手正面放 1/2 号坑都在 S2，小车不换站。
- /goto 超时或 busy：保留原 requestId 和站点，1 秒后重试，避免重复调度。/status 断线时继续等待查询，绝不当作已到站。unknown 时先重新查 /ready，通过后换新 requestId 请求目标站点。failed/canceled/rejected 或响应不匹配时暂停并报告 failed，保留当前放置队列。
- 处理小车异常后，可手动调用 `/scene/car_retry`（std_srvs/srv/Trigger）重新查询/请求：拒绝的 goto 保留编号，已终止的 failed/canceled 在 ready 后换编号。恢复到站后继续原步骤。程序退出不会自动调用 /cancel，小车按协议可继续到站；/cancel 不属于急停。
```bash
ros2 service call /scene/car_retry std_srvs/srv/Trigger '{}'
```

站点名称大小写：scene 内部使用 S1～S6 逻辑编号，HTTP 客户端从 /ready 的 stations 匹配实际名称，并按服务端原样发送 /goto。例如服务端公布 S1～S6 时发送 S6，统一发送大写 S6；同站点复查也保留实际名称。ready=false 时继续等待并记录原因（如操作员正在手动接管），不会发送 /goto。

调整 A1/A2 阈值（单位度）：修改config/A1.yaml中的grasp_tilt_threshold_deg，更新安装配置后重启。`dry_run:=true` 记录分流、α 和 A2 夹爪目标序列，不发送运动或夹爪命令。

测试配置：grasp_require_s6_ready 默认 false，grasp 跳过 /ready 的 S6 检查，直接进入原夹爪闭合及拍照准备；正式运行设为 true 恢复 ready=true 且 currentStation=S6 检查。空闲、持件、控制器及订阅者检查保留。

拍照无工件完成消息：仅已请求grasp拍照且处于idle/awaiting_second_target等待时，接收非retained的精确对象 {"label":"no","position1":"no","position2":"no","orientation":"no"}。四字段全部为no才判为本次抓取结束，关闭拍照接收门控；无已记录工件时自动执行end（body_home→双臂home→双夹爪0mm并等到位），有已记录背面工件且另一臂空闲时，优先双臂同步pre→躯干body_home→交换→双臂同步pre，再执行body_home及双臂home并进入place；仅有正面工件时先body_home及双臂home完成，再进入现有place流程（包含既有导航/交接/拍照/放置规则）。持件按workpiece_faces/attached_workpiece记录，部分no、旧消息或运动中消息不会触发完成；持件记录不完整时由放置入口报错，不清除记录。

全no且背面持件时先双臂同步pre、躯干body_home，再完成交换并双臂回pre；交换失败停止，不进入放置。随后全no持件放置前回end姿态：躯干六轴到配置body_home并等待→双臂同步到home并等待→才调用放置流程及请求车辆移动。全程保持夹爪开度和持件记录，不执行end中的夹爪0mm动作；任一步失败停止，不请求车辆。空手全no仍执行完整end。

其余越界忽略（不满足仅Y越界A1/A3例外）：无遮挡正面/背面α≤75°、无遮挡背面α>75°、有遮挡正面/背面任意有效α，均忽略目标并向waitingforphoto发送no，不请求新照片，保持原等待阶段及持件/计数；dry_run仅预览不发布，发布失败停止。范围外无遮挡正面/背面α>75°若X范围内且仅Y越界则进入受限A2，其余忽略并发送no。

### 普通 A2 当前八目标路径

普通A2：范围内高侧向低侧往返拨动
适用范围内无遮挡正面/背面且α≥grasp_tilt_threshold_deg；当前launch默认25°。
position2为直径162mm工件圆心。原始局部Z翻转为朝上法线n后，令h=sqrt(nx²+ny²)、高侧水平单位方向d=−(nx,ny)/h。
起点S.XY=position2.XY+d×(0.081×nz+0.010)m，S.Z=position2.Z+0.081×h−a3_high_side_drop_m（默认0.015m）（真实高侧边沿沿body_base Z下降15mm，可通过a3_high_side_drop_m配置）；高到低方向u=−d。水平或竖直等无法确定高侧的退化姿态拒绝。
夹爪先闭合到0mm并等到位。按下列八目标执行，位移均在body_base下，相对前一目标：
1. PTP到S上方100mm悬停。
2. 直线下降100mm到S。
3. 沿u前拨80mm，PTP；由a2_push_distance_m配置，当前0.080m。
4. Z上升100mm，PTP。
5. 沿u前移40mm，PTP。
6. Z下降80mm，PTP。
7. 沿−u回拨60mm，PTP。
8. 保持XY，Z上升100mm，PTP。
最后目标相对S：沿u净前移60mm、Z净上升120mm。悬停Z=真实高侧边沿Z+85mm；末点Z=真实高侧边沿Z+105mm。
初始工具姿态保留MQTT局部X的水平投影朝向，工具+Z朝body_base−Z；局部X投影退化时使用局部Y。首段可按allow_tool_z_rotation搜索，后续锁定选定目标姿态。
PTP仅约束目标，不保证中间路径直线、同高或姿态恒定；所有工件尖端目标均保留工具到法兰补偿。
八目标完成后：操作臂pre→夹爪0mm到位→躯干直线body_photo→waitingforphoto发送grasp复拍。
不附着、不计数，不增加J4，保留另一臂工件和首/第二件等待阶段。
准备：仅当position2.Y在body_j6_y_min/max范围内（默认±0.10m，含边界），J6左−0.5/右+0.5rad；其他五轴保持反馈。
躯干X按原始position2.X，复用body_x_*：X≤0.53m后移0.20m，0.70≤X<0.82m前移0.10m，X≥0.82m前移0.25m，其余不平移。

逆解拒绝与异常
A1和普通A2在尚未运动的规划拒绝、可用旋转候选耗尽后，操作臂pre→躯干直线body_photo；不增加J4，恢复完成向waitingforphoto发送非retained纯文本no并开放MQTT收件门控，继续等待合法目标，保留持件和计数。
仅Y越界A1的候选仍受肘部约束，不会改用普通话题绕过限制。规划拒绝后的pre/body_photo恢复属于原有恢复流程，不附加肘部约束。
运行故障、停止或反馈无效不触发上述规划恢复；任一恢复步骤失败即停止。

详细分类见 [工件流程分类](../../../工件流程分类.txt)。

2026-12-09本次部署核对：工具尖端2cm约束、A1接近轨迹候选评分和完整工件相对变换均已同步到tianji，远端6包构建成功，安装模块只读验证通过。该次部署采用完整XYZ；后续高度回归修正恢复交接局部Z标定，修正尚未部署；未启动机器人、未发送运动命令、未做实机验证。

2026-12-09范围分流部署核对：原始MQTT position2.x/y范围判断及x_max=0.94已部署tianji，远端6包构建成功，13项关键文件/安装模块核对通过。未启动机器人、未发送运动命令、未实机验证。


普通A2首段选优：a2_rank_candidates默认true且allow_tool_z_rotation=true时，仅在第1段“到起点上方10cm悬停点”下发前，比较最多24个工具局部Z朝向对应的完整PTP接近轨迹。保留原逆解、关节限位及速度/加速度检查，按该段累计归一化关节变化量最小者优先，并列优先绝对绕Z角更小者；候选间搜索预算45秒。第2～8段不预规划参与评分，保持首段选定朝向，从实际反馈逐段求解，通过原安全检查即可执行。
无可行首段时按原规则回pre/body_photo，完成后发送no并继续等待合法MQTT目标；首段成功不保证后七段均可解。控制接口复用target_pose_a1_ranked及a1_choice，rank_flow=A2区分普通A2，a2_rank_scope=approach_only；日志a2_candidate_selected记录选择。未新增肘部/尖端Y限制或护栏碰撞模型，越界高倾角分支不变；禁用a2_rank_candidates或allow_tool_z_rotation后沿用原流程。

中央区域方位过滤：首件/第二件在运动及背面交接前，按实际抓取臂检查原始MQTT局部+Z的XY投影方位角（+X=0°、朝+Y逆时针）。A1取position1.Y，A2/A3取position2.Y；central_grasp_y_min_m < Y < central_grasp_y_max_m（默认−0.05～+0.05m，严格边界）且落在该臂central_grasp_{left,right}_heading_min/max_deg内时忽略（左默认[0,180]°、右[180,360]°，含端点，0=360）。参数统一在A1.yaml；XY投影为零时不触发。命中记录central_heading_ignored，向现有waitingforphoto话题发送非retained纯文本no，保留拍照许可、等待阶段及持件计数，继续等待合法目标，不进入交接或运动；发布失败沿用fault处理。

自动循环：发送一次 `/scene/start` 的 `start` 后，S6 的匹配 arrived 自动调用原有 grasp 入口（保留 grasp_require_s6_ready 配置及 /ready 检查）；抓取收尾后到放置站自动调用 place，全部工件放置并完成躯干/双臂回位后自动再次 start 返回 S6。无需重复手动 grasp/place/start，也不通过 shell 再发布命令。完整抓取消息 {label: no, position1: no, position2: no, orientation: no} 在有效拍照等待时：仍持件则保留/启用循环，放完剩余工件并回位后返回S6重新grasp拍照确认，合法目标继续原抓取流程；空手收到全no才关闭循环并执行end。普通越界/方位过滤发送的 no 不结束循环。坑位继续累计，沿用8坑容量限制，满位停止并记录auto_cycle_capacity_reached；错误/导航失败沿用停止或人工重试，不自动重试运动。单独手动grasp/place通常不启用循环；持件收到全no时会启用放完返回S6确认流程。空闲时接受end关闭循环。

放置位置补偿：config/place.yaml新增place_left_offset_x/y/z_m、place_right_offset_x/y/z_m（实际为六个独立参数），单位米，默认均0.0（0mm），支持正负值并要求有限且在[-1,1]m内。按最终实际放置臂，在body_base下对视觉position1逐轴加偏移，再换算法兰目标；orientation不变，悬停/下降/回退共用同一补偿目标，5cm高度差保持，不重复叠加。place_target_received记录raw_workpiece_position、position_offset_m及补偿后workpiece_position。scene.launch.py默认加载并校验该文件，可用place_config_file覆盖路径；修改后重启scene生效。
