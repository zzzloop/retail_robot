# 机器人工控机

工控机执行订单状态机，负责移动协同、驻停确认、VLA 动作、机械臂保持和交付。复制本目录后可独立运行。使用 Python 3.10+。

配套 Web 服务见 [retail_server](https://github.com/zzzloop/retail_server)。

    python -m pip install -r requirements.txt
    python main.py

默认连接 http://127.0.0.1:28641，使用模拟硬件、模拟导航和模拟 VLA。

在实验室工控机 192.168.50.120 上使用 config.lan.yaml。它将订单服务指向 192.168.50.227:28641，并把 OpenPI 推理地址预设为 192.168.50.227:23789。局域网配置使用 robot_auth: ip，服务器检查工控机来源地址，无需令牌。旧配置副本也可在两侧增加顶层字段 robot_auth: ip，服务器保留 robot_allowed_ip。

    conda activate retail_robot
    python main.py --config config.lan.yaml

局域网配置默认以模拟模式联调。误用旧版系统 Python 时，启动入口会尝试从现有 Conda 运行 retail_robot 环境。接入实机时，可复制为 config.local.yaml 并通过 --config 指定，在副本中设置硬件、模型字段和动作参数。

## 无线链路排查

在工控机的项目目录运行以下命令。第一条只读检查通往服务器的网卡、驱动、频段、允许的 5 GHz 频率、信号和近期连接事件。第二条连续 105 秒记录服务器的可达性变化。

    bash scripts/wifi_link.sh
    bash scripts/wifi_link.sh watch

如果无线省电处于开启状态，可以在设备空闲时执行 `bash scripts/wifi_link.sh power-test`。它会尝试临时关闭省电，测量 105 秒，退出时还原。可对照 Unix 时间检查丢包是否与驱动报告的扫描或重连事件重合。若关闭省电确实改善链路，用 `bash scripts/wifi_link.sh save-power-off` 对当前网卡生效，并保存到该网络配置。

若中断与长时间扫描重合，在机器人空闲、零售和控制程序停止后，从工控机本地终端执行 `bash scripts/wifi_link.sh ap-test`。测试会临时复制当前 NetworkManager 配置，绑定当前 5 GHz 接入点的 BSSID，测量 105 秒后恢复原连接。切换和恢复时各有一次 Wi-Fi 重连，SSH 可能中断。对比测试前后的丢包和扫描事件。

若测试有效且全程只用一个接入点，可运行 `bash scripts/wifi_link.sh save-ap 已验证的BSSID`，在下一次连接时生效。保存前会检查当前 BSSID 并打印还原命令。锁定会限制漫游，具体效果取决于驱动和其他扫描程序。

## 一代 BPX 只读检查

这里使用已有 ROS1 Noetic 的系统 Python。`source` 只加载工作区环境。若 `localhost:11311` 无法注册节点，先在工控机通过原 BPX 控制台启动硬件，再确认检查终端使用同一个 ROS master。

1. 确认底盘已驻停、机械臂周围清空、现场急停可用。在工控机运行 `cd ~/ROS/openpi-bpx-control-center && bash start_console.sh`。打开终端打印的页面，点击「一键启动」。现场只运行这一个控制台。它按原顺序启动 Feetech、CAN、Damiao、腕部相机、机器人网络桥及 OpenPI 控制桥，策略初始为停用。
2. 在另一个终端加载工作区后运行 `rostopic list`，核对三路相机和 Damiao、Feetech 反馈。若列表仍连不上，查看原控制台的驱动启动日志及其 ROS master 地址。若只看到 `/rosout`，继续检查原控制台的相机及驱动进程。
3. 在原控制台确认传感器就绪，再由现场操作员执行「移动到任务起始姿态」并等待关节反馈确认到位。原桥使用已保存的起始姿态限速抬臂，腰部的 Eyou 三轴不参与回位。若原桥配置为 `DRY-RUN / NO OUTPUT`，该模式无法回位。实际抬臂使用已经验收的实机配置。
4. 保持旧控制台的策略处于停用，用下方命令做单次推理或三路监看。`check_bpx.py` 只读取传感器和验证预测，报告中的 `waist_source` 区分腰部实测反馈与固定姿态输入。

在工控机新开终端，进入 `retail_robot` 目录执行：

    source ~/ROS/humanoid_control_ws/devel/setup.bash
    rostopic list
    /usr/bin/python3 scripts/check_bpx.py

脚本默认读取本项目的 `bpx/config/bpx_policy.json`，复用项目内的 BPX 图像解码器和关节映射。需要读取旧部署配置时可用 `--bridge-dir ~/ROS/openpi_bpx_ros1`。输出三路图像形状、23 维 qpos、夹爪反馈和腰部来源。腰部缺反馈时，只有配置允许使用固定姿态才会标记为 `configured_frozen_position`。对齐检查使用本机消息到达时间。

服务器管理员页启动 π0.5 并显示就绪后，可以用同一套传感器做一次真实推理。默认读取 config.lan.yaml 中的推理地址 192.168.50.227:23789，使用本地副本时请同步更新 vla.port。切换模型期间暂停独立推理检查及其他 BPX 控制台的策略执行。

    /usr/bin/python3 scripts/check_bpx.py --infer chips_blue --arm left

单次检查只订阅 ROS 反馈，验证预测的 30×23 动作块，计算 21 电机映射并检查所选手臂的限位。这个脚本没有电机发布器。底盘驻停、独占控制和持续夹持仍需要在真实控制器上验证。

需要在零售管理页实时看三路画面时，先结束工控机的零售订单进程，然后在已加载 ROS1 环境的终端运行监看。监看使用原 BPX 环境的 OpenCV 压缩预览，保留原始 640×360 像素供模型使用。监看期间显示只读状态并暂停接单，模型只调用一次。

    /usr/bin/python3 scripts/check_bpx.py --monitor --infer chips_blue --arm left

原 BPX 控制台持续显示 `WAITING` 时，可以直接读取已有控制桥的状态。以启动桥的工控机用户执行，无需启动新的 ROS 节点。

    /usr/bin/python3 scripts/check_bpx.py --bridge-status

`network_connected: true` 表示桥已完成 OpenPI 握手和元数据读取。桥仍在等待时，根据 `sensors.missing`、`sensors.stale` 和两项 `skew_sec` 检查相机或关节反馈。若网络未连接，核对输出的 `server` 是否为 `192.168.50.227:23789`，并查看 `network_error`。原桥从 `~/ROS/openpi_bpx_ros1/config/bpx_policy.json` 读取部署配置，零售工控机配置里的修改不会传给原桥。

### 用订单触发真实 π0.5 推理

服务器和工控机都需更新。在零售管理员页启动 49999，等模型就绪。保持原 BPX 控制台的驱动和相机运行，策略保持停用。在工控机退出零售模拟订单进程或原来的 `--monitor`，从当前项目目录运行。

    source ~/ROS/humanoid_control_ws/devel/setup.bash
    /usr/bin/python3 scripts/check_bpx.py --order-inference

从顾客页提交蓝色薯片订单。可直接点选，也可输入「请用左手拿蓝色薯片」。在管理员页点击「确认开始只读推理」。工控机在确认后读取新鲜的三路画面及关节反馈，将订单内校验过的英文指令发给 π0.5，页面回报动作形状及耗时。此模式无电机发布器，无需为订单启用旧控制台策略。

### 固定台架实机抓取

在实验室现场固定底盘并隔离底盘驱动，清空机械臂活动范围，确认硬件急停可用。若原控制台显示「全部任务已停止」、运行数为 0，保持其待机即可。结束原先运行的零售只读监看或模拟订单进程。在工控机项目目录运行独立启动入口。

    sudo /usr/bin/python3 scripts/start_bpx_retail.py --base-secured

该命令使用现有的 `~/ROS/humanoid_control_ws` 和 `~/ROS/tele_ws` 下的 ROS 驱动和相机包。它检查旧驱动和 `/cmd_vel` 的占用，再启动 ROS master、三路相机、达妙 CAN、小臂与大臂驱动，最后启动本项目的策略桥。只配置已识别的达妙 CAN 接口。系统提示 sudo 时用工控机本地账号认证。现场普通用户的系统 Python 继续使用已经用于只读推理的 PyYAML、NumPy、OpenCV、MessagePack 和 websockets 环境。

项目自带 `bpx/config/start_pose.json` 和策略配置，保留原工程的映射、姿态数据、限位和回位实现。现场已验收的配置若有变化，可复制到零售项目中并通过 `--policy-config` 指定，配置内的相对起始姿态路径以该副本所在目录为准，且实机副本须允许 `publish_commands`。零售启动器把电机命令重映射到 `/retail_bpx/arm_commands`，并检查只有达妙与飞特驱动接收这一路指令。Eyou 有有效反馈时使用实测值；未发现腰部反馈节点且动作话题已隔离时，沿用原 BPX 的配置姿态作为模型输入。`--check` 可只做依赖、配置与占用检查。

在零售管理员页启动兼容一代 BPX 的 π0.5 检查点，例如 `pi05_bpx_cf_ours/bpx_quad_diff_fm_bs4_v004/49999`。顾客任选商品，默认左臂，文字订单可指定右臂。管理员点「启动策略控制」后，原 BPX 节点负责限速回位。双臂到位后，模型目标只更新所选机械臂和夹爪，腰部固定在回位前的姿态。动作块用完或过期时，BPX 桥保持当前关节位置与夹爪目标，收到新鲜动作后继续。持续等待超过原配置的 `inference_timeout_sec`（默认 8 秒）或控制链路失效时停止。点「停止控制」可中止回位、抓取或等待，抓稳时可点「确认抓稳并停止策略」。下一次试验可重新下单和启动策略。

三路预览由独立线程上传最新帧，每路最高 8 帧/秒。管理员页以 JPEG 预览显示最新画面。预览上传故障会在工控机终端单独显示。

### 抓取与放置分段调试

先更新两端。工控机使用下列命令，底盘驱动仍需隔离。每次在货架或前台启动策略前，现场把底盘停稳并固定。

    sudo /usr/bin/python3 scripts/start_bpx_retail.py --base-secured --manual-delivery

1. 顾客下单后，在管理员页点「确认接单」。手动推到货架，停稳后点「已到货架，开始抓取」。
2. BPX 先回位，再调用订单指定的左臂或右臂。实测夹爪比观察到的最大开口收拢至少 0.10 rad，手臂离开起始姿态至少 0.08 rad，且执行臂和夹爪的实测及命令窗口在连续 1.5 秒内稳定时，桥截断抓取策略并保持姿态。也可用「人工确认抓稳并保持」。
3. 等页面进入持物保持，现场看清物品确实夹稳，再手推回前台。停稳后点「已回前台，开始放置」。桥从持物姿态采集新观测，用同一个检查点和同一只手臂执行放置。
4. 确认物品稳定放在桌面上后点「确认已放稳，结束订单」。全过程可用「停止控制」结束当前单。

放置示教请保留如下英文标签，左右臂各录。抓取示教末尾保留夹爪和关节稳定的持物段。稳定判定使用关节和夹爪位置，物品是否夹稳由现场确认。初始阈值需结合两臂台架数据复核。

    Place the object held in your left gripper on the table.
    Place the object held in your right gripper on the table.

每次人工到位确认默认可等 180 秒。抓取及放置各自使用 `pick.timeout_seconds`（默认 45 秒）。持物期间持续发布保持目标，订单心跳、关节反馈或控制权失效时停止当前试验。

整套启动终端的 Ctrl+C 会依次停止策略桥、驱动及相机。先结束订单，再现场支撑机械臂后退出整套进程。软件取消订单时驱动保持运行。

实机接单检查 Feetech 驱动的 `/feetech_feedback_valid_mask`，分别记录十路舵机上次成功回复的时间。有效回复可以跨批次累计。超过原 BPX 配置的 `sensor_timeout_sec`（默认 0.5 秒）时，页面显示超时舵机的 ID 并停止控制。`1023` 表示当前这一批十路都有效。管理员页「当前任务」下方和 `check_bpx.py --bridge-status` 会显示接单受阻原因。刷频和串口读失败详情由 ROS 写入 `/root/.ros/log`，启动终端只显示接单与任务状态变化。

## 一代 TRACER 底盘独立检查

在已运行的 ROS1 系统上，从独立终端检查现有话题和状态。使用 --seconds 0 仅查询 ROS 图，默认再采样 3 秒 /tracer_status。脚本不启动底盘驱动，不切换控制模式，不发布 /cmd_vel，也不向订单流程授予移动许可。

    source ~/ROS/tracer_ws/devel/setup.bash
    /usr/bin/python3 scripts/check_chassis.py

若尚无对应工作区，可在已有 ROS 环境先用 `/usr/bin/python3 scripts/check_chassis.py --seconds 0`。确认实际节点名、命令发布者与反馈源后，再单独核对控制权、反馈是否来自当前 CAN 数据和底层制动联锁。旧版驱动启动过程中会调用 EnableCommandedMode，检查时仅使用现场已有节点。

## 导航和人工联调

- mock 模拟往返货架与前台。move_seconds 设置移动时间，fail_at 可指定模拟失败的站点。
- manual 由操作员使用原有遥控器。操作员驻停后在管理员页确认到达。货架和前台各有独立确认。用 Mock 硬件走完人工流程时，可把 pick.mode 一并设为 manual 以测试抓取确认。
- external 等待实际导航协议。取得协议后，按 navigation/base.py 实现 NavigationAdapter。navigate_to 只在真正到达后返回，get_status 提供当前状态和目标，cancel 停止本适配器控制的底盘并等待停止。配置 navigation.external_adapter 为模块:类。现有业务的站点标识为 counter、shelf_1、shelf_2、shelf_3，负责导航的一侧自行维护站点与地图之间的映射。
- 切换导航模式时，先确认机器人空闲、底盘驻停、机械臂安全，再修改配置并重启工控机进程。暂停会停止任务推进并保持，操作员确认现场后可取消本单。

## 接入已有 OpenPI 服务

服务器端继续用已有的 π0.5 推理环境。只在工控机启用真实推理时，为本项目的 Python 环境安装 OpenPI 的轻量客户端及传输依赖。若实验室使用自定义 OpenPI 分支，客户端优先选用同一版本。

    python -m pip install "openpi-client @ git+https://github.com/Physical-Intelligence/openpi.git#subdirectory=packages/openpi-client" "websockets>=14,<17"

配置 vla.host、vla.port，以及策略实际需要的 state_dim、action_dim、action_horizon、execute_steps、control_hz。填写 vla.fields.state、prompt 和 actions，并把相机逻辑名 head、left_wrist、right_wrist 映射到训练策略使用的字段。需要嵌套图像字典时用 image_container 指定其名称。checkpoint_config 和 checkpoint_dir 用于记录服务器加载的 checkpoint，加载由现有的 OpenPI 推理进程完成。

客户端沿用 OpenPI WebSocket 和 MessagePack 编码。模型坐标系、关节顺序、单位、绝对或增量动作、图像大小和 HWC 或 CHW 布局由实际训练接口决定。适配器应提交按训练输入预处理的 uint8 图像和未额外归一化的状态。控制器要按实际动作语义执行，每个执行步独立核对设备联锁。

订单带有 left 或 right。工控机会同时校验商品、手臂和英文抓取指令。OpenPI 继续使用约定的图像、状态与固定英文 prompt；选臂随订单传给硬件适配器。左、右演示均使用对应的[固定训练指令](https://github.com/zzzloop/retail_server/blob/main/products.json)，两种手臂的输出由同一套动作维度和接口描述。

## 接入实验室硬件

1. 依据 hardware/base.py 接入真实硬件，提供 RobotHardware 子类，通过 hardware.adapter 模块:类加载。feedback 返回新鲜的驻停反馈、模型状态、图像和可用关节/夹爪反馈。没有测量依据时返回未知，控制器报告未知驻停时会中止抓取或交付。
2. 在硬件适配器实现 set_base_motion 的互斥授权和关断。None 代表禁止任何主动底盘运动，manual 和 external 只授权对应的控制来源。apply_action(action, arm=...) 只向所选手臂及夹爪下发命令，另一臂和夹爪保持。若模型输出包含双臂，按真实动作字段提取被选中的通道。执行仍需保留设备限位、控制器 watchdog 和现有硬件急停，每步独立判断底盘联锁。异步调用须及时返回或取消，同步 SDK 要放在适配器自己的控制线程中并保证迟到指令失效。
3. hold 须返回真实控制器进入保持的确认，preserve_grip 为 true 时保持夹持。release_to_operator(arm=...) 在前台驻停且操作员确认安全接收后被调用，只释放订单选择的夹爪。适配器同时核对本机交付联锁。place_product 预留给以后独立验证过的放置技能。
4. 优先用 pick.mode: manual。操作员检查商品已抓牢、机械臂已撤离且处于安全运输姿态，再确认。feedback(arm=...) 返回模型需要的完整状态，以及所选臂的夹爪数据和真实 shelf_clear。必须在 Feedback.gripper_arm 填写这组夹爪数据的实际来源侧，工控机会核对它与订单一致。可分别在 pick.arm_profiles.left 和 pick.arm_profiles.right 配置 transport_joints、joint_tolerance、max_joint_speed、gripper_ranges，覆盖公共配置。运输关节向量与 feedback.joint_positions 使用同一维度、顺序和单位。反馈模式要求连续稳定样本；人工确认仍会核对驻停、可读取的撤离反馈和已配置的运输姿态。
5. 有预览需求时，实现 camera_previews，返回 head、left_wrist、right_wrist 的缓存 JPEG，单帧不超过约 200 KB。将 camera_preview_seconds 设为 1 起步，按带宽和设备负载调整。
6. 在底盘固定条件下验证抓取、动作失效和夹持保持后，再尝试 manual 往返。实机配置需同时设置 hardware_mode: real、vla_mode: openpi、navigation_mode: manual 或 external、real_motion_enabled: true，并提供真实适配器及模型字段。实机失败或取消后会在工控机锁定新任务。由现场操作员检查并恢复设备，之后重启工控机，适配器 ready 通过才重新接单。

通信中断后会停止新动作并尝试确认底盘停稳和控制器保持。网页暂停和硬件急停用途不同，现场急停走原有控制链路。

## 本地执行器验证

    python -m unittest discover -s scripts -p "check_safety.py"

升级双臂协议时，先结束当前订单，再更新并重启服务器和工控机。不同协议的进程无法配对。
