# 变更日志

本文件记录天链机器人 ROS2 工作空间（tl_robot_ros2）的所有重要变更。

格式遵循 [Keep a Changelog](https://keepachangelog.com/zh-CN/1.0.0/)：

- 最新发布版本：`[3.2.0]`（2026-11-24，git tag `V3.2.0`）
- 自 3.2.0 起，已发布的版本章节按变更类型整理（新增/修复/变更/移除），不再按日期分组；历史版本保留原有分类
- 未发布的变更记录在 `[Unreleased]` 下，按日期（新 → 旧）分组整理
- 正式发布时，将 `[Unreleased]` 内容合并进版本号章节（`## [x.y.z] - YYYY-MM-DD`），并重置 `[Unreleased]`
- 条目末尾括号内为提交短哈希，便于溯源

## [Unreleased]

### 新增

- tl_driver：新增 `rclcpp_components` 组件支持（插件名 `tl_driver::DriverNode`）；节点实现编入 `libtl_driver_component.so`，`tl_driver` 可执行文件保留，新增 `tl_driver_component.launch.py`（须用 `component_container_mt`）；组件模式下执行器由容器提供，`executor_threads` 仅普通节点模式生效。
- 新增 10 款臂型：`tcb605lf`、`tcb605lvf`、`tcb605vf`、`tcb610f`、`tcb610vf`、`tcb705lf`、`tcb705lvf`、`tcb705vf`、`tcb710f`、`tcb710vf`。支持臂型由 14 款扩展到 **24 款**（6 轴 12 款 / 7 轴 12 款），`tl_description`（URDF/mesh/rviz/description launch）、`tl_driver`（config/launch）、`tl_moveit2_config`（MoveIt2 配置包）、`tl_gazebo`（模型描述/启动）、`tl_bringup`（一键启动）均已提供对应文件；启动命令形式不变，仍为 `ros2 launch tl_bringup tl_<arm_type>_bringup.launch.py`。
- 新增：`tl_description` 的 `tl_description.launch.py arm_type:=<arm_type>` 与 `tl_driver` 的 `tl_driver.launch.py arm_type:=<arm_type>` 可选值扩展到 24 款，并按系列分组。

### 修复

- 修复：`tl_example` 无法编译。`ex_info_query.cpp` 的泛型服务调用委托依赖响应中的 `success` 字段，而 V3 的 `/tl_driver/fk`、`/tl_driver/ik` 已改为 `int32 status`；现按响应是否带 `success` 字段区分打印，FK/IK 由调用方按 `status` 判定。
- 修复：24 款臂型的 MoveIt2 SRDF 碰撞矩阵缺少「永不碰撞」对（新增 10 款共 37 对，既有 14 款中 9 款共 15 对，如 `link4`-`link6`、`camera_link`-`link3`），会导致碰撞检测多算、特定构型下误报碰撞；已用 `moveit_setup_assistant collisions_updater` 重算补齐。
- 修复：8 款加长款（`tcb605l`、`tcb605lf`、`tcb605lv`、`tcb605lvf`、`tcb705l`、`tcb705lf`、`tcb705lv`、`tcb705lvf`）的 URDF 连杆名为 `Link1`~`Link7`，与其余型号及 SRDF/Gazebo/MoveIt 配置中的 `link1`~`link7` 不一致，导致 SRDF 引用不存在的 link；现统一为小写。

### 变更

- 变更：24 款 URDF 的 mesh 引用由 SolidWorks 导出的中文备注包名（如 `package://TCB605(URDF模型)/meshes/link0.STL`、`package://TCB705-V（长款）-调整/...`）统一为 `package://tl_description/meshes/<arm_type>/...`——旧写法 ROS 无法解析，RViz/Gazebo 会显示不出模型。
- 变更：mesh 文件名大小写统一（`Link1.STL` → `link1.STL`、`camera_Link.STL` → `camera_link.STL`），避免 Linux 下引用不到文件。
- 变更：相机 link 名统一为 `camera_link`（`tcb605v`、`tcb605vf`、`tcb710v`、`tcb710vf` 原为 `camera_Link`），与既有 TF frame 名及 MoveIt2 配置保持一致。
- 变更：移除 SolidWorks 导出的非标准 `<mujoco>` 块；`robot name` 由 `<arm_type>` 统一为 `tl_<arm_type>`，与 SRDF / Gazebo / MoveIt2 配置一致（消除 MoveIt 加载时的 robot name 不匹配警告）。
- 变更：24 款 URDF 的惯性参数随新模型更新，质量与惯量较旧模型明显增大（旧值偏小，如 `tcb605` 整臂 0.85 kg → 6.91 kg），用于动力学调试；joint origin / axis / limit 等运动学参数未变。
- 变更：`/joint_states` 的关节名配置（`arm_joints`）在 6 轴型号为 `joint1`~`joint6`、7 轴型号为 `joint1`~`joint7`，随新增 10 款同步提供。
- 变更：`/joint_states` 的 `velocity` / `effort` 缺失告警（控制器固件不支持 `jointSpeed` / `jointTorque` 时）由每 5 s 重复改为**状态变化时各打印一次**；字段恢复可用时补一条 INFO。固件不支持的机型不再持续刷屏，换控制器时可从日志看出状态切换。

## [3.2.0] - 2026-11-24

### 新增

- tl_driver：新增本地运动学后端 `kinematics_local.{hpp,cpp}`，启动时由控制器回读 DH、关节限位与当前工具手构建一次；运行期修改不重建，模型不可用时不回退控制器。
- tl_driver：新增 `/tl_driver/set_servo_cst_gravity_compensation`（`std_srvs/srv/SetBool`），透传控制器在 CST 模式下的重力补偿开关；`open_servo_cst` 默认开启，本服务用于运行期切换，驱动不缓存开关状态，`close_servo_cst` 不会自动复位。
- tl_ros2_interface：新增 `DragTrajectoryPlayback.srv`（`trajectory_name` + `velocity`）、`DragTrajectoryDelete.srv`、`DragTrajectoryList.srv`；tl_driver 新增 `/tl_driver/drag_trajectory_playback`、`/tl_driver/drag_trajectory_delete`、`/tl_driver/drag_trajectory_list`。回放/删除驱动侧拒绝空名、超长（>255 字节）、控制字符、路径分隔符与 `..`，回放速度限制 [1,100]；删除需控制器固件 24.03+；服务数 44 → 48。

### 修复

- 修复：`real_hardware_demo.launch.py`（14 个臂型）不再启动 `joint_state_broadcaster`。`/joint_states` 由 `tl_driver` 发布且同时是 `tl_hardware` 的状态输入，broadcaster 会把状态接口回播到同一话题，形成双发布者与自反馈，MoveIt2 侧看到的 `/joint_states` 在关节顺序、时间戳与字段集合间交错（表现为跳变）；虚拟 `demo.launch.py` 仍由 broadcaster 发布，不受影响。

### 变更

- 变更：`tl_driver` 预编译 SDK 库与头文件升级至 V3.2（`V3.2.0-0-g99a5905-20261124`）；驱动改用 `tl::IKOptions` 显式求解参数，本地逆解按新 `KinematicsStatus` 分派状态。
- **破坏性变更**：`/tl_driver/fk` 与 `/tl_driver/ik` 收敛为本地模型（仅 `frame=1`），删除请求字段 `source`；FK 响应由 `bool success` 改为 `int32 status`。两者 `status` 统一使用 `tl::KinematicsStatus`：FK 0=OK、-1=参数/模型非法；IK 0~5 成功（0=OK、1=SINGULAR_WRIST、2=SINGULAR_ELBOW、3=SINGULAR_SHOULDER、4=SINGULAR_ARM_ANGLE、5=BRANCH_SWITCHED），6=UNREACHABLE、7=NO_SOLUTION、8=LIMIT_EXCEEDED、9=NOT_CONVERGED，-1=参数/模型非法；驱动级 -2=未连接。**IK 消费方须按 `0 <= status <= 5` 判定成功**（旧 `status == 0 || status == 1` 会把换支成功当成失败，`status >= 0` 会把 6~9 失败码当成成功）。
- **破坏性变更**：`/tl_driver/set_drag_mode` 删除 3D 鼠标模式，取值由 0/1/2/3（无/3D鼠标/力矩/位置）改为 0/1/2（无/力矩/位置）；沿用旧值 `2`/`3` 语义改变且越界值现在直接返回失败。
- **破坏性变更**：`/tl_driver/open_servo_cst` 服务类型由 `std_srvs/srv/Trigger` 改为 `tl_ros2_interface/srv/OpenServoCst`（`bool disable_gravity_compensation`），打开 CST 时选择重力补偿且**默认开启**；驱动先下发重力补偿开关，失败则不进入 CST；运行期仍可用 `/tl_driver/set_servo_cst_gravity_compensation` 切换。
- **破坏性变更**：`/tl_driver/drag_trajectory_playback`、`/tl_driver/drag_trajectory_delete` 的 `trajectory_name` 只接受 `.txt`（V3 轨迹文件格式；SDK 对旧 `.json` 仅作兼容）。
- **破坏性变更**：参数 `feedback_rate` 更名为 `line_speed_rate`，默认值由 100 Hz 下调为 10 Hz（范围 0–20、0=关闭，只控制 `/tl_driver/line_speed` 发布频率；实际发布率受 6001 查询耗时限制）；使用方需同步修改 YAML / launch 覆盖；仍传旧名会在启动时报错并提示改用新名。
- 变更：7 轴 `/tl_driver/ik` 未指定 `arm_angle` 时改为「连续性优先」选解（先取参考关节角臂角 ψ(ref)，解不连续时在 ±12° 内精搜，最后全周网格兜底），减少逐帧换支；显式传入 `arm_angle` 时仍为硬约束。
- 变更：控制器逆解统一走 `/tl_driver/coord_transform`（`origin_coord=1/3`，`target_coord=0`），`tl_teleop` / `tl_teleop_f710` 原有调用方式不变；工具坐标系（`origin_coord=2`）按控制器坐标转换语义处理，不锚定当前 TCP。
- 变更：`tl_hardware` 不再导出 `effort` 状态接口。`/joint_states.effort` 为额定扭矩千分之一（‰），控制器未提供额定扭矩参数，无法换算为 ros2_control 约定的 N·m；需要力矩时请直接订阅 `/joint_states`。
- 变更：`CartesianPose.arm_angle` 明确为冗余臂角 ψ（rad）；`/tl_driver/fk` 的本地路径由 `arm_angle_of` 输出，`/tl_driver/ik` 对 7 轴作为 ψ 硬约束、6 轴忽略。
- 变更：`tl_driver` 启动时校验控制器机型轴数与 `arm_joints`，不一致即抛异常退出；`get_robot_type` 查询失败或机型不是串联系列 6/7 轴时仅告警。

### 移除

- **破坏性变更**：删除 `/tl_driver/joint_speed`、`/tl_driver/joint_torque` 话题及 `JointSpeed`、`JointTorque` 消息；关节速度、力矩改由 `/joint_states` 的 `velocity`（rad/s）与 `effort`（‰ 额定扭矩，不是 N·m）发布，与关节角同帧同时间戳，控制器版本 24.10.0-20261112150423 及以上支持。控制器不支持 `jointSpeed`/`jointTorque` 查询开关时驱动自动退回只订阅关节角，`velocity`/`effort` 为空数组。
- **破坏性变更**：删除 `/tl_driver/set_axis_zero_pos` 服务与 `SetAxisZeroPos.srv`（服务数 45 → 44）。

## [3.1.0] - 2026-11-09

### 新增

- tl_ros2_interface：新增 `SetTeachType.srv` / `GetTeachType.srv`（`int32 type`，0=点动 1=拖拽），驱动侧暴露为 `/tl_driver/set_teach_type` 与 `/tl_driver/get_teach_type`
- tl_driver：`set_teach_type` 仅接受 0/1，其他值返回 `Invalid teach type` 且不下发控制器；`get_teach_type` 查询失败时 `type` 保持 `-1` 哨兵值，避免误判为点动；两个服务注册在 `config` 域（与 `set_drag_mode` 同域），服务数 39 → 41
- tl_driver：新增周期同步速度（CSV）与周期同步扭矩（CST）透传——开关服务 `/tl_driver/open_servo_csv`、`/tl_driver/close_servo_csv`、`/tl_driver/open_servo_cst`、`/tl_driver/close_servo_cst`（均为 `Trigger`），下发话题 `/tl_driver/set_servo_csv_velocity`（rad/s，6/7 元素）与 `/tl_driver/set_servo_cst_torque`（‰ 额定扭矩，6/7 元素，范围 [-1000, 1000]，越界整帧丢弃）；服务数 41 → 45，订阅 1 → 3
- **破坏性变更**：新增错误/告警话题 `/tl_driver/error_info`（`ErrorInfo`）；6001 主端口错误回调每收到一条推送即发布一帧，日志仍按 1 s 节流避免刷屏
- tl_driver：新增 `joint_speed_rate`、`joint_torque_rate`（默认 10 Hz，0=关闭）；`/tl_driver/line_speed` 与 `/tl_driver/joint_speed` 由同一次 6001 查询产生，共用 `joint_speed_rate` 和 `header.stamp`；监测定时器独立成组，速度/力矩共用 `diagnostic_group_` 串行执行，慢查询不阻塞快查询
- tl_ros2_interface：新增 `Fk.srv` / `Ik.srv` 与 `/tl_driver/fk`、`/tl_driver/ik` 服务（REP 103 输入输出，驱动边界换算 mm / 度）
- tl_driver：实施状态话题化（架构评审 §14）——连接后在 7000 端口启动 ACS（`channel=1/position=0`）与 MCS（`channel=2/position=1`）双通道连续反馈，回调只解析并写通道快照；`/joint_states`、`/tcp_pose` 默认由快照驱动，不再每周期调用 `get_current_position`
- tl_driver：新增参数 `state_source`（`stream`/`poll`，默认 `stream`）、`state_stream_interval_ms`（默认 10）、`joint_dynamics_rate`（默认 10）、`joint_thermal_rate`（默认 0.5）、`io_state_rate`（默认 10）；ACS/MCS 两个通道独立降级——单通道失效 3 s 后仅该通道回退同步查询（20 Hz），恢复 1 s 后切回
- tl_driver：新增话题 `/tl_driver/joint_dynamics`（10 Hz）、`/tl_driver/joint_thermal`（0.5 Hz）、`/tl_driver/io_state`（10 Hz），均为 reliable + transient_local + depth 1
- tl_driver：1 Hz 状态流看门狗，通道超过 3×interval 无新帧时重发 `mode=1`，连续 3 次失败记录故障告警
- tl_ros2_interface：新增 `JointDynamics.msg`、`JointThermal.msg`、`IoState.msg` 与 `Move.action`、`PlayTrack.action`
- tl_driver：实施 Action 适用面（架构评审 §15）——新增 `/tl_driver/move_joint`、`/tl_driver/move_linear`、`/tl_driver/play_track` action；现有 `moveJ`/`moveL` 话题与 `track_playback` 服务保留；cancel 因 SDK 无通用停止接口而显式拒绝
- tl_driver：action 执行串行化（同一时刻仅一个运动 goal），goal 带 `timeout_sec`（<=0 用节点参数 `motion_action_timeout`/`track_action_timeout`），`move_*` feedback 提供进度与 MCS 当前位姿
- tl_teleop_f710：仿真模式改为节点内 KDL IK，250 Hz 发布 `set_servoj_pos`；`sim_bridge` 仅转发关节角到 Gazebo position controller，不再依赖 ServoL
- tl_driver：新增 `publish_rate` 参数（默认 100 Hz，范围 1–1000；越界或类型错误均以非零码启动失败，不再 SIGABRT）；`arm_joints` 数量限制为 1–8，非法配置启动即失败
- tl_driver：新增 `src/convert/units.hpp` 集中单位换算，运动指令 / ServoJ / ServoL / 工具与用户坐标 / DH / 关节参数 / 线速度在边界转换；ServoJ 约束自动补齐 6 轴第 7 位
- tl_driver：启动日志新增驱动包自身版本行（`Driver Version: x.y.z`，取自 `package.xml`），与已有的 `SDK Version` 行并列输出（`c857ac0`）
- `scripts/workspace_measure`：FK/IK 工作空间图由三视图改为四视图，新增 YZ 截面（切 `|X|<0.05`/`0.08`），布局调整为 2×2（3D + XZ/XY/YZ）

### 修复

- **修复（回归自 `7ff2ea8` 回调组分拆）**：`register_entities()` 末尾的 `service_group_.reset()` 释放的是「短服务回调组」的唯一强引用（rclcpp 的 `Node` 只持 `WeakPtr`，实体也只弱引用），组被销毁后该组下 31 个服务（session/transform/config/io/state 全域，含新增的 teach_type）注册成功、`ros2 service list` 可见，但**回调永不执行**、调用方只能超时；`motion_service_group_` 因有独立成员持有而未受影响，现象表现为「运动类服务正常、其余服务全挂」
- tl_driver：新增 `selected_service_group_` 专作注册期的组传参槽位，`select_service_group()` 只改它，`service_group_` / `motion_service_group_` 两个持有者保持常驻；`create_service()` 未选组时仍抛 `logic_error`
- tl_driver：所有服务回调统一加异常边界——回调内部抛异常时返回 `success=false` 与 `message`（`Internal error: ...`），不再越过回调终止驱动进程
- tl_driver：初始化连接或切入示教模式失败由 `exit(0)` 改为 `EXIT_FAILURE`，便于 systemd/launch/CI 识别启动失败
- tl_driver：修正服务结果语义——`get_robot_joint_param`、`get_drag_status` 查询失败不再返回 `success=true`；`set_axis_zero_pos` 改用自身文案；`set_robot_joint_param` 的上下电失败、`queue_motion_set_status` 的示教模式切换/下电失败均回写 `success=false`
- tl_driver：状态发布补齐 `switch` 默认分支（未知运行状态发布 `UNKNOWN`），按数据实际长度裁剪关节位姿并校验 TCP 位姿长度，避免发布空 `JointState` 或越界读取
- tl_driver：连接时任一端口失败会关闭另一已建立端口并清零 fd，避免重试时 fd 泄漏与控制器侧连接堆积
- tl_hardware：修复 MoveIt2 / ros2_control 启动瞬间机械臂先被拉向零位、轨迹控制器接管后才停下的问题：硬件接口 `on_activate()` 改用当前关节角播种命令接口，启动阶段不再下发零位指令（`46e8132`）
- tl_hardware、tl_teleop、tl_teleop_f710 补齐对 `tl_driver` 的 `<exec_depend>` 声明：三个包运行期都经 `/tl_driver/*` 服务与话题通信，此前缺该声明时 `rosdep install` 不会拉取 `tl_driver`（`89bef4d`）
- tl_teleop：修复 /tcp_pose 单位误用（m 被当作 mm），遥操作 IK 目标点错误导致控制器报 9754「目标位置不可达」的问题（`2c5b2e4`）
- tl_teleop：修复 6 轴模式 ServoJ 速度/加速度/加加速度数组仅分配 6 元素、与 7 元素透传契约不一致的问题（`07230b8`）

### 变更

- tl_driver：CSV/CST/ServoJ 共用 7000 端口的 servoJ 会话且 SDK 不做互斥检测，接口与文档均注明「同一时刻只能开启一种模式」；力矩补偿尚未实现，CST 只做原始力矩透传
- **破坏性变更**：`/tl_driver/joint_speed`、`/tl_driver/line_speed` 与 `/tl_driver/joint_torque` 改为在同一个定时器内先后发布（各自独立查询与时间戳）；参数 `joint_speed_rate`、`joint_torque_rate` 合并为 `feedback_rate`（默认 100 Hz，范围 0–100）
- **破坏性变更**：`/arm_status` 话题改为按需服务 `/tl_driver/get_arm_status`（`GetArmStatus.srv`，响应含 `success` / `message` / `run_state`）；删除 `ArmStatus.msg` 与 10 Hz 运行状态查询定时器，回调组 7 → 6，服务数 38 → 39
- tl_driver：`tl_example` 示例、接口测试清单、接口说明书与包 README 同步改为调用 `get_arm_status`
- **破坏性变更**：`ArmStatus` 删除 `speed` / `speed_valid` 字段，恢复 `/tl_driver/get_speed` 服务（`GetSpeed.srv`）；运行速度不再随 10 Hz 话题发布，也不再由定时器轮询
- **破坏性变更**：`JointDynamics.msg` 与 `JointThermal.msg` 合并为 `JointMonitor.msg`，话题 `/tl_driver/joint_dynamics`、`/tl_driver/joint_thermal` 合并为 `/tl_driver/joint_monitor`；删除 `motor_current_sync`、`motor_torque_sync`、`positioner_voltage` 字段
- **破坏性变更**：诊断话题按查询拆分——力矩拆到 `/tl_driver/joint_torque`（`JointTorque.msg`），线速度拆到 `/tl_driver/line_speed`（`LineSpeed.msg`），关节速度保留在 `/tl_driver/joint_speed`（`JointSpeed.msg`，删除 `joint_speed_sync`）；`/tl_driver/joint_monitor` 只保留 `motor_current`、`temperature`、`joint_voltage`
- tl_driver：`joint_dynamics_rate` 更名为 `joint_monitor_rate`，默认值改为 2 Hz；`/tl_driver/joint_monitor` 在同一回调内依次查询电流、温度、电压并整帧发布，不跨帧缓存；删除 `joint_thermal_rate` 参数与独立热查询定时器
- tl_driver：11 个自声明参数改以 `read_only` descriptor 声明，运行期 `ros2 param set` 由 rclcpp 直接拒绝（删除原 on-set 回调与 handle）；rclcpp 内建参数（`use_sim_time` 等）保持标准可变语义（81177b2）
- tl_driver：`/arm_status` 运行状态与速度查询合并到同一 10 Hz 定时器（速度每 10 tick 查一次），删除 `speed_query_timer_`、`status_mutex_` 与发布前消息拷贝，查询频率与失败语义不变（27e4f38）
- **破坏性变更**：`MoveCommand` 裁剪未使用字段（`target_pos_name`、`target_pos_type`、`time`、`posidtype`、`configuration`、`spin`），`target_pos_value` 改为 `float64[14]`；驱动按 SDK 默认语义硬编码（`PosType::data`、各整型 0）
- **破坏性变更**：`JointDynamics` / `JointThermal` 诊断数组改为定长（本体 7、外部轴 5），力矩字段 `int32[]` → `float64[7/5]`；子查询失败或元素缺失时填 `quiet_NaN()`，消费方改用 `std::isnan()` 判定，不再用空数组
- tl_driver：回调组 13 → 7（短服务合并为 `service_group_`、删除 `timer_group_` 与状态流看门狗组），执行器线程数参数化 `executor_threads`（默认 `max(4, min(hardware_concurrency, 8))`，范围 1–64）
- tl_driver：`RobotStateFrameData` / `ArmClient::StateFrame` 改为 `std::array<double, 7>` + 有效长度，消除每帧 vector 分配；状态流 fps 日志由 INFO 降为 DEBUG
- tl_driver：`arm_joints` 数量上限 8 → 7，与 7000 状态帧固定 7 轴、诊断消息定长 7 保持一致
- tl_driver：错误/告警异步回调只在 6001 主端口注册，7000 端口仅注册机器人状态推送
- tl_driver：力矩单位统一为**额定扭矩千分之一（‰）**，`JointDynamics.motor_torque` / `motor_torque_sync` 注释、说明书与单位对照表同步；±1000 对应 ±100% 额定扭矩，不是 N·m 也不是 %
- **行为变更**：`/joint_states`、`/tcp_pose` 改由 7000 端口机器人状态帧通知的独立发布线程发布，不再经过 100 Hz 定时器；6001 端口的同步查询不再阻塞位姿话题（实机基线：100 Hz 话题仅 58–78 Hz，最大间隔 0.41 s）
- **行为变更**：`/arm_status` 的运行状态查询由 100 Hz 降到 10 Hz 并缓存，100 Hz 定时器只发布缓存（`stamp` 为采样时刻）；首次查询成功前不发布该话题，连续 3 次查询失败后停止发布，避免长期冻结在最后一次状态；新增 `status_group_` 回调组
- **行为变更**：stream 模式下 `publish_rate` 只控制 `/arm_status` 与回退轮询上限；`/joint_states`、`/tcp_pose` 频率由 7000 帧率决定，消息 `stamp` 改为帧接收时刻
- **变更**：`joint_thermal_rate` 默认值 0.5 → 1.0 Hz
- tl_driver：`ArmClient` 在状态回调内按通道统计帧率，每 5 s 输出一次 INFO，便于确认 ACS/MCS 实际推送频率
- **行为变更**：`/tl_driver/get_robot_state` 不再调用 SDK 或等待状态帧，`position=0/1` 返回最近缓存报文；缓存超过 3×`state_stream_interval_ms` 未更新返回 `"No fresh cached state"`，`state_source=poll` 返回 `"State stream disabled"`，`stop=true` 返回 `success=false, "State stream is managed internally"`，`position` 非 0/1 返回 `"Unsupported position"`
- tl_driver：服务回调组按域拆分（session/motion/transform/config/io/state），`get_robot_state` 因等待状态帧（最长可达 61 s）单独成组，消除单次慢调用冻结其余服务的队头阻塞（架构评审 P1-1）
- tl_driver：`get_robot_state` 增加入参校验——`channel` 限 1–9、`mode` 限 0/1、`mode=1` 时 `interval` 限 10–60000 ms；`stop=true` 只停止持续推送并立即返回，不再白等 5 s 超时
- tl_driver：`/tl_driver/get_pos_reachable` 响应新增 `bool reachable`，`success` 改为表示查询本身是否成功；`pos` 长度必须为 14（接口变更，旧客户端需同步）
- tl_driver：SDK 状态帧与错误/告警日志改走 rclcpp（默认 1 s 节流），不再直接写 stdout，`ros2 launch` 可按级别过滤
- tl_driver：`/joint_states`、`/tcp_pose`、`/arm_status` 发布路径复用消息与缓冲，消除 100 Hz 周期内的重复分配；ServoJ 逐帧日志降为 DEBUG/每秒一条，状态读取失败改为 5 s WARN 节流，避免高频日志拖慢控制线程
- tl_driver：`ArmSession` 会话状态改为原子类型，`fd()` / `fd_aux()` 返回一次性快照并断言 `fd > 0`，状态发布与多 SDK 调用路径复用同一快照（P0-2 剩余项）
- tl_example：6 个示例（`ex_digital_io` / `ex_info_query` / `ex_move_control` / `ex_servoj` / `ex_teach_control` / `medical_demo`）删除 connect/disconnect 客户端与状态机步骤，依赖驱动启动自动连接
- tl_teleop_f710：ServoJ 初始化状态机删除 connect 步骤并重排状态编号；仿真模式完成态由 6 改为 5
- tl_teleop：`get_rpy2quat` 改为本地数学转换，不再依赖驱动服务
- tl_example / `test_all_interfaces.py`：同步移除已下线服务的调用；说明书删除对应章节，章节号保持不变以避免破坏既有引用
- **破坏性变更**：全部 ROS 接口统一为 REP 103 单位——关节角 rad、笛卡尔位置 m、线速度 m/s、关节速度 rad/s；控制器 / SDK 的 mm / 度 / % 由 `tl_driver` 在边界换算。受影响接口：`MoveCommand`（关节 rad、位置 m、MOVL 速度 m/s）、`/tl_driver/set_servoj_pos`（rad）、`ServolMove`（m、step m）、`CartesianPose`（`SetUserCoord` 改 m）、`ToolParam`（m、rad）、`RobotDHParam`（rad、m）、`RobotJointParam`（rad、rad/s、rad/s²）、`OpenServoJ`（rad/s 系列）、`CoordTransform`（rad、m）、`GetCurrentLineJointSpeed`（m/s、rad/s）。`get_pos_reachable` 的 14 维协议包保留控制器 mm + 单位标志位口径
- tl_hardware：`write()` 直接发布 rad，`servoj_vmax/amax/jmax` 改用 rad 默认值（等价原 30/100/500 度制）
- tl_teleop / tl_teleop_f710 / tl_example：内部计算与发布统一 rad / m，配置参数保留度制并在读取时换算；`tl_teleop` 的 `max_pos_delta_mm` 更名为 `max_pos_delta_m`（默认 0.3 m）

### 移除

- **破坏性变更**：删除 `state_source` 参数与 `poll` 回退路径；7000 状态流无帧时 `/joint_states`、`/tcp_pose` 停更，需重启驱动恢复
- **破坏性变更**：删除 `publish_rate` 参数；`/arm_status` 改为每次 10 Hz 运行状态查询成功后直接发布，不再由独立定时器重复发布缓存
- tl_driver：删除 1 Hz 状态流看门狗（回调组 8 → 7）；状态流改在上下电与模式切换完成后启动，任一通道请求失败即启动失败；运行期控制器停推后需重启驱动恢复
- **破坏性变更**：删除 `/tl_driver/track_playback` 服务与 `tl_ros2_interface/srv/TrackPlayback.srv`（服务数 36 → 35），轨迹回放统一走 `/tl_driver/play_track` action（校验、互斥、超时、进度反馈）
- **破坏性变更**：移除 `/tl_driver/moveJ`、`/tl_driver/moveL` 话题订阅（订阅数 3 → 1），一次性运动统一走 `move_joint` / `move_linear` action；`tl_example` 的 `ex_move_control`、`medical_demo` 迁移到 action
- **破坏性变更**：查询类接口统一话题化，`tl_driver` 服务数 45 → 36。删除 `/tl_driver/get_speed`（改读 `/arm_status.speed` / `speed_valid`，1 Hz 缓存）、`get_robot_state`（改读 `/joint_states`、`/tcp_pose`、`/arm_status`）、`get_joint_temperature` / `get_joint_voltage`（改读 `/tl_driver/joint_thermal`）、`get_motor_current`（改读 `/tl_driver/joint_dynamics`）、`get_current_motor_torque` / `get_current_line_joint_speed`（改读 `/tl_driver/joint_dynamics`）、`get_joint_software_version`（改为启动日志逐轴打印，查询失败仅告警）、`set_robot_joint_param`
- **破坏性变更**：删除 `/tl_driver/io_state` 话题与 `IoState.msg`（发布数 6 → 5，msg 14 → 11）；数字 IO 读写统一走 `get_digital_input_output` / `set_digital_output` 服务
- **破坏性变更**：tl_driver 移除 `/tl_driver/connect_arm` 与 `/tl_driver/disconnect_arm` 服务，服务数量 47 → 45（架构评审 D-10）。连接只在 `DriverNode::init()`（`spin()` 之前）建立，断开只在 `~DriverNode()`（`spin()` 返回后）执行；控制器掉线后的恢复方式为重启驱动节点
- **破坏性变更**：移除 ServoL 功能——删除 `/tl_driver/set_servol_pos` 话题与 `tl_ros2_interface/msg/ServolMove`；`tl_driver` 订阅数 4→3、接口包 msg 12→11。笛卡尔直线伺服改由消费方本地 IK 后经 `/tl_driver/set_servoj_pos` 下发
- **破坏性变更**：tl_driver 移除 18 个不属于 ROS 驱动职责的服务，服务数量 65 → 47。移除范围：纯数学变换（`get_quat2rpy` / `get_rpy2quat` / `get_rpy2r` / `get_tr2r` / `get_r2tr`）、控制器作业文件（`get_all_job_filename` / `job_run` / `job_delete` / `job_insert_moveJ` / `job_insert_moveL` / `job_insert_imove` / `job_insert_moveC`）、全局路点（`get_global_pos` / `set_global_pos`）、`get_nexmotion_lib_version`、`set_dh_param`、`restore_default_dh_param`、`log_download`。`tl_ros2_interface` 中的 srv 定义暂保留，供外部工具按需引用

### 文档

- 文档：接口说明书新增 9.7/9.8 章节与接口矩阵条目，接口包 README 新增 5.30/5.31 章节；补注「开启力引导拖拽需先 `set_drag_mode(1)` 再 `set_teach_type(1)`，顺序不可颠倒」
- 文档：接口说明书、接口包 README、单位对照表、测试清单与 `ex_info_query` 示例同步；服务数 35 → 38，发布数 5 → 7
- 文档：说明书补充章节编号缺口说明、接口总矩阵（16.1）与移除清单（16.2）
- 文档：`tl_driver服务与话题说明书.md` 更名 `tl_driver接口说明书.md`；解散第 16 章，状态流与回滚参数并入 15.4、诊断话题说明并入 4.8/4.10、运动 Action 并入 7.1/7.2；第 7 章更名「运动控制接口」并删除 MoveJ/MoveL 话题章节
- 文档/测试：同步删除 ServoL 章节、单位表、接口测试与未使用导入；架构评审文档记录移除结论
- tl_ros2_interface：msg / srv 字段注释与 `README.md` 同步新单位；新增 `src/tl_driver/doc/tl_driver单位对照表.md`，说明书升至 V1.8
- tl_ros2_interface：12 个 msg 头部标注用途（话题载荷 / 仅作 srv 嵌套参数 / 未接线）并在 README 补分类说明，避免把只作服务参数的结构误读为话题接口（`d29b9f1`）

### 工程

- tl_driver 测试：新增 `test_units.cpp`，更新 `test_msg_convert.cpp` 覆盖 rad/m 转换
- tl_driver：专有库更新到 V3.1.0（`lib/arm`、`lib/x86` 的 `libtl_host.so` 与 `lib/include/` 下 14 个 API 头），`README.md`、`AGENTS.md` 中的版本标注同步订正为 V3.1.0（`87a456e`）
- tl_teleop：PXREA 状态回调由逐帧 JSON 打印改为每 100 帧输出一次平均帧率，避免日志刷屏（`e60f924`）

## [3.0.0] - 2026-09-02

### 新增

- tl_example 示例程序：数字 IO、信息查询、运动控制、队列运动、ServoJ、示教控制及医疗/实验室 moveL 队列示例（`b74b1e0`）
- `fk_workspace.py` 支持 `--arm-type` 指定臂型，覆盖全部 14 种型号，图表标题与输出文件名随臂型联动（`3b62410`）

### 修复

- tl_driver 专有库更新到 V3.0.2，修复控制器返回角度而非弧度的问题（`4b5dff0`）
- 清除 tl_driver 全部编译警告：SDK 弃用 int 接口迁移到枚举重载（RobotMode/ServoState/Coord/DragMode/IoLevel/RunState），SDK 返回值统一为 `Result` 类型（纯类型收紧，行为不变）（`8dca93f`）
- 修复 tl_example 构建失败：移除已删除的 ex_driver_quick_test 目标，ex_info_query 的 DH 参数打印适配新标准 DH 消息（`b4ad6ca`）

### 变更

- 全部功能包 `cmake_minimum_required` 统一升级到 3.16（`923080a`）
- 统一全部 14 种臂型默认通讯 IP 为 `192.168.1.13`（tl_tcb610v 配置同步更新）（`ffe0a3d`）
- 所有 tl_driver launch 文件新增 `arm_ip` 参数，启动时可覆盖默认 IP（优先于 config 文件）（`ffe0a3d`）
- 迁移接口测试脚本到 `tl_driver/test`，清理旧测试（`b0c5057`）
- 取消注释并测试全部接口（跳过危险与运动接口）（`0c00b3e`）
- 重新提交 `tl_driver.cpp`（`f9bcc3a`）
- tl_driver SDK 更新到 V3.0 版本（`2f8ac51`）
- tl_driver 补充遗漏的接口（`16980c7`）
- tl_driver 调整部分接口调用（`2930bd0`）
- 修复 `get/set_dh_param`，适配新 SDK 标准 DH 参数（`dda23c0`）

### 文档

- 新增 tl_driver ROS2 接口全面测试文档（`7d6ca97`）

### 工程

- 忽略 hetest 测试文件（`dd71277`）
## [2.0.0] - 2026-08-21

### 新增

- f710 手柄遥操作功能包，支持 Gazebo 仿真遥操作及 6 轴、7 轴实体机械臂遥操作（`3f86c43`）
- tl_hardware 功能包（`8932fa0`），真实硬件接口支持并集成 servoj 控制服务（`8d0989e`），优化硬件接口性能并改进关节状态处理（`29da8e1`）
- 基于 servoj 的 servol 节点（`994f363`）
- MoveIt2 控制真实机械臂完成所有型号适配（`9ae0401`）
- 六轴遥操作适配（`87a930b`）
- 示例程序（`5e2519b`）
- TCB705 机械臂工作空间测量工具（`0a46541`）
- 控制循环性能计时功能（`5dd1fa4`）
- `GetCurrentMode` 服务，支持查询机械臂当前模式（`4b41369`）
- `/tl_driver/get_current_motor_torque` 与 `/tl_driver/get_current_line_joint_speed` 两个服务（`8bf9588`）
- tl_driver 新增 14 个独立 launch 文件（每种臂型一个），替代参数选择配置方式（`794ab48`）
- tl_driver 增加 ARM 平台支持（`0e4a536`）
- 605/610 系列 MoveIt2 + Gazebo 仿真（`f8657b6`）、705 系列（`82dd2ce`）、tcb710v、tcb710 仿真（`dd59d39`）
- Apache License 2.0（`8f4375b`）
- AGENTS.md 工作空间说明与手眼标定说明文档（`77af61a`）

### 修复

- `power_on` 各伺服状态下电逻辑（`1ce6ad6`）
- ros2_control Xacro YAML 加载函数调用：`load_yaml` → `xacro.load_yaml`（`e38e1ae`）
- 改为直接调用 SDK，逆解问题解决（`1b06d73`）
- tl_driver/lib 的动态库链接问题（`80cf401`、`fa77577`；`5443547` 曾回退）
- package.xml 补充 tl_ros2_interface 依赖声明（`56fb609`）
- 将 `T_tool_camera` 重命名为 `T_camera_tool` 以匹配实际变换方向（`fac0a78`）
- 移除硬编码路径，改为代码自动推导，提高可移植性（`dbf8ca5`）
- 统一 6 轴系列 gazebo_moveit_demo\* launch 文件名（去掉 tl 前缀）与 7 轴系列（`38c7428`）

### 变更

- tl_teleop 异步 IK + 控制循环实时性优化（`5aa2b12`）
- tl_teleop_f710 全面重构 C++ 遥操作节点，修复多项 Bug（`ea31815`）
- tl_teleop_f710 从 servol 改为 servoj 并修复 bug（`7efda43`）
- 遥操作用 ROS2 接口重构（`c601013`）
- tl_driver 使用回调组重构（`d564be7`）
- 定时器回调组多线程执行方式改为互斥（`4757255`）
- 优化上电时序（`a26e7d8`）
- tl_teleop 优化资源清理和退出顺序（`f11e958`）
- tl_driver 初始化上电后添加 2 s 延时（`6c0ff29`）
- tl_driver/lib 规范命名（`2af8842`）
- control_node.py 用 ROS2 接口重写（`9c4b7b2`）
- tl_vision calib_node.py 使用封装的 ROS2 接口重构（`ddfbc26`）
- tl_description 更新模型文件，同步变更 tl_gazebo 与 tl_moveit2 模型调用路径（`d704a2e`）
- tl_description 每种类型机械臂分别添加对应 launch 文件（`34193d8`）
- tl_vision 更新 launch 文件，control_node 与 calib_node 依赖 tl_driver（`6a72fd9`）
- 统一 cpp/python 格式化规则并添加到 githook（`2a6c984`）
- 补充注释（`daef348`）

### 移除

- 从远程仓库删除 tl_vision 功能包（`a58d072`）

### 文档

- 新增 tl_teleop README（`da562c9`）
- 更新 tl_teleop README（`1cc7217`）
- 新增 tl_teleop_f710 Readme（`d14c830`），更新 tl_teleop_f710 Readme（`9a896b4`）
- 更新 tl_driver 服务与话题说明书（`fc8bdda`、`24821f0`、`bc91dc9`）
- 完善 MoveIt2 控制真实机械臂的相关文档（`1a68afe`）
- 添加 tl_gazebo README（`906455a`）
- 添加 tl_moveit2_config 文档（`080eb3b`）
- 更新手眼标定说明文档（`1b564d1`），并移动至 `src/tl_vision/README.md`（`cc11ca8`）
- 按功能分类服务与话题，将简短功能描述改为详细描述（`372e118`）
- AGENTS.md 增加命名规范（`95c6929`）
- 更新 README.md（`8623d99`、`70151d5`）及各功能包文档（`6b216fb`、`f9e79e3`、`78c0e76`、`85f8ee3`、`ff855c9`、`ef5fa18`）

### 工程

- 更新 .gitignore（`16624b1`、`4c2c577`、`b9c163f`）
- 更新 AGENT.md（`4687476`）
- 更新 gitnexus 配置（`c4b779f`）

---

**备注**：
- `a9139ac`（保存工作）为临时保存，已被 `f0cb692`（Revert "保存工作"）回退，未计入本版本。
- `829c416`（Merge PR #3 from tlibot-cn/dev）为合并提交，无独立用户可见变更。
- 标签 `V2.0.0` 指向 `1ce6ad6`（2026-08-21），master 分支 tip；tag 之后的分支提交记入 `[3.0.0]`。
- 当前发版分支为 `release`，历史经重放后部分提交哈希与旧 master 线不同，`[3.0.0]` 内哈希均以 `release` 分支实际提交为准。
