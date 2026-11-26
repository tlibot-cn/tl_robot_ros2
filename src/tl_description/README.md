<div align="center">

# 天链机器人tl_description使用说明书

</div>

## 目录
* 1.[tl_description功能包说明](#tl_description功能包说明)
* 2.[tl_description功能包使用](#tl_description功能包使用)
* 3.[tl_description功能包架构说明](#tl_description功能包架构说明)
* 4.[tl_description功能包话题说明](#tl_description功能包话题说明)

## tl_description功能包说明
tl_description功能包为显示机器人模型和TF变换的功能包，通过该功能包，我们可以实现电脑中的虚拟机械臂与现实中的实际机械臂的联动的效果。
* 1.功能包使用。
* 2.功能包架构说明。
* 3.功能包话题说明。
通过这三部分内容的介绍可以帮助大家：
* 1.了解该功能包的使用。
* 2.熟悉功能包中的文件构成及作用。
* 3.熟悉功能包相关的话题，方便开发和使用
## tl_description功能包使用
配置环境后我们可以通过以下命令直接启动节点，运行tl_description功能包。tl_description提供两种启动方式：

**方式一：通用启动（推荐开发调试使用）**

通过 `tl_description.launch.py` 传入 `arm_type` 参数，适用于快速切换不同臂型：
```
ros2 launch tl_description tl_description.launch.py arm_type:=<arm_type> use_sim:=<use_sim>
```

**方式二：快捷启动（推荐日常使用）**

每种臂型都有对应的专用 launch 文件，无需传参，直接启动：

| 臂型 | 启动命令 |
|------|----------|
| TCB605 | `ros2 launch tl_description tcb605_description.launch.py` |
| TCB605F | `ros2 launch tl_description tcb605f_description.launch.py` |
| TCB605L | `ros2 launch tl_description tcb605l_description.launch.py` |
| TCB605LF | `ros2 launch tl_description tcb605lf_description.launch.py` |
| TCB605LV | `ros2 launch tl_description tcb605lv_description.launch.py` |
| TCB605LVF | `ros2 launch tl_description tcb605lvf_description.launch.py` |
| TCB605V | `ros2 launch tl_description tcb605v_description.launch.py` |
| TCB605VF | `ros2 launch tl_description tcb605vf_description.launch.py` |
| TCB610 | `ros2 launch tl_description tcb610_description.launch.py` |
| TCB610F | `ros2 launch tl_description tcb610f_description.launch.py` |
| TCB610V | `ros2 launch tl_description tcb610v_description.launch.py` |
| TCB610VF | `ros2 launch tl_description tcb610vf_description.launch.py` |
| TCB705 | `ros2 launch tl_description tcb705_description.launch.py` |
| TCB705F | `ros2 launch tl_description tcb705f_description.launch.py` |
| TCB705L | `ros2 launch tl_description tcb705l_description.launch.py` |
| TCB705LF | `ros2 launch tl_description tcb705lf_description.launch.py` |
| TCB705LV | `ros2 launch tl_description tcb705lv_description.launch.py` |
| TCB705LVF | `ros2 launch tl_description tcb705lvf_description.launch.py` |
| TCB705V | `ros2 launch tl_description tcb705v_description.launch.py` |
| TCB705VF | `ros2 launch tl_description tcb705vf_description.launch.py` |
| TCB710 | `ros2 launch tl_description tcb710_description.launch.py` |
| TCB710F | `ros2 launch tl_description tcb710f_description.launch.py` |
| TCB710V | `ros2 launch tl_description tcb710v_description.launch.py` |
| TCB710VF | `ros2 launch tl_description tcb710vf_description.launch.py` |

> 以下文档示例均以 **TCB605** 为例进行说明，其他臂型操作方式相同。

`use_sim` 参数（默认 `false`）控制是否启用仿真模式。当进行仿真控制时，`use_sim` 设置为 `true`，此时 `joint_state_publisher_gui` 节点会发布关节状态话题 `/joint_states` 并生成 GUI 滑动条，通过拖动滑动条可以手动控制每个关节的角度或位置，例如 tcb605 机械臂的仿真启动命令:
```
ros2 launch tl_description tcb605_description.launch.py use_sim:=true
```
节点启动成功后，将弹出以下画面，通过拖动滑动条可以控制每个关节的角度:
<div align="center">

![image](doc/tl_description.png)  

</div>

当进行真实机械臂控制时，`use_sim` 设置为 `false`（默认值），此时节点需要订阅 `/joint_states` 话题计算机器人各连杆的 tf 变换，否则 RViz2 中无法正常显示机械臂模型运动，因此需要启动 tl_driver 功能包提供 `/joint_states` 话题输入，首先启动 tl_driver 功能包（以 TCB605 为例）:
```
ros2 launch tl_driver tl_tcb605_driver.launch.py
```
然后再启动 tl_description:
```
ros2 launch tl_description tcb605_description.launch.py
```
节点启动成功后，控制真实机械臂时，Rviz2 中的机械臂模型会进行对应角度的运动。

## tl_description功能包架构说明
## 功能包文件总览
```
├── CMakeLists.txt                           # 编译规则文件
├── config                                   # 关节名称配置（24 款，每型号一个 YAML）
│   ├── joint_names_tcb605.yaml
│   ├── joint_names_tcb605f.yaml
│   ├── joint_names_tcb605l.yaml
│   ├── joint_names_tcb605lv.yaml
│   ├── joint_names_tcb605v.yaml
│   ├── joint_names_tcb610.yaml
│   ├── joint_names_tcb610v.yaml
│   ├── joint_names_tcb705.yaml
│   ├── joint_names_tcb705f.yaml
│   ├── joint_names_tcb705l.yaml
│   ├── joint_names_tcb705lv.yaml
│   ├── joint_names_tcb705v.yaml
│   ├── joint_names_tcb710.yaml
│   └── joint_names_tcb710v.yaml
├── doc                                      # 辅助文档、图片文件
│   └── tl_description.png
├── launch                                   # 启动文件（24 款 + 1 个通用）
│   ├── tl_description.launch.py             # 通用启动（需传 arm_type 参数）
│   └── <arm_type>_description.launch.py     # 例：tcb605_description.launch.py
├── meshes                                   # 模型文件
│   ├── tcb605                            # tcb605机械臂模型文件
│   │   ├── link0.STL
│   │   ├── link1.STL
│   │   ├── link2.STL
│   │   ├── link3.STL
│   │   ├── link4.STL
│   │   ├── link5.STL
│   │   └── link6.STL
│   ├── tcb605f                           # tcb605f机械臂模型文件
│   │   ├── link0.STL
│   │   ├── link1.STL
│   │   ├── link2.STL
│   │   ├── link3.STL
│   │   ├── link4.STL
│   │   ├── link5.STL
│   │   └── link6.STL
│   ├── tcb605l                           # tcb605l机械臂模型文件
│   │   ├── link0.STL
│   │   ├── link1.STL
│   │   ├── link2.STL
│   │   ├── link3.STL
│   │   ├── link4.STL
│   │   ├── link5.STL
│   │   └── link6.STL
│   ├── tcb605lv                          # tcb605lv机械臂模型文件
│   │   ├── camera_link.STL
│   │   ├── link0.STL
│   │   ├── link1.STL
│   │   ├── link2.STL
│   │   ├── link3.STL
│   │   ├── link4.STL
│   │   ├── link5.STL
│   │   └── link6.STL
│   ├── tcb605v                           # tcb605v机械臂模型文件
│   │   ├── camera_link.STL
│   │   ├── link0.STL
│   │   ├── link1.STL
│   │   ├── link2.STL
│   │   ├── link3.STL
│   │   ├── link4.STL
│   │   ├── link5.STL
│   │   └── link6.STL
│   ├── tcb610                            # tcb610机械臂模型文件
│   │   ├── link0.STL
│   │   ├── link1.STL
│   │   ├── link2.STL
│   │   ├── link3.STL
│   │   ├── link4.STL
│   │   ├── link5.STL
│   │   └── link6.STL
│   ├── tcb610v                           # tcb610v机械臂模型文件
│   │   ├── camera_link.STL
│   │   ├── link0.STL
│   │   ├── link1.STL
│   │   ├── link2.STL
│   │   ├── link3.STL
│   │   ├── link4.STL
│   │   ├── link5.STL
│   │   └── link6.STL
│   ├── tcb705                            # tcb705机械臂模型文件
│   │   ├── link0.STL
│   │   ├── link1.STL
│   │   ├── link2.STL
│   │   ├── link3.STL
│   │   ├── link4.STL
│   │   ├── link5.STL
│   │   ├── link6.STL
│   │   └── link7.STL
│   ├── tcb705f                           # tcb705f机械臂模型文件
│   │   ├── link0.STL
│   │   ├── link1.STL
│   │   ├── link2.STL
│   │   ├── link3.STL
│   │   ├── link4.STL
│   │   ├── link5.STL
│   │   ├── link6.STL
│   │   └── link7.STL
│   ├── tcb705l                           # tcb705l机械臂模型文件
│   │   ├── link0.STL
│   │   ├── link1.STL
│   │   ├── link2.STL
│   │   ├── link3.STL
│   │   ├── link4.STL
│   │   ├── link5.STL
│   │   ├── link6.STL
│   │   └── link7.STL
│   ├── tcb705lv                          # tcb705lv机械臂模型文件
│   │   ├── camera_link.STL
│   │   ├── link0.STL
│   │   ├── link1.STL
│   │   ├── link2.STL
│   │   ├── link3.STL
│   │   ├── link4.STL
│   │   ├── link5.STL
│   │   ├── link6.STL
│   │   └── link7.STL
│   ├── tcb705v                           # tcb705v机械臂模型文件
│   │   ├── camera_link.STL
│   │   ├── link0.STL
│   │   ├── link1.STL
│   │   ├── link2.STL
│   │   ├── link3.STL
│   │   ├── link4.STL
│   │   ├── link5.STL
│   │   ├── link6.STL
│   │   └── link7.STL
│   ├── tcb710                            # tcb710机械臂模型文件
│   │   ├── link0.STL
│   │   ├── link1.STL
│   │   ├── link2.STL
│   │   ├── link3.STL
│   │   ├── link4.STL
│   │   ├── link5.STL
│   │   ├── link6.STL
│   │   └── link7.STL
│   └── tcb710v                           # tcb710v机械臂模型文件
│       ├── camera_link.STL
│       ├── link0.STL
│       ├── link1.STL
│       ├── link2.STL
│       ├── link3.STL
│       ├── link4.STL
│       ├── link5.STL
│       ├── link6.STL
│       └── link7.STL
├── package.xml                              # 依赖说明文件
├── README.md                                # 说明文档
├── rviz                                     # rviz2配置文件
│   ├── tcb605f.rviz
│   ├── tcb605l.rviz
│   ├── tcb605lv.rviz
│   ├── tcb605.rviz
│   ├── tcb605v.rviz
│   ├── tcb610.rviz
│   ├── tcb610v.rviz
│   ├── tcb705f.rviz
│   ├── tcb705l.rviz
│   ├── tcb705lv.rviz
│   ├── tcb705.rviz
│   ├── tcb705v.rviz
│   ├── tcb710.rviz
│   └── tcb710v.rviz
└── urdf                                     # urdf描述文件
    ├── tcb605.csv
    ├── tcb605.urdf                       # tcb605机械臂urdf描述文件
    ├── tcb605f.csv
    ├── tcb605f.urdf                      # tcb605f机械臂urdf描述文件
    ├── tcb605l.csv
    ├── tcb605l.urdf                      # tcb605l机械臂urdf描述文件
    ├── tcb605lv.csv
    ├── tcb605lv.urdf                     # tcb605lv机械臂urdf描述文件
    ├── tcb605v.csv 
    ├── tcb605v.urdf                      # tcb605v机械臂urdf描述文件
    ├── tcb610.csv
    ├── tcb610.urdf                       # tcb610机械臂urdf描述文件     
    ├── tcb610v.csv
    ├── tcb610v.urdf                      # tcb610v机械臂urdf描述文件 
    ├── tcb705.csv
    ├── tcb705.urdf                       # tcb705机械臂urdf描述文件 
    ├── tcb705f.csv
    ├── tcb705f.urdf                      # tcb705f机械臂urdf描述文件
    ├── tcb705l.csv
    ├── tcb705l.urdf                      # tcb705l机械臂urdf描述文件
    ├── tcb705lv.csv
    ├── tcb705lv.urdf                     # tcb705lv机械臂urdf描述文件
    ├── tcb705v.csv
    ├── tcb705v.urdf                      # tcb705v机械臂urdf描述文件
    ├── tcb710.csv
    ├── tcb710.urdf                       # tcb710机械臂urdf描述文件
    ├── tcb710v.csv
    └── tcb710v.urdf                      # tcb710v机械臂urdf描述文件
```
> `config` / `launch` / `meshes` / `rviz` / `urdf` 五类文件按 `<arm_type>` 一一对应，共 **24 套**。
> 上面的目录树以其中 14 款为例，其余 10 款结构完全相同：
> `tcb605lf`、`tcb605lvf`、`tcb605vf`、`tcb610f`、`tcb610vf`、`tcb705lf`、`tcb705lvf`、`tcb705vf`、`tcb710f`、`tcb710vf`。
> 6 轴型号为 `link0.STL`~`link6.STL`，7 轴型号再加 `link7.STL`，带 `V`（视觉）的型号再加 `camera_link.STL`。

## 新增臂型的模型规范

从 SolidWorks 的 URDF Exporter 导出模型后，必须按以下约定整理，否则 RViz / MoveIt2 / Gazebo 都加载不出来：

| 项 | 约定 | 典型错误 |
|---|---|---|
| `<arm_type>` | 全小写、无短横：`TCB605L-VF` → `tcb605lvf` | 大写、带 `-` |
| 文件名 | `urdf/<arm_type>.urdf` / `urdf/<arm_type>.csv` | `TCB605-VF.urdf` |
| `package://` 前缀 | `package://tl_description/meshes/<arm_type>/` | `package://TCB605(URDF模型)/meshes/...`（ROS 无法解析） |
| `robot name` | `tl_<arm_type>`（与 SRDF / Gazebo / MoveIt2 一致） | `TCB605(URDF模型)`、`tcb605`（MoveIt 会告警） |
| link 名 | `link0`~`link6`（7 轴再加 `link7`），全小写 | 加长款导出成 `Link1`~`Link7` |
| 相机 link | `camera_link` + fixed 关节 `camera_joint` | `camera_Link` |
| mesh 文件名 | 文件名主体全小写，扩展名保持 `.STL` | `Link1.STL`、`camera_Link.STL` |
| 非标准标签 | 删除 SolidWorks 附加的 `<mujoco>` 块 | — |

每个新臂型还需要在五层同步补齐文件：

1. **`tl_description`**：`meshes/<arm_type>/`、`rviz/<arm_type>.rviz`、`config/joint_names_<arm_type>.yaml`、`launch/<arm_type>_description.launch.py`，并在 `tl_description.launch.py` 的 `configs` 与 `choices` 中注册。
2. **`tl_driver`**：`config/tl_<arm_type>_config.yaml`（`arm_type` 用大写如 `TCB605LVF`，`arm_joints` 按轴数列 `joint1`~`jointN`）、`launch/tl_<arm_type>_driver.launch.py`，并在 `tl_driver.launch.py` 的 `configs` 与 `choices` 中注册。
3. **`tl_moveit2_config`**：新建 `tl_<arm_type>_config/` 包，可复制同轴数、同相机状态的现有包改名（6 轴无相机 / 6 轴带相机 / 7 轴无相机 / 7 轴带相机 四种基底）。
4. **`tl_gazebo`**：`config/gazebo_<arm_type>_description.urdf.xacro` + `launch/gazebo_<arm_type>_demo.launch.py`。
5. **`tl_bringup`**：`launch/tl_<arm_type>_bringup.launch.py`。

> 新 MoveIt2 包的 SRDF 若由同系列模板复制而来，必须重算自碰撞矩阵并补齐缺失的「永不碰撞」对（缺了不会报错，但会让碰撞检测多算、个别构型误报）：
>
> ```bash
> ros2 run moveit_setup_assistant collisions_updater \
>   --config-pkg <pkg_share> --urdf <urdf> --srdf <srdf> \
>   --output /tmp/new.srdf --default --always --keep --trials 20000
> ```
>
> 对比输出与现有 SRDF 的 `disable_collisions` 行即可得到缺失项。

## tl_description功能包话题说明
如下为该功能包的话题说明。  
```
  Subscribers:
    /joint_states: sensor_msgs/msg/JointState
    /parameter_events: rcl_interfaces/msg/ParameterEvent
  Publishers:
    /parameter_events: rcl_interfaces/msg/ParameterEvent
    /robot_description: std_msgs/msg/String
    /rosout: rcl_interfaces/msg/Log
    /tf: tf2_msgs/msg/TFMessage
    /tf_static: tf2_msgs/msg/TFMessage
  Service Servers:
    /robot_state_publisher/describe_parameters: rcl_interfaces/srv/DescribeParameters
    /robot_state_publisher/get_parameter_types: rcl_interfaces/srv/GetParameterTypes
    /robot_state_publisher/get_parameters: rcl_interfaces/srv/GetParameters
    /robot_state_publisher/list_parameters: rcl_interfaces/srv/ListParameters
    /robot_state_publisher/set_parameters: rcl_interfaces/srv/SetParameters
    /robot_state_publisher/set_parameters_atomically: rcl_interfaces/srv/SetParametersAtomically
  Service Clients:

  Action Servers:

  Action Clients:
```
主要关注以下几个话题。
Subscribers:代表其订阅的话题，其中的/joint_states代表机械臂当前的状态，当进行仿真时/joint_state_publisher_gui
会发布该话题， 通过GUI滑动条可以控制机械臂，当控制真实机械臂时，tl_driver功能包运行时会发布该话题，这样Rviz2中的模型就会根据实际的机械臂状态进行运动。
Publishers:代表其当前发布的话题，其最主要发布的话题为/tf和/tf_static，这两个话题描述了机械臂关节与关节之间的坐标变换关系，也就是TF变换。
剩余话题和服务使用场景较少，可自行了解。