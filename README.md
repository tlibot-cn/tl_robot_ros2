# 天链机器人 ROS2 机械臂工作空间

TL 系列机械臂 ROS2 接口与功能包集 — 四川天链机器人股份有限公司

## 环境要求

- Ubuntu 22.04
- ROS2 Humble
- 控制器版本 2403

## 支持机械臂型号

共 **24 款**，结构上只有「轴数」与「是否带相机」两个维度会影响建模：

- **6 轴系列（12 款）**：TCB605、TCB605F、TCB605L、TCB605LF、TCB605LV、TCB605LVF、TCB605V、TCB605VF、TCB610、TCB610F、TCB610V、TCB610VF
- **7 轴系列（12 款）**：TCB705、TCB705F、TCB705L、TCB705LF、TCB705LV、TCB705LVF、TCB705V、TCB705VF、TCB710、TCB710F、TCB710V、TCB710VF
- 命名规则：`TCB` + 负载能力（05=5kg, 10=10kg）+ 后缀，后缀可组合——`F`=力控、`L`=加长、`V`=视觉（带 `camera_link`）
- 机型名统一写作大写并用 `-` 分隔后缀（如 `TCB605L-VF`），在 ROS 侧一律转成小写无短横的 `arm_type`（如 `tcb605lvf`）

## 版本选择（V2 / V3）

本仓库同时维护两条产品线，V2 与 V3 **互不兼容**。选哪个版本只取决于机械臂配套的示教器类型，装错版本会导致接口、单位与控制器行为不匹配：

| 版本 | 适用机械臂 | 对应分支 / 标签 | 预编译 SDK | 单位口径 |
| :--: | :-- | :-- | :-- | :-- |
| **V2** | 老 PC 示教器机型 | `V2` 分支（最新 `V2.0.1`） | V3.0 之前的版本 | 笛卡尔位置 mm、姿态 rad、关节角（度） |
| **V3** | 新版 Web 示教器机型 | `master`（稳定）/ `dev`（开发），最新 `V3.2.0` | V3.2.0 | REP 103：m / rad |

- 不确定机型属于哪一版：看控制器上运行的是 PC 客户端（V2）还是浏览器网页版示教器（V3）。
- 两版的 API 头文件、服务/话题集合与单位口径都不同，**不可混用**；机械臂升级为 Web 示教器后，需整体切换到 V3。
- 本文其余章节默认按 **V3** 描述；使用 V2 时先 `git checkout V2` 再编译，接口说明以 V2 分支内的文档为准。

## 搭建环境

### 安装 ROS2

参考 ROS2 官方安装指南：

> [ROS2 Humble 安装教程](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html)

### 编译

```bash
# 克隆仓库（按上节选择版本：V3 用 master，V2 用 V2 分支）
git clone -b master https://github.com/tlibot-cn/tl_robot_ros2.git ~/tl_robot_ros2_cpp

# 编译
cd ~/tl_robot_ros2_cpp
colcon build
source install/setup.bash
```

编译完成后即可进行各功能包的运行操作。

### 安装格式化工具

```bash
sudo apt install clang-format
pip install black isort ruff
```

## 代码规范

项目统一使用以下格式化配置，所有成员在提交前需确保代码格式一致。

### CI 格式检查

仓库已接入 GitHub Actions（`.github/workflows/ci.yml`）：push 到 master/dev、
提交 PR 时自动执行格式检查（纯文档变更不触发），格式不合格会阻断合并；
同时以矩阵方式编译 `tl_driver`（`linux-x86_64` + `linux-arm64`，复用
`.github/workflows/build.yml`），编译失败同样阻断合并。发布流程见
`.github/workflows/release.yml`（打版本标签触发，发版前先跑同一套双架构构建）。提交前本地先跑一遍格式化：

```bash
./scripts/format-cpp.sh
black .
```

> `isort .`（import 排序）不纳入 CI 强制检查——仓库历史 import 顺序存在漂移，需排序时自行运行即可。

### C++ 格式

- 配置：`.clang-format`（clang-format v14）
- Allman 大括号风格，2 空格缩进，120 列宽限制
- CI 强制格式检查，提交时请先本地格式化

手动格式化（自动跳过 SDK 库头文件 `lib/include/`）：
```bash
./scripts/format-cpp.sh                          # 格式化所有 C++ 文件
./scripts/format-cpp.sh src/tl_driver/src/       # 格式化指定目录
./scripts/format-cpp.sh src/tl_driver/src/node/driver_node.cpp  # 格式化指定文件
```

### Python 格式

- 配置：`pyproject.toml`（Black / Ruff / isort）
- 4 空格缩进，100 列宽限制

手动格式化：
```bash
ruff format src/
# 或
black src/
# 需要时再排序 import（非 CI 强制）
isort src/
```

## 运行

### 真实机械臂

```bash
source ~/tl_robot_ros2_cpp/install/setup.bash
ros2 launch tl_bringup tl_<arm_type>_bringup.launch.py
```

`<arm_type>` 可选：`tcb605`、`tcb605f`、`tcb605l`、`tcb605lf`、`tcb605lv`、`tcb605lvf`、`tcb605v`、`tcb605vf`、`tcb610`、`tcb610f`、`tcb610v`、`tcb610vf`、`tcb705`、`tcb705f`、`tcb705l`、`tcb705lf`、`tcb705lv`、`tcb705lvf`、`tcb705v`、`tcb705vf`、`tcb710`、`tcb710f`、`tcb710v`、`tcb710vf`

**修改通信参数**：编辑 `src/tl_driver/config/` 下对应型号的 YAML，修改 `arm_ip`、`arm_port` 等参数。

### MoveIt2 + RViz 虚拟控制

```bash
source ~/tl_robot_ros2_cpp/install/setup.bash
ros2 launch tl_<arm_type>_config demo.launch.py
```

替换 `<arm_type>` 为对应型号名称。

### Gazebo 仿真

```bash
source ~/tl_robot_ros2_cpp/install/setup.bash
ros2 launch tl_gazebo gazebo_<arm_type>_demo.launch.py
```

## 工作空间结构

```
tl_robot_ros2_cpp/
├── src/           # ROS2 功能包源码
├── build/         # 编译中间产物（已 gitignore）
├── install/       # 编译输出（已 gitignore）
└── log/           # 编译日志（已 gitignore）
```

各功能包的详细用途请参见 [`src/README.md`](src/README.md)。

## 安全注意事项

- 每次使用前检查机械臂安装情况，包括固定螺丝是否松动
- 机械臂运行过程中，人员不可处于机械臂工作范围内
- 不使用时将机械臂置于安全位置并断开电源

## 许可与联系

**许可证**： Apache License 2.0

**公司官网**：[https://www.tlibot.com/](https://www.tlibot.com/)

**四川天链机器人股份有限公司**

如有问题，请在仓库 issue 提出或联系包维护者。
