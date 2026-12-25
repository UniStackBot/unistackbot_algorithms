# unistackbot_algorithms

[UniStackBot](https://github.com/UniStackBot/UniStackBot) 以机器人模型和统一控制契约为基础，以纯 C++ 实时控制为核心。本仓负责可选运动学库和参考求解器。详见 [发布记录](CHANGELOG.md)。

**UniStackBot 生态的官方通用运动学库与参考求解器仓库**：集中提供与控制框架主仓解耦的运动学正逆解（FK / 数值 IK / TRAC-IK / IKFast 解析解）、移动底盘运动学（含多舵轮解算）与双臂全身阻尼最小二乘（DLS）参考实现。

本仓库是**完全可选的按需扩展仓**：
- 内部**仅依赖 [unistackbot_common](https://github.com/UniStackBot/unistackbot_common)**（零依赖主框架 `UniStackBot`、零依赖 `unistackbot_interfaces` 与硬件层）；
- 主框架 `UniStackBot` 的核心运行、内置适配器（`joint_position_adapter` / `external_algorithm_adapter`）与 10/10 端到端验收**不强依赖本仓**；
- 当本仓存在于工作区中时，`unistackbot_controller` 会自动检测并顺带编译只读末端正运动学广播器 `ee_state_broadcaster`（开启 `BUILD_DEBUG_TOOLS` 后另编译 `fk_tool`）。

```mermaid
flowchart LR
  COMMON["unistackbot_common<br/>(零ROS基础组件 + ABI v6契约)"]
  ALG["unistackbot_algorithms (本仓)<br/>FK · TRAC-IK · IKFast · BaseKinematics · DualArm DLS"]
  TEAM["各业务团队独立算法仓<br/>(手臂 / 底盘 / 灵巧手 / 人形WBC)"]

  ALG --> COMMON
  TEAM --> COMMON
  TEAM -. 可按需复用 FK/IK 库 .-> ALG
```

---

## 一、包与核心模块

| 目录 / 包名 | 职责 | 核心模块 |
|---|---|---|
| [unistackbot_algorithm/](unistackbot_algorithm/README.md) | 通用运动学接口与基础数学库 | `urdf_fk/`（基于 URDF/KDL 的正运动学与雅可比）、`ik_solver/`（抽象求解器接口与冗余偏好）、`ik_result/`（统一求解返回码与健康评级）、`base_kinematics/`（移动底盘接口）、`chassis/`（底盘求解接口）、`whole_body/`（全身求解接口） |
| [unistackbot_algorithm_solvers/](unistackbot_algorithm_solvers/README.md) | 求解器插件与具体数值/解析实现 | `trac_ik_solver/`（内嵌 TRAC-IK + NLopt 数值逆解）、`analytic_piper/`（Piper 6 轴球腕 IKFast 解析解）、`base_kinematics/`（通用与 N-舵轮运动学解算）、`whole_body/dualarm_dls.hpp`（双臂 DLS 全身求解参考）、`ik_plugins/`（pluginlib 求解器插件导出） |
| [unistackbot_chassis_plugins/](unistackbot_chassis_plugins/README.md) | 纯 CMake 的通用舵轮底盘控制 | N 舵轮正逆解、限速与制动状态机、ABI v6 BodyTwist 插件 |
| [unistackbot_wbc_plugins/](unistackbot_wbc_plugins/README.md) | 纯 CMake 的形态无关全身控制与规划 | Pinocchio 约减模型、预分配 Eigen ADMM+KKT 精修 QP、3 层 HQP、球/平面自碰撞屏障、Ruckig 关节/多末端同步规划与 ABI v6 `wbc_arm` 插件 |

---

## 二、系统依赖与构建

### 1. 前置依赖

- Ubuntu 22.04 + ROS 2 Humble
- 系统数学与运动学库：`libeigen3-dev`、`liborocos-kdl-dev`、`libnlopt-cxx-dev`、`ros-humble-kdl-parser`、`ros-humble-urdf`
- 内部依赖：仅需同工作区中存在 [unistackbot_common](https://github.com/UniStackBot/unistackbot_common)

### 2. 独立构建与离线求解器测试

算法构建只需将 `unistackbot_common` 与本仓放入工作区 `src/`。下方 Piper 测试另需 [模型仓](https://github.com/UniStackBot/unistackbot_robots) 和 `ros-humble-xacro`。从工作区根目录开始执行。

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-up-to unistackbot_algorithm_solvers
source install/setup.bash

colcon build --packages-select unistackbot_description
source install/setup.bash
bash src/unistackbot_algorithms/unistackbot_algorithm_solvers/analytic_piper/test/run_wrist_check_test.sh
```

> 提示：
> - 若采用非标准多仓目录布局，可通过环境变量 `UNISTACKBOT_COMMON_DIR=/path/to/unistackbot_common` 指定公共仓路径；
> - 若在完整 6 仓工作区中只想编译精简核心 5 仓、跳过本仓，请在 `colcon build` 时传入 `--packages-ignore unistackbot_algorithm unistackbot_algorithm_solvers unistackbot_chassis_plugins`。

---

## 三、多团队如何编写自己的独立算法插件仓？

实际工程协作中，手臂组、底盘组、末端/灵巧手组、人形 WBC / RL 组建议**按控制域各自建独立仓库**，直接实现 `unistackbot_contract` 的 ABI v6 `ControlAlgorithm` 5 方法契约，并通过 `qualify_algorithm_plugin --check-rt-safe` 三关准入，无需把业务代码合入本仓或主框架仓：

- 标准 3 层算法仓模板：[templates/external_algorithm_plugin](https://github.com/UniStackBot/UniStackBot/tree/unistackbot_22.04/templates/external_algorithm_plugin)
- 算法插件编写指南：[writing_control_algorithm_plugin.md](https://github.com/UniStackBot/UniStackBot/blob/unistackbot_22.04/docs/guides/writing_control_algorithm_plugin.md)
- 多仓协作工作区规范：[multirepo_workspace_guide.md](https://github.com/UniStackBot/UniStackBot/blob/unistackbot_22.04/docs/guides/multirepo_workspace_guide.md)

---

## 四、目录结构

```text
unistackbot_algorithms/
├── LICENSE
├── README.md
├── unistackbot_algorithm/           # 通用 FK / IK / 底盘 / 全身接口与基础库
│   ├── urdf_fk/
│   ├── ik_solver/
│   ├── ik_result/
│   ├── base_kinematics/
│   ├── chassis/
│   └── whole_body/
└── unistackbot_algorithm_solvers/   # 数值/解析求解器与 pluginlib 实现
    ├── trac_ik_solver/              # vendored TRAC-IK
    ├── analytic_common/
    ├── analytic_piper/              # Piper IKFast 解析解
    ├── base_kinematics/             # N-steer 舵轮与底盘运动学
    ├── whole_body/                  # DualArm DLS
    └── ik_plugins/
```

---

## 五、UniStackBot 生态仓库导航

| 仓库 | 定位 |
|---|---|
| [unistackbot_common](https://github.com/UniStackBot/unistackbot_common) | 零 ROS 实时基础组件与 ABI v6 控制算法契约 |
| [unistackbot_interfaces](https://github.com/UniStackBot/unistackbot_interfaces) | ROS 2 消息与服务定义 |
| [unistackbot_hardware](https://github.com/UniStackBot/unistackbot_hardware) | 零 ROS 硬件总线、电机协议与安全状态机 |
| [unistackbot_robots](https://github.com/UniStackBot/unistackbot_robots) | 开源多形态机器人 URDF / MuJoCo 模型资产 |
| [UniStackBot](https://github.com/UniStackBot/UniStackBot) | 控制框架主仓（UnifiedController、仿真、统一启动与全栈验收） |
| [unistackbot_algorithms](https://github.com/UniStackBot/unistackbot_algorithms)（本仓） | 官方通用运动学与参考求解器 |

## 许可证

本仓库源码采用 [Apache-2.0](LICENSE) 许可证；`trac_ik_solver/vendor/trac_ik` 等内嵌第三方求解器遵循其目录内附带的原始 [LICENSE](unistackbot_algorithm_solvers/trac_ik_solver/vendor/LICENSE)。
