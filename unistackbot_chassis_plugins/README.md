# 通用舵轮底盘插件

`unistackbot_chassis_plugins/swerve_chassis` 实现 UniStackBot ABI v6 的 `BodyTwist`、`Stop` 和 `Resume`。舵向关节接收位置命令，驱动轮接收角速度命令。插件按资源名绑定通道和观测。至少配置两个轮模块，可独立声明轮心坐标、转向角限位、偏置、符号与防滑姿态。偏置表示轮子朝车体前方时的关节读数，正转向符号与车体坐标系 `atan2(vy, vx)` 一致。

逆解先计算每个轮心的刚体平面速度。分支模式 0 按实测角就近选择滚动方向，模式 1 增加低速分区确认、换支迟滞及近瞬心轮保持。最小二乘正解假定轮子无侧滑，以观测轮速与舵角估计车体速度，返回秩、残差和条件数。也可调用一阶低通滤波器。正解是轮速估计，不能替代独立的位姿观测。

大角度转向切换先制动，保持制动起点的舵向并投影剩余速度，再对齐新方向。部件命令过期后平滑降至静止。`Stop` 锁存并保持实测舵向，`Resume` 在有有效观测且制动结束后重锚。统一控制器的急停服务仍按宿主自身的急停策略工作。停用时，宿主关闭周期交接后插件在时间预算内收敛规划器，生命周期回执仅确认终态命令。阈值和限幅均以 SI 单位或弧度给出。

## 构建与离线测试

用已安装 `unistackbot_common` 和 `unistackbot_contract` 6 的前缀构建，系统依赖 Eigen 3 和 yaml-cpp。

```bash
cmake -S . -B build -DCMAKE_PREFIX_PATH=/path/to/install -DBUILD_TESTING=ON
cmake --build build
ctest --test-dir build --output-on-failure
```

## R1 Pro 三舵轮仿真

[R1 Pro 预设](config/r1_pro_chassis.yaml) 可在完整多仓工作区中显式选用。默认 R1 Pro 控制器的算法映射保持原样。

```bash
ros2 launch unistackbot_bringup robot.launch.py \
  robot:=r1_pro backend:=mujoco mode:=split algorithm_profile:=swerve_chassis
```

向 `/chassis_controller/command` 发布 `Command`（`cmd_type=3`）并填充命令身份和有效期。使用 `twist[0]`、`twist[1]`、`twist[5]` 分别提供车体坐标系纵向、横向和偏航速度。
