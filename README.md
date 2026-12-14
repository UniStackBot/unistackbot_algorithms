# unistackbot_algorithms

[运动学 SDK](unistackbot_algorithm/README.md) 提供 FK、雅可比及求解器接口。[参考实现](unistackbot_algorithm_solvers/README.md) 提供解析 IK、TRAC-IK、底盘与全身求解器。本仓只依赖 [unistackbot_common](https://github.com/UniStackBot/unistackbot_common) 这一内部仓。系统依赖包括 Humble、KDL、URDF、Eigen 和 NLopt。

把两个仓放到工作区 src 下，在工作区根目录构建。下列 StationLite 测试使用随仓夹具，无需启动机器人。

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-up-to unistackbot_algorithm_solvers
source install/setup.bash
cd src/unistackbot_algorithms
bash unistackbot_algorithm_solvers/analytic_stationlite/test/run_stationlite_ik_test.sh
```

非标准布局可设置 UNISTACKBOT_COMMON_DIR 指向 common 仓库根目录。完整工作区检测到本仓会自动编译 ee_state_broadcaster。只使用主框架和内置适配器时可省略本仓，或在构建时传入 `--packages-ignore unistackbot_algorithm unistackbot_algorithm_solvers`。
