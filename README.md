# Sampled Contact Control

**阻抗、导纳与离散测力条件下的机器人接触稳定性。** 这个项目提供可独立调用的 C++14 控制律、基于官方 UR16e 惯性参数的 MATLAB 分析，以及 MuJoCo 六关节动力学复核。所有默认示例均可离线运行。

The first study asks whether force measurements with the same mean age can produce different contact stability. It includes the controller code, the pinned robot description, experiments and machine-readable results.

![MuJoCo contact growth rates against timing and damping](simulation/results/delay-order.png)

图中 0 表示本周期测力，1 表示上一周期测力。增长率大于零表示局部小扰动逐周期放大。前三组各有一半旧数据，最后一组始终使用旧数据。

| 从这里开始 | 对应内容 |
| --- | --- |
| [研究问题、证据和边界](docs/contact-stability.md) | 研究动机、1,200 个参数组合、阻尼选择与可证伪的后续实验 |
| [MATLAB 仿真](matlab/run_contact_study.m) | 刚体质量矩阵、末端雅可比、接触线性化和离散稳定边界 |
| [MuJoCo 复核](simulation/verify_mujoco.py) | 在完整六关节机构上施加单边接触力，并和 MATLAB 逐项核对 |
| [原始 UR 实机实验记录](docs/ur-hardware-experiments.md) | 项目演化前的实验说明，包括 RTDE 接口、轨迹控制和装配代码 |

从仓库根目录复现研究结果：

```sh
matlab -batch "addpath('matlab'); run_contact_study;"
uv run --python 3.12 --with mujoco==4.1.0 --with numpy python simulation/verify_mujoco.py
uv run --python 3.12 --with matplotlib --with numpy python simulation/plot_delay_results.py
```

已验证环境为 MATLAB R2025b、Python 3.12、MuJoCo 4.1.0 和 Windows。MATLAB 部分使用基础矩阵运算及随 MATLAB 提供的 XML 读取接口。已生成的结果随仓库提供。

## 独立运行阻抗与导纳控制算法

算法入口在 [AxisCompliance.hpp](src/ur_impedance_control/include/AxisCompliance.hpp)。第一版针对单个平移轴，单位采用 m、s、N。外力正方向与坐标正方向一致。多条解耦的平移轴可分别调用。以下实验只需要 C++14 和 CMake。

两种实现使用同一个目标动力学。令偏差 `e = x - x_ref`，则

```text
M e_ddot + B e_dot + K e = F_ext
```

| 接口 | 输入 | 输出与使用条件 |
| --- | --- | --- |
| `admittanceStep` 导纳 | 环境施加的外力、上一步偏差和速度、采样周期 | 用后向欧拉法求出新偏差和速度。位置伺服的指令为 `x_ref + e`。第一次调用可从零偏差开始。 |
| `impedanceForce` 阻抗 | 实测位置和速度、参考位置/速度/加速度、轴向等效质量、外力 | 输出执行器力，假设补偿后的对象满足 `m x_ddot = F_cmd + F_ext`。取 `m = M` 时外力反馈项为零。 |

原有 `impedance_controller.cpp` 把实测力积分成虚拟运动，再通过雅可比和 `servoJ` 执行。从外环信号流看，这是导纳实现。新增阻抗接口的输出单位是 N，接到实机需要另行实现并验证力或力矩执行层。算法中的单轴等效质量、零延迟测力和理想执行条件界定了下面结果的适用范围。

从仓库根目录构建并运行（Windows PowerShell，使用 Ninja）：

```powershell
cmake -S src/ur_impedance_control -B build/offline -G Ninja -DSCC_BUILD_ROBOT=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build build/offline
ctest --test-dir build/offline -V
.\build\offline\compliance_response.exe | Set-Content -Encoding ascii build/offline/response.csv
```

对照程序以 8 ms 为周期，在第 1 至 2 秒施加 +4 N 方波，参数为 M = 2 kg、B = 40 N·s/m、K = 200 N/m。理论静态偏移为 20 mm。CSV 每行给出区间末时刻、该区间外力、导纳位移指令、阻抗对象位移和执行器力。导纳使用理想位置跟踪假设，阻抗使用 3 kg 点质量对象，对每个采样区间内保持的力作精确积分。测试用临界阻尼系统的连续时间解析解分别核对两条曲线，同时检验移动参考、静态平衡、零刚度自由质量以及变步长下导纳模型的离散能量收支。
