# 2.5.22 振荡审计与移动质量影响

2026-11-29。对象是双轴被动轴承实验台。本轮依据源码、固定输入复现、数学导数核对和原始资料；没有连接实物，没有以仿真收敛作为实物结论。

## 已确认的问题与修正

1. **普通 PID 的小幅制动被清零。** 旧分配器在纠偏向量低于 1°进入/0.5°退出的方位回差阈值时，直接把俯仰归中，连非零 D 项和小配平量也被丢弃。这里的阈值是纠偏输出角，不是机体角度。固定输入从 −0.2°变成 0°，间隔 10 ms，Kd=0.12、滤波 0.03 s 时，D 已是 −0.6°，旧版仍发 1500 µs，新版为 1496 µs。现在回差只保持方位，俯仰保留沿该方向的有符号投影。
2. **力矩模式的阻尼轴错位。** 2.5.15 交换了 `gimbalLean` 的实物 X/Y，解析角速度没有同步交换。竖直时只给陀螺 X=4°/s，物理倾角 X 的导数应是 −4°/s；Kd=0.01 时，旧版把 +0.04 N·m 的 D 给了 Y，新版给 X。使用独立四元数积分后的倾角差分核对了竖直、倾斜姿态和三个陀螺轴。
3. **吸气模式抗积分坐标缺少推力符号。** 输出已乘 `thrustSign`，残差未乘，受阻时可能持续积累。固定阻塞输入下，10 秒积分由约 1.998°变为约 0.068°，剩余量对应原有半个 PWM 量化容差。默认 Ki=0 时此项不会积累，但开启积分后需要正确处理。
4. **收敛减油门可能切掉制动能力。** 旧目标油门公式允许负误差变化率把请求压至零；D 即便保留，也可能没有推力来制动。现在联动运行的请求下限为配置的基础油门，收敛仍可降低额外增量；起动仍从零限速上升，历史输入不能加油门，停止和故障保持停止语义。基础油门本身是否足够没有实测，25%不等于已确认的起转阈值或推力。
5. **转向中分配公式切换。** 旧版方位误差大于 5°才投影，其余情况使用最终目标俯仰。现在先限制本拍可发送方位指令，再统一投影，去除这一切换。PWM 指令仍不等于实测舵角。

前两项分别影响普通角度模式和推力力矩模式。没有同一振荡事件的实物录制，不能确定各项对现场振荡的占比。

## 算法选择与适用边界

采用**测量微分 PD + 受限向量投影分配 + 分配残差抗积分饱和**，保留既有低通、行程、限速和方位回差。默认 Kp=0.6、Ki=0、Kd=0.12 保持不变。

二维纠偏向量为 v，本拍受限方位的单位向量为 b，俯仰需求取 `dot(v,b)`。小纠偏冻结方位选择，但继续输出可实现的制动和配平分量。剩余向量供抗积分处理，吸气时也转回 PID 坐标。

这是现有机构的局部分配修正，不是 KPCA/MPC 复现，没有证明含回差、量化与限位的整个系统全局连续或稳定。弱向量的正交分量仍需超过回差阈值才会转向；实体舵机死区也可能大于几微秒的变化。

## 电机和舵机移动为什么会影响振荡

此台架应绕轴承支点分析，不能直接照搬自由飞行器绕总重心的模型。云台运动会同时改变移动刚体的质心位置、重力矩、惯量与轴间耦合；加减速还向机体传递反作用。转子旋转时可能叠加依赖转速的陀螺效应。等效推力方向相同的两组舵角，不保证其重心与机械反作用相同。

在统一坐标系中，关于支点的重力矩为 `tau_g = sum(r_i(q) × m_i*g)`，总重心为 `r_c(q)=sum(m_i*r_i(q))/sum(m_i)`。完整动力学还有机体与云台加速度的耦合项，单个固定重心偏移不能代替全部效应。

仅作量级示例：移动质量 0.2 kg、其质心离转轴 30 mm、转动 20°，若总质量 1 kg，横向总重心变化约 2.05 mm，重力矩变化约 0.020 N·m。这些是假设数字，不是本机测量。

低油门会减小推力纠偏能力，移动质量引起的重力矩却不会按油门同比减小。因此有效控制效能应考虑 `d(tau_thrust+tau_gravity)/dq`，而不只是推力项。本轮通过减少零附近不必要转向、保留制动和基础油门处理明确的软件问题；没有填入猜测的重心前馈参数，也没有改用户已有标定、行程或非对称输出比例。

仍缺少移动机构质量/质心、实际舵角与跟随延迟、振荡频率及同期姿态/陀螺/PID/油门记录。没有这些证据，暂不能确定重心补偿系数、增益调度、加速度整形参数或陷波频率。

## 原始论文与其他项目参考

| 资料 | 阅读范围、采用与限制 |
|---|---|
| NASA，[Simulation-Based Analysis and Prediction of Thrust Vector Servoelastic Coupling](https://ntrs.nasa.gov/api/citations/20230009355/downloads/M20-7916_Paper.pdf) | 已读引言和耦合方程。移动发动机惯性载荷与执行器滞后能参与结构耦合；采用“执行器不能视作理想角度源”的要求。大型柔性火箭的特定共振没有被认定为本台架故障。 |
| Sasaki 等，2023，[Adaptive Thrust Vector Control for Deorbiting Space Debris Using a Gimbaled Thruster](https://www.jstage.jst.go.jp/article/jesa/1/0/1_52/_article/-char/en) | 已核对作者摘要：质量、惯量和推力点相对重心的位置影响控制效能。完整 PDF 未取得，未实现或声称复现其自适应控制器。 |
| [ADCS Design for a Sounding Rocket with Thrust Vectoring](https://link.springer.com/article/10.1007/s42496-023-00161-w) | 已读控制设计及执行器建模部分。采用将执行器动态纳入判断的原则，未复制其自由飞行增益。 |
| [KPCA for Thrust Vectoring Systems Exhibiting Singular Points](https://arxiv.org/html/2411.01944v2) | 已读分配映射和奇异点讨论。参考其对分配连续性的重视；其特定系统的稳定性证明不能直接用于本项目。 |
| Hueber、Huser，2025，[Experimental Validation of a Flexure-Based Gimbal](https://www.eucass.eu/component/docindexer/?id=7222&task=download) | 已读实际机构、振动及验证讨论。支持独立验证机械动态；未采用其频率和驱动参数作为本台架参数。 |
| PX4，[ControlAllocator.cpp](https://github.com/PX4/PX4-Autopilot/blob/main/src/modules/control_allocator/ControlAllocator.cpp) 与 [控制器结构](https://docs.px4.io/main/en/flight_stack/controller_diagrams) | 查阅分配、执行器限速和反馈状态，也核对了测量微分和抗饱和。采用职责划分思路，没有接入整套 PX4。 |
| ArduPilot，[AC_PID.cpp](https://github.com/ArduPilot/ardupilot/blob/master/libraries/AC_PID/AC_PID.cpp) 与 [AP_Math/control.cpp](https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_Math/control.cpp) | 查阅滤波、饱和及输入整形。参考约束处理思想，没有直接复制 GPL 源码，也没有在缺少测量时增加整形参数。 |
| PREDICT-EPFL，[PolyMPC TVC 示例](https://github.com/PREDICT-EPFL/polympc/blob/master/docs/source/applications.rst) | 已核对其状态、惯量、力臂和舵角/舵速约束。其六自由度模型不等于被动轴承台架。示例链接的旧 `EPFLRocketTeam/tvc_drone` 仓库当前为 404，未声称访问成功。 |
| fdiwth，[TVC drone 控制说明](https://github.com/fdiwth/tvc-drone/blob/main/docs/en/Software.md) 与 [LQR 计算源码](https://github.com/fdiwth/tvc-drone/blob/main/apps/python/lqr_compute.py) | 核对了其质量、惯量、力臂和状态空间建模。参考以物理参数构造控制器的方式；其固定参数、自由飞行 LQI 增益不能直接套用，也不能据文档宣称 LQR 无需调试。 |

本轮选择 PD 加分配修正，因为已有可直接复现的反馈通路错误，而现有参数不足以支持可信的 LQR/MPC/自适应补偿。

## 回滚与验证

- 优化前飞控 `b6d6541dd69743daa41fb6c8d16fedc88ad572ad`，Studio `e835dc094e587412faf75bd36bedee9e045b68ec`，均在 GitHub `codex/oscillation-baseline-20261129`。
- 优化分支 `codex/oscillation-continuous-feedback-20261129`，实际目录仍是 `D:/Code/TVC_Electronics-legacy/TVC_Electronics` 与 `D:/Code/TVC-Studio-legacy`。
- 对照源 `tests/oscillation-probe.cpp`；结果在 `D:/Code/TVC-Build/oscillation-20261129`。这是固定输入软件复现，不是台架收敛曲线。
- 验证明细见该目录 `verification-summary.json`。宿主复用既有硬件桩及 Arduino 前置声明，函数体与头文件来自本轮源码，不等于正式 ESP32 构建。
- 旧 `servo-travel-routing.test.cpp` 依赖已删除的 `StartupPreposition.h`，无法编译；没有为了测试恢复已取消的预定位。有效行程由当前 `azimuth-half-turn.test.cpp` 检查。
- 未编译 ESP32 镜像、未烧录、未连接或驱动实物，没有声称实物振幅下降了某个百分比。
